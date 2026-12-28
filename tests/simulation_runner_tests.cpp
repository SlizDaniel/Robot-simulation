#include <gtest/gtest.h>
#include <robot_simulation/simulation_runner.hpp>
#include <robot_simulation/math_constants.hpp>

#include <limits>
#include <stdexcept>

#include "helpers.hpp"

namespace robot_simulation {
namespace {
SceneConfig makeConfig() {
    return {
        {100.0, 100.0},
        {{0.0, 0.0, 0.0}, {2.0, 2.0}, {2.0, 0.0}},
        {},
        0.5,
        3,
        {0.0, 0.0, 0.2}
    };
}
}

TEST(SimulationRunnerTests, StartsWithConfigurationState) {
    const SceneConfig config = makeConfig();

    const SimulationRunner runner(config);

    EXPECT_EQ(runner.getControlMode(), ControlMode::Reactive);
    const Pose pose = runner.getRobotPose();
    const Velocity velocity = runner.getRobotVelocity();
    EXPECT_DOUBLE_EQ(pose.x, config.robot.pose.x);
    EXPECT_DOUBLE_EQ(pose.y, config.robot.pose.y);
    EXPECT_DOUBLE_EQ(pose.theta, config.robot.pose.theta);
    EXPECT_DOUBLE_EQ(velocity.linear_velocity, config.robot.velocity.linear_velocity);
    EXPECT_DOUBLE_EQ(velocity.angular_velocity, config.robot.velocity.angular_velocity);
    EXPECT_EQ(runner.getSimulationStep(), 0U);
    EXPECT_DOUBLE_EQ(runner.getSimulationTime(), 0.0);
    EXPECT_FALSE(runner.isStopped());
    ASSERT_EQ(runner.getTrajectory().size(), 1U);
    EXPECT_DOUBLE_EQ(runner.getTrajectory().front().x, config.robot.pose.x);
}

TEST(SimulationRunnerTests, ExposesConfigurationAsIndependentCopy) {
    const SceneConfig config = makeConfig();
    SimulationRunner runner(config);

    SceneConfig exposed = runner.getSceneConfig();
    exposed.robot.pose.x = 42.0;
    runner.update();

    EXPECT_DOUBLE_EQ(runner.getSceneConfig().robot.pose.x, config.robot.pose.x);
    EXPECT_DOUBLE_EQ(runner.getSceneConfig().dt, config.dt);
}

TEST(SimulationRunnerTests, DescribesMountedSensorsInMeasurementOrder) {
    SimulationRunner runner(makeConfig());
    const std::vector<SensorDescription> sensors = runner.getSensorDescriptions();

    ASSERT_EQ(sensors.size(), 3U);
    EXPECT_EQ(sensors[0].role, "front_left");
    EXPECT_EQ(sensors[1].role, "front");
    EXPECT_EQ(sensors[2].role, "front_right");
    for (std::size_t i = 0; i < sensors.size(); ++i) {
        EXPECT_EQ(sensors[i].id, i);
        EXPECT_DOUBLE_EQ(sensors[i].relative_pose.x, 0.0);
        EXPECT_DOUBLE_EQ(sensors[i].relative_pose.y, 0.0);
        EXPECT_DOUBLE_EQ(sensors[i].min_distance, 0.02);
        EXPECT_DOUBLE_EQ(sensors[i].max_distance, 4.0);
        EXPECT_DOUBLE_EQ(sensors[i].field_of_view, pi / 12.0);
    }
    EXPECT_NEAR(sensors[0].relative_pose.theta, pi / 4.0, tolerance);
    EXPECT_DOUBLE_EQ(sensors[1].relative_pose.theta, 0.0);
    EXPECT_NEAR(sensors[2].relative_pose.theta, -pi / 4.0, tolerance);

    const SimulationUpdate update = runner.update();
    ASSERT_EQ(update.raycast_results.size(), sensors.size());
    const json snapshot_json = json::parse(SnapshotToJson(runner.getSimulationSnapshot()));
    const json& results = snapshot_json.at("update").at("raycast_results");
    for (std::size_t i = 0; i < sensors.size(); ++i) {
        EXPECT_EQ(results.at(i).at("sensor_id"), sensors[i].id);
    }
}

TEST(SimulationRunnerTests, ObservesFrontBeamAndSeedsSafeFootprint){
    SceneConfig config = makeConfig();
    config.environment_size = {20.0, 20.0};
    config.obstacles.push_back({{5.0, 0.0, 0.0}, {2.0, 2.0}});
    SimulationRunner runner(config);
    EXPECT_THROW(runner.getObservedGrid(), std::logic_error);

    const MappingMeasurement measurement = runner.observe(0.5);
    const ObservedGrid& grid = runner.getObservedGrid();

    EXPECT_EQ(measurement.status, MeasurementStatus::Hit);
    EXPECT_EQ(measurement.step, 0U);
    EXPECT_NEAR(measurement.distance, 4.0, tolerance);
    EXPECT_EQ(grid.getCellState({-1, -1}), CellState::Free);
    EXPECT_EQ(grid.getCellState({-3, -1}), CellState::Unknown);
    EXPECT_EQ(grid.getCellState({6, 0}), CellState::Free);
    EXPECT_EQ(grid.getCellState({8, 0}), CellState::Occupied);
    EXPECT_EQ(grid.getCellState({9, 0}), CellState::Unknown);
    EXPECT_EQ(runner.getSimulationStep(), 0U);

    const std::size_t revision = grid.getRevision();
    runner.observe(0.5);
    EXPECT_EQ(runner.getObservedGrid().getRevision(), revision);
    EXPECT_THROW(runner.observe(1.0), std::invalid_argument);
    EXPECT_EQ(runner.getObservedGrid().getRevision(), revision);

    runner.reset();
    EXPECT_THROW(runner.getObservedGrid(), std::logic_error);
}

TEST(SimulationRunnerTests, ObservesCurrentPoseAfterAnAcceptedStep){
    SceneConfig config = makeConfig();
    config.obstacles.push_back({{6.0, 0.0, 0.0}, {2.0, 2.0}});
    SimulationRunner runner(config);

    const MappingMeasurement first = runner.observe(0.5);
    ASSERT_TRUE(runner.update().step_accepted);
    const MappingMeasurement second = runner.observe(0.5);

    EXPECT_EQ(first.step, 0U);
    EXPECT_EQ(second.step, 1U);
    EXPECT_NEAR(first.sensor_pose.x, 0.0, tolerance);
    EXPECT_NEAR(second.sensor_pose.x, runner.getRobotPose().x, tolerance);
    EXPECT_NEAR(second.distance, 5.0 - runner.getRobotPose().x, tolerance);
    EXPECT_EQ(runner.getObservedGrid().getCellState({10, 0}), CellState::Occupied);
}

TEST(SimulationRunnerTests, AcceptedManualStepSeedsTheNewFootprint){
    SimulationRunner runner(makeConfig());
    runner.observe(0.5);
    ASSERT_EQ(runner.getObservedGrid().getCellState({-3, -1}), CellState::Unknown);

    runner.setManualVelocity({-1.0, 0.0});
    ASSERT_TRUE(runner.update().step_accepted);

    EXPECT_EQ(runner.getObservedGrid().getCellState({-3, -1}), CellState::Free);
    EXPECT_EQ(runner.getObservedGrid().getCellState({-3, 1}), CellState::Free);
    EXPECT_EQ(runner.getObservedGrid().getCellState({-4, -1}), CellState::Unknown);
}

TEST(SimulationRunnerTests, AcceptedReactiveStepSeedsTheNewFootprint){
    SimulationRunner runner(makeConfig());
    runner.observe(0.5);
    ASSERT_EQ(runner.getObservedGrid().getCellState({3, 1}), CellState::Unknown);

    ASSERT_TRUE(runner.update().step_accepted);

    EXPECT_EQ(runner.getObservedGrid().getCellState({3, 1}), CellState::Free);
}

TEST(SimulationRunnerTests, RejectedStepDoesNotSeedTheAttemptedFootprint){
    SceneConfig config = makeConfig();
    config.obstacles.push_back({{-2.25, 0.0, 0.0}, {2.0, 2.0}});
    SimulationRunner runner(config);
    runner.observe(0.5);
    const std::size_t revision = runner.getObservedGrid().getRevision();

    runner.setManualVelocity({-1.0, 0.0});
    ASSERT_FALSE(runner.update().step_accepted);

    EXPECT_EQ(runner.getObservedGrid().getRevision(), revision);
    EXPECT_EQ(runner.getObservedGrid().getCellState({-3, -1}), CellState::Unknown);
}

TEST(SimulationRunnerTests, AcceptedStepDoesNotCreateAnObservedMap){
    SimulationRunner runner(makeConfig());

    ASSERT_TRUE(runner.update().step_accepted);

    EXPECT_THROW(runner.getObservedGrid(), std::logic_error);
}

TEST(SimulationRunnerTests, FootprintBeyondTheCellLimitKeepsTheStepAndTheMap){
    SimulationRunner runner(makeConfig());
    runner.observe(0.00325);
    const std::size_t columns = runner.getObservedGrid().getColumnCount();

    runner.setManualVelocity({-1.0, 0.0});
    SimulationUpdate update{};
    ASSERT_NO_THROW(update = runner.update());

    EXPECT_TRUE(update.step_accepted);
    EXPECT_NEAR(runner.getRobotPose().x, -0.5, tolerance);
    const ObservedGrid& grid = runner.getObservedGrid();
    EXPECT_EQ(grid.getCellState(grid.getCellId({-1.4, 0.5})), CellState::Unknown);
    EXPECT_EQ(runner.getObservedGrid().getColumnCount(), columns);
}

TEST(SimulationRunnerTests, AcceptedManualStepMapsWhatTheSensorSees){
    SimulationRunner runner(makeConfig());
    runner.observe(0.5);
    ASSERT_EQ(runner.getObservedGrid().getCellState({8, 0}), CellState::Unknown);

    runner.setManualVelocity({1.0, 0.0});
    ASSERT_TRUE(runner.update().step_accepted);

    EXPECT_EQ(runner.getObservedGrid().getCellState({8, 0}), CellState::Free);
}

TEST(SimulationRunnerTests, ManualTurnRevealsANewDirection){
    SimulationRunner runner(makeConfig());
    runner.observe(0.5);
    ASSERT_EQ(runner.getObservedGrid().getCellState({0, 6}), CellState::Unknown);

    runner.setManualVelocity({0.0, pi});
    ASSERT_TRUE(runner.update().step_accepted);

    EXPECT_EQ(runner.getObservedGrid().getCellState({0, 6}), CellState::Free);
}

TEST(SimulationRunnerTests, ManualStepMapsWithBothSideSensors){
    SimulationRunner runner(makeConfig());
    runner.observe(0.5);
    ASSERT_EQ(runner.getObservedGrid().getCellState({4, 4}), CellState::Unknown);
    ASSERT_EQ(runner.getObservedGrid().getCellState({4, -5}), CellState::Unknown);

    runner.setManualVelocity({0.5, 0.0});
    ASSERT_TRUE(runner.update().step_accepted);

    EXPECT_EQ(runner.getObservedGrid().getCellState({4, 4}), CellState::Free);
    EXPECT_EQ(runner.getObservedGrid().getCellState({4, -5}), CellState::Free);
}

TEST(SimulationRunnerTests, ManualStepDoesNotCreateAnObservedMap){
    SimulationRunner runner(makeConfig());
    runner.setManualVelocity({1.0, 0.0});

    ASSERT_TRUE(runner.update().step_accepted);

    EXPECT_THROW(runner.getObservedGrid(), std::logic_error);
}

TEST(SimulationRunnerTests, ReactiveStepDoesNotMeasure){
    SimulationRunner runner(makeConfig());
    runner.observe(0.5);

    ASSERT_TRUE(runner.update().step_accepted);

    EXPECT_EQ(runner.getObservedGrid().getCellState({8, 0}), CellState::Unknown);
}

TEST(SimulationRunnerTests, ManualDrivingContinuesWhenTheMapIsFull){
    SimulationRunner runner(makeConfig());
    runner.observe(0.0043);
    const std::size_t revision = runner.getObservedGrid().getRevision();
    runner.setManualVelocity({0.0, pi});

    SimulationUpdate update{};
    ASSERT_NO_THROW(update = runner.update());

    EXPECT_TRUE(update.step_accepted);
    EXPECT_EQ(runner.getControlMode(), ControlMode::Manual);
    EXPECT_EQ(runner.getObservedGrid().getRevision(), revision);

    ASSERT_NO_THROW(update = runner.update());

    EXPECT_TRUE(update.step_accepted);
    EXPECT_GT(runner.getObservedGrid().getRevision(), revision);
}

TEST(SimulationRunnerTests, DescribesAndDrivesACustomSensorSetup){
    SceneConfig config = makeConfig();
    config.sensor_mounts = {{1.0, 0.0, 0.0}, {-1.0, 0.0, pi}};
    SimulationRunner runner(config);

    const std::vector<SensorDescription> sensors = runner.getSensorDescriptions();
    ASSERT_EQ(sensors.size(), 2U);
    EXPECT_EQ(sensors[0].role, "front");
    EXPECT_EQ(sensors[1].role, "rear");
    EXPECT_NEAR(runner.observe(0.5).sensor_pose.x, 1.0, tolerance);
    const SimulationUpdate update = runner.update();
    EXPECT_TRUE(update.step_accepted);
    EXPECT_EQ(update.raycast_results.size(), 2U);
}

TEST(SimulationRunnerTests, RejectsASceneWithoutSensors){
    SceneConfig config = makeConfig();
    config.sensor_mounts.clear();

    EXPECT_THROW(SimulationRunner{config}, std::invalid_argument);
}

TEST(SimulationRunnerTests, RejectedMapAllocationLeavesObservedStateUninitialized){
    SimulationRunner runner(makeConfig());

    EXPECT_THROW(runner.observe(0.000001), std::length_error);
    EXPECT_THROW(runner.getObservedGrid(), std::logic_error);
    EXPECT_EQ(runner.getSimulationStep(), 0U);
}

TEST(SimulationRunnerTests, SnapshotCanBeSerializedBeforeFirstStep) {
    const SceneConfig config = makeConfig();
    const SimulationRunner runner(config);

    const json snapshot_json = json::parse(SnapshotToJson(runner.getSimulationSnapshot()));

    EXPECT_EQ(snapshot_json.at("robot_pose").at("x"), config.robot.pose.x);
    EXPECT_EQ(snapshot_json.at("robot_velocity").at("linear_velocity"),
              config.robot.velocity.linear_velocity);
    EXPECT_EQ(snapshot_json.at("simulation_step"), 0U);
    EXPECT_EQ(snapshot_json.at("simulation_time"), 0.0);
    EXPECT_FALSE(snapshot_json.at("stopped"));
    EXPECT_TRUE(snapshot_json.at("update").is_null());
}

TEST(SimulationRunnerTests, SnapshotCanBeSerializedAfterStep) {
    const SceneConfig config = makeConfig();
    SimulationRunner runner(config);

    const SimulationUpdate update = runner.update();
    const json snapshot_json = json::parse(SnapshotToJson(runner.getSimulationSnapshot()));
    const json& update_json = snapshot_json.at("update");

    EXPECT_TRUE(update.step_accepted);
    EXPECT_EQ(snapshot_json.at("robot_pose").at("x"), 1.0);
    EXPECT_EQ(snapshot_json.at("simulation_step"), 1U);
    EXPECT_EQ(snapshot_json.at("simulation_time"), 0.5);
    EXPECT_FALSE(snapshot_json.at("stopped"));
    ASSERT_FALSE(update_json.is_null());
    EXPECT_EQ(update_json.at("stop_reason"), "None");
    EXPECT_TRUE(update_json.at("step_accepted"));
    ASSERT_EQ(update_json.at("raycast_results").size(), 3U);
}

TEST(SimulationRunnerTests, AdvancesWithConfiguredVelocityAndReportsFrontSensors) {
    const SceneConfig config = makeConfig();
    SimulationRunner runner(config);

    const SimulationUpdate update = runner.update();

    EXPECT_TRUE(update.step_accepted);
    EXPECT_EQ(update.stop_reason, StopReason::None);
    EXPECT_EQ(update.raycast_results.size(), 3U);
    EXPECT_NEAR(runner.getRobotPose().x, 1.0, tolerance);
    EXPECT_DOUBLE_EQ(runner.getRobotPose().y, 0.0);
    EXPECT_EQ(runner.getSimulationStep(), 1U);
    EXPECT_DOUBLE_EQ(runner.getSimulationTime(), 0.5);
    EXPECT_FALSE(runner.isStopped());
    ASSERT_EQ(runner.getTrajectory().size(), 2U);
    EXPECT_NEAR(runner.getTrajectory().back().x, runner.getRobotPose().x, tolerance);
}

TEST(SimulationRunnerTests, AppliesManualVelocityOnTheNextStep) {
    SimulationRunner runner(makeConfig());

    runner.setManualVelocity({-5.0, 0.0});

    EXPECT_EQ(runner.getControlMode(), ControlMode::Manual);
    EXPECT_EQ(runner.getSimulationStep(), 0U);
    EXPECT_DOUBLE_EQ(runner.getRobotPose().x, 0.0);
    EXPECT_DOUBLE_EQ(runner.getRobotVelocity().linear_velocity, 2.0);
    ASSERT_TRUE(runner.update().step_accepted);
    EXPECT_NEAR(runner.getRobotPose().x, -2.5, tolerance);

    runner.setManualVelocity({0.0, 2.0 * pi});
    ASSERT_TRUE(runner.update().step_accepted);
    EXPECT_NEAR(runner.getRobotPose().x, -2.5, tolerance);
    EXPECT_NEAR(runner.getRobotPose().theta, pi, tolerance);
}

TEST(SimulationRunnerTests, InvalidManualVelocityPreservesTheCurrentModeAndCommand) {
    SimulationRunner runner(makeConfig());
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double infinity = std::numeric_limits<double>::infinity();

    EXPECT_THROW(runner.setManualVelocity({nan, 0.0}), std::invalid_argument);
    EXPECT_EQ(runner.getControlMode(), ControlMode::Reactive);

    runner.setManualVelocity({1.0, 0.0});
    const Velocity invalid_commands[] = {{nan, 0.0}, {0.0, infinity},
        {-5.1, 0.0}, {0.0, 2.0 * pi + 0.1}};
    for (const Velocity& command : invalid_commands){
        EXPECT_THROW(runner.setManualVelocity(command), std::invalid_argument);
    }

    EXPECT_EQ(runner.getControlMode(), ControlMode::Manual);
    ASSERT_TRUE(runner.update().step_accepted);
    EXPECT_NEAR(runner.getRobotPose().x, 0.5, tolerance);
    EXPECT_DOUBLE_EQ(runner.getRobotPose().theta, 0.0);
}

TEST(SimulationRunnerTests, StopHoldsManualPoseAndKeepsTheObservedMap) {
    SimulationRunner runner(makeConfig());
    runner.setManualVelocity({1.0, 1.0});
    ASSERT_TRUE(runner.update().step_accepted);
    runner.observe(0.5);
    const auto revision = runner.getObservedGrid().getRevision();
    const Pose pose = runner.getRobotPose();

    runner.stop();

    EXPECT_EQ(runner.getControlMode(), ControlMode::Idle);
    EXPECT_FALSE(runner.isStopped());
    EXPECT_EQ(runner.getSimulationStep(), 1U);
    EXPECT_DOUBLE_EQ(runner.getRobotVelocity().linear_velocity, 0.0);
    EXPECT_DOUBLE_EQ(runner.getRobotVelocity().angular_velocity, 0.0);
    for (int step = 0; step < 2; ++step){
        ASSERT_TRUE(runner.update().step_accepted);
        const Pose current = runner.getRobotPose();
        EXPECT_DOUBLE_EQ(current.x, pose.x);
        EXPECT_DOUBLE_EQ(current.y, pose.y);
        EXPECT_DOUBLE_EQ(current.theta, pose.theta);
    }
    EXPECT_EQ(runner.getObservedGrid().getRevision(), revision);

    runner.reset();
    EXPECT_EQ(runner.getControlMode(), ControlMode::Reactive);
    ASSERT_TRUE(runner.update().step_accepted);
    EXPECT_NEAR(runner.getRobotPose().x, 1.0, tolerance);
}

TEST(SimulationRunnerTests, StopsAfterPredictedObstacleCollisionAndRejectsFurtherUpdates) {
    SceneConfig config = makeConfig();
    config.dt = 1.0;
    config.obstacles.push_back({{4.0, 0.0, 0.0}, {2.0, 2.0}});
    SimulationRunner runner(config);

    const SimulationUpdate update = runner.update();

    EXPECT_FALSE(update.step_accepted);
    EXPECT_EQ(update.stop_reason, StopReason::ObstacleCollision);
    EXPECT_TRUE(runner.isStopped());
    EXPECT_EQ(runner.getControlMode(), ControlMode::Idle);
    EXPECT_EQ(runner.getSimulationStep(), 0U);
    EXPECT_DOUBLE_EQ(runner.getRobotVelocity().linear_velocity, 0.0);
    EXPECT_DOUBLE_EQ(runner.getRobotVelocity().angular_velocity, 0.0);
    EXPECT_EQ(runner.getTrajectory().size(), 1U);

    runner.stop();
    EXPECT_TRUE(runner.isStopped());
    EXPECT_THROW(runner.setManualVelocity({-1.0, 0.0}), std::logic_error);
    EXPECT_THROW(runner.update(), std::logic_error);
}

TEST(SimulationRunnerTests, RejectsExcessiveCollisionSamplingWithoutChangingSession) {
    SceneConfig config = makeConfig();
    config.robot.velocity.linear_velocity = 30000.0;
    config.controller.safe_distance = 15.0;
    config.obstacles.push_back({{10.0, 0.0, 0.0}, {2.0, 2.0}});
    SimulationRunner runner(config);

    EXPECT_THROW(runner.update(), std::invalid_argument);
    EXPECT_DOUBLE_EQ(runner.getRobotPose().x, config.robot.pose.x);
    EXPECT_DOUBLE_EQ(runner.getRobotVelocity().linear_velocity,
        config.robot.velocity.linear_velocity);
    EXPECT_EQ(runner.getSimulationStep(), 0U);
    EXPECT_DOUBLE_EQ(runner.getSimulationTime(), 0.0);
    EXPECT_FALSE(runner.isStopped());
    EXPECT_FALSE(runner.getSimulationSnapshot().update.has_value());
}

TEST(SimulationRunnerTests, StopsBeforeLeavingEnvironment) {
    SceneConfig config = makeConfig();
    config.environment_size = {10.0, 10.0};
    config.robot.pose = {3.0, 0.0, 0.0};
    config.dt = 1.0;
    SimulationRunner runner(config);

    const SimulationUpdate update = runner.update();

    EXPECT_FALSE(update.step_accepted);
    EXPECT_EQ(update.stop_reason, StopReason::OutOfEnvironment);
    EXPECT_TRUE(runner.isStopped());
    EXPECT_DOUBLE_EQ(runner.getRobotPose().x, 3.0);
    EXPECT_EQ(runner.getSimulationStep(), 0U);
}

TEST(SimulationRunnerTests, ResetRestoresInitialSessionAfterStop) {
    SceneConfig config = makeConfig();
    config.dt = 1.0;
    config.obstacles.push_back({{4.0, 0.0, 0.0}, {2.0, 2.0}});
    SimulationRunner runner(config);
    runner.update();

    runner.reset();

    EXPECT_FALSE(runner.isStopped());
    EXPECT_EQ(runner.getSimulationStep(), 0U);
    EXPECT_DOUBLE_EQ(runner.getSimulationTime(), 0.0);
    EXPECT_DOUBLE_EQ(runner.getRobotPose().x, config.robot.pose.x);
    EXPECT_DOUBLE_EQ(runner.getRobotVelocity().linear_velocity, config.robot.velocity.linear_velocity);
    ASSERT_EQ(runner.getTrajectory().size(), 1U);
    EXPECT_DOUBLE_EQ(runner.getTrajectory().front().x, config.robot.pose.x);
    const SimulationSnapshot snapshot = runner.getSimulationSnapshot();
    EXPECT_FALSE(snapshot.stopped);
    EXPECT_EQ(snapshot.simulation_step, 0U);
    EXPECT_DOUBLE_EQ(snapshot.simulation_time, 0.0);
    EXPECT_FALSE(snapshot.update.has_value());
}

TEST(SimulationRunnerTests, RejectsRobotOutsideInitialEnvironment) {
    SceneConfig config = makeConfig();
    config.environment_size = {10.0, 10.0};
    config.robot.pose = {5.0, 0.0, 0.0};

    EXPECT_THROW({ SimulationRunner runner(config); }, std::invalid_argument);
}

TEST(SimulationRunnerTests, RejectsInitialRobotObstacleCollision) {
    SceneConfig config = makeConfig();
    config.obstacles.push_back({{0.0, 0.0, 0.0}, {2.0, 2.0}});

    EXPECT_THROW({ SimulationRunner runner(config); }, std::invalid_argument);
}

TEST(SimulationRunnerTests, RejectsInvalidSimulationRayCount) {
    SceneConfig config = makeConfig();
    config.ray_count = 2;

    EXPECT_THROW({ SimulationRunner runner(config); }, std::invalid_argument);
}

TEST(SimulationRunnerTests, NavigatesToGoalAndStops) {
    SceneConfig config = makeConfig();
    config.environment_size = {20.0, 20.0};
    config.robot.size = {0.2, 0.2};
    config.robot.pose = {-3.5, -3.5, 0.0};
    config.dt = 0.1;
    SimulationRunner runner(config);

    const auto path = runner.navigateTo({3.5, -3.5}, 20);
    ASSERT_FALSE(path.empty());
    EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::FollowingPath);
    EXPECT_EQ(runner.getControlMode(), ControlMode::Navigation);
    for (int step = 0; step < 300 &&
        runner.getNavigationStatus() == NavigationStatus::FollowingPath; ++step){
        ASSERT_TRUE(runner.update().step_accepted);
    }
    EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::GoalReached);
    EXPECT_EQ(runner.getControlMode(), ControlMode::Idle);
    EXPECT_NEAR(runner.getRobotPose().x, 3.5, tolerance);
    EXPECT_NEAR(runner.getRobotPose().y, -3.5, tolerance);
    EXPECT_DOUBLE_EQ(runner.getRobotVelocity().linear_velocity, 0.0);
    EXPECT_DOUBLE_EQ(runner.getRobotVelocity().angular_velocity, 0.0);

    const Pose completed_pose = runner.getRobotPose();
    const std::size_t completed_step = runner.getSimulationStep();
    const double completed_time = runner.getSimulationTime();
    EXPECT_THROW(runner.update(), std::logic_error);
    EXPECT_DOUBLE_EQ(runner.getRobotPose().x, completed_pose.x);
    EXPECT_DOUBLE_EQ(runner.getRobotPose().y, completed_pose.y);
    EXPECT_EQ(runner.getSimulationStep(), completed_step);
    EXPECT_DOUBLE_EQ(runner.getSimulationTime(), completed_time);
    EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::GoalReached);

    ASSERT_FALSE(runner.navigateTo({4.5, -3.5}, 20).empty());
    for (int step = 0; step < 100 &&
        runner.getNavigationStatus() == NavigationStatus::FollowingPath; ++step){
        ASSERT_TRUE(runner.update().step_accepted);
    }
    EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::GoalReached);
    EXPECT_NEAR(runner.getRobotPose().x, 4.5, tolerance);

    runner.reset();
    EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::Idle);
    EXPECT_EQ(runner.getControlMode(), ControlMode::Reactive);
    EXPECT_TRUE(runner.getNavigationPath().empty());
}

TEST(SimulationRunnerTests, GoalToleranceAppliesWhenGoalIsSubmitted) {
    SceneConfig config = makeConfig();
    config.environment_size = {20.0, 20.0};
    config.robot.size = {0.2, 0.2};
    config.robot.pose = {0.5, 0.5, 0.0};
    config.dt = 0.1;

    SimulationRunner within_tolerance(config);
    within_tolerance.navigateTo({0.549, 0.5});
    EXPECT_EQ(within_tolerance.getNavigationStatus(), NavigationStatus::GoalReached);
    EXPECT_EQ(within_tolerance.getControlMode(), ControlMode::Idle);
    EXPECT_EQ(within_tolerance.getSimulationStep(), 0U);
    EXPECT_DOUBLE_EQ(within_tolerance.getRobotPose().x, 0.5);

    SimulationRunner outside_tolerance(config);
    outside_tolerance.navigateTo({0.551, 0.5});
    EXPECT_EQ(outside_tolerance.getNavigationStatus(), NavigationStatus::FollowingPath);
}

TEST(SimulationRunnerTests, GoalToleranceAppliesAfterStep) {
    SceneConfig config = makeConfig();
    config.environment_size = {20.0, 20.0};
    config.robot.size = {0.2, 0.2};
    config.robot.pose = {0.5, 0.5, 0.0};
    config.dt = 0.1;

    SimulationRunner within_tolerance(config);
    within_tolerance.navigateTo({0.745, 0.5});
    ASSERT_TRUE(within_tolerance.update().step_accepted);
    EXPECT_EQ(within_tolerance.getNavigationStatus(), NavigationStatus::GoalReached);
    EXPECT_NEAR(within_tolerance.getRobotPose().x, 0.7, tolerance);

    SimulationRunner outside_tolerance(config);
    outside_tolerance.navigateTo({0.755, 0.5});
    ASSERT_TRUE(outside_tolerance.update().step_accepted);
    EXPECT_EQ(outside_tolerance.getNavigationStatus(), NavigationStatus::FollowingPath);
}

TEST(SimulationRunnerTests, AcceptsManualVelocityOnlyAfterActiveNavigationEnds) {
    SceneConfig config = makeConfig();
    config.environment_size = {20.0, 20.0};
    config.robot.size = {0.2, 0.2};
    config.robot.pose = {0.5, 0.5, 0.0};
    config.dt = 0.1;
    SimulationRunner runner(config);
    runner.navigateTo({0.7, 0.5});

    EXPECT_THROW(runner.setManualVelocity({-1.0, 0.0}), std::logic_error);
    EXPECT_EQ(runner.getControlMode(), ControlMode::Navigation);
    ASSERT_TRUE(runner.update().step_accepted);
    ASSERT_EQ(runner.getNavigationStatus(), NavigationStatus::GoalReached);

    runner.setManualVelocity({-1.0, 0.0});
    EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::Idle);
    EXPECT_TRUE(runner.getNavigationPath().empty());
    ASSERT_TRUE(runner.update().step_accepted);
    EXPECT_NEAR(runner.getRobotPose().x, 0.6, tolerance);
}

TEST(SimulationRunnerTests, StopCancelsActiveNavigationAndAllowsManualVelocity) {
    SceneConfig config = makeConfig();
    config.robot.pose = {2.5, 2.5, 0.0};
    SimulationRunner runner(config);
    runner.navigateTo({12.5, 2.5});
    ASSERT_TRUE(runner.update().step_accepted);
    EXPECT_NEAR(runner.getRobotPose().x, 3.5, tolerance);
    EXPECT_THROW(runner.setManualVelocity({-1.0, 0.0}), std::logic_error);

    runner.stop();

    EXPECT_EQ(runner.getControlMode(), ControlMode::Idle);
    EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::Idle);
    EXPECT_TRUE(runner.getNavigationPath().empty());
    EXPECT_EQ(runner.getActiveWaypointIndex(), 0U);
    EXPECT_DOUBLE_EQ(runner.getRobotVelocity().linear_velocity, 0.0);
    ASSERT_TRUE(runner.update().step_accepted);
    EXPECT_NEAR(runner.getRobotPose().x, 3.5, tolerance);

    runner.setManualVelocity({-1.0, 0.0});
    ASSERT_TRUE(runner.update().step_accepted);
    EXPECT_NEAR(runner.getRobotPose().x, 3.0, tolerance);
}

TEST(SimulationRunnerTests, FailsAfterNavigationStepLimitAndResetsForNewGoal) {
    SceneConfig config = makeConfig();
    config.environment_size = {20.0, 20.0};
    config.robot.size = {0.2, 0.2};
    config.robot.pose = {-3.5, -3.5, 0.0};
    config.robot.velocity.linear_velocity = std::numeric_limits<double>::min();
    config.dt = 0.1;
    SimulationRunner runner(config);

    EXPECT_THROW(runner.navigateTo({-2.5, -3.5}, 20, 0.0, 0), std::invalid_argument);
    runner.navigateTo({-2.5, -3.5}, 20, 0.0, 3);
    for (int step = 0; step < 2; ++step){
        ASSERT_TRUE(runner.update().step_accepted);
        EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::FollowingPath);
    }
    ASSERT_TRUE(runner.update().step_accepted);
    EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::Failed);
    EXPECT_EQ(runner.getControlMode(), ControlMode::Idle);
    EXPECT_DOUBLE_EQ(runner.getRobotPose().x, config.robot.pose.x);
    EXPECT_DOUBLE_EQ(runner.getRobotVelocity().linear_velocity, 0.0);
    EXPECT_EQ(runner.getSimulationStep(), 3U);
    EXPECT_FALSE(runner.isStopped());
    EXPECT_THROW(runner.update(), std::logic_error);
    EXPECT_EQ(runner.getSimulationStep(), 3U);

    runner.navigateTo({-2.5, -3.5}, 20, 0.0, 2);
    ASSERT_TRUE(runner.update().step_accepted);
    EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::FollowingPath);
    ASSERT_TRUE(runner.update().step_accepted);
    EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::Failed);

    runner.reset();
    EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::Idle);
}

TEST(SimulationRunnerTests, ReachesGoalOnLastAllowedStep) {
    SceneConfig config = makeConfig();
    config.environment_size = {20.0, 20.0};
    config.robot.size = {0.2, 0.2};
    config.robot.pose = {-3.5, -3.5, 0.0};
    config.dt = 0.1;
    SimulationRunner runner(config);

    runner.navigateTo({-2.5, -3.5}, 20, 0.0, 5);
    for (int step = 0; step < 5; ++step){
        ASSERT_TRUE(runner.update().step_accepted);
    }
    EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::GoalReached);
    EXPECT_NEAR(runner.getRobotPose().x, -2.5, tolerance);
}

TEST(SimulationRunnerTests, NavigationRejectsUnsafeGoalWithoutReplacingPath) {
    SceneConfig config = makeConfig();
    config.environment_size = {20.0, 20.0};
    config.robot.size = {0.2, 0.2};
    config.robot.pose = {-4.5, 0.5, 0.0};
    config.obstacles.push_back({{0.0, 0.0, 0.0}, {1.0, 1.0}});
    SimulationRunner runner(config);

    const auto path = runner.navigateTo({4.5, 0.5}, 20);
    ASSERT_GT(path.size(), 10U);
    EXPECT_THROW(runner.navigateTo({0.0, 0.0}, 20), std::invalid_argument);
    EXPECT_THROW(runner.navigateTo({4.5, 0.5}, 20, 4.0), std::invalid_argument);
    EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::FollowingPath);
    EXPECT_EQ(runner.getControlMode(), ControlMode::Navigation);
    EXPECT_EQ(runner.getNavigationPath().size(), path.size());
}

TEST(SimulationRunnerTests, DrivesPlannedDetourAroundObstacle) {
    SceneConfig config = makeConfig();
    config.environment_size = {20.0, 20.0};
    config.robot.size = {0.2, 0.2};
    config.robot.pose = {-4.5, 0.5, 0.0};
    config.obstacles.push_back({{0.0, 0.0, 0.0}, {1.0, 1.0}});
    config.dt = 0.1;
    SimulationRunner runner(config);
    runner.navigateTo({4.5, 0.5}, 20);

    for (int step = 0; step < 500 &&
        runner.getNavigationStatus() == NavigationStatus::FollowingPath; ++step){
        ASSERT_TRUE(runner.update().step_accepted);
    }
    EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::GoalReached);
    EXPECT_NEAR(runner.getRobotPose().x, 4.5, tolerance);
    EXPECT_NEAR(runner.getRobotPose().y, 0.5, tolerance);
    EXPECT_FALSE(runner.isStopped());
}

TEST(SimulationRunnerTests, TurnsTowardGoalBehindRobot) {
    SceneConfig config = makeConfig();
    config.environment_size = {20.0, 20.0};
    config.robot.size = {0.2, 0.2};
    config.robot.pose = {0.5, 0.5, 0.0};
    config.dt = 0.1;
    SimulationRunner runner(config);
    runner.navigateTo({-2.5, 0.5}, 20);

    ASSERT_TRUE(runner.update().step_accepted);
    EXPECT_DOUBLE_EQ(runner.getRobotVelocity().linear_velocity, 0.0);
    EXPECT_NE(runner.getRobotVelocity().angular_velocity, 0.0);
    for (int step = 0; step < 300 &&
        runner.getNavigationStatus() == NavigationStatus::FollowingPath; ++step){
        ASSERT_TRUE(runner.update().step_accepted);
    }
    EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::GoalReached);
    EXPECT_NEAR(runner.getRobotPose().x, -2.5, tolerance);
}
}  // namespace robot_simulation
