#include <gtest/gtest.h>
#include <robot_simulation/scene_config.hpp>
#include <robot_simulation/math_constants.hpp>
#include <array>
#include <utility>

namespace robot_simulation {
TEST(SceneConfigTests, ParsesCompleteDefaultConfiguration) {
    const json json_data = {
        {"environment", {{"width", 12.0}, {"length", 30.0}}},
        {"robot", {
            {"pose", {{"x", -8.0}, {"y", 0.0}, {"theta", 0.0}}},
            {"size", {{"width", 1.5}, {"length", 2.0}}},
            {"velocity", {{"linear_velocity", 2.0}, {"angular_velocity", 0.0}}}
        }},
        {"obstacles", {{{
            "pose", {{"x", 8.0}, {"y", 0.0}, {"theta", 0.0}}
        }, {
            "size", {{"width", 4.0}, {"length", 2.0}}
        }}}},
        {"simulation", {{"dt", 0.5}, {"ray_count", 3}}},
        {"controller", {
            {"safe_distance", 5.0},
            {"critical_distance", 2.0},
            {"velocity_gain_critical", 0.2}
        }}
    };

    const SceneConfig config = parseJsonToSimulationConfiguration(json_data);

    EXPECT_DOUBLE_EQ(config.environment_size.width, 12.0);
    EXPECT_DOUBLE_EQ(config.environment_size.length, 30.0);
    EXPECT_DOUBLE_EQ(config.robot.pose.x, -8.0);
    EXPECT_DOUBLE_EQ(config.robot.size.length, 2.0);
    EXPECT_DOUBLE_EQ(config.robot.velocity.linear_velocity, 2.0);
    ASSERT_EQ(config.obstacles.size(), 1U);
    EXPECT_DOUBLE_EQ(config.obstacles[0].pose.x, 8.0);
    EXPECT_DOUBLE_EQ(config.obstacles[0].size.width, 4.0);
    EXPECT_DOUBLE_EQ(config.dt, 0.5);
    EXPECT_EQ(config.ray_count, 3);
    EXPECT_DOUBLE_EQ(config.controller.safe_distance, 5.0);
    EXPECT_DOUBLE_EQ(config.controller.critical_distance, 2.0);
    EXPECT_DOUBLE_EQ(config.controller.velocity_gain_critical, 0.2);
}

TEST(SceneConfigTests, SerializesCompleteConfiguration) {
    const SceneConfig config {
        {12.0, 30.0},
        {{-8.0, 0.0, 0.0}, {1.5, 2.0}, {2.0, 0.0}},
        {{{8.0, 0.0, 0.0}, {4.0, 2.0}}, {{-2.0, 3.0, 1.0}, {1.0, 5.0}}},
        0.5,
        3,
        {5.0, 2.0, 0.2}
    };

    const json json_data = json::parse(ConfigurationToJson(config));

    EXPECT_EQ(json_data.at("environment").at("width"), 12.0);
    EXPECT_EQ(json_data.at("robot").at("velocity").at("linear_velocity"), 2.0);
    ASSERT_EQ(json_data.at("obstacles").size(), 2U);
    EXPECT_EQ(json_data.at("obstacles").at(1).at("pose").at("y"), 3.0);
    EXPECT_EQ(json_data.at("simulation").at("ray_count"), 3);
    EXPECT_EQ(json_data.at("controller").at("velocity_gain_critical"), 0.2);

    const SceneConfig parsed_config = parseJsonToSimulationConfiguration(json_data);
    EXPECT_DOUBLE_EQ(parsed_config.robot.size.width, config.robot.size.width);
    EXPECT_DOUBLE_EQ(parsed_config.obstacles[1].size.length, config.obstacles[1].size.length);
}

TEST(SceneConfigTests, SerializesSensorDescriptionsWithConfiguration) {
    const SceneConfig config {
        {12.0, 30.0},
        {{-8.0, 0.0, 0.0}, {1.5, 2.0}, {2.0, 0.0}},
        {}, 0.5, 3, {5.0, 2.0, 0.2}
    };
    const std::vector<SensorDescription> sensors {
        {0U, "front_left", {0.0, 0.0, pi / 4.0}, 0.0, 20.0, pi / 2.0}
    };

    const json json_data = json::parse(ConfigurationWithSensorsToJson(config, sensors));

    EXPECT_EQ(json_data.at("environment").at("length"), config.environment_size.length);
    ASSERT_EQ(json_data.at("sensors").size(), 1U);
    const json& sensor = json_data.at("sensors").at(0);
    EXPECT_EQ(sensor.at("id"), 0U);
    EXPECT_EQ(sensor.at("role"), "front_left");
    EXPECT_EQ(sensor.at("relative_pose").at("theta"), pi / 4.0);
    EXPECT_EQ(sensor.at("min_distance"), 0.0);
    EXPECT_EQ(sensor.at("max_distance"), 20.0);
    EXPECT_EQ(sensor.at("field_of_view"), pi / 2.0);
}

TEST(SceneConfigTests, SerializesSnapshotWithoutUpdate) {
    const SimulationSnapshot snapshot {
        {1.5, -2.0, 0.25},
        {3.0, -0.5},
        7U,
        3.5,
        false,
        std::nullopt
    };

    const json json_data = json::parse(SnapshotToJson(snapshot));

    EXPECT_EQ(json_data.at("robot_pose").at("x"), 1.5);
    EXPECT_EQ(json_data.at("robot_pose").at("y"), -2.0);
    EXPECT_EQ(json_data.at("robot_pose").at("theta"), 0.25);
    EXPECT_EQ(json_data.at("robot_velocity").at("linear_velocity"), 3.0);
    EXPECT_EQ(json_data.at("robot_velocity").at("angular_velocity"), -0.5);
    EXPECT_EQ(json_data.at("simulation_step"), 7U);
    EXPECT_EQ(json_data.at("simulation_time"), 3.5);
    EXPECT_FALSE(json_data.at("stopped"));
    EXPECT_TRUE(json_data.at("update").is_null());
}

TEST(SceneConfigTests, SerializesSnapshotWithUpdateAndRaycastResults) {
    const SimulationSnapshot snapshot {
        {4.0, 5.0, 1.0},
        {0.0, 0.0},
        2U,
        1.0,
        true,
        SimulationUpdate {
            StopReason::ObstacleCollision,
            false,
            {
                {true, 2.5, DetectionType::OBJECTDETECTED},
                {false, 20.0, DetectionType::OBJECTOUTOFRANGE},
                {false, infinity, DetectionType::NOOBJECTDETECTED}
            }
        }
    };

    const json json_data = json::parse(SnapshotToJson(snapshot));
    const json& json_update = json_data.at("update");
    const json& raycast_results = json_update.at("raycast_results");

    EXPECT_TRUE(json_data.at("stopped"));
    EXPECT_EQ(json_update.at("stop_reason"), "ObstacleCollision");
    EXPECT_FALSE(json_update.at("step_accepted"));
    ASSERT_EQ(raycast_results.size(), 3U);
    EXPECT_EQ(raycast_results.at(0).at("sensor_id"), 0U);
    EXPECT_TRUE(raycast_results.at(0).at("object_detected"));
    EXPECT_EQ(raycast_results.at(0).at("distance_to_object"), 2.5);
    EXPECT_EQ(raycast_results.at(0).at("detection_type"), "OBJECTDETECTED");
    EXPECT_FALSE(raycast_results.at(1).at("object_detected"));
    EXPECT_EQ(raycast_results.at(1).at("sensor_id"), 1U);
    EXPECT_EQ(raycast_results.at(1).at("detection_type"), "OBJECTOUTOFRANGE");
    EXPECT_FALSE(raycast_results.at(2).at("object_detected"));
    EXPECT_EQ(raycast_results.at(2).at("sensor_id"), 2U);
    EXPECT_TRUE(raycast_results.at(2).at("distance_to_object").is_null());
    EXPECT_EQ(raycast_results.at(2).at("detection_type"), "NOOBJECTDETECTED");
}

TEST(SceneConfigTests, SerializesAllStopReasons) {
    const std::array<std::pair<StopReason, const char*>, 3> stop_reasons = {{
        {StopReason::None, "None"},
        {StopReason::OutOfEnvironment, "OutOfEnvironment"},
        {StopReason::ObstacleCollision, "ObstacleCollision"}
    }};

    for (const auto& [stop_reason, expected_name] : stop_reasons) {
        const SimulationSnapshot snapshot {
            {}, {}, 0U, 0.0, false,
            SimulationUpdate {stop_reason, true, {}}
        };

        const json json_data = json::parse(SnapshotToJson(snapshot));
        EXPECT_EQ(json_data.at("update").at("stop_reason"), expected_name);
    }
}

TEST(SceneConfigTests, SerializesEmptyObservedGrid) {
    const ObservedGrid grid(0.1);

    const json json_data = json::parse(ObservedGridToJson(grid));

    EXPECT_TRUE(json_data.at("resolution").is_null());
    EXPECT_TRUE(json_data.at("origin").is_null());
    EXPECT_EQ(json_data.at("width"), 0U);
    EXPECT_EQ(json_data.at("height"), 0U);
    EXPECT_EQ(json_data.at("revision"), 0U);
    EXPECT_EQ(json_data.at("cells"), json::array());
}

TEST(SceneConfigTests, SerializesObservedGridRowByRowFromTheLowerLeftCorner) {
    ObservedGrid grid(0.5);
    grid.setCellState({-2, -1}, CellState::Free);
    grid.setCellState({0, 0}, CellState::Occupied);

    const json json_data = json::parse(ObservedGridToJson(grid));

    EXPECT_EQ(json_data.at("resolution"), 0.5);
    EXPECT_EQ(json_data.at("origin").at("x"), -1.0);
    EXPECT_EQ(json_data.at("origin").at("y"), -0.5);
    EXPECT_EQ(json_data.at("width"), 3U);
    EXPECT_EQ(json_data.at("height"), 2U);
    EXPECT_EQ(json_data.at("revision"), grid.getRevision());
    EXPECT_EQ(json_data.at("cells"), json::array({0, -1, -1, -1, -1, 100}));
}
}  // namespace robot_simulation
