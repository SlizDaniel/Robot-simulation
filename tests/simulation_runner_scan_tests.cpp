#include <gtest/gtest.h>
#include <robot_simulation/simulation_runner.hpp>
#include <robot_simulation/math_constants.hpp>
#include <robot_simulation/occupancy_grid.hpp>
#include <robot_simulation/path_planner.hpp>
#include <robot_simulation/environment.hpp>
#include <robot_simulation/obstacle.hpp>
#include <robot_simulation/robot.hpp>
#include <cmath>
#include <stdexcept>
#include <vector>
#include "helpers.hpp"

namespace robot_simulation{
    namespace{
        SceneConfig makeRoom(double theta = 0.0, double dt = 0.5){
            return {
                {20.0, 20.0},
                {{0.25, 0.25, theta}, {1.0, 1.0}, {2.0, 0.0}},
                {
                    {{3.75, 0.0, 0.0}, {10.0, 1.0}},
                    {{-3.75, 0.0, 0.0}, {10.0, 1.0}},
                    {{0.0, 3.75, 0.0}, {1.0, 10.0}},
                    {{0.0, -3.75, 0.0}, {1.0, 10.0}}
                },
                dt,
                3,
                {0.0, 0.0, 0.2}
            };
        }

        CellState stateAt(const SimulationRunner& runner, int column, int row){
            return runner.getObservedGrid().getCellState({column, row});
        }

        int runScan(SimulationRunner& runner){
            int steps = 0;
            while (runner.getScanStatus() == ScanStatus::Scanning && steps < 1000){
                runner.update();
                ++steps;
            }
            return steps;
        }

        void expectSameHeading(double actual, double expected){
            EXPECT_NEAR(std::cos(actual), std::cos(expected), tolerance);
            EXPECT_NEAR(std::sin(actual), std::sin(expected), tolerance);
        }

        SceneConfig makePlanningRoom(const Pose& start, const std::vector<ObstacleConfig>& extra = {}){
            SceneConfig config = makeRoom();
            config.robot.pose = start;
            config.robot.size = {0.3, 0.3};
            config.obstacles.insert(config.obstacles.end(), extra.begin(), extra.end());
            return config;
        }

        void scanFully(SimulationRunner& runner){
            runner.startScan();
            runScan(runner);
            ASSERT_EQ(runner.getScanStatus(), ScanStatus::Complete);
        }

        void drive(SimulationRunner& runner, const Velocity& velocity, int steps){
            runner.setManualVelocity(velocity);
            for (int step = 0; step < steps; ++step){
                ASSERT_TRUE(runner.update().step_accepted);
            }
            runner.stop();
        }

        CellState observedAt(const SimulationRunner& runner, const Point& point){
            return runner.getObservedGrid().getCellState(runner.getObservedGrid().getCellId(point));
        }

        OccupancyGrid planningGrid(const SimulationRunner& runner, double safety_margin = 0.0){
            return OccupancyGrid::fromObservedGrid(runner.getObservedGrid(),
                runner.getSceneConfig().robot.size, safety_margin);
        }

        std::vector<SquareId> planTo(const SimulationRunner& runner, const Point& goal,
            double safety_margin = 0.0){
            const OccupancyGrid grid = planningGrid(runner, safety_margin);
            const Pose pose = runner.getRobotPose();
            return planPath(grid, grid.getSquareId({pose.x, pose.y}), grid.getSquareId(goal));
        }

        void expectSafePath(const SimulationRunner& runner, const Point& goal){
            const SceneConfig config = runner.getSceneConfig();
            const OccupancyGrid grid = planningGrid(runner);
            const std::vector<SquareId> path = planTo(runner, goal);
            ASSERT_FALSE(path.empty());
            const Pose pose = runner.getRobotPose();
            EXPECT_EQ(path.front(), grid.getSquareId({pose.x, pose.y}));
            EXPECT_EQ(path.back(), grid.getSquareId(goal));

            Environment environment(config.environment_size);
            for (const ObstacleConfig& obstacle : config.obstacles){
                environment.addObstacle(Obstacle(obstacle.pose, obstacle.size));
            }
            for (std::size_t i = 0; i < path.size(); ++i){
                const Point center = grid.getSquareCentre(path[i]);
                ASSERT_EQ(observedAt(runner, center), CellState::Free);
                for (int turn = 0; turn < 16; ++turn){
                    const Robot robot({center.x, center.y, turn * pi / 8.0}, {}, config.robot.size);
                    ASSERT_TRUE(environment.isRobotInside(robot))
                        << "x " << center.x << " y " << center.y;
                    ASSERT_FALSE(environment.collides(robot))
                        << "x " << center.x << " y " << center.y;
                }
                if (i > 0){
                    const int dx = static_cast<int>(path[i].first) -
                        static_cast<int>(path[i - 1].first);
                    const int dy = static_cast<int>(path[i].second) -
                        static_cast<int>(path[i - 1].second);
                    ASSERT_EQ(std::abs(dx) + std::abs(dy), 1);
                }
            }
        }

        std::vector<Point> navigateObserved(SimulationRunner& runner, const Point& goal,
            double safety_margin = 0.0, int cells_per_side = 20){
            return runner.navigateTo(goal, cells_per_side, safety_margin, 10000,
                MapSource::Observed);
        }

        void followRoute(SimulationRunner& runner){
            for (int step = 0; step < 5000 &&
                runner.getNavigationStatus() == NavigationStatus::FollowingPath; ++step){
                ASSERT_TRUE(runner.update().step_accepted);
            }
        }

        void expectReached(const SimulationRunner& runner, const Point& goal){
            EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::GoalReached);
            EXPECT_EQ(runner.getControlMode(), ControlMode::Idle);
            EXPECT_FALSE(runner.isStopped());
            EXPECT_LE(std::hypot(runner.getRobotPose().x - goal.x,
                runner.getRobotPose().y - goal.y), 0.05 + tolerance);
        }

        void expectNoRoute(const SimulationRunner& runner){
            EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::Idle);
            EXPECT_TRUE(runner.getNavigationPath().empty());
        }

        void expectSameRoute(const std::vector<Point>& actual, const std::vector<Point>& expected){
            ASSERT_EQ(actual.size(), expected.size());
            for (std::size_t i = 0; i < actual.size(); ++i){
                expectPointNear(actual[i], expected[i]);
            }
        }

        const Point thin_post{1.795, 0.045};
        const Point behind_post{2.25, 0.05};

        SceneConfig makePostScene(){
            return {
                {20.0, 20.0},
                {{0.05, 0.05, 0.0}, {0.3, 0.3}, {2.0, 0.0}},
                {{{1.8, 0.05, 0.0}, {0.02, 0.02}}},
                0.5,
                3,
                {0.0, 0.0, 0.2}
            };
        }

        void driveUntilBlocked(SimulationRunner& runner){
            scanFully(runner);
            ASSERT_EQ(observedAt(runner, thin_post), CellState::Free);
            navigateObserved(runner, behind_post);
            followRoute(runner);
            ASSERT_EQ(runner.getNavigationStatus(), NavigationStatus::Blocked);
        }
    }

    TEST(SimulationRunnerScanTests, HasDocumentedDefaultSettings){
        const ScanSettings settings;

        EXPECT_DOUBLE_EQ(settings.resolution, 0.1);
        EXPECT_DOUBLE_EQ(settings.sample_angle, pi / 36.0);
        EXPECT_DOUBLE_EQ(settings.angular_speed, pi / 3.0);
    }

    TEST(SimulationRunnerScanTests, StartTakesTheFirstMeasurementWithoutMoving){
        SimulationRunner runner(makeRoom());
        EXPECT_EQ(runner.getScanStatus(), ScanStatus::Idle);

        runner.startScan();

        EXPECT_EQ(runner.getScanStatus(), ScanStatus::Scanning);
        EXPECT_EQ(runner.getControlMode(), ControlMode::Scanning);
        EXPECT_EQ(runner.getSimulationStep(), 0U);
        EXPECT_DOUBLE_EQ(runner.getRobotPose().theta, 0.0);
        EXPECT_EQ(stateAt(runner, 32, 2), CellState::Occupied);
        EXPECT_EQ(stateAt(runner, 2, 32), CellState::Unknown);
    }

    TEST(SimulationRunnerScanTests, MeasuresOnlyAtSamplePoints){
        SimulationRunner runner(makeRoom(0.0, 1.0 / 48.0));
        runner.startScan();

        for (int step = 0; step < 3; ++step){
            ASSERT_TRUE(runner.update().step_accepted);
        }
        EXPECT_EQ(stateAt(runner, 22, 5), CellState::Unknown);

        ASSERT_TRUE(runner.update().step_accepted);
        EXPECT_NEAR(runner.getRobotPose().theta, pi / 36.0, tolerance);
        EXPECT_EQ(stateAt(runner, 22, 5), CellState::Free);
    }

    TEST(SimulationRunnerScanTests, CompletesOneFullTurnAndStops){
        SimulationRunner runner(makeRoom());
        runner.startScan();

        EXPECT_EQ(runScan(runner), 72);

        EXPECT_EQ(runner.getScanStatus(), ScanStatus::Complete);
        EXPECT_EQ(runner.getControlMode(), ControlMode::Idle);
        EXPECT_DOUBLE_EQ(runner.getRobotVelocity().linear_velocity, 0.0);
        EXPECT_DOUBLE_EQ(runner.getRobotVelocity().angular_velocity, 0.0);
        EXPECT_NEAR(runner.getRobotPose().x, 0.25, tolerance);
        EXPECT_NEAR(runner.getRobotPose().y, 0.25, tolerance);
        expectSameHeading(runner.getRobotPose().theta, 0.0);
        EXPECT_EQ(stateAt(runner, 32, 2), CellState::Occupied);
        EXPECT_EQ(stateAt(runner, 2, 32), CellState::Occupied);
        EXPECT_EQ(stateAt(runner, -33, 2), CellState::Occupied);
        EXPECT_EQ(stateAt(runner, 2, -33), CellState::Occupied);

        ASSERT_TRUE(runner.update().step_accepted);
        EXPECT_EQ(runner.getScanStatus(), ScanStatus::Complete);
        expectSameHeading(runner.getRobotPose().theta, 0.0);
    }

    TEST(SimulationRunnerScanTests, ScansAFullTurnFromANonzeroHeading){
        SimulationRunner runner(makeRoom(0.5));
        runner.startScan();

        EXPECT_EQ(runScan(runner), 72);

        expectSameHeading(runner.getRobotPose().theta, 0.5);
        EXPECT_EQ(stateAt(runner, 32, 2), CellState::Occupied);
        EXPECT_EQ(stateAt(runner, 2, 32), CellState::Occupied);
        EXPECT_EQ(stateAt(runner, -33, 2), CellState::Occupied);
        EXPECT_EQ(stateAt(runner, 2, -33), CellState::Occupied);
    }

    TEST(SimulationRunnerScanTests, CanScanAgainAfterCompleting){
        SimulationRunner runner(makeRoom());
        runner.startScan();
        runScan(runner);

        runner.startScan();

        EXPECT_EQ(runner.getScanStatus(), ScanStatus::Scanning);
        EXPECT_EQ(runScan(runner), 72);
        EXPECT_EQ(runner.getScanStatus(), ScanStatus::Complete);
    }

    TEST(SimulationRunnerScanTests, ScanLeavesNoFalseObstaclesInOpenSpace){
        SimulationRunner runner(makeRoom());
        runner.startScan();
        runScan(runner);

        for (int column = -25; column < 25; ++column){
            for (int row = -25; row < 25; ++row){
                ASSERT_EQ(stateAt(runner, column, row), CellState::Free)
                    << "column " << column << " row " << row;
            }
        }
    }

    TEST(SimulationRunnerScanTests, ScansWithASingleSensorMountedSideways){
        SceneConfig config = makeRoom();
        config.sensor_mounts = {{0.0, 0.0, pi / 2.0}};
        SimulationRunner runner(config);
        runner.startScan();

        EXPECT_EQ(runScan(runner), 72);

        EXPECT_EQ(runner.getScanStatus(), ScanStatus::Complete);
        EXPECT_EQ(stateAt(runner, 32, 2), CellState::Occupied);
        EXPECT_EQ(stateAt(runner, 2, 32), CellState::Occupied);
        EXPECT_EQ(stateAt(runner, -33, 2), CellState::Occupied);
        EXPECT_EQ(stateAt(runner, 2, -33), CellState::Occupied);
    }

    TEST(SimulationRunnerScanTests, RejectsAResolutionDifferentFromTheExistingMap){
        SimulationRunner runner(makeRoom());
        runner.observe(0.5);

        EXPECT_THROW(runner.startScan(), std::invalid_argument);

        EXPECT_EQ(runner.getScanStatus(), ScanStatus::Idle);
        EXPECT_EQ(runner.getControlMode(), ControlMode::Reactive);
    }

    TEST(SimulationRunnerScanTests, ClearsAReachedNavigationGoal){
        SimulationRunner runner(makeRoom());
        runner.navigateTo({0.25, 0.25});
        ASSERT_EQ(runner.getNavigationStatus(), NavigationStatus::GoalReached);

        runner.startScan();

        EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::Idle);
        EXPECT_TRUE(runner.getNavigationPath().empty());
        EXPECT_NO_THROW(runner.update());
    }

    TEST(SimulationRunnerScanTests, RejectsStartDuringNavigationOrAnotherScan){
        SimulationRunner navigating(makeRoom());
        navigating.navigateTo({1.25, 0.25});
        ASSERT_EQ(navigating.getControlMode(), ControlMode::Navigation);
        EXPECT_THROW(navigating.startScan(), std::logic_error);
        EXPECT_EQ(navigating.getControlMode(), ControlMode::Navigation);

        SimulationRunner scanning(makeRoom());
        scanning.startScan();
        EXPECT_THROW(scanning.startScan(), std::logic_error);
        EXPECT_EQ(scanning.getScanStatus(), ScanStatus::Scanning);
    }

    TEST(SimulationRunnerScanTests, RejectsStartInAStoppedSession){
        SimulationRunner runner(makeRoom());
        runner.setManualVelocity({5.0, 0.0});
        for (int step = 0; step < 5 && !runner.isStopped(); ++step){
            runner.update();
        }
        ASSERT_TRUE(runner.isStopped());

        EXPECT_THROW(runner.startScan(), std::logic_error);
        EXPECT_THROW(runner.getObservedGrid(), std::logic_error);
    }

    TEST(SimulationRunnerScanTests, ResetClearsTheScan){
        SimulationRunner runner(makeRoom());
        runner.startScan();

        runner.reset();

        EXPECT_EQ(runner.getScanStatus(), ScanStatus::Idle);
        EXPECT_EQ(runner.getControlMode(), ControlMode::Reactive);
    }

    TEST(SimulationRunnerScanTests, RejectsManualVelocityDuringAScan){
        SimulationRunner runner(makeRoom());
        runner.startScan();

        EXPECT_THROW(runner.setManualVelocity({1.0, 0.0}), std::logic_error);

        EXPECT_EQ(runner.getControlMode(), ControlMode::Scanning);
        EXPECT_EQ(runScan(runner), 72);
        EXPECT_EQ(runner.getScanStatus(), ScanStatus::Complete);
        EXPECT_NEAR(runner.getRobotPose().x, 0.25, tolerance);
        EXPECT_EQ(stateAt(runner, 2, 32), CellState::Occupied);
    }

    TEST(SimulationRunnerScanTests, RejectsNavigationDuringAScan){
        SimulationRunner runner(makeRoom());
        runner.startScan();

        EXPECT_THROW(runner.navigateTo({1.25, 0.25}), std::logic_error);

        EXPECT_EQ(runner.getControlMode(), ControlMode::Scanning);
        EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::Idle);
        EXPECT_TRUE(runner.getNavigationPath().empty());
        EXPECT_EQ(runScan(runner), 72);
        EXPECT_EQ(runner.getScanStatus(), ScanStatus::Complete);
        EXPECT_EQ(stateAt(runner, 2, 32), CellState::Occupied);
    }

    TEST(SimulationRunnerScanTests, StopCancelsTheScanAndKeepsTheMap){
        SimulationRunner runner(makeRoom());
        runner.startScan();
        for (int step = 0; step < 10; ++step){
            ASSERT_TRUE(runner.update().step_accepted);
        }
        const std::size_t revision = runner.getObservedGrid().getRevision();
        const double heading = runner.getRobotPose().theta;

        runner.stop();

        EXPECT_EQ(runner.getScanStatus(), ScanStatus::Cancelled);
        EXPECT_EQ(runner.getControlMode(), ControlMode::Idle);
        ASSERT_TRUE(runner.update().step_accepted);
        expectSameHeading(runner.getRobotPose().theta, heading);
        EXPECT_EQ(runner.getObservedGrid().getRevision(), revision);
        EXPECT_EQ(stateAt(runner, 32, 2), CellState::Occupied);

        runner.startScan();

        EXPECT_EQ(runner.getScanStatus(), ScanStatus::Scanning);
        EXPECT_EQ(runScan(runner), 72);
    }

    TEST(SimulationRunnerScanTests, StopAfterACompletedScanKeepsItComplete){
        SimulationRunner runner(makeRoom());
        runner.startScan();
        runScan(runner);

        runner.stop();

        EXPECT_EQ(runner.getScanStatus(), ScanStatus::Complete);
    }

    TEST(SimulationRunnerScanTests, CollisionBlocksTheScanAndKeepsTheMap){
        SceneConfig config = makeRoom();
        config.obstacles.push_back({{0.25, 0.9, 0.0}, {0.2, 0.2}});
        SimulationRunner runner(config);
        runner.startScan();

        EXPECT_LT(runScan(runner), 72);

        EXPECT_TRUE(runner.isStopped());
        EXPECT_EQ(runner.getScanStatus(), ScanStatus::Blocked);
        EXPECT_EQ(runner.getControlMode(), ControlMode::Idle);
        EXPECT_EQ(stateAt(runner, 32, 2), CellState::Occupied);
    }

    TEST(SimulationRunnerScanTests, FullMapFailsTheScanAndKeepsTheMap){
        SimulationRunner runner(SceneConfig{
            {4000.0, 4000.0},
            {{0.0, 0.0, 0.0}, {1.0, 1.0}, {5.0, 0.0}},
            {},
            0.5,
            3,
            {0.0, 0.0, 0.2}
        });
        runner.observe(0.1);
        for (int step = 0; step < 600; ++step){
            ASSERT_TRUE(runner.update().step_accepted);
        }
        runner.stop();
        runner.startScan();

        int steps = 0;
        ASSERT_NO_THROW(steps = runScan(runner));

        EXPECT_LT(steps, 72);
        EXPECT_EQ(runner.getScanStatus(), ScanStatus::Failed);
        EXPECT_EQ(runner.getControlMode(), ControlMode::Idle);
        EXPECT_FALSE(runner.isStopped());
        EXPECT_DOUBLE_EQ(runner.getRobotVelocity().angular_velocity, 0.0);
        const std::size_t revision = runner.getObservedGrid().getRevision();
        const double heading = runner.getRobotPose().theta;
        ASSERT_TRUE(runner.update().step_accepted);
        expectSameHeading(runner.getRobotPose().theta, heading);
        EXPECT_EQ(runner.getObservedGrid().getRevision(), revision);
        EXPECT_EQ(stateAt(runner, 0, 0), CellState::Free);
    }

    TEST(SimulationRunnerScanTests, ThereIsNoMapToPlanOnBeforeAScan){
        SimulationRunner runner(makePlanningRoom({0.25, 0.25, 0.0}));

        EXPECT_THROW(planTo(runner, {2.05, 2.05}), std::logic_error);
    }

    TEST(SimulationRunnerScanTests, PlansSafePathsToVisibleGoals){
        SimulationRunner runner(makePlanningRoom({0.25, 0.25, 0.0}));
        scanFully(runner);

        expectSafePath(runner, {2.05, 2.05});
        expectSafePath(runner, {-2.05, 2.05});
        expectSafePath(runner, {-2.05, -2.05});
        expectSafePath(runner, {2.05, -2.05});
        EXPECT_EQ(planTo(runner, {0.25, 0.25}).size(), 1U);
    }

    TEST(SimulationRunnerScanTests, PlansAroundAnObstacle){
        SimulationRunner runner(makePlanningRoom({-1.45, 0.25, 0.0},
            {{{0.0, 0.25, 0.0}, {0.6, 0.6}}}));
        scanFully(runner);

        expectSafePath(runner, {-1.45, 1.55});
        expectSafePath(runner, {0.05, 1.55});
    }

    TEST(SimulationRunnerScanTests, PlansInOpenSpaceWithoutSeeingAnyWall){
        const SceneConfig config{
            {20.0, 20.0},
            {{-4.5, 0.5, 0.0}, {0.2, 0.2}, {2.0, 0.0}},
            {{{0.0, 0.0, 0.0}, {1.0, 1.0}}},
            0.5,
            3,
            {0.0, 0.0, 0.2}
        };
        SimulationRunner runner(config);
        scanFully(runner);

        expectSafePath(runner, {-2.05, 0.55});
        expectSafePath(runner, {-4.45, 3.05});
        EXPECT_THROW(planTo(runner, {4.55, 0.55}), std::out_of_range);
    }

    TEST(SimulationRunnerScanTests, RejectsAnUnseenGoalBehindAnObstacle){
        SimulationRunner runner(makePlanningRoom({-1.45, 0.25, 0.0},
            {{{0.0, 0.25, 0.0}, {0.6, 0.6}}}));
        scanFully(runner);
        ASSERT_EQ(observedAt(runner, {0.85, 0.25}), CellState::Unknown);

        EXPECT_THROW(planTo(runner, {0.85, 0.25}), std::invalid_argument);
    }

    TEST(SimulationRunnerScanTests, RejectsAGoalOnAnObstacleSurface){
        SimulationRunner runner(makePlanningRoom({0.25, 0.25, 0.0}));
        scanFully(runner);
        ASSERT_EQ(observedAt(runner, {3.25, 0.25}), CellState::Occupied);

        EXPECT_THROW(planTo(runner, {3.25, 0.25}), std::invalid_argument);
    }

    TEST(SimulationRunnerScanTests, RejectsAGoalOutsideTheMap){
        SimulationRunner runner(makePlanningRoom({0.25, 0.25, 0.0}));
        scanFully(runner);

        EXPECT_THROW(planTo(runner, {8.05, 8.05}), std::out_of_range);
        EXPECT_THROW(planTo(runner, {-8.05, 0.25}), std::out_of_range);
    }

    TEST(SimulationRunnerScanTests, RejectsASeenGoalWithoutEnoughClearance){
        SimulationRunner runner(makePlanningRoom({0.25, 0.25, 0.0}));
        scanFully(runner);
        ASSERT_EQ(observedAt(runner, {2.95, 0.25}), CellState::Free);

        EXPECT_THROW(planTo(runner, {2.95, 0.25}), std::invalid_argument);
    }

    TEST(SimulationRunnerScanTests, SafetyMarginRejectsAGoalNearAWall){
        SimulationRunner runner(makePlanningRoom({0.25, 0.25, 0.0}));
        scanFully(runner);

        EXPECT_FALSE(planTo(runner, {2.55, 0.25}).empty());
        EXPECT_THROW(planTo(runner, {2.55, 0.25}, 0.4), std::invalid_argument);
        EXPECT_FALSE(planTo(runner, {1.55, 0.25}, 0.4).empty());
    }

    TEST(SimulationRunnerScanTests, RejectsPlanningWhenTheStartIsTooCloseToAWall){
        SimulationRunner runner(makePlanningRoom({3.0, 0.25, 0.0}));
        scanFully(runner);

        EXPECT_THROW(planTo(runner, {0.25, 0.25}), std::invalid_argument);
    }

    TEST(SimulationRunnerScanTests, ACancelledScanIsNotEnoughToLeaveTheStart){
        SimulationRunner runner(makePlanningRoom({0.25, 0.25, 0.0}));
        runner.startScan();
        for (int step = 0; step < 18; ++step){
            ASSERT_TRUE(runner.update().step_accepted);
        }
        runner.stop();

        EXPECT_THROW(planTo(runner, {2.05, 2.05}), std::invalid_argument);

        scanFully(runner);
        expectSafePath(runner, {2.05, 2.05});
    }

    TEST(SimulationRunnerScanTests, RescanningDoesNotBlockAPlannedRoute){
        SimulationRunner runner(makePlanningRoom({-1.45, 0.25, 0.0},
            {{{0.0, 0.25, 0.0}, {0.6, 0.6}}}));
        scanFully(runner);
        scanFully(runner);
        scanFully(runner);

        expectSafePath(runner, {0.05, 1.55});
    }

    TEST(SimulationRunnerScanTests, ScanningFromASecondPositionRevealsAHiddenGoal){
        SimulationRunner runner(makePlanningRoom({-1.45, 0.25, 0.0},
            {{{0.0, 0.25, 0.0}, {0.6, 0.6}}}));
        scanFully(runner);
        ASSERT_EQ(observedAt(runner, {1.15, 0.25}), CellState::Unknown);

        drive(runner, {0.0, pi}, 1);
        drive(runner, {1.0, 0.0}, 3);
        drive(runner, {0.0, -pi}, 1);
        drive(runner, {1.0, 0.0}, 5);
        scanFully(runner);

        expectSafePath(runner, {1.15, 0.25});
        expectSafePath(runner, {-1.45, 0.25});
    }

    TEST(SimulationRunnerScanTests, AGapNarrowerThanTheClearanceHasNoPath){
        SimulationRunner runner(makePlanningRoom({-1.45, 0.05, 0.0}, {
            {{0.0, 1.5, 0.0}, {2.5, 0.2}},
            {{0.0, -1.5, 0.0}, {2.5, 0.2}}
        }));
        scanFully(runner);
        drive(runner, {1.0, 0.0}, 6);
        scanFully(runner);

        EXPECT_TRUE(planTo(runner, {-1.45, 0.05}).empty());
    }

    TEST(SimulationRunnerScanTests, AGapWiderThanTheClearanceHasAPath){
        SimulationRunner runner(makePlanningRoom({-1.45, 0.05, 0.0}, {
            {{0.0, 2.15, 0.0}, {2.5, 0.2}},
            {{0.0, -2.15, 0.0}, {2.5, 0.2}}
        }));
        scanFully(runner);
        drive(runner, {1.0, 0.0}, 6);
        scanFully(runner);

        expectSafePath(runner, {-1.45, 0.05});
    }

    TEST(SimulationRunnerScanTests, TheSameScanGivesTheSamePath){
        SimulationRunner first(makePlanningRoom({0.25, 0.25, 0.0}));
        SimulationRunner second(makePlanningRoom({0.25, 0.25, 0.0}));
        scanFully(first);
        scanFully(second);

        EXPECT_EQ(planTo(first, {2.05, 2.05}), planTo(second, {2.05, 2.05}));
    }

    TEST(SimulationRunnerScanTests, NavigationUsesGroundTruthByDefault){
        SimulationRunner implicit(makePlanningRoom({0.25, 0.25, 0.0}));
        SimulationRunner explicit_source(makePlanningRoom({0.25, 0.25, 0.0}));

        const std::vector<Point> route = implicit.navigateTo({2.05, 2.05}, 100);

        expectSameRoute(explicit_source.navigateTo({2.05, 2.05}, 100, 0.0, 10000,
            MapSource::GroundTruth), route);
        EXPECT_THROW(implicit.getObservedGrid(), std::logic_error);
    }

    TEST(SimulationRunnerScanTests, ObservedNavigationNeedsAMap){
        SimulationRunner runner(makePlanningRoom({0.25, 0.25, 0.0}));

        EXPECT_THROW(navigateObserved(runner, {2.05, 2.05}), std::logic_error);

        expectNoRoute(runner);
        EXPECT_EQ(runner.getControlMode(), ControlMode::Reactive);
    }

    TEST(SimulationRunnerScanTests, ObservedRouteFollowsThePlanOnTheObservedMap){
        SimulationRunner runner(makePlanningRoom({0.25, 0.25, 0.0}));
        scanFully(runner);
        const Point goal{2.05, 1.55};
        const OccupancyGrid grid = planningGrid(runner);
        std::vector<Point> expected;
        for (const SquareId cell : planTo(runner, goal)){
            expected.push_back(grid.getSquareCentre(cell));
        }
        expected.push_back(goal);

        const std::vector<Point> route = navigateObserved(runner, goal);

        expectSameRoute(route, expected);
        expectSameRoute(runner.getNavigationPath(), expected);
        EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::FollowingPath);
        EXPECT_EQ(runner.getControlMode(), ControlMode::Navigation);
    }

    TEST(SimulationRunnerScanTests, DrivesAroundAnObstacleToAnObservedGoal){
        SimulationRunner runner(makePlanningRoom({-1.45, 0.25, 0.0},
            {{{0.0, 0.25, 0.0}, {0.6, 0.6}}}));
        scanFully(runner);

        navigateObserved(runner, {0.05, 1.55});
        followRoute(runner);
        expectReached(runner, {0.05, 1.55});

        navigateObserved(runner, {-1.45, 0.25});
        followRoute(runner);
        expectReached(runner, {-1.45, 0.25});
    }

    TEST(SimulationRunnerScanTests, ObservedNavigationIgnoresCellsPerSide){
        SimulationRunner coarse(makePlanningRoom({0.25, 0.25, 0.0}));
        SimulationRunner fine(makePlanningRoom({0.25, 0.25, 0.0}));
        scanFully(coarse);
        scanFully(fine);

        expectSameRoute(navigateObserved(coarse, {2.05, 2.05}, 0.0, 3),
            navigateObserved(fine, {2.05, 2.05}, 0.0, 200));
    }

    TEST(SimulationRunnerScanTests, ObservedNavigationAppliesTheSafetyMargin){
        SimulationRunner runner(makePlanningRoom({0.25, 0.25, 0.0}));
        scanFully(runner);

        EXPECT_THROW(navigateObserved(runner, {2.55, 0.25}, 0.4), std::invalid_argument);
        expectNoRoute(runner);

        EXPECT_NO_THROW(navigateObserved(runner, {2.55, 0.25}));
        EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::FollowingPath);
    }

    TEST(SimulationRunnerScanTests, AnUnseenGoalDoesNotFallBackToGroundTruth){
        SimulationRunner runner(makePlanningRoom({-1.45, 0.25, 0.0},
            {{{0.0, 0.25, 0.0}, {0.6, 0.6}}}));
        scanFully(runner);
        ASSERT_EQ(observedAt(runner, {1.15, 0.25}), CellState::Unknown);

        EXPECT_THROW(navigateObserved(runner, {1.15, 0.25}, 0.0, 100), std::invalid_argument);

        expectNoRoute(runner);
        EXPECT_EQ(runner.getControlMode(), ControlMode::Idle);
        EXPECT_NO_THROW(runner.navigateTo({1.15, 0.25}, 100));
    }

    TEST(SimulationRunnerScanTests, ObservedNavigationRejectsAGoalOutsideTheMap){
        SimulationRunner runner(makePlanningRoom({0.25, 0.25, 0.0}));
        scanFully(runner);

        EXPECT_THROW(navigateObserved(runner, {8.05, 8.05}), std::out_of_range);

        expectNoRoute(runner);
    }

    TEST(SimulationRunnerScanTests, ObservedNavigationRejectsAnUnreachableGoal){
        SimulationRunner runner(makePlanningRoom({-1.45, 0.05, 0.0}, {
            {{0.0, 1.5, 0.0}, {2.5, 0.2}},
            {{0.0, -1.5, 0.0}, {2.5, 0.2}}
        }));
        scanFully(runner);
        drive(runner, {1.0, 0.0}, 6);
        scanFully(runner);

        EXPECT_THROW(navigateObserved(runner, {-1.45, 0.05}), std::runtime_error);

        expectNoRoute(runner);
    }

    TEST(SimulationRunnerScanTests, ARejectedObservedGoalKeepsTheActiveRoute){
        SimulationRunner runner(makePlanningRoom({0.25, 0.25, 0.0}));
        scanFully(runner);
        const Point goal{2.05, 2.05};
        const std::vector<Point> route = navigateObserved(runner, goal);
        for (int step = 0; step < 5; ++step){
            ASSERT_TRUE(runner.update().step_accepted);
        }
        const std::size_t waypoint = runner.getActiveWaypointIndex();

        EXPECT_THROW(navigateObserved(runner, {3.25, 0.25}), std::invalid_argument);
        EXPECT_THROW(navigateObserved(runner, {8.05, 8.05}), std::out_of_range);

        expectSameRoute(runner.getNavigationPath(), route);
        EXPECT_EQ(runner.getActiveWaypointIndex(), waypoint);
        EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::FollowingPath);
        EXPECT_EQ(runner.getControlMode(), ControlMode::Navigation);
        followRoute(runner);
        expectReached(runner, goal);
    }

    TEST(SimulationRunnerScanTests, ARejectedObservedGoalKeepsAGroundTruthRoute){
        SimulationRunner runner(makePlanningRoom({0.25, 0.25, 0.0}));
        const std::vector<Point> route = runner.navigateTo({2.05, 2.05}, 100);

        EXPECT_THROW(navigateObserved(runner, {-2.05, -2.05}), std::logic_error);

        expectSameRoute(runner.getNavigationPath(), route);
        EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::FollowingPath);
    }

    TEST(SimulationRunnerScanTests, ObservedPlanningDoesNotReplaceTheGroundTruthGrid){
        SimulationRunner runner(makePlanningRoom({-1.45, 0.25, 0.0},
            {{{0.0, 0.25, 0.0}, {0.6, 0.6}}}));
        scanFully(runner);
        navigateObserved(runner, {-1.45, 1.55}, 0.0, 100);
        runner.stop();

        EXPECT_NO_THROW(runner.navigateTo({1.15, 0.25}, 100));
    }

    TEST(SimulationRunnerScanTests, ObservedPlanningDoesNotReuseTheGroundTruthGrid){
        SimulationRunner runner(makePlanningRoom({-1.45, 0.25, 0.0},
            {{{0.0, 0.25, 0.0}, {0.6, 0.6}}}));
        scanFully(runner);
        runner.navigateTo({1.15, 0.25}, 100);
        runner.stop();

        EXPECT_THROW(navigateObserved(runner, {1.15, 0.25}, 0.0, 100), std::invalid_argument);
    }

    TEST(SimulationRunnerScanTests, ANewScanIsUsedByTheNextObservedGoal){
        SimulationRunner runner(makePlanningRoom({-1.45, 0.25, 0.0},
            {{{0.0, 0.25, 0.0}, {0.6, 0.6}}}));
        scanFully(runner);
        ASSERT_THROW(navigateObserved(runner, {1.15, 0.25}), std::invalid_argument);

        drive(runner, {0.0, pi}, 1);
        drive(runner, {1.0, 0.0}, 3);
        drive(runner, {0.0, -pi}, 1);
        drive(runner, {1.0, 0.0}, 5);
        scanFully(runner);
        navigateObserved(runner, {1.15, 0.25});
        followRoute(runner);

        expectReached(runner, {1.15, 0.25});
    }

    TEST(SimulationRunnerScanTests, ObservedNavigationTakesOverFromManualControl){
        SimulationRunner runner(makePlanningRoom({0.25, 0.25, 0.0}));
        scanFully(runner);
        runner.setManualVelocity({1.0, 0.0});

        navigateObserved(runner, {-2.05, 0.25});

        EXPECT_EQ(runner.getControlMode(), ControlMode::Navigation);
        followRoute(runner);
        expectReached(runner, {-2.05, 0.25});
    }

    TEST(SimulationRunnerScanTests, AnObservedGoalWithinToleranceIsReachedImmediately){
        SimulationRunner runner(makePlanningRoom({0.25, 0.25, 0.0}));
        scanFully(runner);

        navigateObserved(runner, {0.28, 0.25});

        expectReached(runner, {0.28, 0.25});
        EXPECT_DOUBLE_EQ(runner.getRobotVelocity().linear_velocity, 0.0);
    }

    TEST(SimulationRunnerScanTests, ObservedNavigationRespectsTheStepLimit){
        SimulationRunner runner(makePlanningRoom({0.25, 0.25, 0.0}));
        scanFully(runner);

        runner.navigateTo({2.05, 2.05}, 20, 0.0, 1, MapSource::Observed);
        ASSERT_TRUE(runner.update().step_accepted);

        EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::Failed);
        EXPECT_EQ(runner.getControlMode(), ControlMode::Idle);
    }

    TEST(SimulationRunnerScanTests, ObservedNavigationIsRejectedDuringAScan){
        SimulationRunner runner(makePlanningRoom({0.25, 0.25, 0.0}));
        scanFully(runner);
        runner.startScan();

        EXPECT_THROW(navigateObserved(runner, {2.05, 2.05}), std::logic_error);

        EXPECT_EQ(runner.getScanStatus(), ScanStatus::Scanning);
        EXPECT_EQ(runner.getControlMode(), ControlMode::Scanning);
    }

    TEST(SimulationRunnerScanTests, NavigationAddsNewSightingsToTheMap){
        SimulationRunner runner(makePlanningRoom({0.25, 0.25, 0.0}));
        runner.observe(0.1);
        ASSERT_EQ(observedAt(runner, {0.25, 3.25}), CellState::Unknown);

        runner.navigateTo({0.25, 2.05}, 100);
        followRoute(runner);

        expectReached(runner, {0.25, 2.05});
        EXPECT_EQ(observedAt(runner, {0.25, 3.25}), CellState::Occupied);
    }

    TEST(SimulationRunnerScanTests, NavigationDoesNotCreateAMap){
        SimulationRunner runner(makePlanningRoom({0.25, 0.25, 0.0}));
        runner.navigateTo({2.05, 2.05}, 100);
        followRoute(runner);

        expectReached(runner, {2.05, 2.05});
        EXPECT_THROW(runner.getObservedGrid(), std::logic_error);
    }

    TEST(SimulationRunnerScanTests, AThinPostFoundOnTheWayStopsTheRobot){
        SimulationRunner runner(makePostScene());
        driveUntilBlocked(runner);

        EXPECT_FALSE(runner.isStopped());
        EXPECT_EQ(runner.getControlMode(), ControlMode::Idle);
        EXPECT_DOUBLE_EQ(runner.getRobotVelocity().linear_velocity, 0.0);
        EXPECT_DOUBLE_EQ(runner.getRobotVelocity().angular_velocity, 0.0);
        EXPECT_LT(runner.getRobotPose().x, 1.64);
    }

    TEST(SimulationRunnerScanTests, TheRobotStaysPutAfterABlockedRoute){
        SimulationRunner runner(makePostScene());
        driveUntilBlocked(runner);
        const Pose pose = runner.getRobotPose();

        for (int step = 0; step < 5; ++step){
            ASSERT_TRUE(runner.update().step_accepted);
        }

        EXPECT_NEAR(runner.getRobotPose().x, pose.x, tolerance);
        EXPECT_NEAR(runner.getRobotPose().y, pose.y, tolerance);
        expectSameHeading(runner.getRobotPose().theta, pose.theta);
        EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::Blocked);
    }

    TEST(SimulationRunnerScanTests, ANewScanIsAcceptedAfterABlockedRoute){
        SimulationRunner runner(makePostScene());
        driveUntilBlocked(runner);

        scanFully(runner);

        EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::Idle);
        EXPECT_FALSE(runner.isStopped());
    }

    TEST(SimulationRunnerScanTests, ANewGoalIsAcceptedAfterABlockedRoute){
        SimulationRunner runner(makePostScene());
        driveUntilBlocked(runner);

        navigateObserved(runner, {0.05, 0.05});
        followRoute(runner);

        expectReached(runner, {0.05, 0.05});
    }

    TEST(SimulationRunnerScanTests, ManualControlWorksAfterABlockedRoute){
        SimulationRunner runner(makePostScene());
        driveUntilBlocked(runner);

        EXPECT_NO_THROW(runner.setManualVelocity({-0.2, 0.0}));
        EXPECT_TRUE(runner.update().step_accepted);
        EXPECT_EQ(runner.getControlMode(), ControlMode::Manual);
    }

    TEST(SimulationRunnerScanTests, AGroundTruthRouteIsNotBlockedByTheObservedMap){
        SimulationRunner runner(makePostScene());
        scanFully(runner);

        runner.navigateTo(behind_post, 200);
        followRoute(runner);

        expectReached(runner, behind_post);
    }

    TEST(SimulationRunnerScanTests, AGroundTruthRouteAfterAnObservedOneIsNotRechecked){
        SimulationRunner runner(makePostScene());
        scanFully(runner);
        navigateObserved(runner, {0.05, 0.05});
        runner.stop();

        runner.navigateTo(behind_post, 200);
        followRoute(runner);

        expectReached(runner, behind_post);
    }

    TEST(SimulationRunnerScanTests, ARejectedGoalDoesNotTurnOffTheRecheck){
        SimulationRunner runner(makePostScene());
        scanFully(runner);
        navigateObserved(runner, behind_post);

        EXPECT_THROW(runner.navigateTo({1.8, 0.05}, 200), std::invalid_argument);
        followRoute(runner);

        EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::Blocked);
        EXPECT_FALSE(runner.isStopped());
    }

    TEST(SimulationRunnerScanTests, NavigationContinuesWhenTheMapIsFull){
        SimulationRunner runner(SceneConfig{
            {100.0, 100.0},
            {{0.5, 0.5, 0.0}, {2.0, 2.0}, {2.0, 0.0}},
            {},
            1.0,
            3,
            {0.0, 0.0, 0.2}
        });
        runner.observe(0.0043);
        const std::size_t revision = runner.getObservedGrid().getRevision();
        runner.navigateTo({0.5, 10.5}, 100);

        SimulationUpdate update{};
        ASSERT_NO_THROW(update = runner.update());

        EXPECT_TRUE(update.step_accepted);
        EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::FollowingPath);
        EXPECT_EQ(runner.getObservedGrid().getRevision(), revision);
    }

    TEST(SimulationRunnerScanTests, TheRecheckKeepsTheRoutesSafetyMargin){
        SceneConfig config = makePostScene();
        config.obstacles = {{{1.75, 0.2, 0.0}, {0.02, 0.02}}};
        const Point goal{2.6, 0.05};

        SimulationRunner runner(config);
        scanFully(runner);
        navigateObserved(runner, goal, 0.3);
        followRoute(runner);

        EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::Blocked);
        EXPECT_FALSE(runner.isStopped());
    }
}
