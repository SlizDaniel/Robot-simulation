#include <gtest/gtest.h>
#include <robot_simulation/simulation_runner.hpp>
#include <robot_simulation/occupancy_grid.hpp>
#include <robot_simulation/math_constants.hpp>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <vector>
#include "helpers.hpp"

namespace robot_simulation{
    namespace{
        constexpr double reached_distance = 0.05 + 1e-9;
        constexpr int step_budget = 100000;

        SceneConfig makeScene(double half_x, double half_y, const Pose& start,
            std::vector<ObstacleConfig> obstacles = {}){
            obstacles.push_back({{half_x + 0.25, 0.0, 0.0}, {2.0 * half_y + 1.0, 0.5}});
            obstacles.push_back({{-half_x - 0.25, 0.0, 0.0}, {2.0 * half_y + 1.0, 0.5}});
            obstacles.push_back({{0.0, half_y + 0.25, 0.0}, {0.5, 2.0 * half_x + 1.0}});
            obstacles.push_back({{0.0, -half_y - 0.25, 0.0}, {0.5, 2.0 * half_x + 1.0}});
            return {
                {2.0 * half_y + 4.0, 2.0 * half_x + 4.0},
                {start, {0.3, 0.3}, {2.0, 0.0}},
                obstacles,
                0.5,
                3,
                {0.0, 0.0, 0.2}
            };
        }

        SceneConfig makeOpenScene(){
            return makeScene(5.0, 5.0, {-2.0, 0.0, 0.0});
        }

        SceneConfig makeWallScene(){
            return makeScene(4.0, 4.0, {-2.0, -2.0, 0.0},
                {{{0.0, -1.5, 0.0}, {5.0, 0.3}}});
        }

        SceneConfig makeCorridorScene(){
            return makeScene(15.0, 4.0, {-12.0, 0.0, 0.0});
        }

        SceneConfig makeUShapeScene(){
            return makeScene(5.0, 5.0, {-0.5, 0.0, 0.0}, {
                {{1.0, 0.0, 0.0}, {3.3, 0.3}},
                {{0.0, 1.5, 0.0}, {0.3, 2.3}},
                {{0.0, -1.5, 0.0}, {0.3, 2.3}}
            });
        }

        SceneConfig makeClosedBoxScene(){
            return makeScene(4.0, 4.0, {-2.0, -2.0, 0.0}, {
                {{3.0, 2.0, 0.0}, {2.3, 0.3}},
                {{1.0, 2.0, 0.0}, {2.3, 0.3}},
                {{2.0, 3.0, 0.0}, {0.3, 2.3}},
                {{2.0, 1.0, 0.0}, {0.3, 2.3}}
            });
        }

        SceneConfig makePostScene(){
            return makeScene(5.0, 5.0, {0.05, 0.05, 0.0},
                {{{1.8, 0.05, 0.0}, {0.02, 0.02}}});
        }

        SceneConfig makeSmallScene(){
            return makeScene(1.0, 1.0, {0.0, 0.0, 0.0});
        }

        double distanceBetween(const Point& first, const Point& second){
            return std::hypot(first.x - second.x, first.y - second.y);
        }

        Point positionOf(const SimulationRunner& runner){
            return {runner.getRobotPose().x, runner.getRobotPose().y};
        }

        ExplorationSettings withMaxScans(std::size_t max_scans){
            ExplorationSettings settings;
            settings.max_scans = max_scans;
            return settings;
        }

        struct Leg{
            std::vector<Point> path;
            Point start{};
            Point end{};
            bool ended = false;
        };

        struct Trace{
            std::vector<Point> scans;
            std::vector<Leg> legs;
        };

        void expectRouteSafeOnObservedMap(const SimulationRunner& runner,
            const ExplorationSettings& settings){
            const OccupancyGrid grid = OccupancyGrid::fromObservedGrid(runner.getObservedGrid(),
                runner.getSceneConfig().robot.size, settings.safety_margin);
            const Pose pose = runner.getRobotPose();
            bool leaving_unsafe_cell = grid.isOccupied(grid.getSquareId({pose.x, pose.y}));
            for (const Point& waypoint : runner.getNavigationPath()){
                const bool unsafe = grid.isOccupied(grid.getSquareId(waypoint));
                if (!unsafe){
                    leaving_unsafe_cell = false;
                }
                EXPECT_TRUE(!unsafe || leaving_unsafe_cell)
                    << "unsafe waypoint x " << waypoint.x << " y " << waypoint.y;
            }
        }

        void explore(SimulationRunner& runner, const Point& goal, Trace& trace,
            const ExplorationSettings& settings = {}){
            runner.startExploration(goal, settings);
            trace.scans.push_back(positionOf(runner));
            ControlMode previous = runner.getControlMode();
            for (int step = 0; step < step_budget &&
                runner.getExplorationStatus() == ExplorationStatus::Exploring; ++step){
                const Point before = positionOf(runner);
                ASSERT_TRUE(runner.update().step_accepted);
                const ControlMode mode = runner.getControlMode();
                if (previous == ControlMode::Scanning){
                    ASSERT_NEAR(distanceBetween(before, positionOf(runner)), 0.0, tolerance);
                }
                if (previous == ControlMode::Navigation && mode != ControlMode::Navigation){
                    trace.legs.back().end = positionOf(runner);
                    trace.legs.back().ended = true;
                }
                if (mode == ControlMode::Navigation && previous != ControlMode::Navigation){
                    trace.legs.push_back({runner.getNavigationPath(), positionOf(runner)});
                    expectRouteSafeOnObservedMap(runner, settings);
                }
                if (mode == ControlMode::Scanning && previous != ControlMode::Scanning){
                    trace.scans.push_back(positionOf(runner));
                }
                previous = mode;
            }
        }

        Trace explore(SimulationRunner& runner, const Point& goal,
            const ExplorationSettings& settings = {}){
            Trace trace;
            explore(runner, goal, trace, settings);
            return trace;
        }

        void advanceUntil(SimulationRunner& runner, ControlMode mode){
            for (int step = 0; step < step_budget && runner.getControlMode() != mode &&
                runner.getExplorationStatus() == ExplorationStatus::Exploring; ++step){
                ASSERT_TRUE(runner.update().step_accepted);
            }
            ASSERT_EQ(runner.getControlMode(), mode);
        }

        void expectReached(const SimulationRunner& runner, const Point& goal){
            EXPECT_EQ(runner.getExplorationStatus(), ExplorationStatus::Reached);
            EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::GoalReached);
            EXPECT_EQ(runner.getControlMode(), ControlMode::Idle);
            EXPECT_FALSE(runner.isStopped());
            EXPECT_DOUBLE_EQ(runner.getRobotVelocity().linear_velocity, 0.0);
            EXPECT_DOUBLE_EQ(runner.getRobotVelocity().angular_velocity, 0.0);
            EXPECT_LE(distanceBetween(positionOf(runner), goal), reached_distance);
        }

        void expectStandingStill(SimulationRunner& runner){
            const Point position = positionOf(runner);
            const double theta = runner.getRobotPose().theta;
            for (int step = 0; step < 5; ++step){
                ASSERT_NO_THROW(runner.update());
            }
            EXPECT_EQ(runner.getControlMode(), ControlMode::Idle);
            EXPECT_NEAR(distanceBetween(positionOf(runner), position), 0.0, tolerance);
            EXPECT_NEAR(runner.getRobotPose().theta, theta, tolerance);
        }

        void expectGaveUp(SimulationRunner& runner){
            EXPECT_EQ(runner.getExplorationStatus(), ExplorationStatus::GaveUp);
            EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::Idle);
            EXPECT_EQ(runner.getControlMode(), ControlMode::Idle);
            EXPECT_FALSE(runner.isStopped());
            EXPECT_DOUBLE_EQ(runner.getRobotVelocity().linear_velocity, 0.0);
            EXPECT_DOUBLE_EQ(runner.getRobotVelocity().angular_velocity, 0.0);
            expectStandingStill(runner);
        }

        void expectNothingStarted(const SimulationRunner& runner){
            EXPECT_EQ(runner.getExplorationStatus(), ExplorationStatus::Idle);
            EXPECT_EQ(runner.getExplorationScanCount(), 0U);
            EXPECT_EQ(runner.getControlMode(), ControlMode::Reactive);
            EXPECT_THROW(runner.getObservedGrid(), std::logic_error);
        }

        void fillObservedMap(SimulationRunner& runner){
            ObservedGrid& map = const_cast<ObservedGrid&>(runner.getObservedGrid());
            const GridCell minimum = map.getMinimumCell();
            const int columns = static_cast<int>(map.getColumnCount());
            const int rows = static_cast<int>(map.getMaxCells() / map.getColumnCount());
            map.expandToInclude(minimum, {minimum.column + columns - 1, minimum.row + rows - 1});
        }
    }

    TEST(SimulationRunnerExplorationTests, GivesUpOnAGoalOutsideTheWorld){
        SimulationRunner runner(SceneConfig{
            {4.0, 4.0},
            {{0.0, 0.0, 0.0}, {0.3, 0.3}, {2.0, 0.0}},
            {},
            0.5,
            3,
            {0.0, 0.0, 0.2}
        });

        explore(runner, {3.0, 0.0});

        expectGaveUp(runner);
    }

    TEST(SimulationRunnerExplorationTests, IsIdleBeforeItStarts){
        const SimulationRunner runner(makeOpenScene());

        expectNothingStarted(runner);
    }

    TEST(SimulationRunnerExplorationTests, StartsWithAScanWithoutMoving){
        SimulationRunner runner(makeOpenScene());

        runner.startExploration({2.0, 0.0});

        EXPECT_EQ(runner.getExplorationStatus(), ExplorationStatus::Exploring);
        EXPECT_EQ(runner.getExplorationScanCount(), 1U);
        EXPECT_EQ(runner.getControlMode(), ControlMode::Scanning);
        EXPECT_EQ(runner.getScanStatus(), ScanStatus::Scanning);
        EXPECT_EQ(runner.getSimulationStep(), 0U);
        EXPECT_FALSE(runner.getObservedGrid().isEmpty());
    }

    TEST(SimulationRunnerExplorationTests, DrivesStraightToAVisibleGoalAfterOneScan){
        SimulationRunner runner(makeOpenScene());
        const Point goal{1.0, 0.3};

        const Trace trace = explore(runner, goal);

        expectReached(runner, goal);
        EXPECT_EQ(runner.getExplorationScanCount(), 1U);
        ASSERT_EQ(trace.legs.size(), 1U);
        expectPointNear(trace.legs.front().path.back(), goal);
    }

    TEST(SimulationRunnerExplorationTests, AGoalAtTheStartIsReachedWithoutDriving){
        SimulationRunner runner(makeOpenScene());

        const Trace trace = explore(runner, {-2.0, 0.0});

        expectReached(runner, {-2.0, 0.0});
        EXPECT_TRUE(trace.legs.empty());
    }

    TEST(SimulationRunnerExplorationTests, ReachesAGoalHiddenBehindAWall){
        SimulationRunner runner(makeWallScene());
        const Point goal{2.0, -2.0};

        const Trace trace = explore(runner, goal);

        expectReached(runner, goal);
        EXPECT_GT(runner.getExplorationScanCount(), 1U);
        ASSERT_FALSE(trace.legs.empty());
        expectPointNear(trace.legs.back().path.back(), goal);
    }

    TEST(SimulationRunnerExplorationTests, ReachesAGoalBeyondTheSensorRange){
        SimulationRunner runner(makeCorridorScene());
        const Point goal{12.0, 0.0};

        explore(runner, goal);

        expectReached(runner, goal);
        EXPECT_GE(runner.getExplorationScanCount(), 4U);
    }

    TEST(SimulationRunnerExplorationTests, EscapesAUShapedWall){
        SimulationRunner runner(makeUShapeScene());
        const Point goal{3.0, 0.0};

        explore(runner, goal);

        expectReached(runner, goal);
        EXPECT_GT(runner.getExplorationScanCount(), 1U);
    }

    TEST(SimulationRunnerExplorationTests, ScansAgainAtTheEndOfEveryLeg){
        SimulationRunner runner(makeWallScene());

        const Trace trace = explore(runner, {2.0, -2.0});

        ASSERT_EQ(runner.getExplorationStatus(), ExplorationStatus::Reached);
        ASSERT_GT(trace.legs.size(), 1U);
        ASSERT_EQ(trace.scans.size(), trace.legs.size());
        EXPECT_EQ(runner.getExplorationScanCount(), trace.scans.size());
        for (std::size_t i = 0; i + 1 < trace.legs.size(); ++i){
            EXPECT_TRUE(trace.legs[i].ended);
            expectPointNear(trace.scans[i + 1], trace.legs[i].end);
        }
    }

    TEST(SimulationRunnerExplorationTests, EveryLegToASpotEndsAtTheSafeCellNearestTheGoal){
        SimulationRunner runner(makeCorridorScene());
        const Point goal{12.0, 0.0};
        const ExplorationSettings settings;
        std::vector<Point> scanned{positionOf(runner)};
        runner.startExploration(goal, settings);
        ControlMode previous = runner.getControlMode();
        int legs_to_spots = 0;

        for (int step = 0; step < step_budget &&
            runner.getExplorationStatus() == ExplorationStatus::Exploring; ++step){
            ASSERT_TRUE(runner.update().step_accepted);
            const ControlMode mode = runner.getControlMode();
            if (mode == ControlMode::Scanning && previous != ControlMode::Scanning){
                scanned.push_back(positionOf(runner));
            }
            if (mode == ControlMode::Navigation && previous != ControlMode::Navigation &&
                distanceBetween(runner.getNavigationPath().back(), goal) > tolerance){
                const std::optional<Point> expected = chooseExplorationSpot(
                    runner.getObservedGrid(), runner.getSceneConfig().robot.size,
                    positionOf(runner), goal, scanned, settings);
                ASSERT_TRUE(expected.has_value());
                expectPointNear(runner.getNavigationPath().back(), *expected);
                ++legs_to_spots;
            }
            previous = mode;
        }

        EXPECT_GT(legs_to_spots, 1);
    }

    TEST(SimulationRunnerExplorationTests, ARouteBlockedOnTheWayLeadsToAnotherScan){
        SimulationRunner runner(makePostScene());
        const Point goal{2.25, 0.05};

        const Trace trace = explore(runner, goal);

        expectReached(runner, goal);
        ASSERT_GE(trace.legs.size(), 2U);
        ASSERT_GE(trace.scans.size(), 2U);
        EXPECT_GT(distanceBetween(trace.legs.front().end, trace.legs.front().path.back()), 0.1);
        expectPointNear(trace.scans[1], trace.legs.front().end);
    }

    TEST(SimulationRunnerExplorationTests, GetsOutWhenItsOwnCellIsNotSafe){
        SceneConfig config = makeOpenScene();
        config.robot.pose = {4.75, 0.05, pi};
        SimulationRunner runner(config);
        const Point goal{1.0, 0.0};

        explore(runner, goal);

        expectReached(runner, goal);
    }

    TEST(SimulationRunnerExplorationTests, GivesUpWhenTheNearestSafeCellIsFarAway){
        SceneConfig config = makeOpenScene();
        config.robot.pose = {4.75, 0.05, pi};
        SimulationRunner runner(config);
        ExplorationSettings settings;
        settings.safety_margin = 0.6;

        explore(runner, {1.0, 0.0}, settings);

        expectGaveUp(runner);
        expectPointNear(positionOf(runner), {4.75, 0.05});
    }

    TEST(SimulationRunnerExplorationTests, ScansAgainWhenASpotIsReachedWithoutDriving){
        SceneConfig config = makeSmallScene();
        config.robot.pose = {0.52, 0.05, 0.0};
        SimulationRunner runner(config);
        ExplorationSettings settings = withMaxScans(3);
        settings.min_scan_distance = 0.01;

        explore(runner, {10.0, 0.05}, settings);

        expectGaveUp(runner);
    }

    TEST(SimulationRunnerExplorationTests, KeepsTheSafetyMarginOnEveryRoute){
        SimulationRunner runner(makeWallScene());
        ExplorationSettings settings;
        settings.safety_margin = 0.2;

        explore(runner, {2.0, -2.0}, settings);

        expectReached(runner, {2.0, -2.0});
    }

    TEST(SimulationRunnerExplorationTests, TheSameSceneGivesTheSameDrive){
        SimulationRunner first(makeWallScene());
        SimulationRunner second(makeWallScene());

        explore(first, {2.0, -2.0});
        explore(second, {2.0, -2.0});

        EXPECT_EQ(first.getExplorationScanCount(), second.getExplorationScanCount());
        ASSERT_EQ(first.getTrajectory().size(), second.getTrajectory().size());
        for (std::size_t i = 0; i < first.getTrajectory().size(); ++i){
            EXPECT_DOUBLE_EQ(first.getTrajectory()[i].x, second.getTrajectory()[i].x);
            EXPECT_DOUBLE_EQ(first.getTrajectory()[i].y, second.getTrajectory()[i].y);
        }
    }

    TEST(SimulationRunnerExplorationTests, GivesUpOnAnEnclosedGoal){
        SimulationRunner runner(makeClosedBoxScene());

        explore(runner, {2.0, 2.0}, withMaxScans(8));

        expectGaveUp(runner);
        EXPECT_LE(runner.getExplorationScanCount(), 8U);
    }

    TEST(SimulationRunnerExplorationTests, GivesUpWhenNoSpotIsLeft){
        SimulationRunner runner(makeSmallScene());
        ExplorationSettings settings = withMaxScans(100);
        settings.min_scan_distance = 1.0;

        explore(runner, {10.0, 0.0}, settings);

        expectGaveUp(runner);
        EXPECT_LT(runner.getExplorationScanCount(), 100U);
    }

    TEST(SimulationRunnerExplorationTests, GivesUpAtTheScanLimit){
        SimulationRunner runner(makeCorridorScene());

        const Trace trace = explore(runner, {12.0, 0.0}, withMaxScans(2));

        expectGaveUp(runner);
        EXPECT_EQ(runner.getExplorationScanCount(), 2U);
        EXPECT_EQ(trace.scans.size(), 2U);
    }

    TEST(SimulationRunnerExplorationTests, ALimitOfOneScanStillAllowsDrivingToAVisibleGoal){
        SimulationRunner runner(makeOpenScene());

        explore(runner, {1.0, 0.3}, withMaxScans(1));

        expectReached(runner, {1.0, 0.3});
    }

    TEST(SimulationRunnerExplorationTests, StopCancelsDuringAScan){
        SimulationRunner runner(makeWallScene());
        runner.startExploration({2.0, -2.0});
        ASSERT_TRUE(runner.update().step_accepted);

        runner.stop();

        EXPECT_EQ(runner.getExplorationStatus(), ExplorationStatus::Cancelled);
        EXPECT_EQ(runner.getScanStatus(), ScanStatus::Cancelled);
        EXPECT_FALSE(runner.getObservedGrid().isEmpty());
        expectStandingStill(runner);
        EXPECT_EQ(runner.getExplorationStatus(), ExplorationStatus::Cancelled);
    }

    TEST(SimulationRunnerExplorationTests, StopCancelsDuringADrive){
        SimulationRunner runner(makeWallScene());
        runner.startExploration({2.0, -2.0});
        advanceUntil(runner, ControlMode::Navigation);
        ASSERT_TRUE(runner.update().step_accepted);

        runner.stop();

        EXPECT_EQ(runner.getExplorationStatus(), ExplorationStatus::Cancelled);
        EXPECT_EQ(runner.getNavigationStatus(), NavigationStatus::Idle);
        EXPECT_EQ(runner.getExplorationScanCount(), 1U);
        expectStandingStill(runner);
    }

    TEST(SimulationRunnerExplorationTests, OtherCommandsAreRejectedWhileScanning){
        SimulationRunner runner(makeWallScene());
        runner.startExploration({2.0, -2.0});

        EXPECT_THROW(runner.startExploration({1.0, 1.0}), std::logic_error);
        EXPECT_THROW(runner.startScan(), std::logic_error);
        EXPECT_THROW(runner.setManualVelocity({1.0, 0.0}), std::logic_error);
        EXPECT_THROW(runner.navigateTo({-1.0, -1.0}), std::logic_error);

        EXPECT_EQ(runner.getExplorationStatus(), ExplorationStatus::Exploring);
        EXPECT_EQ(runner.getExplorationScanCount(), 1U);
    }

    TEST(SimulationRunnerExplorationTests, OtherCommandsAreRejectedWhileDriving){
        SimulationRunner runner(makeWallScene());
        const Point goal{2.0, -2.0};
        runner.startExploration(goal);
        advanceUntil(runner, ControlMode::Navigation);
        const Point start = positionOf(runner);
        const std::vector<Point> path = runner.getNavigationPath();

        EXPECT_THROW(runner.startExploration({1.0, 1.0}), std::logic_error);
        EXPECT_THROW(runner.startScan(), std::logic_error);
        EXPECT_THROW(runner.setManualVelocity({1.0, 0.0}), std::logic_error);
        EXPECT_THROW(runner.navigateTo(start), std::logic_error);
        EXPECT_THROW(runner.navigateTo(start, 20, 0.0, 10000, MapSource::Observed),
            std::logic_error);

        ASSERT_EQ(runner.getNavigationPath().size(), path.size());
        expectPointNear(runner.getNavigationPath().back(), path.back());
        for (int step = 0; step < step_budget &&
            runner.getExplorationStatus() == ExplorationStatus::Exploring; ++step){
            ASSERT_TRUE(runner.update().step_accepted);
        }
        expectReached(runner, goal);
    }

    TEST(SimulationRunnerExplorationTests, OtherControlsWorkAfterACancel){
        SimulationRunner runner(makeWallScene());
        runner.startExploration({2.0, -2.0});
        runner.stop();

        EXPECT_NO_THROW(runner.setManualVelocity({0.0, 1.0}));
        EXPECT_TRUE(runner.update().step_accepted);
        runner.stop();
        explore(runner, {2.0, -2.0});

        expectReached(runner, {2.0, -2.0});
    }

    TEST(SimulationRunnerExplorationTests, ANewExplorationIsAcceptedAfterTheGoalIsReached){
        SimulationRunner runner(makeOpenScene());
        explore(runner, {1.0, 0.3});
        ASSERT_EQ(runner.getExplorationStatus(), ExplorationStatus::Reached);

        explore(runner, {-1.0, -0.3});

        expectReached(runner, {-1.0, -0.3});
        EXPECT_EQ(runner.getExplorationScanCount(), 1U);
    }

    TEST(SimulationRunnerExplorationTests, ResetClearsTheExploration){
        SimulationRunner runner(makeOpenScene());
        runner.startExploration({2.0, 0.0});

        runner.reset();

        expectNothingStarted(runner);
    }

    TEST(SimulationRunnerExplorationTests, RejectsAGoalThatIsNotFinite){
        SimulationRunner runner(makeOpenScene());
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double infinity = std::numeric_limits<double>::infinity();

        EXPECT_THROW(runner.startExploration({nan, 0.0}), std::invalid_argument);
        EXPECT_THROW(runner.startExploration({0.0, infinity}), std::invalid_argument);

        expectNothingStarted(runner);
    }

    TEST(SimulationRunnerExplorationTests, RejectsInvalidSettings){
        SimulationRunner runner(makeOpenScene());
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const std::vector<ExplorationSettings> invalid{
            {-0.1, 0.5, 30}, {nan, 0.5, 30}, {0.0, 0.0, 30},
            {0.0, -1.0, 30}, {0.0, nan, 30}, {0.0, 0.5, 0}
        };

        for (const ExplorationSettings& settings : invalid){
            EXPECT_THROW(runner.startExploration({2.0, 0.0}, settings), std::invalid_argument);
        }

        expectNothingStarted(runner);
    }

    TEST(SimulationRunnerExplorationTests, RejectsARobotWithoutLinearSpeed){
        SceneConfig config = makeOpenScene();
        config.robot.velocity = {0.0, 0.0};
        SimulationRunner runner(config);

        EXPECT_THROW(runner.startExploration({2.0, 0.0}), std::invalid_argument);

        expectNothingStarted(runner);
    }

    TEST(SimulationRunnerExplorationTests, RejectsAMapWithAnotherResolution){
        SimulationRunner runner(makeOpenScene());
        runner.observe(0.5);

        EXPECT_THROW(runner.startExploration({2.0, 0.0}), std::invalid_argument);

        EXPECT_EQ(runner.getExplorationStatus(), ExplorationStatus::Idle);
        EXPECT_EQ(runner.getControlMode(), ControlMode::Reactive);
    }

    TEST(SimulationRunnerExplorationTests, IsRejectedDuringAScanOrADrive){
        SimulationRunner scanning(makeOpenScene());
        scanning.startScan();
        SimulationRunner driving(makeOpenScene());
        driving.navigateTo({2.0, 0.0});

        EXPECT_THROW(scanning.startExploration({2.0, 0.0}), std::logic_error);
        EXPECT_THROW(driving.startExploration({2.0, 0.0}), std::logic_error);

        EXPECT_EQ(scanning.getExplorationStatus(), ExplorationStatus::Idle);
        EXPECT_EQ(driving.getExplorationStatus(), ExplorationStatus::Idle);
    }

    TEST(SimulationRunnerExplorationTests, IsRejectedAfterACollision){
        SimulationRunner runner(makeSmallScene());
        runner.setManualVelocity({2.0, 0.0});
        for (int step = 0; step < 10 && !runner.isStopped(); ++step){
            runner.update();
        }
        ASSERT_TRUE(runner.isStopped());

        EXPECT_THROW(runner.startExploration({1.0, 0.0}), std::logic_error);
    }

    TEST(SimulationRunnerExplorationTests, GivesUpWhenTheMapFillsUpDuringAScan){
        SimulationRunner runner(makeScene(8.0, 8.0, {0.0, 0.0, 0.0}));
        runner.startScan();
        for (int step = 0; step < step_budget &&
            runner.getScanStatus() == ScanStatus::Scanning; ++step){
            ASSERT_TRUE(runner.update().step_accepted);
        }
        ASSERT_EQ(runner.getScanStatus(), ScanStatus::Complete);
        runner.setManualVelocity({-1.0, 0.0});
        ASSERT_TRUE(runner.update().step_accepted);
        ASSERT_TRUE(runner.update().step_accepted);
        runner.stop();
        fillObservedMap(runner);

        explore(runner, {0.0, 0.0});

        EXPECT_EQ(runner.getScanStatus(), ScanStatus::Failed);
        EXPECT_EQ(runner.getExplorationScanCount(), 1U);
        expectGaveUp(runner);
    }

    TEST(SimulationRunnerExplorationTests, GivesUpWhenThereIsNoRoomForTheNextScan){
        SimulationRunner runner(makeCorridorScene());
        runner.startExploration({12.0, 0.0});
        advanceUntil(runner, ControlMode::Navigation);
        fillObservedMap(runner);

        for (int step = 0; step < step_budget &&
            runner.getExplorationStatus() == ExplorationStatus::Exploring; ++step){
            ASSERT_NO_THROW(runner.update());
        }

        EXPECT_EQ(runner.getExplorationScanCount(), 1U);
        expectGaveUp(runner);
    }
}
