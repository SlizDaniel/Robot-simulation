#include <gtest/gtest.h>
#include <robot_simulation/simulation_runner.hpp>
#include <robot_simulation/math_constants.hpp>
#include <cmath>
#include <stdexcept>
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
}
