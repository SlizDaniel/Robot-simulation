#include <gtest/gtest.h>
#include <robot_simulation/avoid_obstacles_controller.hpp>
#include <robot_simulation/distance_sensors_front_setup.hpp>
#include <robot_simulation/math_constants.hpp>
#include <robot_simulation/simulation.hpp>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "helpers.hpp"

namespace robot_simulation {
    namespace {
        void addFrontSensors(Robot& robot, double min_distance = 0.0) {
            const DistanceSensor left_sensor(min_distance, 20.0, Pose{0.0, 0.0, pi / 4.0}, pi / 2.0);
            const DistanceSensor front_sensor(min_distance, 20.0, Pose{}, pi / 2.0);
            const DistanceSensor right_sensor(min_distance, 20.0, Pose{0.0, 0.0, -pi / 4.0}, pi / 2.0);
            robot.addDistanceSensor(left_sensor);
            robot.addDistanceSensor(front_sensor);
            robot.addDistanceSensor(right_sensor);
        }

        Environment criticalObstacleEnvironment() {
            Environment environment(Rectangle{100.0, 100.0});
            environment.addObstacle(Obstacle(Pose{4.0, 0.0, 0.0}, Rectangle{1.0, 1.0}));
            return environment;
        }
    }

    TEST(AvoidObstaclesControllerTests, StoresConstructorDistances) {
        const AvoidObstaclesController controller(10.0, 5.0);

        EXPECT_DOUBLE_EQ(controller.getSafeDistance(), 10.0);
        EXPECT_DOUBLE_EQ(controller.getCriticalDistance(), 5.0);
    }

    TEST(AvoidObstaclesControllerTests, RejectsInvalidConstructorParameters) {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double infinity = std::numeric_limits<double>::infinity();

        EXPECT_THROW(AvoidObstaclesController(-0.1, 0.0), std::invalid_argument);
        EXPECT_THROW(AvoidObstaclesController(1.0, -0.1), std::invalid_argument);
        EXPECT_THROW(AvoidObstaclesController(4.0, 5.0), std::invalid_argument);
        EXPECT_THROW(AvoidObstaclesController(5.0, 1.0, -0.1), std::invalid_argument);
        EXPECT_THROW(AvoidObstaclesController(5.0, 1.0, 0.51), std::invalid_argument);
        EXPECT_THROW(AvoidObstaclesController(nan, 1.0), std::invalid_argument);
        EXPECT_THROW(AvoidObstaclesController(5.0, infinity), std::invalid_argument);
    }

    TEST(AvoidObstaclesControllerTests, AcceptsBoundaryConstructorParameters) {
        EXPECT_NO_THROW(AvoidObstaclesController(5.0, 5.0, 0.0));
        EXPECT_NO_THROW(AvoidObstaclesController(5.0, 5.0, 0.5));
    }

    TEST(AvoidObstaclesControllerTests, LeavesVelocityUnchangedWithoutDetection) {
        Robot robot(Pose{}, Velocity{2.0, -0.25}, Rectangle{1.0, 2.0});
        addFrontSensors(robot);
        Environment environment(Rectangle{100.0, 100.0});
        const AvoidObstaclesController controller(10.0, 5.0);

        const Velocity velocity = controller.calculateVelocity(robot, environment, 1);

        EXPECT_DOUBLE_EQ(velocity.linear_velocity, 2.0);
        EXPECT_DOUBLE_EQ(velocity.angular_velocity, -0.25);
        EXPECT_DOUBLE_EQ(robot.getVelocity().linear_velocity, 2.0);
        EXPECT_DOUBLE_EQ(robot.getVelocity().angular_velocity, -0.25);
    }

    TEST(AvoidObstaclesControllerTests, StopsAndTurnsRightInCriticalZoneWhenSidesAreEqual) {
        Robot robot(Pose{}, Velocity{2.0, 0.0}, Rectangle{1.0, 2.0});
        addFrontSensors(robot);
        Environment environment = criticalObstacleEnvironment();
        const AvoidObstaclesController controller(10.0, 5.0);

        const Velocity velocity = controller.calculateVelocity(robot, environment, 1);

        EXPECT_DOUBLE_EQ(velocity.linear_velocity, 0.0);
        EXPECT_NEAR(velocity.angular_velocity, -pi / 2.0, tolerance);
    }

    TEST(AvoidObstaclesControllerTests, TurnsLeftWhenLeftSideIsClearerInCriticalZone) {
        Robot robot(Pose{}, Velocity{2.0, 0.0}, Rectangle{1.0, 2.0});
        addFrontSensors(robot);
        Environment environment = criticalObstacleEnvironment();
        environment.addObstacle(Obstacle(
            Pose{3.0 * std::cos(-pi / 4.0), 3.0 * std::sin(-pi / 4.0), 0.0}, Rectangle{1.0, 1.0}));
        const AvoidObstaclesController controller(10.0, 5.0);

        const Velocity velocity = controller.calculateVelocity(robot, environment, 1);

        EXPECT_DOUBLE_EQ(velocity.linear_velocity, 0.0);
        EXPECT_NEAR(velocity.angular_velocity, pi / 2.0, tolerance);
    }

    TEST(AvoidObstaclesControllerTests, TurnsRightWhenRightSideIsClearerInCriticalZone) {
        Robot robot(Pose{}, Velocity{2.0, 0.0}, Rectangle{1.0, 2.0});
        addFrontSensors(robot);
        Environment environment = criticalObstacleEnvironment();
        environment.addObstacle(Obstacle(
            Pose{3.0 * std::cos(pi / 4.0), 3.0 * std::sin(pi / 4.0), 0.0}, Rectangle{1.0, 1.0}));
        const AvoidObstaclesController controller(10.0, 5.0);

        const Velocity velocity = controller.calculateVelocity(robot, environment, 1);

        EXPECT_DOUBLE_EQ(velocity.linear_velocity, 0.0);
        EXPECT_NEAR(velocity.angular_velocity, -pi / 2.0, tolerance);
    }

    TEST(AvoidObstaclesControllerTests, IgnoresOutOfRangeDetection) {
        Robot robot(Pose{}, Velocity{2.0, 0.25}, Rectangle{1.0, 2.0});
        addFrontSensors(robot, 5.0);
        Environment environment = criticalObstacleEnvironment();
        const AvoidObstaclesController controller(10.0, 5.0);

        const Velocity velocity = controller.calculateVelocity(robot, environment, 1);

        EXPECT_DOUBLE_EQ(velocity.linear_velocity, 2.0);
        EXPECT_DOUBLE_EQ(velocity.angular_velocity, 0.25);
    }

    TEST(AvoidObstaclesControllerTests, SlowsDownInSafeZone) {
        Robot robot(Pose{}, Velocity{2.0, 0.0}, Rectangle{1.0, 2.0});
        addFrontSensors(robot);
        Environment environment(Rectangle{100.0, 100.0});
        environment.addObstacle(Obstacle(Pose{7.0, 0.0, 0.0}, Rectangle{1.0, 1.0}));
        const AvoidObstaclesController controller(10.0, 5.0);

        const Velocity velocity = controller.calculateVelocity(robot, environment, 1);

        EXPECT_NEAR(velocity.linear_velocity, 1.6, tolerance);
        EXPECT_LT(velocity.linear_velocity, robot.getVelocity().linear_velocity);
    }

    TEST(AvoidObstaclesControllerTests, UsesSafeZoneAtCriticalDistanceBoundary) {
        Robot robot(Pose{}, Velocity{2.0, 0.0}, Rectangle{1.0, 2.0});
        addFrontSensors(robot);
        Environment environment(Rectangle{100.0, 100.0});
        environment.addObstacle(Obstacle(Pose{5.5, 0.0, 0.0}, Rectangle{1.0, 1.0}));
        const AvoidObstaclesController controller(10.0, 5.0);

        const Velocity velocity = controller.calculateVelocity(robot, environment, 1);

        EXPECT_NEAR(velocity.linear_velocity, 1.6, tolerance);
        EXPECT_DOUBLE_EQ(velocity.angular_velocity, 0.0);
    }

    TEST(AvoidObstaclesControllerTests, LeavesVelocityUnchangedAtSafeDistanceBoundary) {
        Robot robot(Pose{}, Velocity{2.0, 0.0}, Rectangle{1.0, 2.0});
        addFrontSensors(robot);
        Environment environment(Rectangle{100.0, 100.0});
        environment.addObstacle(Obstacle(Pose{10.5, 0.0, 0.0}, Rectangle{1.0, 1.0}));
        const AvoidObstaclesController controller(10.0, 5.0);

        const Velocity velocity = controller.calculateVelocity(robot, environment, 1);

        EXPECT_DOUBLE_EQ(velocity.linear_velocity, 2.0);
        EXPECT_DOUBLE_EQ(velocity.angular_velocity, 0.0);
    }

    TEST(AvoidObstaclesControllerTests, ClampsAngularVelocityInSafeZone) {
        Robot robot(Pose{}, Velocity{2.0, 2.0 * pi}, Rectangle{1.0, 2.0});
        addFrontSensors(robot);
        Environment environment(Rectangle{100.0, 100.0});
        environment.addObstacle(Obstacle(Pose{7.0, 0.0, 0.0}, Rectangle{1.0, 1.0}));
        const AvoidObstaclesController controller(10.0, 5.0);

        const Velocity velocity = controller.calculateVelocity(robot, environment, 1);

        EXPECT_DOUBLE_EQ(velocity.angular_velocity, 2.0 * pi);
    }

    TEST(AvoidObstaclesControllerTests, RejectsInvalidRayCounts) {
        Robot robot(Pose{}, Velocity{}, Rectangle{1.0, 2.0});
        addFrontSensors(robot);
        Environment environment(Rectangle{100.0, 100.0});
        const AvoidObstaclesController controller(10.0, 5.0);

        EXPECT_THROW(controller.calculateVelocity(robot, environment, 0), std::invalid_argument);
        EXPECT_THROW(controller.calculateVelocity(robot, environment, 2), std::invalid_argument);
    }

    TEST(AvoidObstaclesControllerTests, WorksWithASingleSensor) {
        Robot robot(Pose{}, Velocity{2.0, 0.0}, Rectangle{0.2, 0.2});
        setupDistanceSensorsOnRobot(robot, {Pose{}});
        Environment environment(Rectangle{100.0, 100.0});
        environment.addObstacle(Obstacle(Pose{1.0, 0.0, 0.0}, Rectangle{0.2, 0.2}));
        const AvoidObstaclesController controller(2.0, 1.5);

        const Velocity velocity = controller.calculateVelocity(robot, environment, 3);

        EXPECT_DOUBLE_EQ(velocity.linear_velocity, 0.0);
        EXPECT_NEAR(velocity.angular_velocity, -pi / 2.0, tolerance);
    }

    TEST(AvoidObstaclesControllerTests, UsesTheNearestEchoOfEverySensorOnASide) {
        Robot robot(Pose{}, Velocity{2.0, 0.0}, Rectangle{0.2, 0.2});
        setupDistanceSensorsOnRobot(robot, {Pose{},
            Pose{0.0, 0.0, pi / 4.0}, Pose{0.0, 0.0, pi / 2.0},
            Pose{0.0, 0.0, -pi / 4.0}, Pose{0.0, 0.0, -pi / 2.0}});
        Environment environment(Rectangle{100.0, 100.0});
        environment.addObstacle(Obstacle(Pose{1.0, 0.0, 0.0}, Rectangle{0.2, 0.2}));
        environment.addObstacle(Obstacle(
            Pose{2.0 * std::cos(pi / 4.0), 2.0 * std::sin(pi / 4.0), 0.0}, Rectangle{0.2, 0.2}));
        environment.addObstacle(Obstacle(
            Pose{std::cos(-pi / 4.0), std::sin(-pi / 4.0), 0.0}, Rectangle{0.2, 0.2}));
        const AvoidObstaclesController controller(2.0, 1.5);

        const Velocity velocity = controller.calculateVelocity(robot, environment, 3);

        EXPECT_DOUBLE_EQ(velocity.linear_velocity, 0.0);
        EXPECT_NEAR(velocity.angular_velocity, pi / 2.0, tolerance);
    }

    TEST(AvoidObstaclesControllerTests, IgnoresRearFacingSensors) {
        Robot robot(Pose{}, Velocity{2.0, 0.0}, Rectangle{0.2, 0.2});
        setupDistanceSensorsOnRobot(robot, {Pose{0.0, 0.0, pi}});
        Environment environment(Rectangle{100.0, 100.0});
        environment.addObstacle(Obstacle(Pose{-1.0, 0.0, 0.0}, Rectangle{0.2, 0.2}));
        const AvoidObstaclesController controller(2.0, 1.5);

        const Velocity velocity = controller.calculateVelocity(robot, environment, 3);

        EXPECT_DOUBLE_EQ(velocity.linear_velocity, 2.0);
    }

    TEST(AvoidObstaclesControllerTests, IntegratesWithFrontSensorSetup) {
        Robot robot(Pose{}, Velocity{2.0, 0.0}, Rectangle{1.0, 2.0});
        setupDistanceSensorsOnRobot(robot);
        Environment environment = Environment(Rectangle{100.0, 100.0});
        environment.addObstacle(Obstacle(Pose{3.0, 0.0, 0.0}, Rectangle{1.0, 1.0}));
        const AvoidObstaclesController controller(10.0, 5.0);

        const Velocity velocity = controller.calculateVelocity(robot, environment, 1);

        EXPECT_DOUBLE_EQ(velocity.linear_velocity, 0.0);
        EXPECT_NEAR(velocity.angular_velocity, -pi / 2.0, tolerance);
    }

    TEST(AvoidObstaclesControllerTests, DetectsObstacleCloserThanPreviousDefaultMinimumRange) {
        Robot robot(Pose{}, Velocity{2.0, 0.0}, Rectangle{0.2, 0.2});
        setupDistanceSensorsOnRobot(robot);
        Environment environment(Rectangle{100.0, 100.0});
        environment.addObstacle(Obstacle(Pose{1.0, 0.0, 0.0}, Rectangle{0.2, 0.2}));
        const AvoidObstaclesController controller(10.0, 5.0);

        const Velocity velocity = controller.calculateVelocity(robot, environment, 1);

        EXPECT_DOUBLE_EQ(velocity.linear_velocity, 0.0);
    }

    TEST(AvoidObstaclesControllerTests, StopsLinearMotionDuringSimulationUpdateInCriticalZone) {
        Robot robot(Pose{}, Velocity{2.0, 0.0}, Rectangle{1.0, 2.0});
        addFrontSensors(robot);
        Environment environment = criticalObstacleEnvironment();
        const AvoidObstaclesController controller(10.0, 5.0);
        const Velocity velocity = controller.calculateVelocity(robot, environment, 1);
        robot.setVelocity(velocity.linear_velocity, velocity.angular_velocity);
        Simulation simulation(0.5, robot, environment, 1);

        const SimulationUpdate update = simulation.update();
        const Pose pose = robot.getPose();

        EXPECT_TRUE(update.step_accepted);
        EXPECT_NEAR(pose.x, 0.0, tolerance);
        EXPECT_NEAR(pose.y, 0.0, tolerance);
        EXPECT_NEAR(pose.theta, -pi / 4.0, tolerance);
    }

    TEST(AvoidObstaclesControllerTests, ReturnsCruiseCommandAfterCriticalObstacleLeavesFrontDirection) {
        Robot robot(Pose{}, Velocity{2.0, 0.0}, Rectangle{1.0, 2.0});
        addFrontSensors(robot);
        Environment environment = criticalObstacleEnvironment();
        const AvoidObstaclesController controller(10.0, 5.0);
        const Velocity critical_velocity = controller.calculateVelocity(robot, environment, 1);
        robot.setVelocity(critical_velocity.linear_velocity, critical_velocity.angular_velocity);
        Simulation simulation(0.5, robot, environment, 1);
        ASSERT_TRUE(simulation.update().step_accepted);

        robot.setVelocity(2.0, 0.0);
        const Velocity velocity = controller.calculateVelocity(robot, environment, 1);

        EXPECT_DOUBLE_EQ(velocity.linear_velocity, 2.0);
        EXPECT_DOUBLE_EQ(velocity.angular_velocity, 0.0);
    }
}
