#include <gtest/gtest.h>
#include <robot_simulation/distance_sensors_front_setup.hpp>
#include <robot_simulation/math_constants.hpp>
#include <limits>
#include <stdexcept>

#include "helpers.hpp"

namespace robot_simulation {
    TEST(DistanceSensorsFrontSetupTests, AddsThreeSensorsWithExpectedOrientations) {
        Robot robot(Pose{}, Velocity{}, Rectangle{1.0, 2.0});

        setupDistanceSensorsOnRobot(robot);
        const std::vector<DistanceSensor>& sensors = robot.getDistanceSensors();

        ASSERT_EQ(sensors.size(), 3U);
        for (const DistanceSensor& sensor : sensors){
            EXPECT_DOUBLE_EQ(sensor.getSensorMinDistance(), 0.02);
            EXPECT_DOUBLE_EQ(sensor.getSensorMaxDistance(), 4.0);
            EXPECT_DOUBLE_EQ(sensor.getSensorFieldOfView(), pi / 12.0);
        }
        EXPECT_NEAR(sensors[0].getRelativeToRobotPose().theta, pi / 4.0, tolerance);
        EXPECT_NEAR(sensors[1].getRelativeToRobotPose().theta, 0.0, tolerance);
        EXPECT_NEAR(sensors[2].getRelativeToRobotPose().theta, -pi / 4.0, tolerance);
        EXPECT_EQ(forwardSensorId(robot), 1U);
    }

    TEST(DistanceSensorsFrontSetupTests, PreservesExistingSensorsAndAppendsTheMounts) {
        Robot robot(Pose{}, Velocity{}, Rectangle{1.0, 2.0});
        const DistanceSensor existing_sensor(0.0, 5.0, Pose{1.0, 0.0, pi}, pi / 2.0);
        robot.addDistanceSensor(existing_sensor);

        setupDistanceSensorsOnRobot(robot, {Pose{0.5, 0.0, pi / 2.0}});

        ASSERT_EQ(robot.getDistanceSensors().size(), 2U);
        EXPECT_DOUBLE_EQ(robot.getDistanceSensors()[0].getSensorMaxDistance(), 5.0);
        EXPECT_DOUBLE_EQ(robot.getDistanceSensors()[1].getRelativeToRobotPose().x, 0.5);
        EXPECT_EQ(forwardSensorId(robot), 1U);
    }

    TEST(DistanceSensorsFrontSetupTests, PicksTheSensorClosestToStraightAheadInAnyOrder) {
        Robot robot(Pose{}, Velocity{}, Rectangle{1.0, 2.0});

        setupDistanceSensorsOnRobot(robot, {Pose{0.0, 0.0, pi / 2.0},
            Pose{0.0, 0.0, pi}, Pose{0.0, 0.0, 2.0 * pi - 0.1}});

        EXPECT_EQ(forwardSensorId(robot), 2U);
        EXPECT_NEAR(mountAngle(robot.getDistanceSensors()[2]), -0.1, tolerance);
    }

    TEST(DistanceSensorsFrontSetupTests, RejectsNonFiniteMounts) {
        Robot robot(Pose{}, Velocity{}, Rectangle{1.0, 2.0});
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double infinity = std::numeric_limits<double>::infinity();

        EXPECT_THROW(setupDistanceSensorsOnRobot(robot, {Pose{}, Pose{0.0, 0.0, nan}}),
            std::invalid_argument);
        EXPECT_THROW(setupDistanceSensorsOnRobot(robot, {Pose{infinity, 0.0, 0.0}}),
            std::invalid_argument);
        EXPECT_TRUE(robot.getDistanceSensors().empty());
        EXPECT_THROW(forwardSensorId(robot), std::logic_error);
    }
}
