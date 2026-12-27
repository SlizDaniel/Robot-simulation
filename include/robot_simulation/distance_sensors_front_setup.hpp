#pragma once
#include <robot_simulation/distance_sensor.hpp>
#include <robot_simulation/robot.hpp>
#include <vector>
namespace robot_simulation {
    std::vector<Pose> defaultSensorMounts();
    void setupDistanceSensorsOnRobot(Robot& robot,
        const std::vector<Pose>& mounts = defaultSensorMounts());
    double mountAngle(const DistanceSensor& sensor);
    DistanceSensorID forwardSensorId(const Robot& robot);
}//robot_simulation
