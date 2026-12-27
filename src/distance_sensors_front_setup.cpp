#include <robot_simulation/distance_sensors_front_setup.hpp>
#include <robot_simulation/math_constants.hpp>
#include <robot_simulation/robot.hpp>
#include <cmath>
#include <stdexcept>

namespace robot_simulation {
    namespace{
        constexpr double min_range = 0.02;
        constexpr double max_range = 4.0;
        constexpr double field_of_view = pi / 12.0;
    }

    std::vector<Pose> defaultSensorMounts(){
        return {{0.0, 0.0, pi / 4.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, -pi / 4.0}};
    }

    void setupDistanceSensorsOnRobot(Robot& robot, const std::vector<Pose>& mounts){
        std::vector<DistanceSensor> sensors;
        for (const Pose& mount : mounts){
            sensors.emplace_back(min_range, max_range, mount, field_of_view);
        }
        for (const DistanceSensor& sensor : sensors){
            robot.addDistanceSensor(sensor);
        }
    }

    double mountAngle(const DistanceSensor& sensor){
        return std::remainder(sensor.getRelativeToRobotPose().theta, 2.0 * pi);
    }

    DistanceSensorID forwardSensorId(const Robot& robot){
        const std::vector<DistanceSensor>& sensors = robot.getDistanceSensors();
        if (sensors.empty()){
            throw std::logic_error("Robot has no distance sensors");
        }
        DistanceSensorID forward = 0;
        for (DistanceSensorID id = 1; id < sensors.size(); ++id){
            if (std::abs(mountAngle(sensors[id])) < std::abs(mountAngle(sensors[forward]))){
                forward = id;
            }
        }
        return forward;
    }
}
