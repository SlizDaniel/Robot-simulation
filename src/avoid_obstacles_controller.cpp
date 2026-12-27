#include <robot_simulation/avoid_obstacles_controller.hpp>
#include <robot_simulation/distance_sensors_front_setup.hpp>
#include <robot_simulation/robot.hpp>
#include <robot_simulation/math_constants.hpp>
#include <algorithm>
#include <cmath>
#include <vector>
#include <stdexcept>

namespace robot_simulation {
    namespace {
        constexpr double critical_turn_rate = pi / 2.0;
    }

    AvoidObstaclesController::AvoidObstaclesController (double safe_distance, double critical_distance, double velocity_gain):
                            safe_distance_(safe_distance), critical_distance_(critical_distance), velocity_gain_critical_(velocity_gain){
        if (!std::isfinite(safe_distance_) || !std::isfinite(critical_distance_) ||
            !std::isfinite(velocity_gain_critical_)){
            throw std::invalid_argument("Controller parameters must be finite");
        }
        if (safe_distance_ < 0 || critical_distance_ < 0){
            throw std::invalid_argument("Controller distances must be non-negative numbers!");
        }
        if (safe_distance_ < critical_distance_){
            throw std::invalid_argument("Safe distance should be higher than critical distance!");
        }
        if (velocity_gain_critical_ < 0.0 || velocity_gain_critical_ > 0.5){
            throw std::invalid_argument("Velocity critical distance gain should be in range [0, 0.5]");
        }
    }
    namespace{
        double detectedDistance(const RaycastResult& result){
            if (!result.object_detected || result.detection_type != DetectionType::OBJECTDETECTED){
                return infinity;
            }
            return result.distance_to_object;
        }

        Velocity setNewVelocities(double left_sensor_distance, double right_sensor_distance,
                                  Velocity current_velocity, double velocity_gain_critical){
            if (left_sensor_distance > right_sensor_distance){
                if (current_velocity.angular_velocity <= 0){
                    return {-velocity_gain_critical * current_velocity.linear_velocity,
                        -current_velocity.angular_velocity * velocity_gain_critical / 4};
                }
                else {
                    return {-velocity_gain_critical * current_velocity.linear_velocity,
                        -pi * velocity_gain_critical / 2};
                }
            }
            if (left_sensor_distance <= right_sensor_distance) {
                if (current_velocity.angular_velocity <= 0) {
                    return {-velocity_gain_critical * current_velocity.linear_velocity,
                        current_velocity.angular_velocity * velocity_gain_critical / 4};
                } 
                else {
                    return {-velocity_gain_critical * current_velocity.linear_velocity,
                        pi * velocity_gain_critical / 2};
                }
            }
        return {0.0, 0.0};
        }
    }//namespace

    Velocity AvoidObstaclesController::calculateVelocity(Robot& robot, 
            Environment& environment, int ray_count) const {
        Velocity current_robot_velocity = robot.getVelocity();
        Pose robot_position = robot.getPose();
        const std::vector<DistanceSensor>& sensors = robot.getDistanceSensors();
        double forward_angle = infinity;
        for (const DistanceSensor& sensor : sensors){
            forward_angle = std::min(forward_angle, std::abs(mountAngle(sensor)));
        }
        double front_sensor_distance = infinity;
        double left_sensor_distance = infinity;
        double right_sensor_distance = infinity;
        for (const DistanceSensor& sensor : sensors){
            const double angle = mountAngle(sensor);
            if (std::abs(angle) > pi / 2.0 + epsilon){
                continue;
            }
            double& nearest = std::abs(angle) - forward_angle <= epsilon ? front_sensor_distance :
                angle > 0.0 ? left_sensor_distance : right_sensor_distance;
            nearest = std::min(nearest, detectedDistance(
                sensor.nearestObjectDetected(environment, ray_count, robot_position)));
        }
        Velocity velocity_correction = {0.0, 0.0};
        if (front_sensor_distance < critical_distance_){
            double angular_velocity = 0.0;
            if (left_sensor_distance > right_sensor_distance){
                angular_velocity = critical_turn_rate;
            }
            else{
                angular_velocity = -critical_turn_rate;
            }
            return {0.0, angular_velocity};
        }
        else if (front_sensor_distance < safe_distance_){
            velocity_correction = setNewVelocities(left_sensor_distance, right_sensor_distance,
                current_robot_velocity, velocity_gain_critical_);
        }
        return {current_robot_velocity.linear_velocity + velocity_correction.linear_velocity,
                std::clamp(current_robot_velocity.angular_velocity + velocity_correction.angular_velocity,
                    -2.0 * pi, 2.0 * pi)};
    }
}//robot_simulation