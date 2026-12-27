#include <robot_simulation/simulation.hpp>
#include <robot_simulation/geometry.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robot_simulation{
    namespace{
        constexpr int mapping_ray_count = 15;
    }

    Simulation::Simulation(double dt, Robot& robot, Environment& environment, int sensor_ray_count):
        step_time_(dt),
        robot_(robot),
        environment_(environment),
        sensor_ray_count_(sensor_ray_count)
        {
            if (!std::isfinite(step_time_) || step_time_ <= 0.0){
                throw std::invalid_argument("Simulation step time must be positive number");
            }
            if (sensor_ray_count_ <= 0 || sensor_ray_count_ % 2 == 0){
                throw std::invalid_argument("Sensor ray count must be positive odd number");
            }
            environment_.putObstaclesIntoContainers();
        }

    std::vector<RaycastResult> Simulation::calculateRaycastResults() const {
        std::vector<RaycastResult> results;
        for(const DistanceSensor& sensor : robot_.getDistanceSensors()){
            results.push_back(sensor.nearestObjectDetected(
                environment_, sensor_ray_count_, robot_.getPose()));
        }
        return results;
    }

    MappingMeasurement Simulation::getMappingMeasurement(DistanceSensorID sensor_id) const{
        const DistanceSensor& sensor = robot_.getDistanceSensors().at(sensor_id);
        const Pose robot_pose = robot_.getPose();
        MappingMeasurement measurement{
            sensor.getWorldPose(robot_pose),
            sensor.getSensorMinDistance(),
            sensor.getSensorMaxDistance(),
            0.0,
            MeasurementStatus::Invalid,
            simulation_step_,
            sensor.getSensorFieldOfView()
        };
        const RaycastResult result = sensor.nearestObjectDetected(
            environment_, mapping_ray_count, robot_pose);
        if (result.object_detected &&
            result.detection_type == DetectionType::OBJECTDETECTED &&
            std::isfinite(result.distance_to_object) &&
            result.distance_to_object >= measurement.min_range &&
            result.distance_to_object <= measurement.max_range){
            measurement.distance = result.distance_to_object;
            measurement.status = MeasurementStatus::Hit;
        }
        else if (!result.object_detected &&
            ((result.detection_type == DetectionType::OBJECTOUTOFRANGE &&
                std::isfinite(result.distance_to_object) &&
                result.distance_to_object > measurement.max_range) ||
            (result.detection_type == DetectionType::NOOBJECTDETECTED &&
                std::isinf(result.distance_to_object)))){
            measurement.status = MeasurementStatus::NoHit;
        }
        return measurement;
    }

    SimulationUpdate Simulation::update(std::size_t max_collision_samples){
        if (max_collision_samples == 0 || max_collision_samples > 1000000){
            throw std::invalid_argument("Maximum collision samples must be between 1 and 1000000");
        }
        const Rectangle size = robot_.getSize();
        const Velocity velocity = robot_.getVelocity();
        const double radius = std::hypot(size.length, size.width) / 2.0;
        const double speed = std::abs(velocity.linear_velocity)
            + radius * std::abs(velocity.angular_velocity);
        const double distance_between_checks = std::min(size.length, size.width) / 2.0;
        if (!std::isfinite(radius) || !std::isfinite(speed) ||
            !std::isfinite(distance_between_checks) || distance_between_checks <= 0.0){
            throw std::invalid_argument("Invalid collision sampling configuration");
        }
        const double required_samples = speed * step_time_ / distance_between_checks;
        if (!std::isfinite(required_samples) ||
            required_samples > static_cast<double>(max_collision_samples)){
            throw std::invalid_argument("Collision sampling exceeds configured sample limit");
        }
        const std::size_t samples = std::max<std::size_t>(1,
            static_cast<std::size_t>(std::ceil(required_samples)));

        for (std::size_t i = 1; i <= samples; ++i){
            const double time = step_time_ * static_cast<double>(i) /
                static_cast<double>(samples);
            const Pose pose = robot_.robotNextPose(time);
            const RectangleCorners corners = calculateRectangleCorners(pose, size);

            if (!environment_.isRobotInside(corners)){
                robot_.stop();
                return {StopReason::OutOfEnvironment, false, calculateRaycastResults()};
            }
            if (environment_.collides(corners, pose)){
                robot_.stop();
                return {StopReason::ObstacleCollision, false, calculateRaycastResults()};
            }
        }
        robot_.move(step_time_);
        simulation_step_ += 1;

        return(SimulationUpdate{StopReason::None, true, calculateRaycastResults()});
    }

    SimulationResult Simulation::runSteps(std::size_t step_count){
        std::size_t executed_steps = 0;
        while(executed_steps < step_count){
            SimulationUpdate step_result = update();
            if (step_result.step_accepted != true){
                return(SimulationResult{executed_steps, false, step_result.stop_reason});
            }
            executed_steps += 1;
        }
        return(SimulationResult{executed_steps, true, StopReason::None});
    }
}//namespace robot_simulation
