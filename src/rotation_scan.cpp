#include <robot_simulation/rotation_scan.hpp>
#include <robot_simulation/math_constants.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robot_simulation{
    namespace{
        constexpr double full_turn = 2.0 * pi;
        constexpr double max_samples = 3600.0;
        constexpr double max_steps = 100000.0;
    }

    RotationScan::RotationScan(double sample_angle, double angular_speed, double dt):
        angular_speed_(angular_speed),
        dt_(dt){
        if (!std::isfinite(sample_angle) || sample_angle <= 0.0 || sample_angle > full_turn ||
            !std::isfinite(angular_speed) || angular_speed <= 0.0 || angular_speed > full_turn ||
            !std::isfinite(dt) || dt <= 0.0){
            throw std::invalid_argument("Invalid rotation scan parameters");
        }
        const double samples = std::ceil(full_turn / sample_angle - epsilon);
        if (samples > max_samples){
            throw std::invalid_argument("Rotation scan has too many samples");
        }
        sample_count_ = static_cast<std::size_t>(samples);
        sample_spacing_ = full_turn / samples;
        remaining_angle_ = sample_spacing_;
        if (samples * std::ceil(sample_spacing_ / (angular_speed * dt) - epsilon) > max_steps){
            throw std::invalid_argument("Rotation scan needs too many steps");
        }
    }

    double RotationScan::nextAngularVelocity() const{
        if (isComplete()){
            return 0.0;
        }
        return std::min(angular_speed_, remaining_angle_ / dt_);
    }

    bool RotationScan::advance(){
        if (isComplete()){
            return false;
        }
        remaining_angle_ -= nextAngularVelocity() * dt_;
        if (remaining_angle_ > epsilon){
            return false;
        }
        ++completed_segments_;
        remaining_angle_ = sample_spacing_;
        return !isComplete();
    }
}
