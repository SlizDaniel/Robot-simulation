#pragma once
#include <cstddef>

namespace robot_simulation{

    class RotationScan{
        public:

        RotationScan(double sample_angle, double angular_speed, double dt);

        std::size_t getSampleCount() const {return sample_count_;}
        double getSampleSpacing() const {return sample_spacing_;}
        bool isComplete() const {return completed_segments_ == sample_count_;}
        double nextAngularVelocity() const;
        bool advance();

        private:

        double angular_speed_;
        double dt_;
        std::size_t sample_count_ = 0;
        double sample_spacing_ = 0.0;
        double remaining_angle_ = 0.0;
        std::size_t completed_segments_ = 0;
    };
}
