#pragma once
#include <robot_simulation/observed_grid.hpp>

namespace robot_simulation{

    class OccupancyMapper{
        public:

        void integrate(ObservedGrid& grid, const MappingMeasurement& measurement) const;

        void seedKnownSafeFootprint(ObservedGrid& grid, const Pose& robot_pose,
            const Rectangle& robot_size) const;
    };
}
