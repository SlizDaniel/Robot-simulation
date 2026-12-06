#pragma once
#include <robot_simulation/occupancy_grid.hpp>
#include <vector>

namespace robot_simulation{
    // Returns an empty path when the free cells cannot connect start to goal.
    std::vector<SquareId> planPath(const OccupancyGrid& grid, SquareId start, SquareId goal);
}
