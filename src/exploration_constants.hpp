#pragma once
#include <cstddef>
#include <robot_simulation/simulation_runner.hpp>

namespace robot_simulation{
    constexpr int exploration_cells_per_side = 20;
    constexpr std::size_t exploration_max_navigation_steps = 10000;
    constexpr MapSource exploration_map_source = MapSource::Observed;
    constexpr double exploration_max_escape_distance = 0.5;
}//robot_simulation
