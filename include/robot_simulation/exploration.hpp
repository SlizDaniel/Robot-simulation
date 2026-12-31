#pragma once
#include <optional>
#include <vector>
#include <robot_simulation/types.hpp>
#include <robot_simulation/observed_grid.hpp>
#include <robot_simulation/occupancy_grid.hpp>

namespace robot_simulation{
    struct ExplorationSettings
    {
        double safety_margin = 0.0;
        double min_scan_distance = 1.0;
        std::size_t max_scans = 30;
    };

    void validateExplorationRequest (const Point& goal, const ExplorationSettings& settings);

    std::optional<Point> chooseExplorationSpot(const ObservedGrid& observed_map,
    const Rectangle& robot_size, const Point& robot_position, const Point& goal,
    const std::vector<Point>& earlier_scan_positions, const ExplorationSettings& settings = {});
    //returns the centre of next scan grid

}//robot_simulation