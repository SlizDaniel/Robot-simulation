#include <algorithm>
#include <optional>
#include <vector>
#include <cmath>
#include <stdexcept>
#include <robot_simulation/exploration.hpp>
#include <robot_simulation/path_planner.hpp>

namespace robot_simulation{
    void validateExplorationRequest (const Point& goal, const ExplorationSettings& settings){
        if (!std::isfinite(goal.x) || !std::isfinite(goal.y)){
            throw std::invalid_argument("Given goal must be finite.");
        }
        if (!std::isfinite(settings.safety_margin) || settings.safety_margin < 0.0){
            throw std::invalid_argument("Safety margin must be finite and not negative.");
        }
        if (!std::isfinite(settings.min_scan_distance) || settings.min_scan_distance <= 0.0){
            throw std::invalid_argument("Minimum scan distance must be finite and positive.");
        }
        if (settings.max_scans == 0){
            throw std::invalid_argument("Scan limit must be at least 1.");
        }
    }

    std::optional<Point> chooseExplorationSpot (const ObservedGrid& observed_map,
    const Rectangle& robot_size, const Point& robot_position, const Point& goal,
    const std::vector<Point>& earlier_scan_positions, const ExplorationSettings& settings){
        validateExplorationRequest(goal, settings);
        if (observed_map.isEmpty()){
            return std::nullopt;
        }
        OccupancyGrid grid = OccupancyGrid::fromObservedGrid(observed_map, robot_size, 
            settings.safety_margin);
        SquareId robot_square;
        try{
            robot_square = grid.getSquareId(robot_position);
        }
        catch(const std::out_of_range&){
            return std::nullopt;
        }
        if(grid.isOccupied(robot_square)){
            return std::nullopt;
        }
        std::vector<SquareId> acceptable_next_squares;
        for (std::size_t row = 0; row < grid.getRowCount(); ++row){
            for (std::size_t col = 0; col < grid.getColumnCount(); ++col){
                Point square_centre = grid.getSquareCentre({col,row});
                if (!grid.isOccupied({col, row})){
                    bool too_close = false;
                    for (const Point& earlier_position: earlier_scan_positions){
                        double distance = std::hypot(square_centre.x - earlier_position.x,
                            square_centre.y - earlier_position.y);
                        if (distance <= settings.min_scan_distance){
                            too_close = true;
                            break;
                        }
                    }
                    if(too_close){
                        continue;
                    }
                    acceptable_next_squares.push_back({col, row});
                }
            }
        }
        std::stable_sort(acceptable_next_squares.begin(), acceptable_next_squares.end(),
            [&](const SquareId& first, const SquareId& second){
                const Point first_centre = grid.getSquareCentre(first);
                const Point second_centre = grid.getSquareCentre(second);
                return std::hypot(first_centre.x - goal.x, first_centre.y - goal.y)
                    < std::hypot(second_centre.x - goal.x, second_centre.y - goal.y);
            });
        for (const SquareId& square : acceptable_next_squares){
            if (!planPath(grid, robot_square, square).empty()){
                return grid.getSquareCentre(square);
            }
        }
        return std::nullopt;
    }
}//robot_simulation