#pragma once
#include <robot_simulation/types.hpp>
#include <robot_simulation/environment.hpp>
#include <robot_simulation/observed_grid.hpp>
#include <robot_simulation/robot.hpp>
#include <vector>

namespace robot_simulation{

    class OccupancyGrid{
        private:
        
        double size_{};
        Point lower_left_corner_{};
        Point upper_right_{};
        std::size_t column_count_{};
        std::size_t row_count_{};

        std::vector<bool> grid_squares_;

        OccupancyGrid() = default;

        public:

        OccupancyGrid(const Environment& environment, const Robot& robot,
            int cells_per_side = 10, double safety_margin = 0.0);

        static OccupancyGrid fromObservedGrid(const ObservedGrid& observed,
            const Rectangle& robot_size, double safety_margin = 0.0);

        double getOccupancyGridSize() const {return size_;}
        std::size_t getColumnCount() const {return column_count_;}
        std::size_t getRowCount() const {return row_count_;}

        bool isOccupied(SquareId square_id) const;

        Point getSquareCentre(SquareId square_id) const;

        SquareId getSquareId(const Point& point) const;

    };
}//robot_simulation
