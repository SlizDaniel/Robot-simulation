#include <robot_simulation/occupancy_grid.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robot_simulation{
    namespace{
        double distanceToObstacle(const Point& point, const Obstacle& obstacle){
            const Pose pose = obstacle.get_obstacle_pose();
            const Rectangle size = obstacle.get_obstacle_size();
            const double dx = point.x - pose.x;
            const double dy = point.y - pose.y;
            const double local_x = std::cos(pose.theta) * dx + std::sin(pose.theta) * dy;
            const double local_y = -std::sin(pose.theta) * dx + std::cos(pose.theta) * dy;
            const double outside_x = std::max(std::abs(local_x) - size.length / 2.0, 0.0);
            const double outside_y = std::max(std::abs(local_y) - size.width / 2.0, 0.0);
            return std::hypot(outside_x, outside_y);
        }

        double worldLimit(double origin, long double cell, double resolution){
            const double value = static_cast<double>(
                static_cast<long double>(origin) + cell * resolution);
            if (!std::isfinite(value)){
                throw std::out_of_range("Observed grid boundary is not finite");
            }
            return value;
        }
    }

    OccupancyGrid::OccupancyGrid(const Environment& environment, const Robot& robot,
        int cells_per_side, double safety_margin){
        const Rectangle environment_size = environment.getEnvironmentSize();
        if (cells_per_side < 5){
            throw std::invalid_argument("Cells per side must be at least 5");
        }
        if (!std::isfinite(safety_margin) || safety_margin < 0.0){
            throw std::invalid_argument("Safety margin must be finite and nonnegative");
        }

        column_count_ = static_cast<std::size_t>(cells_per_side);
        size_ = environment_size.length / static_cast<double>(column_count_);
        lower_left_corner_ = {-environment_size.length / 2.0,
            -environment_size.width / 2.0};
        upper_right_ = {environment_size.length / 2.0, environment_size.width / 2.0};
        const double rows = environment_size.width / size_;
        const double required_rows = std::ceil(rows);
        constexpr std::size_t max_cells = 1000000;
        if (!std::isfinite(size_) || size_ <= 0.0 || !std::isfinite(rows) ||
            required_rows < 1.0 ||
            required_rows > static_cast<double>(max_cells / column_count_)){
            throw std::invalid_argument("Selected number of columns cannot form a navigation grid");
        }
        row_count_ = static_cast<std::size_t>(required_rows);
        grid_squares_.resize(column_count_ * row_count_);

        const Rectangle robot_size = robot.getSize();
        const double robot_radius = std::hypot(robot_size.length / 2.0,
            robot_size.width / 2.0);
        const double half_diagonal = std::hypot(size_ / 2.0, size_ / 2.0);
        const double required_clearance = robot_radius + safety_margin + half_diagonal;

        for (std::size_t row = 0; row < row_count_; ++row){
            for (std::size_t column = 0; column < column_count_; ++column){
                const SquareId square_id{column, row};
                const Point center = getSquareCentre(square_id);
                double nearest_distance = std::min({
                    center.x - lower_left_corner_.x,
                    upper_right_.x - center.x,
                    center.y - lower_left_corner_.y,
                    upper_right_.y - center.y
                });
                for (const Obstacle& obstacle : environment.getObstacles()){
                    nearest_distance = std::min(nearest_distance,
                        distanceToObstacle(center, obstacle));
                }
                grid_squares_[row * column_count_ + column] =
                    nearest_distance <= required_clearance;
            }
        }
    }

    OccupancyGrid OccupancyGrid::fromObservedGrid(const ObservedGrid& observed,
        const Rectangle& robot_size, double safety_margin){
        if (observed.isEmpty()){
            throw std::invalid_argument("Observed grid is empty");
        }
        if (!std::isfinite(robot_size.length) || !std::isfinite(robot_size.width) ||
            robot_size.length <= 0.0 || robot_size.width <= 0.0 ||
            !std::isfinite(safety_margin) || safety_margin < 0.0){
            throw std::invalid_argument("Invalid robot size or safety margin");
        }

        OccupancyGrid grid;
        grid.size_ = observed.getResolution();
        grid.lower_left_corner_ = observed.getAllocatedOrigin();
        grid.column_count_ = observed.getColumnCount();
        grid.row_count_ = observed.getRowCount();
        const GridCell minimum = observed.getMinimumCell();
        const Point reference = observed.getReferenceOrigin();
        grid.upper_right_ = {
            worldLimit(reference.x,
                static_cast<long double>(minimum.column) + grid.column_count_, grid.size_),
            worldLimit(reference.y,
                static_cast<long double>(minimum.row) + grid.row_count_, grid.size_)
        };
        if (grid.upper_right_.x <= grid.lower_left_corner_.x ||
            grid.upper_right_.y <= grid.lower_left_corner_.y){
            throw std::invalid_argument("Observed grid cells are too small for world coordinates");
        }

        const double radius = std::hypot(robot_size.length / 2.0,
            robot_size.width / 2.0);
        const double half_diagonal = std::hypot(grid.size_ / 2.0, grid.size_ / 2.0);
        const double clearance = radius + safety_margin + half_diagonal;
        if (!std::isfinite(clearance)){
            throw std::invalid_argument("Planning clearance must be finite");
        }

        const auto& raw_cells = observed.getCells();
        grid.grid_squares_.assign(raw_cells.size(), true);
        const std::size_t maximum_offset = std::max(grid.column_count_, grid.row_count_);
        const long double possible_offset = std::ceil(
            static_cast<long double>(clearance) / grid.size_ + 0.5L);
        const std::size_t offset = possible_offset >= maximum_offset ?
            maximum_offset : static_cast<std::size_t>(possible_offset);

        for (std::size_t row = 0; row < grid.row_count_; ++row){
            for (std::size_t column = 0; column < grid.column_count_; ++column){
                const std::size_t index = row * grid.column_count_ + column;
                if (raw_cells[index] != CellState::Free){
                    continue;
                }
                const Point center = grid.getSquareCentre({column, row});
                const double distance_to_edge = std::min({
                    center.x - grid.lower_left_corner_.x,
                    grid.upper_right_.x - center.x,
                    center.y - grid.lower_left_corner_.y,
                    grid.upper_right_.y - center.y
                });
                if (distance_to_edge <= clearance){
                    continue;
                }

                const std::size_t first_row = row > offset ? row - offset : 0;
                const std::size_t last_row = std::min(row + offset, grid.row_count_ - 1);
                const std::size_t first_column = column > offset ? column - offset : 0;
                const std::size_t last_column = std::min(column + offset,
                    grid.column_count_ - 1);
                bool blocked = false;
                for (std::size_t other_row = first_row; other_row <= last_row && !blocked;
                    ++other_row){
                    for (std::size_t other_column = first_column;
                        other_column <= last_column; ++other_column){
                        if (raw_cells[other_row * grid.column_count_ + other_column] ==
                            CellState::Free){
                            continue;
                        }
                        const std::size_t column_gap = column > other_column ?
                            column - other_column : other_column - column;
                        const std::size_t row_gap = row > other_row ?
                            row - other_row : other_row - row;
                        const double dx = std::max(
                            (static_cast<double>(column_gap) - 0.5) * grid.size_, 0.0);
                        const double dy = std::max(
                            (static_cast<double>(row_gap) - 0.5) * grid.size_, 0.0);
                        if (std::hypot(dx, dy) <= clearance){
                            blocked = true;
                            break;
                        }
                    }
                }
                grid.grid_squares_[index] = blocked;
            }
        }
        return grid;
    }

    bool OccupancyGrid::isOccupied(SquareId square_id) const{
        if (square_id.first >= column_count_ || square_id.second >= row_count_){
            throw std::out_of_range("Square ID outside occupancy grid");
        }
        return grid_squares_[square_id.second * column_count_ + square_id.first];
    }

    Point OccupancyGrid::getSquareCentre(SquareId square_id) const{
        if (square_id.first >= column_count_ || square_id.second >= row_count_){
            throw std::out_of_range("Square ID outside occupancy grid");
        }
        const double lower_y = lower_left_corner_.y + square_id.second * size_;
        const double upper_y = std::min(lower_y + size_, upper_right_.y);
        return {
            lower_left_corner_.x + (square_id.first + 0.5) * size_,
            lower_y + (upper_y - lower_y) / 2.0
        };
    }

    SquareId OccupancyGrid::getSquareId(const Point& point) const{
        if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
            point.x < lower_left_corner_.x || point.x >= upper_right_.x ||
            point.y < lower_left_corner_.y || point.y >= upper_right_.y){
            throw std::out_of_range("Point outside occupancy grid");
        }
        const double column = (point.x - lower_left_corner_.x) / size_;
        const double row = (point.y - lower_left_corner_.y) / size_;
        if (!std::isfinite(column) || !std::isfinite(row) || column < 0.0 ||
            row < 0.0 || column >= static_cast<double>(column_count_) ||
            row >= static_cast<double>(row_count_)){
            throw std::out_of_range("Point outside occupancy grid");
        }
        return {static_cast<std::size_t>(column), static_cast<std::size_t>(row)};
    }
}//robot_simulation
