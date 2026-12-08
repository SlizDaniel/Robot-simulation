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
    }

    OccupancyGrid::OccupancyGrid(const Environment& environment, const Robot& robot,
        int cells_per_side, double safety_margin):
        environment_size_(environment.getEnvironmentSize()){
        if (cells_per_side < 5){
            throw std::invalid_argument("Cells per side must be at least 5");
        }
        if (!std::isfinite(safety_margin) || safety_margin < 0.0){
            throw std::invalid_argument("Safety margin must be finite and nonnegative");
        }

        column_count_ = static_cast<std::size_t>(cells_per_side);
        size_ = environment_size_.length / static_cast<double>(column_count_);
        const double rows = environment_size_.width / size_;
        const double required_rows = std::ceil(rows);
        constexpr std::size_t max_cells = 1000000;
        if (!std::isfinite(size_) || size_ <= 0.0 || !std::isfinite(rows) ||
            required_rows < 1.0 ||
            required_rows > static_cast<double>(max_cells / column_count_)){
            throw std::invalid_argument("Selected number of columns cannot form a navigation grid");
        }
        row_count_ = static_cast<std::size_t>(required_rows);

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
                    center.x + environment_size_.length / 2.0,
                    environment_size_.length / 2.0 - center.x,
                    center.y + environment_size_.width / 2.0,
                    environment_size_.width / 2.0 - center.y
                });
                for (const Obstacle& obstacle : environment.getObstacles()){
                    nearest_distance = std::min(nearest_distance,
                        distanceToObstacle(center, obstacle));
                }
                if (nearest_distance <= required_clearance){
                    grid_squares_[square_id] = true;
                }
                else{
                    grid_squares_[square_id] = false;
                }
            }
        }
    }

    bool OccupancyGrid::isOccupied(SquareId square_id) const{
        if (square_id.first >= column_count_ || square_id.second >= row_count_){
            throw std::out_of_range("Square ID outside occupancy grid");
        }
        return grid_squares_.at(square_id);
    }

    Point OccupancyGrid::getSquareCentre(SquareId square_id) const{
        if (square_id.first >= column_count_ || square_id.second >= row_count_){
            throw std::out_of_range("Square ID outside occupancy grid");
        }
        const double lower_y = -environment_size_.width / 2.0 + square_id.second * size_;
        const double upper_y = std::min(lower_y + size_, environment_size_.width / 2.0);
        return {
            -environment_size_.length / 2.0 + (square_id.first + 0.5) * size_,
            lower_y + (upper_y - lower_y) / 2.0
        };
    }

    SquareId OccupancyGrid::getSquareId(const Point& point) const{
        if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
            point.x < -environment_size_.length / 2.0 ||
            point.x >= environment_size_.length / 2.0 ||
            point.y < -environment_size_.width / 2.0 ||
            point.y >= environment_size_.width / 2.0){
            throw std::out_of_range("Point outside occupancy grid");
        }
        const double column = (point.x + environment_size_.length / 2.0) / size_;
        const double row = (point.y + environment_size_.width / 2.0) / size_;
        if (!std::isfinite(column) || !std::isfinite(row) || column < 0.0 ||
            row < 0.0 || column >= static_cast<double>(column_count_) ||
            row >= static_cast<double>(row_count_)){
            throw std::out_of_range("Point outside occupancy grid");
        }
        return {static_cast<std::size_t>(column), static_cast<std::size_t>(row)};
    }
}//robot_simulation
