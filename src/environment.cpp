#include <robot_simulation/environment.hpp>
#include <robot_simulation/geometry.hpp>
#include <cmath>
#include <array>
#include <robot_simulation/math_constants.hpp>
#include <algorithm>
#include <vector>
#include <stdexcept>
#include <utility>
#include <unordered_map>
#include <unordered_set>

namespace robot_simulation{
    namespace{
        bool collisionObstacleRobot(const RectangleCorners& robot_corners,
            const Pose& robot_position, const Obstacle& obstacle){

            const RectangleCorners obstacle_corners = obstacle.getObstacleCorners();
            const Pose obstacle_position = obstacle.get_obstacle_pose();
            std::vector<std::array<double, 2>> rotations = {};
            rotations.push_back({std::cos(robot_position.theta), 
                std::sin(robot_position.theta)});
            rotations.push_back({std::cos(robot_position.theta+90*pi/180), 
                std::sin(robot_position.theta+90*pi/180)});
            rotations.push_back({std::cos(obstacle_position.theta), 
                std::sin(obstacle_position.theta)});
            rotations.push_back({std::cos(obstacle_position.theta+90*pi/180), 
                std::sin(obstacle_position.theta+90*pi/180)});

            std::size_t collisions = 0;

            for (std::size_t i = 0; i<rotations.size(); i++){
                std::array<double, 4> robot_projections = {};
                std::array<double, 4> obstacle_projections = {};
                for (std::size_t j=0; j<robot_corners.size(); j++){
                    robot_projections[j] = robot_corners[j].x
                    * rotations[i][0] + robot_corners[j].y * rotations[i][1];
                    obstacle_projections[j] = obstacle_corners[j].x
                    * rotations[i][0] + obstacle_corners[j].y * rotations[i][1];
                }
                double max_robot = *std::max_element(
                    robot_projections.begin(),
                    robot_projections.end());
                double min_robot = *std::min_element(
                    robot_projections.begin(),
                    robot_projections.end());
                double max_obstacle = *std::max_element(
                    obstacle_projections.begin(),
                    obstacle_projections.end());
                double min_obstacle = *std::min_element(
                    obstacle_projections.begin(),
                    obstacle_projections.end());
                if (!(max_robot < min_obstacle || max_obstacle < min_robot)){
                    collisions +=1;
                }    
            }
            return(collisions == rotations.size());
        }

    }

    Environment::Environment(Rectangle size, std::size_t grid_size):
        size_(size),
        grid_size_(grid_size){
            if (!std::isfinite(size_.length) || !std::isfinite(size_.width)){
                throw std::invalid_argument("Environment size must be finite!");
            }
            if (size.length <= 0 || size.width <= 0){
                throw std::invalid_argument("Environment size must be positive!");
            }
            if (!std::isfinite(grid_size_) || (grid_size_ <= 0)){
                throw std::invalid_argument("Grid size must be positive!");
            }
            double remainder_length = std::fmod(size_.length, static_cast<double>(grid_size_));
            double remainder_width = std::fmod(size_.width, static_cast<double>(grid_size_));

            if ((remainder_length > epsilon) || (remainder_width > epsilon)){
                throw std::invalid_argument
                ("Grid size must fit environment size: environment must be divided into equal squares");
            }
        }

    void Environment::putObstaclesIntoContainers(){
        grid_squares_.clear();
        for(const Obstacle& obstacle : obstacles_){
            RectangleCorners obstacle_corners = calculateRectangleCorners(
                obstacle.pose_, obstacle.size_);
            auto x_minmax = std::minmax({obstacle_corners[0].x, obstacle_corners[1].x,
                                         obstacle_corners[2].x, obstacle_corners[3].x});
            auto y_minmax = std::minmax({obstacle_corners[0].y, obstacle_corners[1].y,
                                         obstacle_corners[2].y, obstacle_corners[3].y});

            const double half_length = size_.length / 2.0;
            const double half_width = size_.width / 2.0;
            if (x_minmax.second < -half_length || x_minmax.first > half_length ||
                y_minmax.second < -half_width || y_minmax.first > half_width){
                continue;
            }
            x_minmax.first = std::clamp(x_minmax.first, -half_length, half_length);
            x_minmax.second = std::clamp(x_minmax.second, -half_length, half_length);
            y_minmax.first = std::clamp(y_minmax.first, -half_width, half_width);
            y_minmax.second = std::clamp(y_minmax.second, -half_width, half_width);

            std::size_t first_x_square = static_cast<int>
                (std::floor((size_.length/2) + x_minmax.first) / grid_size_);
            std::size_t second_x_square = static_cast<int>
                (std::floor((size_.length/2) + x_minmax.second) / grid_size_);
            std::size_t first_y_square = static_cast<int>
                (std::floor((size_.width/2) + y_minmax.first) / grid_size_);
            std::size_t second_y_square = static_cast<int>
                (std::floor((size_.width/2) + y_minmax.second) / grid_size_);

            const std::size_t column_count = static_cast<std::size_t>(
                std::ceil(size_.length / static_cast<double>(grid_size_)));
            const std::size_t row_count = static_cast<std::size_t>(
                std::ceil(size_.width / static_cast<double>(grid_size_)));
            first_x_square = std::min(first_x_square, column_count - 1);
            second_x_square = std::min(second_x_square, column_count - 1);
            first_y_square = std::min(first_y_square, row_count - 1);
            second_y_square = std::min(second_y_square, row_count - 1);
            if (first_x_square > 0 &&
                std::fmod(x_minmax.first + half_length,
                    static_cast<double>(grid_size_)) == 0.0){
                --first_x_square;
            }
            if (first_y_square > 0 &&
                std::fmod(y_minmax.first + half_width,
                    static_cast<double>(grid_size_)) == 0.0){
                --first_y_square;
            }

            for(std::size_t i = first_x_square; i <= second_x_square; i++){
                for(std::size_t j = first_y_square; j <= second_y_square; j++){
                    auto& ids = grid_squares_[{i, j}];
                    if (std::find(ids.begin(), ids.end(), *obstacle.id_) == ids.end()){
                        grid_squares_[{i, j}].push_back(*obstacle.id_);
                    }
                }
            }
        }
        grid_ready_ = true;
    }

    bool Environment::collides(const RectangleCorners& robot_corners,
        const Pose& robot_position) const{
        if (!grid_ready_ || !isRobotInside(robot_corners)){
            for (const Obstacle& obstacle : obstacles_){
                if (collisionObstacleRobot(robot_corners, robot_position, obstacle)){
                    return true;
                }
            }
            return false;
        }

        const auto x_minmax = std::minmax({robot_corners[0].x, robot_corners[1].x,
            robot_corners[2].x, robot_corners[3].x});
        const auto y_minmax = std::minmax({robot_corners[0].y, robot_corners[1].y,
            robot_corners[2].y, robot_corners[3].y});
        std::size_t first_x_square = static_cast<std::size_t>(
            std::floor((size_.length / 2.0 + x_minmax.first) / grid_size_));
        std::size_t second_x_square = static_cast<std::size_t>(
            std::floor((size_.length / 2.0 + x_minmax.second) / grid_size_));
        std::size_t first_y_square = static_cast<std::size_t>(
            std::floor((size_.width / 2.0 + y_minmax.first) / grid_size_));
        std::size_t second_y_square = static_cast<std::size_t>(
            std::floor((size_.width / 2.0 + y_minmax.second) / grid_size_));
        const std::size_t column_count = static_cast<std::size_t>(
            std::ceil(size_.length / static_cast<double>(grid_size_)));
        const std::size_t row_count = static_cast<std::size_t>(
            std::ceil(size_.width / static_cast<double>(grid_size_)));
        first_x_square = std::min(first_x_square, column_count - 1);
        second_x_square = std::min(second_x_square, column_count - 1);
        first_y_square = std::min(first_y_square, row_count - 1);
        second_y_square = std::min(second_y_square, row_count - 1);
        if (first_x_square > 0 &&
            std::fmod(x_minmax.first + size_.length / 2.0,
                static_cast<double>(grid_size_)) == 0.0){
            --first_x_square;
        }
        if (first_y_square > 0 &&
            std::fmod(y_minmax.first + size_.width / 2.0,
                static_cast<double>(grid_size_)) == 0.0){
            --first_y_square;
        }
        std::unordered_set<ObstacleId> checked_ids;
        for (std::size_t i = first_x_square; i <= second_x_square; ++i){
            for (std::size_t j = first_y_square; j <= second_y_square; ++j){
                const auto square = grid_squares_.find({i, j});
                if (square == grid_squares_.end()){
                    continue;
                }
                for (ObstacleId id : square->second){
                    if (checked_ids.insert(id).second &&
                        collisionObstacleRobot(robot_corners, robot_position, obstacles_[id])){
                        return true;
                    }
                }
            }
        }
        return false;
    }

    bool Environment::isRobotInside(const RectangleCorners& robot_corners) const {
        for (std::size_t i = 0; i < robot_corners.size(); i++){
            if (!(-size_.length/2 <= robot_corners[i].x && robot_corners[i].x <= size_.length/2
                && -size_.width/2 <= robot_corners[i].y && robot_corners[i].y <= size_.width/2)){
                    return false;
                }
        }
        return true;
    }

    ObstacleId Environment::addObstacle(const Obstacle& obstacle){
        const ObstacleId id = obstacles_.size();
        Obstacle stored_obstacle = obstacle;
        stored_obstacle.id_ = id;
        obstacles_.push_back(std::move(stored_obstacle));
        grid_ready_ = false;
        return id;
    }

    bool Environment::collides(const Robot& robot) const {
        return collides(robot.getRobotCorners(), robot.getPose());
    }

    bool Environment::isRobotInside(const Robot& robot) const {
        return isRobotInside(robot.getRobotCorners());
    }
}//robot_simulation
