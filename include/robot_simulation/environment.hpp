#pragma once
#include <vector>
#include <robot_simulation/obstacle.hpp>
#include <robot_simulation/types.hpp>
#include <robot_simulation/robot.hpp>
#include <map>
#include <utility>

namespace robot_simulation{
    class Environment{
        private:
        friend class Simulation;
        
        Rectangle size_;

        std::size_t grid_size_;

        std::vector<Obstacle> obstacles_{};

        std::map<SquareId, std::vector<ObstacleId>> grid_squares_{};

        bool grid_ready_ = false;

        void putObstaclesIntoContainers();
        
        public:

        Environment(Rectangle size, std::size_t grid_size = 1);

        bool collides(const RectangleCorners& robot_corners, const Pose& robot_position) const;

        bool isRobotInside(const RectangleCorners& robot_corners) const;

        bool collides (const Robot& robot) const;

        bool isRobotInside(const Robot& robot) const;

        ObstacleId addObstacle(const Obstacle& obstacle);

        Rectangle getEnvironmentSize() const {return size_;};

        const std::vector<Obstacle>& getObstacles() const {return obstacles_;}
    
        const auto& getGridSquares() const { return grid_squares_; }
        
        std::size_t getGridSize() const { return grid_size_; }
    };
}// namespace robot_simulation
