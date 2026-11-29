#pragma once
#include <robot_simulation/types.hpp>
#include <optional>

namespace robot_simulation{
    class Obstacle{
        private:
        friend class Environment;

        std::optional<ObstacleId> id_;
        
        Pose pose_;
        
        Rectangle size_;

        public:

        Obstacle(Pose pose, Rectangle rectangle);

        Pose get_obstacle_pose() const {return pose_;}

        Rectangle get_obstacle_size() const {return size_;}

        std::optional<ObstacleId> getObstacleId() const {return id_;}

        RectangleCorners getObstacleCorners() const;
    };
}// namespace robot_simulation
