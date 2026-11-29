#pragma once
#include <array>
#include <cstddef>
#include <vector>
#include <utility>

namespace robot_simulation{

    struct Pose
    {
        double x{};
        double y{};
        double theta{};
    };

    struct Velocity{
        double linear_velocity{};
        double angular_velocity{};
    };

    struct Rectangle{
            double width{};
            double length{};
            
    };
    
    struct Point{
        double x{};
        double y{};
    };

    using SquareId = std::pair<std::size_t, std::size_t>;

    using ObstacleId = std::size_t;

    struct IDsContainer{
        SquareId id{};
        std::vector<ObstacleId> obstacles_id{};
    };

    using RectangleCorners = std::array<Point, 4>;
    using DistanceSensorID = std::size_t;
}// namespace robot_simulation
