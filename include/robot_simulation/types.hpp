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

    enum class CellState{Unknown, Free, Occupied};

    struct GridCell{
        int column{};
        int row{};

        bool operator==(const GridCell& other) const{
            return column == other.column && row == other.row;
        }
    };

    enum class MeasurementStatus{Hit, NoHit, Invalid};

    struct MappingMeasurement{
        Pose sensor_pose{};
        double min_range{};
        double max_range{};
        double distance{};
        MeasurementStatus status = MeasurementStatus::Invalid;
        std::size_t step{};
        double field_of_view{};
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
