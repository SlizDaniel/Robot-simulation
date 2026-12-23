#include <robot_simulation/occupancy_mapper.hpp>
#include <robot_simulation/geometry.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace robot_simulation{
    void OccupancyMapper::integrate(ObservedGrid& grid,
        const MappingMeasurement& measurement) const{
        if (measurement.status == MeasurementStatus::Invalid){
            return;
        }
        if (measurement.status != MeasurementStatus::Hit &&
            measurement.status != MeasurementStatus::NoHit){
            throw std::invalid_argument("Invalid measurement status");
        }
        const Pose pose = measurement.sensor_pose;
        if (!std::isfinite(pose.x) || !std::isfinite(pose.y) ||
            !std::isfinite(pose.theta) ||
            !std::isfinite(measurement.min_range) || measurement.min_range < 0.0 ||
            !std::isfinite(measurement.max_range) ||
            measurement.max_range <= measurement.min_range ||
            (measurement.status == MeasurementStatus::Hit &&
                (!std::isfinite(measurement.distance) ||
                    measurement.distance < measurement.min_range ||
                    measurement.distance > measurement.max_range))){
            throw std::invalid_argument("Invalid mapping measurement");
        }

        const double range = measurement.status == MeasurementStatus::Hit ?
            measurement.distance : measurement.max_range;
        const double direction_x = std::cos(pose.theta);
        const double direction_y = std::sin(pose.theta);
        const auto pointAt = [&](double distance){
            const double x = static_cast<double>(
                static_cast<long double>(pose.x) + distance *
                    static_cast<long double>(direction_x));
            const double y = static_cast<double>(
                static_cast<long double>(pose.y) + distance *
                    static_cast<long double>(direction_y));
            if (!std::isfinite(x) || !std::isfinite(y)){
                throw std::out_of_range("Mapping beam endpoint is not finite");
            }
            return Point{x, y};
        };

        const Point start = pointAt(measurement.min_range);
        const Point end = pointAt(range);
        GridCell cell = grid.getCellId(start);
        const GridCell endpoint = grid.getCellId(end);
        const GridCell minimum{
            std::min(cell.column, endpoint.column),
            std::min(cell.row, endpoint.row)
        };
        const GridCell maximum{
            std::max(cell.column, endpoint.column),
            std::max(cell.row, endpoint.row)
        };
        const long long columns = static_cast<long long>(maximum.column) -
            minimum.column + 1;
        const long long rows = static_cast<long long>(maximum.row) -
            minimum.row + 1;
        if (columns > static_cast<long long>(grid.getMaxCells()) ||
            rows > static_cast<long long>(grid.getMaxCells()) / columns){
            throw std::length_error("Mapping beam exceeds grid cell limit");
        }

        std::vector<GridCell> free_cells;
        const long double length = static_cast<long double>(range) -
            measurement.min_range;
        if (length > 0.0L){
            const Point origin = grid.getReferenceOrigin();
            const long double resolution = grid.getResolution();
            const long double infinity = std::numeric_limits<long double>::infinity();
            const int step_x = direction_x > 0.0 ? 1 : -1;
            const int step_y = direction_y > 0.0 ? 1 : -1;
            long double next_x = direction_x == 0.0 ? infinity :
                (static_cast<long double>(origin.x) +
                    (static_cast<long double>(cell.column) +
                        (step_x > 0 ? 1.0L : 0.0L)) * resolution - start.x) /
                    direction_x;
            long double next_y = direction_y == 0.0 ? infinity :
                (static_cast<long double>(origin.y) +
                    (static_cast<long double>(cell.row) +
                        (step_y > 0 ? 1.0L : 0.0L)) * resolution - start.y) /
                    direction_y;
            next_x = std::max(next_x, 0.0L);
            next_y = std::max(next_y, 0.0L);
            const long double cell_x = direction_x == 0.0 ? infinity :
                resolution / std::abs(direction_x);
            const long double cell_y = direction_y == 0.0 ? infinity :
                resolution / std::abs(direction_y);
            long double traveled = 0.0L;

            while (true){
                if (cell.column == endpoint.column){
                    next_x = infinity;
                }
                if (cell.row == endpoint.row){
                    next_y = infinity;
                }
                const long double next = std::min(next_x, next_y);
                if (next > traveled &&
                    (measurement.status == MeasurementStatus::NoHit ||
                        !(cell == endpoint))){
                    free_cells.push_back(cell);
                }
                if (next >= length){
                    break;
                }
                const bool corner = std::isfinite(next_x) &&
                    std::isfinite(next_y) &&
                    std::abs(next_x - next_y) <=
                        16.0L * std::numeric_limits<double>::epsilon() *
                        std::max({1.0L, std::abs(next_x), std::abs(next_y)});
                const bool cross_x = corner || next_x < next_y;
                const bool cross_y = corner || next_y < next_x;
                if (cross_x){
                    const long long column = static_cast<long long>(cell.column) + step_x;
                    if (column < minimum.column || column > maximum.column){
                        throw std::out_of_range("Mapping beam left its endpoint bounds");
                    }
                    cell.column = static_cast<int>(column);
                    next_x += cell_x;
                }
                if (cross_y){
                    const long long row = static_cast<long long>(cell.row) + step_y;
                    if (row < minimum.row || row > maximum.row){
                        throw std::out_of_range("Mapping beam left its endpoint bounds");
                    }
                    cell.row = static_cast<int>(row);
                    next_y += cell_y;
                }
                traveled = next;
            }
        }

        grid.expandToInclude(minimum, maximum);
        for (GridCell free_cell : free_cells){
            if (grid.getCellState(free_cell) == CellState::Unknown){
                grid.setCellState(free_cell, CellState::Free);
            }
        }
        if (measurement.status == MeasurementStatus::Hit){
            grid.setCellState(endpoint, CellState::Occupied);
        }
    }

    void OccupancyMapper::seedKnownSafeFootprint(ObservedGrid& grid,
        const Pose& robot_pose, const Rectangle& robot_size) const{
        if (!std::isfinite(robot_pose.x) || !std::isfinite(robot_pose.y) ||
            !std::isfinite(robot_pose.theta) ||
            !std::isfinite(robot_size.length) || !std::isfinite(robot_size.width) ||
            robot_size.length <= 0.0 || robot_size.width <= 0.0){
            throw std::invalid_argument("Invalid robot footprint");
        }
        const RectangleCorners corners = calculateRectangleCorners(robot_pose, robot_size);
        Point lower_left{corners[0].x, corners[0].y};
        Point upper_right = lower_left;
        for (const Point& corner : corners){
            if (!std::isfinite(corner.x) || !std::isfinite(corner.y)){
                throw std::out_of_range("Robot footprint is too large");
            }
            lower_left.x = std::min(lower_left.x, corner.x);
            lower_left.y = std::min(lower_left.y, corner.y);
            upper_right.x = std::max(upper_right.x, corner.x);
            upper_right.y = std::max(upper_right.y, corner.y);
        }
        const GridCell minimum = grid.getCellId(lower_left);
        const GridCell maximum = grid.getCellId(upper_right);
        const long long columns = static_cast<long long>(maximum.column) -
            minimum.column + 1;
        const long long rows = static_cast<long long>(maximum.row) -
            minimum.row + 1;
        if (columns > static_cast<long long>(grid.getMaxCells()) ||
            rows > static_cast<long long>(grid.getMaxCells()) / columns){
            throw std::length_error("Robot footprint exceeds grid cell limit");
        }

        const double half_cell = grid.getResolution() / 2.0;
        const double cosine = std::cos(robot_pose.theta);
        const double sine = std::sin(robot_pose.theta);
        std::vector<GridCell> safe_cells;
        GridCell safe_minimum = maximum;
        GridCell safe_maximum = minimum;
        for (long long row = minimum.row; row <= maximum.row; ++row){
            for (long long column = minimum.column; column <= maximum.column; ++column){
                const GridCell cell{static_cast<int>(column), static_cast<int>(row)};
                const Point center = grid.getCellCentre(cell);
                bool contained = true;
                for (int x = -1; x <= 1; x += 2){
                    for (int y = -1; y <= 1; y += 2){
                        const double dx = center.x + x * half_cell - robot_pose.x;
                        const double dy = center.y + y * half_cell - robot_pose.y;
                        const double local_x = cosine * dx + sine * dy;
                        const double local_y = -sine * dx + cosine * dy;
                        if (!std::isfinite(local_x) || !std::isfinite(local_y) ||
                            std::abs(local_x) > robot_size.length / 2.0 ||
                            std::abs(local_y) > robot_size.width / 2.0){
                            contained = false;
                        }
                    }
                }
                if (contained){
                    safe_cells.push_back(cell);
                    safe_minimum.column = std::min(safe_minimum.column, cell.column);
                    safe_minimum.row = std::min(safe_minimum.row, cell.row);
                    safe_maximum.column = std::max(safe_maximum.column, cell.column);
                    safe_maximum.row = std::max(safe_maximum.row, cell.row);
                }
            }
        }
        if (safe_cells.empty()){
            return;
        }
        grid.expandToInclude(safe_minimum, safe_maximum);
        for (GridCell cell : safe_cells){
            if (grid.getCellState(cell) == CellState::Unknown){
                grid.setCellState(cell, CellState::Free);
            }
        }
    }
}
