#include <robot_simulation/occupancy_mapper.hpp>
#include <robot_simulation/geometry.hpp>
#include <robot_simulation/math_constants.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

namespace robot_simulation{
    namespace{
        constexpr int occupied_evidence = 2;
        constexpr int free_evidence = -1;
    }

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
        const bool hit = measurement.status == MeasurementStatus::Hit;
        if (!std::isfinite(pose.x) || !std::isfinite(pose.y) ||
            !std::isfinite(pose.theta) ||
            !std::isfinite(measurement.min_range) || measurement.min_range < 0.0 ||
            !std::isfinite(measurement.max_range) ||
            measurement.max_range <= measurement.min_range ||
            !std::isfinite(measurement.field_of_view) ||
            measurement.field_of_view <= 0.0 || measurement.field_of_view > pi ||
            (hit && (!std::isfinite(measurement.distance) ||
                    measurement.distance < measurement.min_range ||
                    measurement.distance > measurement.max_range))){
            throw std::invalid_argument("Invalid mapping measurement");
        }

        const double half_angle = measurement.field_of_view / 2.0;
        const double tolerance = grid.getResolution() * std::sqrt(0.5);
        const double free_limit = hit ? measurement.distance - tolerance : measurement.max_range;
        const double reach = hit ? measurement.distance : measurement.max_range;

        std::vector<double> angles{pose.theta - half_angle, pose.theta + half_angle};
        for (int quarter = 0; quarter < 4; ++quarter){
            const double axis = quarter * pi / 2.0;
            if (std::abs(std::remainder(axis - pose.theta, 2.0 * pi)) < half_angle){
                angles.push_back(axis);
            }
        }
        Point lower_left{pose.x, pose.y};
        Point upper_right = lower_left;
        for (const double angle : angles){
            const double x = pose.x + reach * std::cos(angle);
            const double y = pose.y + reach * std::sin(angle);
            lower_left.x = std::min(lower_left.x, x);
            lower_left.y = std::min(lower_left.y, y);
            upper_right.x = std::max(upper_right.x, x);
            upper_right.y = std::max(upper_right.y, y);
        }
        const GridCell minimum = grid.getCellId({lower_left.x - tolerance, lower_left.y - tolerance});
        const GridCell maximum = grid.getCellId({upper_right.x + tolerance, upper_right.y + tolerance});
        const long long columns = static_cast<long long>(maximum.column) -
            minimum.column + 1;
        const long long rows = static_cast<long long>(maximum.row) -
            minimum.row + 1;
        if (columns > static_cast<long long>(grid.getMaxCells()) ||
            rows > static_cast<long long>(grid.getMaxCells()) / columns){
            throw std::length_error("Mapping cone exceeds grid cell limit");
        }

        const double cosine = std::cos(pose.theta);
        const double sine = std::sin(pose.theta);
        std::vector<std::pair<GridCell, int>> evidence;
        GridCell first = maximum;
        GridCell last = minimum;
        for (long long row = minimum.row; row <= maximum.row; ++row){
            for (long long column = minimum.column; column <= maximum.column; ++column){
                const GridCell cell{static_cast<int>(column), static_cast<int>(row)};
                const Point center = grid.getCellCentre(cell);
                const double dx = center.x - pose.x;
                const double dy = center.y - pose.y;
                const double forward = cosine * dx + sine * dy;
                const double side = cosine * dy - sine * dx;
                if (std::abs(std::atan2(side, forward)) > half_angle &&
                    (forward < 0.0 || std::abs(side) > tolerance)){
                    continue;
                }
                const double range = std::hypot(dx, dy);
                if (hit && std::abs(range - measurement.distance) <= tolerance){
                    evidence.push_back({cell, occupied_evidence});
                }
                else if (range >= measurement.min_range && range < free_limit){
                    evidence.push_back({cell, free_evidence});
                }
                else{
                    continue;
                }
                first.column = std::min(first.column, cell.column);
                first.row = std::min(first.row, cell.row);
                last.column = std::max(last.column, cell.column);
                last.row = std::max(last.row, cell.row);
            }
        }
        if (evidence.empty()){
            return;
        }
        grid.expandToInclude(first, last);
        for (const auto& [cell, weight] : evidence){
            grid.addEvidence(cell, weight);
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
