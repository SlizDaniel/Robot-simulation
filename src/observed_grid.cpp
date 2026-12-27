#include <robot_simulation/observed_grid.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace robot_simulation{
    namespace{
        constexpr int score_limit = 10;

        double worldCoordinate(double origin, double resolution, long double cell){
            const long double value = static_cast<long double>(origin) +
                cell * static_cast<long double>(resolution);
            const double result = static_cast<double>(value);
            if (!std::isfinite(result)){
                throw std::out_of_range("Grid world coordinate is too large");
            }
            return result;
        }

        int gridCoordinate(double position, double origin, double resolution){
            if (!std::isfinite(position)){
                throw std::invalid_argument("Grid position must be finite");
            }
            const long double cell = std::floor(
                (static_cast<long double>(position) - origin) / resolution);
            if (!std::isfinite(cell) ||
                cell < std::numeric_limits<int>::min() ||
                cell > std::numeric_limits<int>::max()){
                throw std::out_of_range("Grid position is outside coordinate range");
            }
            return static_cast<int>(cell);
        }
    }

    ObservedGrid::ObservedGrid(double resolution, Point reference_origin,
        std::size_t max_cells):
        resolution_(resolution),
        reference_origin_(reference_origin),
        max_cells_(max_cells){
        if (!std::isfinite(resolution_) || resolution_ <= 0.0 ||
            !std::isfinite(reference_origin_.x) ||
            !std::isfinite(reference_origin_.y) ||
            max_cells_ == 0 || max_cells_ > 1000000){
            throw std::invalid_argument("Invalid observed grid parameters");
        }
    }

    GridCell ObservedGrid::getMinimumCell() const{
        if (isEmpty()){
            throw std::logic_error("Observed grid is empty");
        }
        return minimum_cell_;
    }

    Point ObservedGrid::getAllocatedOrigin() const{
        const GridCell minimum = getMinimumCell();
        return {
            worldCoordinate(reference_origin_.x, resolution_, minimum.column),
            worldCoordinate(reference_origin_.y, resolution_, minimum.row)
        };
    }

    GridCell ObservedGrid::getCellId(const Point& point) const{
        return {
            gridCoordinate(point.x, reference_origin_.x, resolution_),
            gridCoordinate(point.y, reference_origin_.y, resolution_)
        };
    }

    Point ObservedGrid::getCellCentre(GridCell cell) const{
        return {
            worldCoordinate(reference_origin_.x, resolution_,
                static_cast<long double>(cell.column) + 0.5L),
            worldCoordinate(reference_origin_.y, resolution_,
                static_cast<long double>(cell.row) + 0.5L)
        };
    }

    CellState ObservedGrid::getCellState(GridCell cell) const{
        if (isEmpty()){
            return CellState::Unknown;
        }
        const long long column = static_cast<long long>(cell.column) - minimum_cell_.column;
        const long long row = static_cast<long long>(cell.row) - minimum_cell_.row;
        if (column < 0 || row < 0 ||
            column >= static_cast<long long>(column_count_) ||
            row >= static_cast<long long>(row_count_)){
            return CellState::Unknown;
        }
        return cells_[static_cast<std::size_t>(row) * column_count_ +
            static_cast<std::size_t>(column)];
    }

    void ObservedGrid::expandToInclude(GridCell minimum, GridCell maximum){
        if (minimum.column > maximum.column || minimum.row > maximum.row){
            throw std::invalid_argument("Grid bounds are not ordered");
        }
        if (!isEmpty()){
            const GridCell old_maximum{
                static_cast<int>(static_cast<long long>(minimum_cell_.column) +
                    column_count_ - 1),
                static_cast<int>(static_cast<long long>(minimum_cell_.row) +
                    row_count_ - 1)
            };
            minimum.column = std::min(minimum.column, minimum_cell_.column);
            minimum.row = std::min(minimum.row, minimum_cell_.row);
            maximum.column = std::max(maximum.column, old_maximum.column);
            maximum.row = std::max(maximum.row, old_maximum.row);
        }

        const long long columns = static_cast<long long>(maximum.column) -
            minimum.column + 1;
        const long long rows = static_cast<long long>(maximum.row) -
            minimum.row + 1;
        if (columns > static_cast<long long>(max_cells_) ||
            rows > static_cast<long long>(max_cells_) / columns){
            throw std::length_error("Observed grid exceeds cell limit");
        }
        worldCoordinate(reference_origin_.x, resolution_, minimum.column);
        worldCoordinate(reference_origin_.y, resolution_, minimum.row);
        worldCoordinate(reference_origin_.x, resolution_,
            static_cast<long double>(maximum.column) + 1.0L);
        worldCoordinate(reference_origin_.y, resolution_,
            static_cast<long double>(maximum.row) + 1.0L);

        if (!isEmpty() && minimum == minimum_cell_ &&
            columns == static_cast<long long>(column_count_) &&
            rows == static_cast<long long>(row_count_)){
            return;
        }

        const std::size_t new_columns = static_cast<std::size_t>(columns);
        std::vector<CellState> new_cells(new_columns * static_cast<std::size_t>(rows),
            CellState::Unknown);
        std::vector<std::int8_t> new_scores(new_cells.size(), 0);
        if (!isEmpty()){
            const std::size_t column_offset = static_cast<std::size_t>(
                static_cast<long long>(minimum_cell_.column) - minimum.column);
            const std::size_t row_offset = static_cast<std::size_t>(
                static_cast<long long>(minimum_cell_.row) - minimum.row);
            for (std::size_t row = 0; row < row_count_; ++row){
                std::copy_n(cells_.begin() + row * column_count_, column_count_,
                    new_cells.begin() + (row + row_offset) * new_columns + column_offset);
                std::copy_n(scores_.begin() + row * column_count_, column_count_,
                    new_scores.begin() + (row + row_offset) * new_columns + column_offset);
            }
        }
        cells_.swap(new_cells);
        scores_.swap(new_scores);
        minimum_cell_ = minimum;
        column_count_ = new_columns;
        row_count_ = static_cast<std::size_t>(rows);
        ++revision_;
    }

    std::size_t ObservedGrid::expandedIndex(GridCell cell){
        expandToInclude(cell, cell);
        const std::size_t column = static_cast<std::size_t>(
            static_cast<long long>(cell.column) - minimum_cell_.column);
        const std::size_t row = static_cast<std::size_t>(
            static_cast<long long>(cell.row) - minimum_cell_.row);
        return row * column_count_ + column;
    }

    void ObservedGrid::setCellState(GridCell cell, CellState state){
        if (state != CellState::Unknown && state != CellState::Free &&
            state != CellState::Occupied){
            throw std::invalid_argument("Invalid cell state");
        }
        const std::size_t index = expandedIndex(cell);
        scores_[index] = state == CellState::Occupied ? score_limit :
            state == CellState::Free ? -score_limit : 0;
        if (cells_[index] != state){
            cells_[index] = state;
            ++revision_;
        }
    }

    void ObservedGrid::addEvidence(GridCell cell, int evidence){
        const std::size_t index = expandedIndex(cell);
        scores_[index] = static_cast<std::int8_t>(
            std::clamp(scores_[index] + evidence, -score_limit, score_limit));
        const CellState state = scores_[index] > 0 ? CellState::Occupied : CellState::Free;
        if (cells_[index] != state){
            cells_[index] = state;
            ++revision_;
        }
    }
}
