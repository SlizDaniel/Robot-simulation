#pragma once
#include <robot_simulation/types.hpp>
#include <cstdint>
#include <vector>

namespace robot_simulation{

    class ObservedGrid{
        private:

        double resolution_;
        Point reference_origin_;
        std::size_t max_cells_;
        GridCell minimum_cell_{};
        std::size_t column_count_ = 0;
        std::size_t row_count_ = 0;
        std::size_t revision_ = 0;
        std::vector<CellState> cells_;
        std::vector<std::int8_t> scores_;

        std::size_t expandedIndex(GridCell cell);

        public:

        ObservedGrid(double resolution, Point reference_origin = {},
            std::size_t max_cells = 1000000);

        double getResolution() const {return resolution_;}
        Point getReferenceOrigin() const {return reference_origin_;}
        std::size_t getMaxCells() const {return max_cells_;}
        std::size_t getColumnCount() const {return column_count_;}
        std::size_t getRowCount() const {return row_count_;}
        std::size_t getRevision() const {return revision_;}
        bool isEmpty() const {return cells_.empty();}
        const std::vector<CellState>& getCells() const {return cells_;}

        GridCell getMinimumCell() const;
        Point getAllocatedOrigin() const;
        GridCell getCellId(const Point& point) const;
        Point getCellCentre(GridCell cell) const;
        CellState getCellState(GridCell cell) const;

        void expandToInclude(GridCell minimum, GridCell maximum);
        void setCellState(GridCell cell, CellState state);
        void addEvidence(GridCell cell, int evidence);
    };
}
