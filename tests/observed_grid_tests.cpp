#include <gtest/gtest.h>
#include <robot_simulation/observed_grid.hpp>
#include "helpers.hpp"
#include <limits>
#include <stdexcept>
#include <vector>

namespace robot_simulation{
    TEST(ObservedGridTests, StartsEmptyAndConvertsWorldCoordinates){
        const ObservedGrid grid(0.5, Point{1.0, -2.0});

        EXPECT_DOUBLE_EQ(grid.getResolution(), 0.5);
        EXPECT_EQ(grid.getColumnCount(), 0U);
        EXPECT_EQ(grid.getRowCount(), 0U);
        EXPECT_EQ(grid.getRevision(), 0U);
        EXPECT_TRUE(grid.isEmpty());
        EXPECT_TRUE(grid.getCells().empty());
        EXPECT_EQ(grid.getCellState({-1, 0}), CellState::Unknown);
        EXPECT_THROW(grid.getMinimumCell(), std::logic_error);
        EXPECT_THROW(grid.getAllocatedOrigin(), std::logic_error);

        EXPECT_EQ(grid.getCellId({1.0, -2.0}), (GridCell{0, 0}));
        EXPECT_EQ(grid.getCellId({0.75, -1.75}), (GridCell{-1, 0}));
        EXPECT_EQ(grid.getCellId({0.5, -2.5}), (GridCell{-1, -1}));
        EXPECT_EQ(grid.getCellId({1.5, -1.5}), (GridCell{1, 1}));
        expectPointNear(grid.getCellCentre({-1, 1}), Point{0.75, -1.25});
        EXPECT_EQ(grid.getCellId(grid.getCellCentre({-1, 1})), (GridCell{-1, 1}));
    }

    TEST(ObservedGridTests, GrowthPreservesCellsInAllDirections){
        ObservedGrid grid(0.5);
        grid.setCellState({0, 0}, CellState::Occupied);

        grid.expandToInclude({-1, 0}, {0, 0});
        grid.expandToInclude({-1, -1}, {0, 0});
        grid.expandToInclude({-1, -1}, {1, 0});
        grid.expandToInclude({-1, -1}, {1, 1});

        EXPECT_FALSE(grid.isEmpty());
        EXPECT_EQ(grid.getMinimumCell(), (GridCell{-1, -1}));
        expectPointNear(grid.getAllocatedOrigin(), Point{-0.5, -0.5});
        EXPECT_EQ(grid.getColumnCount(), 3U);
        EXPECT_EQ(grid.getRowCount(), 3U);
        EXPECT_EQ(grid.getCellState({0, 0}), CellState::Occupied);
        EXPECT_EQ(grid.getCellState({-1, -1}), CellState::Unknown);
        EXPECT_EQ(grid.getCellState({1, 1}), CellState::Unknown);
        EXPECT_EQ(grid.getCellState({2, 0}), CellState::Unknown);
        EXPECT_EQ(grid.getCells()[4], CellState::Occupied);
        expectPointNear(grid.getCellCentre({0, 0}), Point{0.25, 0.25});
    }

    TEST(ObservedGridTests, RevisionChangesWithGeometryOrCellState){
        ObservedGrid grid(1.0);
        grid.expandToInclude({-1, -1}, {1, 1});
        EXPECT_EQ(grid.getRevision(), 1U);

        grid.expandToInclude({0, 0}, {0, 0});
        EXPECT_EQ(grid.getRevision(), 1U);

        grid.setCellState({0, 0}, CellState::Free);
        EXPECT_EQ(grid.getRevision(), 2U);
        grid.setCellState({0, 0}, CellState::Free);
        EXPECT_EQ(grid.getRevision(), 2U);
        grid.setCellState({0, 0}, CellState::Occupied);
        EXPECT_EQ(grid.getRevision(), 3U);
        EXPECT_EQ(grid.getCellState({0, 0}), CellState::Occupied);
    }

    TEST(ObservedGridTests, RejectsInvalidParametersAndCoordinates){
        const double infinity = std::numeric_limits<double>::infinity();
        const double nan = std::numeric_limits<double>::quiet_NaN();

        EXPECT_THROW(ObservedGrid{0.0}, std::invalid_argument);
        EXPECT_THROW(ObservedGrid{-0.5}, std::invalid_argument);
        EXPECT_THROW(ObservedGrid{infinity}, std::invalid_argument);
        EXPECT_THROW(ObservedGrid{nan}, std::invalid_argument);
        EXPECT_THROW((ObservedGrid{1.0, Point{nan, 0.0}}), std::invalid_argument);
        EXPECT_THROW((ObservedGrid{1.0, Point{}, 0}), std::invalid_argument);
        EXPECT_THROW((ObservedGrid{1.0, Point{}, 1000001}), std::invalid_argument);

        const ObservedGrid grid(0.5);
        EXPECT_THROW(grid.getCellId({infinity, 0.0}), std::invalid_argument);
        EXPECT_THROW(grid.getCellId({0.0, nan}), std::invalid_argument);
        EXPECT_THROW(grid.getCellId({1e20, 0.0}), std::out_of_range);
    }

    TEST(ObservedGridTests, RejectedGrowthDoesNotChangeExistingMap){
        ObservedGrid grid(0.5, Point{}, 9);
        grid.setCellState({0, 0}, CellState::Free);
        const std::vector<CellState> original_cells = grid.getCells();
        const GridCell original_minimum = grid.getMinimumCell();
        const std::size_t original_revision = grid.getRevision();

        EXPECT_THROW(grid.expandToInclude({1, 0}, {0, 0}), std::invalid_argument);
        EXPECT_THROW(grid.expandToInclude({-2, -2}, {2, 2}), std::length_error);
        EXPECT_THROW(grid.expandToInclude(
            {std::numeric_limits<int>::min(), 0},
            {std::numeric_limits<int>::max(), 0}), std::length_error);
        EXPECT_THROW(grid.setCellState({100, 0}, CellState::Occupied), std::length_error);
        EXPECT_THROW(grid.setCellState({0, 0}, static_cast<CellState>(255)),
            std::invalid_argument);

        EXPECT_EQ(grid.getMinimumCell(), original_minimum);
        EXPECT_EQ(grid.getColumnCount(), 1U);
        EXPECT_EQ(grid.getRowCount(), 1U);
        EXPECT_EQ(grid.getCells(), original_cells);
        EXPECT_EQ(grid.getRevision(), original_revision);
        EXPECT_EQ(grid.getCellState({0, 0}), CellState::Free);
    }

    TEST(ObservedGridTests, RejectsUnrepresentableWorldExtent){
        ObservedGrid grid(std::numeric_limits<double>::max());
        grid.setCellState({0, 0}, CellState::Free);
        const std::size_t original_revision = grid.getRevision();

        EXPECT_THROW(grid.expandToInclude({2, 0}, {2, 0}), std::out_of_range);
        EXPECT_THROW(grid.getCellCentre({2, 0}), std::out_of_range);
        EXPECT_EQ(grid.getColumnCount(), 1U);
        EXPECT_EQ(grid.getCellState({0, 0}), CellState::Free);
        EXPECT_EQ(grid.getRevision(), original_revision);
    }

    TEST(ObservedGridTests, EvidenceAccumulatesIsBoundedAndSurvivesExpansion){
        ObservedGrid grid(1.0);

        grid.addEvidence({0, 0}, 2);
        EXPECT_EQ(grid.getCellState({0, 0}), CellState::Occupied);
        grid.addEvidence({0, 0}, -1);
        EXPECT_EQ(grid.getCellState({0, 0}), CellState::Occupied);
        grid.addEvidence({3, 2}, -1);
        grid.addEvidence({0, 0}, -1);
        EXPECT_EQ(grid.getCellState({0, 0}), CellState::Free);

        grid.addEvidence({0, 0}, -100);
        const std::size_t revision = grid.getRevision();
        grid.addEvidence({0, 0}, 10);
        EXPECT_EQ(grid.getRevision(), revision);
        grid.addEvidence({0, 0}, 1);
        EXPECT_EQ(grid.getCellState({0, 0}), CellState::Occupied);

        grid.setCellState({1, 0}, CellState::Occupied);
        grid.addEvidence({1, 0}, -1);
        EXPECT_EQ(grid.getCellState({1, 0}), CellState::Occupied);
    }
}
