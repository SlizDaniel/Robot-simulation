#include <gtest/gtest.h>
#include <robot_simulation/exploration.hpp>
#include <robot_simulation/observed_grid.hpp>
#include <optional>
#include <stdexcept>
#include <vector>
#include "helpers.hpp"

namespace robot_simulation{
    namespace{
        const Rectangle robot_size{0.2, 0.2};
        const Point robot_position{1.25, 1.25};

        void setArea(ObservedGrid& grid, GridCell minimum, GridCell maximum, CellState state){
            for (int row = minimum.row; row <= maximum.row; ++row){
                for (int column = minimum.column; column <= maximum.column; ++column){
                    grid.setCellState({column, row}, state);
                }
            }
        }

        ObservedGrid makeFreeSquare(){
            ObservedGrid grid(0.5);
            setArea(grid, {0, 0}, {11, 11}, CellState::Free);
            return grid;
        }

        std::optional<Point> choose(const ObservedGrid& grid, const Point& goal,
            const std::vector<Point>& scanned_spots = {},
            const ExplorationSettings& settings = {}){
            return chooseExplorationSpot(grid, robot_size, robot_position, goal,
                scanned_spots, settings);
        }

        void expectSpot(const std::optional<Point>& actual, const Point& expected){
            ASSERT_TRUE(actual.has_value());
            expectPointNear(*actual, expected);
        }

        ExplorationSettings withMinScanDistance(double min_scan_distance){
            ExplorationSettings settings;
            settings.min_scan_distance = min_scan_distance;
            return settings;
        }
    }

    TEST(ExplorationSpotTests, HasDocumentedDefaultSettings){
        const ExplorationSettings settings;

        EXPECT_DOUBLE_EQ(settings.safety_margin, 0.0);
        EXPECT_DOUBLE_EQ(settings.min_scan_distance, 1.0);
        EXPECT_EQ(settings.max_scans, 30U);
    }

    TEST(ExplorationSpotTests, AnEmptyMapGivesNoSpot){
        const ObservedGrid grid(0.5);

        EXPECT_FALSE(choose(grid, {10.0, 2.75}).has_value());
    }

    TEST(ExplorationSpotTests, PicksTheSafeCellNearestToAGoalOutsideTheMap){
        const ObservedGrid grid = makeFreeSquare();

        expectSpot(choose(grid, {10.0, 2.75}), {5.25, 2.75});
        expectSpot(choose(grid, {10.0, 10.0}), {5.25, 5.25});
    }

    TEST(ExplorationSpotTests, PicksTheGoalCellWhenItIsSafe){
        const ObservedGrid grid = makeFreeSquare();

        expectSpot(choose(grid, {3.25, 3.75}), {3.25, 3.75});
    }

    TEST(ExplorationSpotTests, ReturnsTheCellCentreNotTheGoalItself){
        const ObservedGrid grid = makeFreeSquare();

        expectSpot(choose(grid, {3.1, 3.9}), {3.25, 3.75});
    }

    TEST(ExplorationSpotTests, KeepsClearOfOccupiedCells){
        ObservedGrid grid = makeFreeSquare();
        grid.setCellState({8, 5}, CellState::Occupied);

        expectSpot(choose(grid, {4.25, 2.75}), {4.25, 1.75});
    }

    TEST(ExplorationSpotTests, KeepsClearOfUnknownCells){
        ObservedGrid grid = makeFreeSquare();
        grid.setCellState({8, 5}, CellState::Unknown);

        expectSpot(choose(grid, {4.25, 2.75}), {4.25, 1.75});
    }

    TEST(ExplorationSpotTests, EqualDistancePicksTheLowestRowThenTheLowestColumn){
        const ObservedGrid grid = makeFreeSquare();

        expectSpot(choose(grid, {3.0, 10.0}), {2.75, 5.25});
        expectSpot(choose(grid, {10.0, 3.0}), {5.25, 2.75});
    }

    TEST(ExplorationSpotTests, TheSafetyMarginKeepsTheSpotFurtherFromUnknownSpace){
        const ObservedGrid grid = makeFreeSquare();
        ExplorationSettings settings;
        settings.safety_margin = 0.5;

        expectSpot(choose(grid, {10.0, 2.75}, {}, settings), {4.75, 2.75});
    }

    TEST(ExplorationSpotTests, SkipsCellsCloseToAnEarlierScan){
        const ObservedGrid grid = makeFreeSquare();
        const std::vector<Point> scanned{{5.25, 2.75}};

        expectSpot(choose(grid, {10.0, 2.75}, scanned, withMinScanDistance(0.6)), {5.25, 1.75});
        expectSpot(choose(grid, {10.0, 2.75}, scanned, withMinScanDistance(1.1)), {5.25, 1.25});
    }

    TEST(ExplorationSpotTests, SkipsCellsCloseToAnyOfSeveralScans){
        const ObservedGrid grid = makeFreeSquare();
        const std::vector<Point> scanned{{5.25, 2.75}, {5.25, 1.75}, {5.25, 3.75}};

        expectSpot(choose(grid, {10.0, 2.75}, scanned, withMinScanDistance(0.6)), {5.25, 0.75});
    }

    TEST(ExplorationSpotTests, SkipsCellsExactlyAtTheMinimumScanDistance){
        const ObservedGrid grid = makeFreeSquare();
        const std::vector<Point> scanned{{5.25, 2.75}};

        expectSpot(choose(grid, {10.0, 2.75}, scanned, withMinScanDistance(0.5)), {5.25, 1.75});
    }

    TEST(ExplorationSpotTests, ReturnsNothingWhenEveryReachableCellWasScanned){
        const ObservedGrid grid = makeFreeSquare();

        EXPECT_FALSE(choose(grid, {10.0, 2.75}, {robot_position}, withMinScanDistance(20.0)).has_value());
    }

    TEST(ExplorationSpotTests, IgnoresSafeCellsThatCannotBeReached){
        ObservedGrid grid(0.5);
        setArea(grid, {0, 0}, {5, 5}, CellState::Free);
        setArea(grid, {10, 0}, {15, 5}, CellState::Free);

        expectSpot(choose(grid, {20.0, 1.25}), {2.25, 1.25});
    }

    TEST(ExplorationSpotTests, UsesStraightLineDistanceEvenWhenTheDriveIsLong){
        ObservedGrid grid = makeFreeSquare();
        setArea(grid, {6, 0}, {6, 8}, CellState::Occupied);

        expectSpot(choose(grid, {4.25, 1.25}), {4.25, 1.25});
    }

    TEST(ExplorationSpotTests, WorksWithNegativeCoordinates){
        ObservedGrid grid(0.5);
        setArea(grid, {-12, -12}, {-1, -1}, CellState::Free);

        const std::optional<Point> spot = chooseExplorationSpot(grid, robot_size,
            {-1.25, -1.25}, {-20.0, -2.75}, {});

        expectSpot(spot, {-5.25, -2.75});
    }

    TEST(ExplorationSpotTests, ReturnsNothingWhenTheRobotCellIsNotSafe){
        const ObservedGrid grid = makeFreeSquare();

        EXPECT_FALSE(chooseExplorationSpot(grid, robot_size, {0.25, 0.25},
            {10.0, 2.75}, {}).has_value());
    }

    TEST(ExplorationSpotTests, ReturnsNothingWhenTheRobotIsOutsideTheMap){
        const ObservedGrid grid = makeFreeSquare();

        EXPECT_FALSE(chooseExplorationSpot(grid, robot_size, {-3.0, -3.0},
            {10.0, 2.75}, {}).has_value());
    }

    TEST(ExplorationSpotTests, RejectsANegativeSafetyMargin){
        const ObservedGrid grid = makeFreeSquare();
        ExplorationSettings settings;
        settings.safety_margin = -0.1;

        EXPECT_THROW(choose(grid, {10.0, 2.75}, {}, settings), std::invalid_argument);
    }

    TEST(ExplorationSpotTests, DoesNotChangeTheMap){
        const ObservedGrid grid = makeFreeSquare();
        const std::size_t revision = grid.getRevision();
        const std::vector<CellState> cells = grid.getCells();

        choose(grid, {10.0, 2.75});

        EXPECT_EQ(grid.getRevision(), revision);
        EXPECT_EQ(grid.getCells(), cells);
    }
}
