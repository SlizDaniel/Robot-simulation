#include <gtest/gtest.h>
#include <robot_simulation/occupancy_grid.hpp>
#include <robot_simulation/math_constants.hpp>
#include <robot_simulation/obstacle.hpp>
#include <robot_simulation/observed_grid.hpp>
#include <robot_simulation/robot.hpp>
#include "helpers.hpp"
#include <limits>
#include <stdexcept>

namespace robot_simulation{
    namespace{
        ObservedGrid makeFreeObservedGrid(int minimum, int maximum,
            Point reference_origin = {}){
            ObservedGrid observed(1.0, reference_origin);
            observed.expandToInclude({minimum, minimum}, {maximum, maximum});
            for (int row = minimum; row <= maximum; ++row){
                for (int column = minimum; column <= maximum; ++column){
                    observed.setCellState({column, row}, CellState::Free);
                }
            }
            return observed;
        }
    }

    TEST(OccupancyGridTests, BuildsSquareCellsAndBlocksWorldBoundary){
        const Environment environment(Rectangle{6.0, 10.0});
        const Robot robot(Pose{}, Velocity{}, Rectangle{0.2, 0.2});
        const OccupancyGrid grid(environment, robot, 10);

        EXPECT_NEAR(grid.getOccupancyGridSize(), 1.0, tolerance);
        EXPECT_EQ(grid.getColumnCount(), 10);
        EXPECT_EQ(grid.getRowCount(), 6);
        expectPointNear(grid.getSquareCentre({0, 0}), Point{-4.5, -2.5});
        EXPECT_EQ(grid.getSquareId({-4.5, -2.5}), (SquareId{0, 0}));
        EXPECT_EQ(grid.getSquareId({-4.0, -2.0}), (SquareId{1, 1}));
        EXPECT_EQ(grid.getSquareId({4.999, 2.999}), (SquareId{9, 5}));
        EXPECT_THROW(grid.getSquareId({5.0, 0.0}), std::out_of_range);
        EXPECT_THROW(grid.getSquareId({-5.001, 0.0}), std::out_of_range);
        EXPECT_TRUE(grid.isOccupied({0, 0}));
        EXPECT_FALSE(grid.isOccupied({2, 2}));
    }

    TEST(OccupancyGridTests, AllowsCellsSmallerThanRobotDiameter){
        const Environment environment(Rectangle{10.0, 10.0});
        const Robot robot(Pose{}, Velocity{}, Rectangle{2.0, 4.0});
        const OccupancyGrid grid(environment, robot, 10);

        EXPECT_TRUE(grid.isOccupied({1, 1}));
        EXPECT_FALSE(grid.isOccupied({5, 5}));
    }

    TEST(OccupancyGridTests, BlocksCellNearObstacleInAnotherSquare){
        Environment environment(Rectangle{10.0, 10.0});
        environment.addObstacle(Obstacle(Pose{0.8, 0.5, 0.0}, Rectangle{0.2, 0.2}));
        const Robot robot(Pose{}, Velocity{}, Rectangle{0.2, 0.2});
        const OccupancyGrid grid(environment, robot, 10);

        EXPECT_TRUE(grid.isOccupied({6, 5}));
        EXPECT_FALSE(grid.isOccupied({7, 5}));

        const OccupancyGrid grid_with_margin(environment, robot, 10, 0.8);
        EXPECT_TRUE(grid_with_margin.isOccupied({7, 5}));
    }

    TEST(OccupancyGridTests, AccountsForObstacleRotation){
        Environment straight_environment(Rectangle{10.0, 10.0});
        straight_environment.addObstacle(Obstacle(Pose{0.0, 0.0, 0.0}, Rectangle{0.5, 4.0}));
        Environment rotated_environment(Rectangle{10.0, 10.0});
        rotated_environment.addObstacle(Obstacle(Pose{0.0, 0.0, pi / 4.0}, Rectangle{0.5, 4.0}));
        const Robot robot(Pose{}, Velocity{}, Rectangle{0.2, 0.2});

        const OccupancyGrid straight_grid(straight_environment, robot, 10);
        const OccupancyGrid rotated_grid(rotated_environment, robot, 10);

        EXPECT_FALSE(straight_grid.isOccupied({6, 6}));
        EXPECT_TRUE(rotated_grid.isOccupied({6, 6}));
    }

    TEST(OccupancyGridTests, ClipsLastRowInRectangularScene){
        const Environment rectangular_environment(Rectangle{10.0, 12.0});
        const Robot robot(Pose{}, Velocity{}, Rectangle{0.2, 0.2});
        const OccupancyGrid grid(rectangular_environment, robot, 20);

        EXPECT_NEAR(grid.getOccupancyGridSize(), 0.6, tolerance);
        EXPECT_EQ(grid.getColumnCount(), 20U);
        EXPECT_EQ(grid.getRowCount(), 17U);
        expectPointNear(grid.getSquareCentre({10, 16}), Point{0.3, 4.8});
        EXPECT_EQ(grid.getSquareId({0.0, 4.9}), (SquareId{10, 16}));
        EXPECT_THROW(grid.getSquareId({0.0, 5.0}), std::out_of_range);
        EXPECT_THROW(grid.getSquareId({0.0, 5.1}), std::out_of_range);
        EXPECT_TRUE(grid.isOccupied({10, 16}));
        EXPECT_FALSE(grid.isOccupied({10, 8}));
    }

    TEST(OccupancyGridTests, AppliesRotationAndClearanceInRectangularScene){
        Environment straight_environment(Rectangle{10.0, 12.0});
        straight_environment.addObstacle(Obstacle(Pose{0.0, 0.0, 0.0}, Rectangle{0.5, 4.0}));
        Environment rotated_environment(Rectangle{10.0, 12.0});
        rotated_environment.addObstacle(Obstacle(Pose{0.0, 0.0, pi / 4.0}, Rectangle{0.5, 4.0}));
        const Robot robot(Pose{}, Velocity{}, Rectangle{0.2, 0.2});

        const OccupancyGrid straight_grid(straight_environment, robot, 10);
        const OccupancyGrid rotated_grid(rotated_environment, robot, 10);
        EXPECT_FALSE(straight_grid.isOccupied({6, 5}));
        EXPECT_TRUE(rotated_grid.isOccupied({6, 5}));
    }

    TEST(OccupancyGridTests, SafetyMarginClosesNarrowCorridor){
        Environment environment(Rectangle{10.0, 12.0});
        environment.addObstacle(Obstacle(Pose{0.0, 1.2, 0.0}, Rectangle{1.0, 8.0}));
        environment.addObstacle(Obstacle(Pose{0.0, -1.2, 0.0}, Rectangle{1.0, 8.0}));
        const Robot robot(Pose{}, Velocity{}, Rectangle{0.2, 0.2});

        const OccupancyGrid grid(environment, robot, 20);
        const OccupancyGrid grid_with_margin(environment, robot, 20, 0.1);
        EXPECT_FALSE(grid.isOccupied({10, 8}));
        EXPECT_TRUE(grid_with_margin.isOccupied({10, 8}));
    }

    TEST(OccupancyGridTests, RejectsInvalidCellIdsAndMargins){
        const Robot robot(Pose{}, Velocity{}, Rectangle{0.2, 0.2});

        const Environment square_environment(Rectangle{10.0, 10.0});
        const OccupancyGrid grid(square_environment, robot, 10);
        EXPECT_THROW(grid.isOccupied({10, 0}), std::out_of_range);
        EXPECT_THROW(grid.getSquareCentre({0, 10}), std::out_of_range);
        EXPECT_THROW(OccupancyGrid(square_environment, robot, 10, -1.0),
            std::invalid_argument);
    }

    TEST(OccupancyGridTests, BuildsObservedPlanningSnapshotWithoutChangingRawCells){
        ObservedGrid observed = makeFreeObservedGrid(-4, 4);
        observed.setCellState({0, 0}, CellState::Occupied);
        const auto raw_cells = observed.getCells();
        const std::size_t revision = observed.getRevision();

        const OccupancyGrid grid = OccupancyGrid::fromObservedGrid(
            observed, Rectangle{0.1, 0.1});

        EXPECT_EQ(grid.getColumnCount(), 9U);
        EXPECT_EQ(grid.getRowCount(), 9U);
        EXPECT_NEAR(grid.getOccupancyGridSize(), 1.0, tolerance);
        expectPointNear(grid.getSquareCentre({4, 4}), Point{0.5, 0.5});
        EXPECT_EQ(grid.getSquareId({0.5, 0.5}), (SquareId{4, 4}));
        EXPECT_THROW(grid.getSquareId({5.0, 0.0}), std::out_of_range);
        EXPECT_TRUE(grid.isOccupied({4, 4}));
        EXPECT_TRUE(grid.isOccupied({5, 4}));
        EXPECT_TRUE(grid.isOccupied({5, 5}));
        EXPECT_FALSE(grid.isOccupied({6, 4}));
        EXPECT_TRUE(grid.isOccupied({8, 4}));
        EXPECT_FALSE(grid.isOccupied({7, 4}));
        EXPECT_EQ(observed.getCells(), raw_cells);
        EXPECT_EQ(observed.getRevision(), revision);
    }

    TEST(OccupancyGridTests, ObservedClearanceDependsOnRobotSizeAndMargin){
        ObservedGrid observed = makeFreeObservedGrid(-4, 4);
        observed.setCellState({0, 0}, CellState::Occupied);

        const OccupancyGrid small = OccupancyGrid::fromObservedGrid(
            observed, Rectangle{0.1, 0.1});
        const OccupancyGrid with_margin = OccupancyGrid::fromObservedGrid(
            observed, Rectangle{0.1, 0.1}, 0.8);
        const OccupancyGrid large = OccupancyGrid::fromObservedGrid(
            observed, Rectangle{0.2, 2.0});

        EXPECT_FALSE(small.isOccupied({6, 4}));
        EXPECT_TRUE(with_margin.isOccupied({6, 4}));
        EXPECT_TRUE(large.isOccupied({6, 4}));
        EXPECT_EQ(observed.getCellState({2, 0}), CellState::Free);
    }

    TEST(OccupancyGridTests, ObservedUnknownCellsAndMapEdgesBlockPlanning){
        ObservedGrid observed = makeFreeObservedGrid(-4, 4);
        observed.setCellState({0, 0}, CellState::Unknown);

        const OccupancyGrid grid = OccupancyGrid::fromObservedGrid(
            observed, Rectangle{0.1, 0.1});

        EXPECT_TRUE(grid.isOccupied({4, 4}));
        EXPECT_TRUE(grid.isOccupied({5, 4}));
        EXPECT_FALSE(grid.isOccupied({6, 4}));
        EXPECT_TRUE(grid.isOccupied({0, 4}));
        EXPECT_FALSE(grid.isOccupied({1, 4}));
    }

    TEST(OccupancyGridTests, ObservedSnapshotKeepsItsWorldPositionAfterMapGrowth){
        ObservedGrid observed = makeFreeObservedGrid(-3, 3, Point{0.5, -0.5});
        const OccupancyGrid old_grid = OccupancyGrid::fromObservedGrid(
            observed, Rectangle{0.1, 0.1});
        const Point old_center = old_grid.getSquareCentre({3, 3});

        observed.expandToInclude({-4, -4}, {3, 3});
        const OccupancyGrid new_grid = OccupancyGrid::fromObservedGrid(
            observed, Rectangle{0.1, 0.1});

        expectPointNear(old_grid.getSquareCentre({3, 3}), old_center);
        expectPointNear(new_grid.getSquareCentre({4, 4}), old_center);
        EXPECT_EQ(old_grid.getSquareId(old_center), (SquareId{3, 3}));
        EXPECT_EQ(new_grid.getSquareId(old_center), (SquareId{4, 4}));
    }

    TEST(OccupancyGridTests, RejectsInvalidObservedPlanningInputs){
        const ObservedGrid empty(1.0);
        const Rectangle robot_size{0.1, 0.1};
        EXPECT_THROW(OccupancyGrid::fromObservedGrid(empty, robot_size),
            std::invalid_argument);

        ObservedGrid observed(1.0);
        observed.setCellState({0, 0}, CellState::Free);
        const double nan = std::numeric_limits<double>::quiet_NaN();
        EXPECT_THROW(OccupancyGrid::fromObservedGrid(observed, Rectangle{0.0, 0.1}),
            std::invalid_argument);
        EXPECT_THROW(OccupancyGrid::fromObservedGrid(observed, Rectangle{0.1, nan}),
            std::invalid_argument);
        EXPECT_THROW(OccupancyGrid::fromObservedGrid(observed, robot_size, -0.1),
            std::invalid_argument);
        EXPECT_THROW(OccupancyGrid::fromObservedGrid(observed, robot_size, nan),
            std::invalid_argument);
    }
}//robot_simulation
