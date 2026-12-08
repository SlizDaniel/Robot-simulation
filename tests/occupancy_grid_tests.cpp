#include <gtest/gtest.h>
#include <robot_simulation/occupancy_grid.hpp>
#include <robot_simulation/math_constants.hpp>
#include <robot_simulation/obstacle.hpp>
#include <robot_simulation/robot.hpp>
#include "helpers.hpp"
#include <stdexcept>

namespace robot_simulation{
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
}//robot_simulation
