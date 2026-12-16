#include <gtest/gtest.h>
#include <robot_simulation/path_planner.hpp>
#include <robot_simulation/obstacle.hpp>
#include <robot_simulation/observed_grid.hpp>
#include <cmath>

namespace robot_simulation{
    TEST(PathPlannerTests, FindsShortestStraightPath){
        const Environment environment(Rectangle{20.0, 20.0});
        const Robot robot(Pose{}, Velocity{}, Rectangle{0.2, 0.2});
        const OccupancyGrid grid(environment, robot, 20);

        const auto path = planPath(grid, {4, 10}, {8, 10});
        ASSERT_EQ(path.size(), 5U);
        for (std::size_t i = 0; i < path.size(); ++i){
            EXPECT_EQ(path[i], (SquareId{4 + i, 10}));
        }
        EXPECT_EQ(planPath(grid, {4, 10}, {4, 10}), (std::vector<SquareId>{{4, 10}}));
    }

    TEST(PathPlannerTests, PlansAcrossRectangularSceneWithPartialLastRow){
        const Environment environment(Rectangle{10.0, 12.0});
        const Robot robot(Pose{}, Velocity{}, Rectangle{0.2, 0.2});
        const OccupancyGrid grid(environment, robot, 20);

        const auto path = planPath(grid, {3, 8}, {16, 8});
        ASSERT_EQ(path.size(), 14U);
        for (std::size_t i = 0; i < path.size(); ++i){
            EXPECT_EQ(path[i], (SquareId{3 + i, 8}));
        }
    }

    TEST(PathPlannerTests, DetoursAroundObstacleUsingFreeAdjacentCells){
        Environment environment(Rectangle{20.0, 20.0});
        environment.addObstacle(Obstacle(Pose{0.0, 0.0, 0.0}, Rectangle{1.0, 1.0}));
        const Robot robot(Pose{}, Velocity{}, Rectangle{0.2, 0.2});
        const OccupancyGrid grid(environment, robot, 20);

        const auto path = planPath(grid, {6, 10}, {14, 10});
        ASSERT_GT(path.size(), 9U);
        EXPECT_EQ(path.front(), (SquareId{6, 10}));
        EXPECT_EQ(path.back(), (SquareId{14, 10}));
        for (std::size_t i = 0; i < path.size(); ++i){
            EXPECT_FALSE(grid.isOccupied(path[i]));
            if (i > 0){
                const auto dx = static_cast<int>(path[i].first) - static_cast<int>(path[i - 1].first);
                const auto dy = static_cast<int>(path[i].second) - static_cast<int>(path[i - 1].second);
                EXPECT_EQ(std::abs(dx) + std::abs(dy), 1);
            }
        }
    }

    TEST(PathPlannerTests, ReportsBlockedEndpointsAndDisconnectedAreas){
        Environment environment(Rectangle{20.0, 20.0});
        environment.addObstacle(Obstacle(Pose{0.0, 0.0, 0.0}, Rectangle{20.0, 1.0}));
        const Robot robot(Pose{}, Velocity{}, Rectangle{0.2, 0.2});
        const OccupancyGrid grid(environment, robot, 20);

        EXPECT_TRUE(planPath(grid, {4, 10}, {15, 10}).empty());
        EXPECT_THROW(planPath(grid, {10, 10}, {15, 10}), std::invalid_argument);
        EXPECT_THROW(planPath(grid, {20, 10}, {15, 10}), std::out_of_range);
    }

    TEST(PathPlannerTests, PlansOnObservedSnapshotAndRejectsUnsafeCells){
        ObservedGrid observed(1.0);
        observed.expandToInclude({-4, -4}, {4, 4});
        for (int row = -4; row <= 4; ++row){
            for (int column = -4; column <= 4; ++column){
                observed.setCellState({column, row}, CellState::Free);
            }
        }
        observed.setCellState({0, 0}, CellState::Occupied);

        const Rectangle robot_size{0.1, 0.1};
        const OccupancyGrid grid = OccupancyGrid::fromObservedGrid(observed, robot_size);
        const SquareId start = grid.getSquareId(observed.getCellCentre({-2, 0}));
        const SquareId goal = grid.getSquareId(observed.getCellCentre({2, 0}));
        const std::vector<SquareId> path = planPath(grid, start, goal);

        ASSERT_GT(path.size(), 5U);
        EXPECT_EQ(path.front(), start);
        EXPECT_EQ(path.back(), goal);
        for (std::size_t i = 0; i < path.size(); ++i){
            EXPECT_FALSE(grid.isOccupied(path[i]));
            if (i > 0){
                const int dx = static_cast<int>(path[i].first) -
                    static_cast<int>(path[i - 1].first);
                const int dy = static_cast<int>(path[i].second) -
                    static_cast<int>(path[i - 1].second);
                EXPECT_EQ(std::abs(dx) + std::abs(dy), 1);
            }
        }
        EXPECT_EQ(planPath(grid, start, start), (std::vector<SquareId>{start}));
        EXPECT_THROW(planPath(grid, start, {4, 4}), std::invalid_argument);
        EXPECT_THROW(planPath(grid, {9, 4}, goal), std::out_of_range);

        for (int row = -4; row <= 4; ++row){
            observed.setCellState({0, row}, CellState::Unknown);
        }
        const OccupancyGrid disconnected = OccupancyGrid::fromObservedGrid(
            observed, robot_size);
        EXPECT_TRUE(planPath(disconnected, start, goal).empty());
    }
}
