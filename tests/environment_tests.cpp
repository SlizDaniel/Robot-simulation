#include <gtest/gtest.h>
#include <robot_simulation/environment.hpp>
#include <robot_simulation/math_constants.hpp>
#include <robot_simulation/obstacle.hpp>
#include <robot_simulation/robot.hpp>
#include <robot_simulation/simulation.hpp>
#include <robot_simulation/types.hpp>
#include <limits>
#include <stdexcept>

namespace robot_simulation{
    TEST(EnvironmentTests, StoresConstructorSize){
        const Rectangle size {20.0, 30.0};

        const Environment environment(size);

        const Rectangle actual_size = environment.getEnvironmentSize();

        EXPECT_DOUBLE_EQ(actual_size.width, size.width);
        EXPECT_DOUBLE_EQ(actual_size.length, size.length);
    }

    TEST(EnvironmentTests, RejectsZeroWidth){
        const Rectangle size {0.0, 20.0};

        EXPECT_THROW(Environment{size}, std::invalid_argument);
    }

    TEST(EnvironmentTests, RejectsZeroLength){
        const Rectangle size {20.0, 0.0};

        EXPECT_THROW(Environment{size}, std::invalid_argument);
    }

    TEST(EnvironmentTests, RejectsNegativeWidth){
        const Rectangle size {-20.0, 30.0};

        EXPECT_THROW(Environment{size}, std::invalid_argument);
    }

    TEST(EnvironmentTests, RejectsNegativeLength){
        const Rectangle size {20.0, -30.0};

        EXPECT_THROW(Environment{size}, std::invalid_argument);
    }

    TEST(EnvironmentTests, RejectsNonFiniteSize){
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double infinity = std::numeric_limits<double>::infinity();

        EXPECT_THROW(Environment(Rectangle{nan, 20.0}), std::invalid_argument);
        EXPECT_THROW(Environment(Rectangle{20.0, infinity}), std::invalid_argument);
    }

    TEST(EnvironmentTests, RejectsInvalidGridSize){
        EXPECT_THROW(Environment(Rectangle{12.0, 12.0}, 0), std::invalid_argument);
        EXPECT_THROW(Environment(Rectangle{12.0, 12.0}, 5), std::invalid_argument);
    }

    TEST(EnvironmentTests, StartsWithNoObstacles){
        const Rectangle size {20.0, 30.0};

        const Environment environment(size);

        EXPECT_TRUE(environment.getObstacles().empty());
    }

    TEST(EnvironmentTests, ReportsRobotInsideWhenAllCornersAreWithinEnvironment){
        const Rectangle environment_size {10.0, 10.0};
        const Pose robot_pose {0.0, 0.0, 0.0};
        const Velocity velocity {0.0, 0.0};
        const Rectangle robot_size {2.0, 4.0};
        const Robot robot(robot_pose, velocity, robot_size);

        const Environment environment(environment_size);

        EXPECT_TRUE(environment.isRobotInside(robot));
    }

    TEST(EnvironmentTests, ReportsRobotOutsideWhenCornerExceedsHorizontalBoundary){
        const Rectangle environment_size {10.0, 10.0};
        const Pose robot_pose {3.1, 0.0, 0.0};
        const Velocity velocity {0.0, 0.0};
        const Rectangle robot_size {2.0, 4.0};
        const Robot robot(robot_pose, velocity, robot_size);

        const Environment environment(environment_size);

        EXPECT_FALSE(environment.isRobotInside(robot));
    }

    TEST(EnvironmentTests, ReportsRobotOutsideWhenCornerExceedsVerticalBoundary){
        const Rectangle environment_size {10.0, 10.0};
        const Pose robot_pose {0.0, 4.1, 0.0};
        const Velocity velocity {0.0, 0.0};
        const Rectangle robot_size {2.0, 4.0};
        const Robot robot(robot_pose, velocity, robot_size);

        const Environment environment(environment_size);

        EXPECT_FALSE(environment.isRobotInside(robot));
    }

    TEST(EnvironmentTests, ReportsRobotInsideWhenTouchingBoundary){
        const Rectangle environment_size {10.0, 10.0};
        const Pose robot_pose {3.0, 0.0, 0.0};
        const Velocity velocity {0.0, 0.0};
        const Rectangle robot_size {2.0, 4.0};
        const Robot robot(robot_pose, velocity, robot_size);

        const Environment environment(environment_size);

        EXPECT_TRUE(environment.isRobotInside(robot));
    }

    TEST(EnvironmentTests, ReportsRotatedRobotOutsideWhenCornerExceedsBoundary){
        const Rectangle environment_size {10.0, 10.0};
        const Pose robot_pose {3.5, 0.0, pi / 4.0};
        const Velocity velocity {0.0, 0.0};
        const Rectangle robot_size {2.0, 4.0};
        const Robot robot(robot_pose, velocity, robot_size);

        const Environment environment(environment_size);

        EXPECT_FALSE(environment.isRobotInside(robot));
    }

    TEST(EnvironmentTests, AddsObstacle){
        const Rectangle environment_size {20.0, 30.0};
        const Pose obstacle_pose {2.0, 3.0, 0.2};
        const Rectangle obstacle_size {4.0, 6.0};
        Obstacle obstacle(obstacle_pose, obstacle_size);

        Environment environment(environment_size);
        const ObstacleId id = environment.addObstacle(obstacle);

        const std::vector<Obstacle>& obstacles = environment.getObstacles();

        ASSERT_EQ(obstacles.size(), 1U);
        EXPECT_EQ(id, 0U);
        ASSERT_TRUE(obstacles[0].getObstacleId().has_value());
        EXPECT_EQ(*obstacles[0].getObstacleId(), id);
        EXPECT_FALSE(obstacle.getObstacleId().has_value());
        const Pose actual_pose = obstacles[0].get_obstacle_pose();
        const Rectangle actual_size = obstacles[0].get_obstacle_size();
        EXPECT_DOUBLE_EQ(actual_pose.x, obstacle_pose.x);
        EXPECT_DOUBLE_EQ(actual_pose.y, obstacle_pose.y);
        EXPECT_DOUBLE_EQ(actual_pose.theta, obstacle_pose.theta);
        EXPECT_DOUBLE_EQ(actual_size.width, obstacle_size.width);
        EXPECT_DOUBLE_EQ(actual_size.length, obstacle_size.length);
    }

    TEST(EnvironmentTests, PreservesObstacleInsertionOrder){
        const Rectangle environment_size {20.0, 30.0};
        Obstacle first_obstacle(Pose{1.0, 2.0, 0.0}, Rectangle{2.0, 4.0});
        Obstacle second_obstacle(Pose{5.0, 6.0, pi / 2.0}, Rectangle{3.0, 5.0});

        Environment environment(environment_size);
        const ObstacleId first_id = environment.addObstacle(first_obstacle);
        const ObstacleId second_id = environment.addObstacle(second_obstacle);

        const std::vector<Obstacle>& obstacles = environment.getObstacles();

        ASSERT_EQ(obstacles.size(), 2U);
        EXPECT_EQ(first_id, 0U);
        EXPECT_EQ(second_id, 1U);
        ASSERT_TRUE(obstacles[0].getObstacleId().has_value());
        ASSERT_TRUE(obstacles[1].getObstacleId().has_value());
        EXPECT_EQ(*obstacles[0].getObstacleId(), first_id);
        EXPECT_EQ(*obstacles[1].getObstacleId(), second_id);
        EXPECT_DOUBLE_EQ(obstacles[0].get_obstacle_pose().x, 1.0);
        EXPECT_DOUBLE_EQ(obstacles[0].get_obstacle_pose().y, 2.0);
        EXPECT_DOUBLE_EQ(obstacles[1].get_obstacle_pose().x, 5.0);
        EXPECT_DOUBLE_EQ(obstacles[1].get_obstacle_pose().y, 6.0);
    }

    TEST(EnvironmentTests, AssignsDistinctIdsToIdenticalObstaclesInEachEnvironment){
        const Obstacle obstacle(Pose{1.0, 2.0, 0.0}, Rectangle{2.0, 4.0});
        Environment first_environment(Rectangle{20.0, 30.0});
        Environment second_environment(Rectangle{20.0, 30.0});

        const ObstacleId first_id = first_environment.addObstacle(obstacle);
        const ObstacleId second_id = first_environment.addObstacle(obstacle);
        const ObstacleId other_environment_id = second_environment.addObstacle(
            first_environment.getObstacles().at(second_id));

        EXPECT_EQ(first_id, 0U);
        EXPECT_EQ(second_id, 1U);
        EXPECT_EQ(other_environment_id, 0U);
        EXPECT_EQ(first_environment.getObstacles().at(first_id).getObstacleId(), first_id);
        EXPECT_EQ(first_environment.getObstacles().at(second_id).getObstacleId(), second_id);
        EXPECT_EQ(second_environment.getObstacles().at(other_environment_id).getObstacleId(),
            other_environment_id);
    }

    TEST(EnvironmentTests, DoesNotCollideWhenThereAreNoObstacles){
        const Rectangle environment_size {20.0, 30.0};
        const Pose robot_pose {0.0, 0.0, 0.0};
        const Velocity velocity {0.0, 0.0};
        const Rectangle robot_size {2.0, 4.0};
        Robot robot(robot_pose, velocity, robot_size);

        const Environment environment(environment_size);

        EXPECT_FALSE(environment.collides(robot));
    }

    TEST(EnvironmentTests, DoesNotCollideWithSeparatedObstacle){
        const Rectangle environment_size {20.0, 30.0};
        const Pose robot_pose {0.0, 0.0, 0.0};
        const Velocity velocity {0.0, 0.0};
        const Rectangle robot_size {2.0, 4.0};
        const Pose obstacle_pose {10.0, 0.0, 0.0};
        const Rectangle obstacle_size {2.0, 4.0};
        Robot robot(robot_pose, velocity, robot_size);
        Obstacle obstacle(obstacle_pose, obstacle_size);

        Environment environment(environment_size);
        environment.addObstacle(obstacle);

        EXPECT_FALSE(environment.collides(robot));
    }

    TEST(EnvironmentTests, CollidesWithOverlappingAxisAlignedObstacle){
        const Rectangle environment_size {20.0, 30.0};
        const Pose robot_pose {0.0, 0.0, 0.0};
        const Velocity velocity {0.0, 0.0};
        const Rectangle robot_size {2.0, 4.0};
        const Pose obstacle_pose {3.0, 0.0, 0.0};
        const Rectangle obstacle_size {2.0, 4.0};
        Robot robot(robot_pose, velocity, robot_size);
        Obstacle obstacle(obstacle_pose, obstacle_size);

        Environment environment(environment_size);
        environment.addObstacle(obstacle);

        EXPECT_TRUE(environment.collides(robot));
    }

    TEST(EnvironmentTests, TreatsTouchingRectanglesAsCollision){
        const Rectangle environment_size {20.0, 30.0};
        const Pose robot_pose {0.0, 0.0, 0.0};
        const Velocity velocity {0.0, 0.0};
        const Rectangle robot_size {2.0, 4.0};
        const Pose obstacle_pose {4.0, 0.0, 0.0};
        const Rectangle obstacle_size {2.0, 4.0};
        Robot robot(robot_pose, velocity, robot_size);
        Obstacle obstacle(obstacle_pose, obstacle_size);

        Environment environment(environment_size);
        environment.addObstacle(obstacle);
        Simulation simulation(0.5, robot, environment);

        EXPECT_TRUE(environment.collides(robot));
    }

    TEST(EnvironmentTests, CollidesWithOneOfMultipleObstacles){
        const Rectangle environment_size {20.0, 30.0};
        const Pose robot_pose {0.0, 0.0, 0.0};
        const Velocity velocity {0.0, 0.0};
        const Rectangle robot_size {2.0, 4.0};
        Obstacle separated_obstacle(Pose{10.0, 0.0, 0.0}, Rectangle{2.0, 4.0});
        Obstacle colliding_obstacle(Pose{3.0, 0.0, 0.0}, Rectangle{2.0, 4.0});
        Robot robot(robot_pose, velocity, robot_size);

        Environment environment(environment_size);
        environment.addObstacle(separated_obstacle);
        environment.addObstacle(colliding_obstacle);
        Simulation simulation(0.5, robot, environment);

        EXPECT_TRUE(environment.collides(robot));
    }

    TEST(EnvironmentTests, CollidesWithRotatedRectangles){
        const Rectangle environment_size {20.0, 30.0};
        const Pose robot_pose {0.0, 0.0, pi / 6.0};
        const Velocity velocity {0.0, 0.0};
        const Rectangle robot_size {2.0, 4.0};
        const Pose obstacle_pose {0.5, 0.2, -pi / 4.0};
        const Rectangle obstacle_size {2.0, 4.0};
        Robot robot(robot_pose, velocity, robot_size);
        Obstacle obstacle(obstacle_pose, obstacle_size);

        Environment environment(environment_size);
        environment.addObstacle(obstacle);
        Simulation simulation(0.5, robot, environment);

        EXPECT_TRUE(environment.collides(robot));
    }

    TEST(EnvironmentTests, DoesNotCollideForRotatedRectanglesWithOverlappingAABBs){
        const Rectangle environment_size {20.0, 30.0};
        const Pose robot_pose {5.0, 5.0, pi / 6.0};
        const Velocity velocity {0.0, 0.0};
        const Rectangle robot_size {0.5, 4.0};
        const Pose obstacle_pose {4.7, 5.5196152422706632, pi / 6.0};
        const Rectangle obstacle_size {0.5, 4.0};
        Robot robot(robot_pose, velocity, robot_size);
        Obstacle obstacle(obstacle_pose, obstacle_size);

        Environment environment(environment_size);
        environment.addObstacle(obstacle);
        Simulation simulation(0.5, robot, environment);

        EXPECT_FALSE(environment.collides(robot));
    }

    TEST(EnvironmentTests, FindsLongObstacleAcrossGridSquares){
        Robot robot(Pose{3.5, 0.0, 0.0}, Velocity{}, Rectangle{1.0, 1.0});
        Environment environment(Rectangle{12.0, 12.0}, 2);
        environment.addObstacle(Obstacle(Pose{0.0, 0.0, 0.0}, Rectangle{1.0, 8.0}));
        Simulation simulation(0.5, robot, environment);

        EXPECT_TRUE(environment.collides(robot));
    }

    TEST(EnvironmentTests, ChecksEveryObstacleInTheSameGridSquare){
        Robot robot(Pose{1.5, 1.0, 0.0}, Velocity{}, Rectangle{0.5, 0.5});
        Environment environment(Rectangle{12.0, 12.0}, 4);
        environment.addObstacle(Obstacle(Pose{-0.5, 1.0, 0.0}, Rectangle{0.5, 0.5}));
        environment.addObstacle(Obstacle(Pose{1.5, 1.0, 0.0}, Rectangle{0.5, 0.5}));
        Simulation simulation(0.5, robot, environment);

        EXPECT_TRUE(environment.collides(robot));
    }

    TEST(EnvironmentTests, FindsObstacleTouchingGridLineAndEnvironmentEdge){
        Robot robot(Pose{0.5, 4.5, 0.0}, Velocity{}, Rectangle{1.0, 1.0});
        Environment environment(Rectangle{12.0, 12.0}, 2);
        environment.addObstacle(Obstacle(Pose{-0.5, 6.0, 0.0}, Rectangle{2.0, 1.0}));
        Simulation simulation(0.5, robot, environment);

        EXPECT_TRUE(environment.collides(robot));
    }

    TEST(EnvironmentTests, ChecksNewObstacleAfterGridWasBuilt){
        Robot robot(Pose{0.0, 0.0, 0.0}, Velocity{}, Rectangle{1.0, 1.0});
        Environment environment(Rectangle{12.0, 12.0}, 2);
        Simulation simulation(0.5, robot, environment);
        ASSERT_FALSE(environment.collides(robot));

        environment.addObstacle(Obstacle(Pose{0.0, 0.0, 0.0}, Rectangle{1.0, 1.0}));

        EXPECT_TRUE(environment.collides(robot));
    }

}
