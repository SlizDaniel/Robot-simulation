#include <gtest/gtest.h>
#include <robot_simulation/occupancy_mapper.hpp>
#include <robot_simulation/math_constants.hpp>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace robot_simulation{
    namespace{
        constexpr double cone = pi / 12.0;

        MappingMeasurement hitAt(Pose pose, double distance){
            return {pose, 0.02, 4.0, distance, MeasurementStatus::Hit, 1, cone};
        }

        MappingMeasurement noHit(Pose pose){
            return {pose, 0.02, 4.0, 0.0, MeasurementStatus::NoHit, 1, cone};
        }
    }

    TEST(OccupancyMapperTests, HitClearsTheConeAndMarksTheArc){
        ObservedGrid grid(0.1);
        const OccupancyMapper mapper;

        mapper.integrate(grid, hitAt({0.05, 0.05, 0.0}, 3.0));

        EXPECT_EQ(grid.getCellState({10, 0}), CellState::Free);
        EXPECT_EQ(grid.getCellState({20, 2}), CellState::Free);
        EXPECT_EQ(grid.getCellState({30, 0}), CellState::Occupied);
        EXPECT_EQ(grid.getCellState({30, 3}), CellState::Occupied);
        EXPECT_EQ(grid.getCellState({30, -3}), CellState::Occupied);
        EXPECT_EQ(grid.getCellState({32, 0}), CellState::Unknown);
        EXPECT_EQ(grid.getCellState({20, 6}), CellState::Unknown);
        EXPECT_EQ(grid.getCellState({-2, 0}), CellState::Unknown);
    }

    TEST(OccupancyMapperTests, NoHitClearsTheConeUpToMaximumRange){
        ObservedGrid grid(0.1);
        const OccupancyMapper mapper;

        mapper.integrate(grid, noHit({0.05, 0.05, 0.0}));

        EXPECT_EQ(grid.getCellState({10, 0}), CellState::Free);
        EXPECT_EQ(grid.getCellState({39, 0}), CellState::Free);
        EXPECT_EQ(grid.getCellState({30, 3}), CellState::Free);
        EXPECT_EQ(grid.getCellState({42, 0}), CellState::Unknown);
    }

    TEST(OccupancyMapperTests, BlindZoneStaysUnknown){
        ObservedGrid grid(0.1);
        const OccupancyMapper mapper;

        mapper.integrate(grid, {{0.05, 0.05, 0.0}, 1.0, 4.0, 2.0,
            MeasurementStatus::Hit, 1, cone});

        EXPECT_EQ(grid.getCellState({5, 0}), CellState::Unknown);
        EXPECT_EQ(grid.getCellState({15, 0}), CellState::Free);
        EXPECT_EQ(grid.getCellState({20, 0}), CellState::Occupied);
    }

    TEST(OccupancyMapperTests, ConeIsContinuousNearTheSensorAndInEveryDirection){
        const OccupancyMapper mapper;
        for (const double theta : {0.0, pi / 2.0, pi, -pi / 2.0, pi / 4.0, 2.0, -2.5}){
            ObservedGrid grid(0.1);
            const Pose pose{0.05, 0.05, theta};
            mapper.integrate(grid, hitAt(pose, 2.0));

            for (double range = 0.1; range < 1.8; range += 0.05){
                const GridCell cell = grid.getCellId({pose.x + range * std::cos(theta),
                    pose.y + range * std::sin(theta)});
                EXPECT_EQ(grid.getCellState(cell), CellState::Free)
                    << "theta " << theta << " range " << range;
            }
            EXPECT_EQ(grid.getCellState(grid.getCellId({pose.x + 2.0 * std::cos(theta),
                pose.y + 2.0 * std::sin(theta)})), CellState::Occupied) << "theta " << theta;
        }
    }

    TEST(OccupancyMapperTests, ReadingsThatSeeThroughAGuessClearIt){
        ObservedGrid grid(0.1);
        const OccupancyMapper mapper;
        mapper.integrate(grid, hitAt({0.05, 0.05, 0.0}, 2.0));
        ASSERT_EQ(grid.getCellState({20, 2}), CellState::Occupied);

        for (int reading = 0; reading < 3; ++reading){
            mapper.integrate(grid, noHit({0.05, 0.05, 0.1}));
        }

        EXPECT_EQ(grid.getCellState({20, 2}), CellState::Free);
    }

    TEST(OccupancyMapperTests, RepeatedReadingsDoNotChangeRevision){
        ObservedGrid grid(0.1);
        const OccupancyMapper mapper;
        mapper.integrate(grid, hitAt({0.05, 0.05, 0.0}, 2.0));
        const std::size_t revision = grid.getRevision();

        for (int reading = 0; reading < 20; ++reading){
            mapper.integrate(grid, hitAt({0.05, 0.05, 0.0}, 2.0));
        }

        EXPECT_EQ(grid.getRevision(), revision);
    }

    TEST(OccupancyMapperTests, OneEchoDoesNotOverrideTheGroundUnderTheRobot){
        ObservedGrid grid(0.1);
        const OccupancyMapper mapper;
        mapper.seedKnownSafeFootprint(grid, Pose{}, Rectangle{1.0, 1.0});

        mapper.integrate(grid, hitAt({0.05, 0.05, 0.0}, 0.3));

        EXPECT_EQ(grid.getCellState({3, 0}), CellState::Free);
    }

    TEST(OccupancyMapperTests, InvalidAndRejectedReadingsLeaveMapUnchanged){
        ObservedGrid grid(1.0, Point{}, 4);
        grid.setCellState({0, 0}, CellState::Occupied);
        const std::size_t revision = grid.getRevision();
        const OccupancyMapper mapper;
        const double nan = std::numeric_limits<double>::quiet_NaN();

        mapper.integrate(grid, {Pose{nan, 0.0, 0.0}, 0.0, 5.0, nan,
            MeasurementStatus::Invalid, 1, cone});
        EXPECT_THROW(mapper.integrate(grid, {Pose{0.5, 0.5, 0.0}, 0.0, 5.0, nan,
            MeasurementStatus::Hit, 2, cone}), std::invalid_argument);
        EXPECT_THROW(mapper.integrate(grid, {Pose{0.5, 0.5, 0.0}, 0.0, 5.0, 1.0,
            MeasurementStatus::Hit, 3, 0.0}), std::invalid_argument);
        EXPECT_THROW(mapper.integrate(grid, {Pose{0.5, 0.5, 0.0}, 0.0, 5.0, 1.0,
            MeasurementStatus::Hit, 3, 2.0 * pi}), std::invalid_argument);
        EXPECT_THROW(mapper.integrate(grid, {Pose{0.5, 0.5, 0.0}, 0.0, 5.0, 1.0,
            MeasurementStatus::Hit, 3, nan}), std::invalid_argument);
        EXPECT_THROW(mapper.integrate(grid, {Pose{0.5, 0.5, 0.0}, 0.0, 5.0, 0.0,
            MeasurementStatus::NoHit, 4, cone}), std::length_error);

        EXPECT_EQ(grid.getMinimumCell(), (GridCell{0, 0}));
        EXPECT_EQ(grid.getColumnCount(), 1U);
        EXPECT_EQ(grid.getCellState({0, 0}), CellState::Occupied);
        EXPECT_EQ(grid.getRevision(), revision);
    }

    TEST(OccupancyMapperTests, SeedsOnlyCellsContainedByTheKnownSafeRobotFootprint){
        ObservedGrid grid(0.5, Point{-0.25, -0.25});
        const OccupancyMapper mapper;
        mapper.seedKnownSafeFootprint(grid, Pose{}, Rectangle{2.0, 2.0});

        EXPECT_EQ(grid.getCellState({0, 0}), CellState::Free);
        EXPECT_EQ(grid.getCellState({1, 1}), CellState::Free);
        EXPECT_EQ(grid.getCellState({3, 0}), CellState::Unknown);

        ObservedGrid rotated(0.5, Point{-0.25, -0.25});
        mapper.seedKnownSafeFootprint(rotated, Pose{0.0, 0.0, pi / 4.0},
            Rectangle{2.0, 2.0});
        EXPECT_EQ(rotated.getCellState({0, 0}), CellState::Free);
        EXPECT_EQ(rotated.getCellState({2, 2}), CellState::Unknown);

        ObservedGrid occupied(0.5, Point{-0.25, -0.25});
        occupied.setCellState({0, 0}, CellState::Occupied);
        mapper.seedKnownSafeFootprint(occupied, Pose{}, Rectangle{2.0, 2.0});
        EXPECT_EQ(occupied.getCellState({0, 0}), CellState::Occupied);
        EXPECT_EQ(occupied.getCellState({1, 1}), CellState::Free);
    }
}
