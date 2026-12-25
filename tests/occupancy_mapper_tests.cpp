#include <gtest/gtest.h>
#include <robot_simulation/occupancy_mapper.hpp>
#include <robot_simulation/math_constants.hpp>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace robot_simulation{
    TEST(OccupancyMapperTests, HitMarksFreeCellsAndOccupiedEndpoint){
        ObservedGrid grid(1.0);
        const OccupancyMapper mapper;
        const MappingMeasurement measurement{
            Pose{0.5, 0.5, 0.0}, 0.0, 5.0, 3.0, MeasurementStatus::Hit, 7
        };

        mapper.integrate(grid, measurement);

        EXPECT_EQ(grid.getCellState({0, 0}), CellState::Free);
        EXPECT_EQ(grid.getCellState({1, 0}), CellState::Free);
        EXPECT_EQ(grid.getCellState({2, 0}), CellState::Free);
        EXPECT_EQ(grid.getCellState({3, 0}), CellState::Occupied);
        EXPECT_EQ(grid.getCellState({4, 0}), CellState::Unknown);
        EXPECT_EQ(grid.getColumnCount(), 4U);
        EXPECT_EQ(grid.getRowCount(), 1U);
    }

    TEST(OccupancyMapperTests, NoHitStopsAtMaximumRangeWithoutAddingAnObstacle){
        ObservedGrid grid(1.0);
        const OccupancyMapper mapper;
        const MappingMeasurement measurement{
            Pose{0.5, 0.5, 0.0}, 0.0, 3.5, 0.0, MeasurementStatus::NoHit, 1
        };

        mapper.integrate(grid, measurement);

        for (int column = 0; column <= 3; ++column){
            EXPECT_EQ(grid.getCellState({column, 0}), CellState::Free);
        }
        EXPECT_EQ(grid.getCellState({4, 0}), CellState::Unknown);
    }

    TEST(OccupancyMapperTests, BlindZoneStaysUnknownAndRangeLimitsAreInclusive){
        ObservedGrid grid(1.0);
        const OccupancyMapper mapper;
        mapper.integrate(grid, {
            Pose{0.5, 0.5, 0.0}, 1.0, 3.0, 1.0, MeasurementStatus::Hit, 1
        });

        EXPECT_EQ(grid.getCellState({0, 0}), CellState::Unknown);
        EXPECT_EQ(grid.getCellState({1, 0}), CellState::Occupied);

        mapper.integrate(grid, {
            Pose{0.5, 1.5, 0.0}, 1.0, 3.0, 3.0, MeasurementStatus::Hit, 2
        });

        EXPECT_EQ(grid.getCellState({0, 1}), CellState::Unknown);
        EXPECT_EQ(grid.getCellState({1, 1}), CellState::Free);
        EXPECT_EQ(grid.getCellState({2, 1}), CellState::Free);
        EXPECT_EQ(grid.getCellState({3, 1}), CellState::Occupied);
    }

    TEST(OccupancyMapperTests, HitOnBoundaryKeepsSurfaceCellOccupied){
        ObservedGrid grid(1.0);
        const OccupancyMapper mapper;
        mapper.integrate(grid, {
            Pose{0.5, 0.5, 0.0}, 0.0, 2.0, 0.5, MeasurementStatus::Hit, 1
        });

        EXPECT_EQ(grid.getCellState({0, 0}), CellState::Free);
        EXPECT_EQ(grid.getCellState({1, 0}), CellState::Occupied);

        ObservedGrid reverse_grid(1.0);
        mapper.integrate(reverse_grid, {
            Pose{2.5, 0.5, pi}, 0.0, 2.0, 0.5, MeasurementStatus::Hit, 1
        });

        EXPECT_EQ(reverse_grid.getCellState({2, 0}), CellState::Occupied);
        EXPECT_EQ(reverse_grid.getCellState({1, 0}), CellState::Unknown);
    }

    TEST(OccupancyMapperTests, DiagonalRaySkipsCellsOnlyTouchedAtCorners){
        ObservedGrid grid(1.0);
        const OccupancyMapper mapper;
        mapper.integrate(grid, {
            Pose{0.5, 0.5, pi / 4.0}, 0.0, 4.0, 2.0 * std::sqrt(2.0),
            MeasurementStatus::Hit, 1
        });

        EXPECT_EQ(grid.getCellState({0, 0}), CellState::Free);
        EXPECT_EQ(grid.getCellState({1, 1}), CellState::Free);
        EXPECT_EQ(grid.getCellState({2, 2}), CellState::Occupied);
        EXPECT_EQ(grid.getCellState({1, 0}), CellState::Unknown);
        EXPECT_EQ(grid.getCellState({0, 1}), CellState::Unknown);
    }

    TEST(OccupancyMapperTests, NearAxisBeamOnGridLineStaysInEndpointColumn){
        ObservedGrid grid(0.05);
        const OccupancyMapper mapper;
        ASSERT_NO_THROW(mapper.integrate(grid, {
            Pose{2.0, 3.0, pi / 2.0}, 0.0, 20.0, 2.0, MeasurementStatus::Hit, 1
        }));

        const GridCell endpoint = grid.getCellId({2.0, 5.0});
        EXPECT_EQ(grid.getCellState(endpoint), CellState::Occupied);
        EXPECT_EQ(grid.getCellState({endpoint.column, endpoint.row - 1}),
            CellState::Free);
        EXPECT_EQ(grid.getColumnCount(), 1U);
    }

    TEST(OccupancyMapperTests, NearAxisBeamOnGridLineStaysInEndpointRow){
        ObservedGrid grid(0.5);
        const OccupancyMapper mapper;
        ASSERT_NO_THROW(mapper.integrate(grid, {
            Pose{4.0, 8.0, -pi}, 0.0, 20.0, 2.0, MeasurementStatus::Hit, 1
        }));

        for (int column = 5; column <= 7; ++column){
            EXPECT_EQ(grid.getCellState({column, 16}), CellState::Free);
        }
        EXPECT_EQ(grid.getCellState({4, 16}), CellState::Occupied);
        EXPECT_EQ(grid.getRowCount(), 1U);
    }

    TEST(OccupancyMapperTests, DiagonalBeamEndingOnGridCornerStaysWithinEndpoint){
        const OccupancyMapper mapper;
        const Pose pose{2.0, 2.0, std::atan2(-2.0, -2.0)};
        const double distance = std::hypot(2.0, 2.0);

        ObservedGrid hit_grid(1.0);
        ASSERT_NO_THROW(mapper.integrate(hit_grid, {
            pose, 0.0, 20.0, distance, MeasurementStatus::Hit, 1
        }));
        EXPECT_EQ(hit_grid.getCellState({1, 1}), CellState::Free);
        int occupied_at_corner = 0;
        for (const GridCell cell : {GridCell{-1, -1}, GridCell{0, -1},
            GridCell{-1, 0}, GridCell{0, 0}}){
            if (hit_grid.getCellState(cell) == CellState::Occupied){
                ++occupied_at_corner;
            }
        }
        EXPECT_EQ(occupied_at_corner, 1);

        ObservedGrid no_hit_grid(1.0);
        ASSERT_NO_THROW(mapper.integrate(no_hit_grid, {
            pose, 0.0, distance, 0.0, MeasurementStatus::NoHit, 2
        }));
        EXPECT_EQ(no_hit_grid.getCellState({1, 1}), CellState::Free);
        EXPECT_EQ(no_hit_grid.getCellState({0, 0}), CellState::Free);
    }

    TEST(OccupancyMapperTests, BeamsBetweenGridLinePointsStayWithinEndpoint){
        const OccupancyMapper mapper;
        for (const double resolution : {0.05, 0.1, 0.5, 1.0}){
            for (int start_x = -3; start_x <= 3; ++start_x){
                for (int start_y = -3; start_y <= 3; ++start_y){
                    for (int end_x = -3; end_x <= 3; ++end_x){
                        for (int end_y = -3; end_y <= 3; ++end_y){
                            const double dx = (end_x - start_x) * resolution;
                            const double dy = (end_y - start_y) * resolution;
                            const Pose pose{start_x * resolution,
                                start_y * resolution, std::atan2(dy, dx)};
                            ObservedGrid grid(resolution);
                            ASSERT_NO_THROW(mapper.integrate(grid, {
                                pose, 0.0, 20.0, std::hypot(dx, dy),
                                MeasurementStatus::Hit, 1
                            })) << "resolution " << resolution
                                << ", from (" << start_x << ", " << start_y
                                << ") to (" << end_x << ", " << end_y << ")";
                        }
                    }
                }
            }
        }
    }

    TEST(OccupancyMapperTests, RotatedReadingsGrowMapIntoNegativeCoordinates){
        ObservedGrid grid(1.0, Point{0.25, -0.25});
        const OccupancyMapper mapper;
        mapper.integrate(grid, {
            Pose{1.75, 1.25, -pi / 2.0}, 0.0, 4.0, 2.0,
            MeasurementStatus::Hit, 4
        });

        EXPECT_EQ(grid.getCellState({1, 1}), CellState::Free);
        EXPECT_EQ(grid.getCellState({1, 0}), CellState::Free);
        EXPECT_EQ(grid.getCellState({1, -1}), CellState::Occupied);
        EXPECT_EQ(grid.getMinimumCell(), (GridCell{1, -1}));
    }

    TEST(OccupancyMapperTests, AnotherViewpointRevealsSpaceBehindAnEarlierHit){
        ObservedGrid grid(1.0);
        const OccupancyMapper mapper;
        mapper.integrate(grid, {
            Pose{0.5, 0.5, 0.0}, 0.0, 5.0, 2.0, MeasurementStatus::Hit, 1
        });
        EXPECT_EQ(grid.getCellState({4, 0}), CellState::Unknown);

        mapper.integrate(grid, {
            Pose{5.5, 0.5, pi}, 0.0, 1.0, 0.0, MeasurementStatus::NoHit, 2
        });

        EXPECT_EQ(grid.getCellState({4, 0}), CellState::Free);
        EXPECT_EQ(grid.getCellState({5, 0}), CellState::Free);
        EXPECT_EQ(grid.getCellState({2, 0}), CellState::Occupied);
    }

    TEST(OccupancyMapperTests, OccupiedEvidenceWinsAndRepeatedReadingsDoNotChangeRevision){
        ObservedGrid grid(1.0);
        const OccupancyMapper mapper;
        mapper.integrate(grid, {
            Pose{0.5, 0.5, 0.0}, 0.0, 4.0, 2.0, MeasurementStatus::Hit, 1
        });
        const MappingMeasurement no_hit{
            Pose{0.5, 0.5, 0.0}, 0.0, 4.0, 0.0, MeasurementStatus::NoHit, 2
        };
        mapper.integrate(grid, no_hit);
        const std::size_t revision = grid.getRevision();
        mapper.integrate(grid, no_hit);

        EXPECT_EQ(grid.getCellState({2, 0}), CellState::Occupied);
        EXPECT_EQ(grid.getCellState({3, 0}), CellState::Free);
        EXPECT_EQ(grid.getRevision(), revision);
    }

    TEST(OccupancyMapperTests, InvalidAndRejectedReadingsLeaveMapUnchanged){
        ObservedGrid grid(1.0, Point{}, 4);
        grid.setCellState({0, 0}, CellState::Occupied);
        const std::size_t revision = grid.getRevision();
        const OccupancyMapper mapper;
        const double nan = std::numeric_limits<double>::quiet_NaN();

        mapper.integrate(grid, {
            Pose{nan, 0.0, 0.0}, 0.0, 5.0, nan,
            MeasurementStatus::Invalid, 1
        });
        EXPECT_THROW(mapper.integrate(grid, {
            Pose{0.5, 0.5, 0.0}, 0.0, 5.0, nan,
            MeasurementStatus::Hit, 2
        }), std::invalid_argument);
        EXPECT_THROW(mapper.integrate(grid, {
            Pose{0.5, 0.5, 0.0}, 0.0, 5.0, 0.0,
            MeasurementStatus::NoHit, 3
        }), std::length_error);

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
