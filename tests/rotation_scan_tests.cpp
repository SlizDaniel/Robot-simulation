#include <gtest/gtest.h>
#include <robot_simulation/rotation_scan.hpp>
#include <robot_simulation/math_constants.hpp>
#include <limits>
#include <stdexcept>
#include <vector>
#include "helpers.hpp"

namespace robot_simulation{
    TEST(RotationScanTests, TurnsExactlyOnceWithAnUnevenTimeStep){
        RotationScan scan(pi / 2.0, 1.0, 0.3);
        EXPECT_EQ(scan.getSampleCount(), 4U);
        EXPECT_NEAR(scan.getSampleSpacing(), pi / 2.0, tolerance);
        EXPECT_FALSE(scan.isComplete());

        double turned = 0.0;
        int steps = 0;
        std::vector<int> sample_steps;
        while (!scan.isComplete()){
            ASSERT_LT(steps, 100);
            turned += scan.nextAngularVelocity() * 0.3;
            ++steps;
            if (scan.advance()){
                sample_steps.push_back(steps);
            }
        }

        EXPECT_EQ(steps, 24);
        EXPECT_EQ(sample_steps, (std::vector<int>{6, 12, 18}));
        EXPECT_NEAR(turned, 2.0 * pi, tolerance);
        EXPECT_DOUBLE_EQ(scan.nextAngularVelocity(), 0.0);
        EXPECT_FALSE(scan.advance());
    }

    TEST(RotationScanTests, RoundsTheSampleCountUp){
        const RotationScan scan(1.0, 1.0, 0.1);

        EXPECT_EQ(scan.getSampleCount(), 7U);
        EXPECT_NEAR(scan.getSampleSpacing(), 2.0 * pi / 7.0, tolerance);
    }

    TEST(RotationScanTests, ClampsTheSpeedToTheNextSample){
        RotationScan scan(pi / 2.0, 2.0 * pi, 1.0);

        for (int step = 1; step <= 4; ++step){
            EXPECT_NEAR(scan.nextAngularVelocity(), pi / 2.0, tolerance);
            EXPECT_EQ(scan.advance(), step < 4);
        }
        EXPECT_TRUE(scan.isComplete());
    }

    TEST(RotationScanTests, RejectsInvalidParameters){
        const double nan = std::numeric_limits<double>::quiet_NaN();

        EXPECT_THROW((RotationScan{0.0, 1.0, 0.1}), std::invalid_argument);
        EXPECT_THROW((RotationScan{-1.0, 1.0, 0.1}), std::invalid_argument);
        EXPECT_THROW((RotationScan{nan, 1.0, 0.1}), std::invalid_argument);
        EXPECT_THROW((RotationScan{2.0 * pi + 0.1, 1.0, 0.1}), std::invalid_argument);
        EXPECT_THROW((RotationScan{1.0, 0.0, 0.1}), std::invalid_argument);
        EXPECT_THROW((RotationScan{1.0, -1.0, 0.1}), std::invalid_argument);
        EXPECT_THROW((RotationScan{1.0, 2.0 * pi + 0.1, 0.1}), std::invalid_argument);
        EXPECT_THROW((RotationScan{1.0, infinity, 0.1}), std::invalid_argument);
        EXPECT_THROW((RotationScan{1.0, 1.0, 0.0}), std::invalid_argument);
        EXPECT_THROW((RotationScan{1.0, 1.0, nan}), std::invalid_argument);
        EXPECT_THROW((RotationScan{0.001, 1.0, 0.1}), std::invalid_argument);
        EXPECT_THROW((RotationScan{1.0, 1e-9, 0.1}), std::invalid_argument);
    }
}
