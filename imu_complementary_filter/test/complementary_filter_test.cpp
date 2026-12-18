/*
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "imu_complementary_filter/complementary_filter.h"

namespace {

constexpr double kTolerance = 1e-12;
constexpr double kGain = 0.25;
constexpr double kGravity = 9.81;
constexpr double kTimeStep = 0.1;

TEST(ScaleQuaternion, UsesSlerpForLargeCorrections)
{
    double q0 = 0.8;
    double q1 = 0.6;
    double q2 = 0.0;
    double q3 = 0.0;

    const double angle = std::acos(q0);
    const double expected_q0 = std::cos(kGain * angle);
    const double expected_q1 = std::sin(kGain * angle);

    imu_tools::scaleQuaternion(kGain, q0, q1, q2, q3);

    EXPECT_NEAR(q0, expected_q0, kTolerance);
    EXPECT_NEAR(q1, expected_q1, kTolerance);
    EXPECT_DOUBLE_EQ(q2, 0.0);
    EXPECT_DOUBLE_EQ(q3, 0.0);
}

TEST(ScaleQuaternion, UsesNormalizedLerpForSmallCorrections)
{
    double q0 = 0.95;
    double q1 = std::sqrt(1.0 - q0 * q0);
    double q2 = 0.0;
    double q3 = 0.0;

    const double lerp_q0 = (1.0 - kGain) + kGain * q0;
    const double lerp_q1 = kGain * q1;
    const double norm = std::hypot(lerp_q0, lerp_q1);

    imu_tools::scaleQuaternion(kGain, q0, q1, q2, q3);

    EXPECT_NEAR(q0, lerp_q0 / norm, kTolerance);
    EXPECT_NEAR(q1, lerp_q1 / norm, kTolerance);
    EXPECT_DOUBLE_EQ(q2, 0.0);
    EXPECT_DOUBLE_EQ(q3, 0.0);
}

void expectOrientation(const imu_tools::ComplementaryFilter& filter, double w,
                       double x, double y, double z)
{
    double q0, q1, q2, q3;
    filter.getOrientation(q0, q1, q2, q3);
    EXPECT_NEAR(q0, w, kTolerance);
    EXPECT_NEAR(q1, x, kTolerance);
    EXPECT_NEAR(q2, y, kTolerance);
    EXPECT_NEAR(q3, z, kTolerance);
}

class ZeroAcceleration : public testing::TestWithParam<bool>
{
  protected:
    void update(double ay, double az, double wx)
    {
        if (GetParam())
            filter.update(0.0, ay, az, wx, 0.0, 0.0, 1.0, 0.0, 0.0, kTimeStep);
        else
            filter.update(0.0, ay, az, wx, 0.0, 0.0, kTimeStep);
    }

    imu_tools::ComplementaryFilter filter;
};

TEST_P(ZeroAcceleration, WaitsForNonzeroAccelerationBeforeInitializing)
{
    update(0.0, 0.0, 1.0);
    update(0.0, 0.0, 1.0);
    expectOrientation(filter, 1.0, 0.0, 0.0, 0.0);

    update(kGravity, 0.0, 0.0);
    const double quarter_turn_component = std::sqrt(0.5);
    expectOrientation(filter, quarter_turn_component, quarter_turn_component,
                      0.0, 0.0);
}

TEST_P(ZeroAcceleration, UsesGyroscopeAndResumesGravityCorrection)
{
    ASSERT_TRUE(filter.setGainAcc(1.0));
    update(0.0, kGravity, 0.0);

    update(0.0, 0.0, 1.0);
    const double half_step = kTimeStep / 2.0;
    const double norm = std::hypot(1.0, half_step);
    expectOrientation(filter, 1.0 / norm, half_step / norm, 0.0, 0.0);

    update(0.0, kGravity, 0.0);
    expectOrientation(filter, 1.0, 0.0, 0.0, 0.0);
}

INSTANTIATE_TEST_SUITE_P(UpdateOverloads, ZeroAcceleration, testing::Bool());

TEST(ComplementaryFilter, ScalesGainByRelativeAccelerationError)
{
    constexpr double ax = 6.5;
    const double relative_error =
        (std::hypot(ax, kGravity) - kGravity) / kGravity;
    const double gain_fraction = (0.2 - relative_error) / 0.1;

    imu_tools::ComplementaryFilter adaptive;
    adaptive.setDoAdaptiveGain(true);
    ASSERT_TRUE(adaptive.setGainAcc(kGain));

    imu_tools::ComplementaryFilter fixed;
    ASSERT_TRUE(fixed.setGainAcc(kGain * gain_fraction));

    for (auto* filter : {&adaptive, &fixed})
    {
        filter->update(0.0, 0.0, kGravity, 0.0, 0.0, 0.0, kTimeStep);
        filter->update(ax, 0.0, kGravity, 0.0, 0.0, 0.0, kTimeStep);
    }

    double w, x, y, z;
    fixed.getOrientation(w, x, y, z);
    expectOrientation(adaptive, w, x, y, z);
}

TEST(ComplementaryFilter, GravityDefaultsToStaticGravity)
{
    imu_tools::ComplementaryFilter filter;
    EXPECT_DOUBLE_EQ(filter.getGravity(), kGravity);
}

TEST(ComplementaryFilter, SetGravityUpdatesConfiguration)
{
    imu_tools::ComplementaryFilter filter;

    ASSERT_TRUE(filter.setGravity(1.62));
    EXPECT_DOUBLE_EQ(filter.getGravity(), 1.62);
}

TEST(ComplementaryFilter, RejectsNonPositiveGravity)
{
    imu_tools::ComplementaryFilter filter;
    ASSERT_TRUE(filter.setGravity(3.71));

    EXPECT_FALSE(filter.setGravity(0.0));
    EXPECT_FALSE(filter.setGravity(-1.0));
    EXPECT_FALSE(filter.setGravity(std::numeric_limits<double>::infinity()));
    EXPECT_DOUBLE_EQ(filter.getGravity(), 3.71);
}

TEST(ComplementaryFilter, GravityControlsSteadyStateAndAdaptiveGain)
{
    constexpr double kMoonGravity = 1.62;
    constexpr double kTilt = 0.5;
    const double tilted_q0 = std::cos(kTilt / 2.0);
    const double tilted_q1 = std::sin(kTilt / 2.0);

    imu_tools::ComplementaryFilter moon;
    ASSERT_TRUE(moon.setGravity(kMoonGravity));
    moon.setDoAdaptiveGain(true);
    ASSERT_TRUE(moon.setGainAcc(kGain));
    moon.update(0.0, 0.0, kMoonGravity, 0.0, 0.0, 0.0, kTimeStep);
    moon.setOrientation(tilted_q0, tilted_q1, 0.0, 0.0);
    for (int i = 0; i < 100; i++)
    {
        moon.update(0.0, 0.0, kMoonGravity, 0.0, 0.0, 0.0, kTimeStep);
    }
    EXPECT_TRUE(moon.getSteadyState());
    double moon_q0, moon_q1, moon_q2, moon_q3;
    moon.getOrientation(moon_q0, moon_q1, moon_q2, moon_q3);
    EXPECT_GT(moon_q0, 0.999);
    EXPECT_LT(std::fabs(moon_q1), 1e-2);

    imu_tools::ComplementaryFilter earth;
    earth.setDoAdaptiveGain(true);
    ASSERT_TRUE(earth.setGainAcc(kGain));
    earth.update(0.0, 0.0, kGravity, 0.0, 0.0, 0.0, kTimeStep);
    earth.setOrientation(tilted_q0, tilted_q1, 0.0, 0.0);
    for (int i = 0; i < 100; i++)
    {
        earth.update(0.0, 0.0, kMoonGravity, 0.0, 0.0, 0.0, kTimeStep);
    }
    EXPECT_FALSE(earth.getSteadyState());
    double earth_q0, earth_q1, earth_q2, earth_q3;
    earth.getOrientation(earth_q0, earth_q1, earth_q2, earth_q3);
    EXPECT_NEAR(earth_q0, tilted_q0, 1e-9);
    EXPECT_NEAR(earth_q1, tilted_q1, 1e-9);
    EXPECT_NEAR(earth_q2, 0.0, 1e-9);
    EXPECT_NEAR(earth_q3, 0.0, 1e-9);
}

TEST(ComplementaryFilter, AppliesMagneticCorrectionWithoutAcceleration)
{
    imu_tools::ComplementaryFilter filter;
    ASSERT_TRUE(filter.setGainMag(1.0));
    filter.update(0.0, 0.0, kGravity, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, kTimeStep);

    filter.update(0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, kTimeStep);
    expectOrientation(filter, 1.0, 0.0, 0.0, 0.0);
}

}  // namespace
