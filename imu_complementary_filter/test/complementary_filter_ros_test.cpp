/*
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "imu_complementary_filter/complementary_filter_ros.h"

namespace {

using ImuMsg = sensor_msgs::msg::Imu;

constexpr double kGravity = 9.81;
constexpr double kTimeStep = 0.01;

// Runs a ComplementaryFilterROS node and feeds it IMU messages one at a time.
class ComplementaryFilterRosTest : public ::testing::Test
{
  protected:
    static void SetUpTestSuite()
    {
        // Keep the test topics apart from any other ROS 2 node on the host,
        // and start with bias estimation disabled and the debug topics on.
        const char* argv[] = {"complementary_filter_ros_test",
                              "--ros-args",
                              "-r",
                              "__ns:=/complementary_filter_ros_test",
                              "-p",
                              "do_bias_estimation:=false",
                              "-p",
                              "publish_debug_topics:=true"};
        rclcpp::init(sizeof(argv) / sizeof(argv[0]), argv);
    }

    static void TearDownTestSuite()
    {
        rclcpp::shutdown();
    }

    void SetUp() override
    {
        filter_node_ = std::make_shared<imu_tools::ComplementaryFilterROS>();
        test_node_ = std::make_shared<rclcpp::Node>("test_node");

        publisher_ = test_node_->create_publisher<ImuMsg>("imu/data_raw", 5);
        subscription_ = test_node_->create_subscription<ImuMsg>(
            "imu/data", 5,
            [this](ImuMsg::ConstSharedPtr msg) { output_ = *msg; });

        executor_.add_node(filter_node_);
        executor_.add_node(test_node_);

        // Wait for both ends of both topics to be matched.
        const auto deadline =
            std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while ((publisher_->get_subscription_count() == 0 ||
                subscription_->get_publisher_count() == 0) &&
               std::chrono::steady_clock::now() < deadline)
        {
            executor_.spin_some(std::chrono::milliseconds(10));
        }
        ASSERT_GT(publisher_->get_subscription_count(), 0u);
        ASSERT_GT(subscription_->get_publisher_count(), 0u);
    }

    void TearDown() override
    {
        executor_.remove_node(filter_node_);
        executor_.remove_node(test_node_);
    }

    // Publish one stationary IMU sample and return the filter output, if any.
    // The first sample only initializes the filter and gives no output.
    std::optional<ImuMsg> feed(double ax, double ay, double az, double wz)
    {
        ImuMsg msg;
        msg.header.frame_id = "imu_link";
        msg.header.stamp = rclcpp::Time(1, 0) +
                           rclcpp::Duration::from_seconds(kTimeStep * samples_);
        msg.linear_acceleration.x = ax;
        msg.linear_acceleration.y = ay;
        msg.linear_acceleration.z = az;
        msg.angular_velocity.z = wz;

        output_.reset();
        publisher_->publish(msg);

        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::milliseconds(samples_ ? 2000 : 200);
        while (!output_ && std::chrono::steady_clock::now() < deadline)
        {
            executor_.spin_some(std::chrono::milliseconds(10));
        }

        samples_++;
        return output_;
    }

    // Feed n level samples with a constant yaw rate, return the last output.
    ImuMsg feedLevel(int n, double wz)
    {
        std::optional<ImuMsg> output;
        for (int i = 0; i < n; i++)
        {
            output = feed(0.0, 0.0, kGravity, wz);
        }
        EXPECT_TRUE(output.has_value());
        return output.value_or(ImuMsg());
    }

    // Wait until the number of publishers on a topic is the expected one.
    size_t waitForPublishers(const std::string& topic, size_t expected)
    {
        const auto deadline =
            std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (test_node_->count_publishers(topic) != expected &&
               std::chrono::steady_clock::now() < deadline)
        {
            executor_.spin_some(std::chrono::milliseconds(10));
        }
        return test_node_->count_publishers(topic);
    }

    void setParameter(const rclcpp::Parameter& parameter)
    {
        const auto result = filter_node_->set_parameter(parameter);
        ASSERT_TRUE(result.successful) << result.reason;
    }

    static double roll(const ImuMsg& msg)
    {
        const auto& q = msg.orientation;
        return std::atan2(2.0 * (q.w * q.x + q.y * q.z),
                          1.0 - 2.0 * (q.x * q.x + q.y * q.y));
    }

    static double pitch(const ImuMsg& msg)
    {
        const auto& q = msg.orientation;
        const double sinp = 2.0 * (q.w * q.y - q.x * q.z);
        return std::atan2(sinp, std::sqrt(std::max(0.0, 1.0 - sinp * sinp)));
    }

    static double yaw(const ImuMsg& msg)
    {
        const auto& q = msg.orientation;
        return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    }

    std::shared_ptr<imu_tools::ComplementaryFilterROS> filter_node_;
    std::shared_ptr<rclcpp::Node> test_node_;
    rclcpp::executors::SingleThreadedExecutor executor_;
    rclcpp::Publisher<ImuMsg>::SharedPtr publisher_;
    rclcpp::Subscription<ImuMsg>::SharedPtr subscription_;
    std::optional<ImuMsg> output_;
    int samples_ = 0;
};

TEST_F(ComplementaryFilterRosTest, BiasEstimationCanBeToggledAtRuntime)
{
    constexpr double kGyroBias = 0.005;

    feed(0.0, 0.0, kGravity, kGyroBias);

    // Disabled at start up: the gyro bias is left in the output, and the
    // steady state debug topic is not advertised.
    EXPECT_NEAR(feedLevel(100, kGyroBias).angular_velocity.z, kGyroBias, 1e-9);
    EXPECT_EQ(waitForPublishers("imu/steady_state", 0), 0u);

    // Enabled: the bias is estimated while stationary and removed.
    setParameter(rclcpp::Parameter("bias_alpha", 0.1));
    setParameter(rclcpp::Parameter("do_bias_estimation", true));
    EXPECT_NEAR(feedLevel(200, kGyroBias).angular_velocity.z, 0.0, 1e-6);
    EXPECT_EQ(waitForPublishers("imu/steady_state", 1), 1u);

    // Disabled again: the last estimate is frozen and still removed, while a
    // new rate is not learned anymore.
    setParameter(rclcpp::Parameter("do_bias_estimation", false));
    EXPECT_NEAR(feedLevel(100, 3.0 * kGyroBias).angular_velocity.z,
                2.0 * kGyroBias, 1e-6);
}

TEST_F(ComplementaryFilterRosTest, AccelerometerGainCanBeChangedAtRuntime)
{
    const double tilt = 0.3;
    const double ay = kGravity * std::sin(tilt);
    const double az = kGravity * std::cos(tilt);

    feed(0.0, 0.0, kGravity, 0.0);
    feedLevel(5, 0.0);

    // With a zero gain, the accelerometer doesn't correct the orientation.
    setParameter(rclcpp::Parameter("gain_acc", 0.0));
    std::optional<ImuMsg> output;
    for (int i = 0; i < 20; i++)
    {
        output = feed(0.0, ay, az, 0.0);
    }
    ASSERT_TRUE(output.has_value());
    EXPECT_NEAR(roll(*output), 0.0, 1e-9);

    // With a unit gain, it does at once.
    setParameter(rclcpp::Parameter("gain_acc", 1.0));
    output = feed(0.0, ay, az, 0.0);
    ASSERT_TRUE(output.has_value());
    EXPECT_NEAR(std::fabs(roll(*output)), tilt, 1e-6);
}

TEST_F(ComplementaryFilterRosTest, OrientationStddevCanBeChangedAtRuntime)
{
    feed(0.0, 0.0, kGravity, 0.0);

    setParameter(rclcpp::Parameter("orientation_stddev", 0.5));
    const ImuMsg output = feedLevel(1, 0.0);

    EXPECT_DOUBLE_EQ(output.orientation_covariance[0], 0.25);
    EXPECT_DOUBLE_EQ(output.orientation_covariance[4], 0.25);
    EXPECT_DOUBLE_EQ(output.orientation_covariance[8], 0.25);
}

TEST_F(ComplementaryFilterRosTest, DefaultGravityIsEarthGravity)
{
    EXPECT_DOUBLE_EQ(filter_node_->get_parameter("gravity").as_double(),
                     kGravity);
}

TEST_F(ComplementaryFilterRosTest, GravityCanBeChangedAtRuntime)
{
    constexpr double kMoonGravity = 1.62;
    const double tilt = 0.3;

    setParameter(rclcpp::Parameter("gain_acc", 1.0));
    feed(0.0, 0.0, kGravity, 0.0);

    // Tilt the filter away from level.
    const double ay = kGravity * std::sin(tilt);
    const double az = kGravity * std::cos(tilt);
    std::optional<ImuMsg> output = feed(0.0, ay, az, 0.0);
    ASSERT_TRUE(output.has_value());
    EXPECT_NEAR(std::fabs(roll(*output)), tilt, 1e-6);

    // With the default gravity, 1.62 m/s^2 is far from gravity, so the
    // adaptive gain suppresses the accelerometer correction.
    for (int i = 0; i < 20; i++)
    {
        output = feed(0.0, 0.0, kMoonGravity, 0.0);
    }
    ASSERT_TRUE(output.has_value());
    EXPECT_NEAR(std::fabs(roll(*output)), tilt, 1e-6);

    setParameter(rclcpp::Parameter("gravity", kMoonGravity));
    EXPECT_DOUBLE_EQ(filter_node_->get_parameter("gravity").as_double(),
                     kMoonGravity);

    // Now the same acceleration magnitude is treated as gravity and corrects
    // the orientation back toward identity.
    for (int i = 0; i < 20; i++)
    {
        output = feed(0.0, 0.0, kMoonGravity, 0.0);
    }
    ASSERT_TRUE(output.has_value());
    EXPECT_NEAR(roll(*output), 0.0, 1e-6);
}

TEST_F(ComplementaryFilterRosTest, NonPositiveGravityIsRejected)
{
    EXPECT_FALSE(filter_node_->set_parameter(rclcpp::Parameter("gravity", 0.0))
                     .successful);
    EXPECT_FALSE(filter_node_->set_parameter(rclcpp::Parameter("gravity", -1.0))
                     .successful);
    EXPECT_DOUBLE_EQ(filter_node_->get_parameter("gravity").as_double(),
                     kGravity);
}

TEST_F(ComplementaryFilterRosTest, OutOfRangeGainsAreRejected)
{
    for (const std::string name : {"gain_acc", "gain_mag", "bias_alpha"})
    {
        const double value = filter_node_->get_parameter(name).as_double();

        EXPECT_FALSE(filter_node_->set_parameter(rclcpp::Parameter(name, 1.5))
                         .successful)
            << name;
        EXPECT_FALSE(filter_node_->set_parameter(rclcpp::Parameter(name, -0.1))
                         .successful)
            << name;
        EXPECT_DOUBLE_EQ(filter_node_->get_parameter(name).as_double(), value)
            << name;
    }
}

TEST_F(ComplementaryFilterRosTest, TopologyParametersStayReadOnly)
{
    EXPECT_FALSE(filter_node_->set_parameter(rclcpp::Parameter("use_mag", true))
                     .successful);
    EXPECT_FALSE(
        filter_node_->set_parameter(rclcpp::Parameter("fixed_frame", "map"))
            .successful);
    EXPECT_FALSE(
        filter_node_->set_parameter(rclcpp::Parameter("world_frame", "enu"))
            .successful);
}

TEST_F(ComplementaryFilterRosTest, DefaultWorldFrameIsNwu)
{
    const double tilt = 0.3;
    const double ay = kGravity * std::sin(tilt);
    const double az = kGravity * std::cos(tilt);

    setParameter(rclcpp::Parameter("gain_acc", 1.0));
    feed(0.0, 0.0, kGravity, 0.0);
    const ImuMsg level = feedLevel(5, 0.0);
    EXPECT_NEAR(roll(level), 0.0, 1e-6);
    EXPECT_NEAR(pitch(level), 0.0, 1e-6);
    EXPECT_NEAR(yaw(level), 0.0, 1e-6);

    const std::optional<ImuMsg> tilted = feed(0.0, ay, az, 0.0);
    ASSERT_TRUE(tilted.has_value());
    EXPECT_NEAR(std::fabs(roll(*tilted)), tilt, 1e-6);
    EXPECT_NEAR(pitch(*tilted), 0.0, 1e-6);
    EXPECT_NEAR(yaw(*tilted), 0.0, 1e-6);
}

}  // namespace
