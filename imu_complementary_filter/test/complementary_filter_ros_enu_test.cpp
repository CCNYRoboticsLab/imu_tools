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

#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "imu_complementary_filter/complementary_filter_ros.h"

namespace {

using ImuMsg = sensor_msgs::msg::Imu;
using TfMessage = tf2_msgs::msg::TFMessage;
using TransformStamped = geometry_msgs::msg::TransformStamped;
using Vector3Stamped = geometry_msgs::msg::Vector3Stamped;

constexpr double kGravity = 9.81;
constexpr double kTimeStep = 0.01;
constexpr double kPi = 3.14159265358979323846;

// Runs a ComplementaryFilterROS node with world_frame set to enu and feeds it
// IMU messages one at a time.
class ComplementaryFilterRosEnuTest : public ::testing::Test
{
  protected:
    static void SetUpTestSuite()
    {
        // Keep the test topics apart from any other ROS 2 node on the host,
        // and start with bias estimation disabled, the debug topics on, and
        // the ENU world frame.
        const char* argv[] = {"complementary_filter_ros_enu_test",
                              "--ros-args",
                              "-r",
                              "__ns:=/complementary_filter_ros_enu_test",
                              "-p",
                              "do_bias_estimation:=false",
                              "-p",
                              "publish_debug_topics:=true",
                              "-p",
                              "publish_tf:=true",
                              "-p",
                              "world_frame:=enu"};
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
        tf_subscription_ = test_node_->create_subscription<TfMessage>(
            "/tf", 50, [this](TfMessage::ConstSharedPtr msg) {
                for (const auto& transform : msg->transforms)
                {
                    if (transform.child_frame_id == "imu_link" &&
                        transform.header.frame_id == "odom")
                    {
                        tf_transforms_.push_back(transform);
                    }
                }
            });
        rpy_subscription_ = test_node_->create_subscription<Vector3Stamped>(
            "imu/rpy/filtered", 5,
            [this](Vector3Stamped::ConstSharedPtr msg) { output_rpy_ = *msg; });

        executor_.add_node(filter_node_);
        executor_.add_node(test_node_);

        // Wait for both ends of both topics to be matched.
        const auto deadline =
            std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while ((publisher_->get_subscription_count() == 0 ||
                subscription_->get_publisher_count() == 0 ||
                tf_subscription_->get_publisher_count() == 0 ||
                rpy_subscription_->get_publisher_count() == 0) &&
               std::chrono::steady_clock::now() < deadline)
        {
            executor_.spin_some(std::chrono::milliseconds(10));
        }
        ASSERT_GT(publisher_->get_subscription_count(), 0u);
        ASSERT_GT(subscription_->get_publisher_count(), 0u);
        ASSERT_GT(tf_subscription_->get_publisher_count(), 0u);
        ASSERT_GT(rpy_subscription_->get_publisher_count(), 0u);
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

    void setParameter(const rclcpp::Parameter& parameter)
    {
        const auto result = filter_node_->set_parameter(parameter);
        ASSERT_TRUE(result.successful) << result.reason;
    }

    static double roll(const ImuMsg& msg)
    {
        return roll(msg.orientation);
    }

    static double roll(const geometry_msgs::msg::Quaternion& q)
    {
        return std::atan2(2.0 * (q.w * q.x + q.y * q.z),
                          1.0 - 2.0 * (q.x * q.x + q.y * q.y));
    }

    static double pitch(const ImuMsg& msg)
    {
        return pitch(msg.orientation);
    }

    static double pitch(const geometry_msgs::msg::Quaternion& q)
    {
        const double sinp = 2.0 * (q.w * q.y - q.x * q.z);
        return std::atan2(sinp, std::sqrt(std::max(0.0, 1.0 - sinp * sinp)));
    }

    static double yaw(const ImuMsg& msg)
    {
        return yaw(msg.orientation);
    }

    static double yaw(const geometry_msgs::msg::Quaternion& q)
    {
        return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    }

    std::shared_ptr<imu_tools::ComplementaryFilterROS> filter_node_;
    std::shared_ptr<rclcpp::Node> test_node_;
    rclcpp::executors::SingleThreadedExecutor executor_;
    rclcpp::Publisher<ImuMsg>::SharedPtr publisher_;
    rclcpp::Subscription<ImuMsg>::SharedPtr subscription_;
    rclcpp::Subscription<TfMessage>::SharedPtr tf_subscription_;
    rclcpp::Subscription<Vector3Stamped>::SharedPtr rpy_subscription_;
    std::optional<ImuMsg> output_;
    std::optional<Vector3Stamped> output_rpy_;
    std::vector<TransformStamped> tf_transforms_;
    int samples_ = 0;
};

TEST_F(ComplementaryFilterRosEnuTest, WorldFrameEnuRotatesLevelToYaw90)
{
    setParameter(rclcpp::Parameter("gain_acc", 1.0));
    feed(0.0, 0.0, kGravity, 0.0);
    const ImuMsg level = feedLevel(5, 0.0);
    EXPECT_NEAR(roll(level), 0.0, 1e-6);
    EXPECT_NEAR(pitch(level), 0.0, 1e-6);
    EXPECT_NEAR(yaw(level), kPi / 2.0, 1e-6);

    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while ((tf_transforms_.empty() || !output_rpy_.has_value()) &&
           std::chrono::steady_clock::now() < deadline)
    {
        executor_.spin_some(std::chrono::milliseconds(10));
    }
    ASSERT_FALSE(tf_transforms_.empty());
    ASSERT_TRUE(output_rpy_.has_value());

    const TransformStamped& tf = tf_transforms_.back();
    EXPECT_EQ(tf.header.frame_id, "odom");
    EXPECT_EQ(tf.child_frame_id, "imu_link");
    EXPECT_NEAR(roll(tf.transform.rotation), 0.0, 1e-6);
    EXPECT_NEAR(pitch(tf.transform.rotation), 0.0, 1e-6);
    EXPECT_NEAR(yaw(tf.transform.rotation), kPi / 2.0, 1e-6);

    EXPECT_NEAR(output_rpy_->vector.x, 0.0, 1e-6);
    EXPECT_NEAR(output_rpy_->vector.y, 0.0, 1e-6);
    EXPECT_NEAR(output_rpy_->vector.z, kPi / 2.0, 1e-6);
}

TEST_F(ComplementaryFilterRosEnuTest, WorldFrameEnuPreservesRoll)
{
    const double tilt = 0.3;
    const double ay = kGravity * std::sin(tilt);
    const double az = kGravity * std::cos(tilt);

    setParameter(rclcpp::Parameter("gain_acc", 1.0));
    feed(0.0, 0.0, kGravity, 0.0);
    feedLevel(5, 0.0);

    const std::optional<ImuMsg> tilted = feed(0.0, ay, az, 0.0);
    ASSERT_TRUE(tilted.has_value());
    EXPECT_NEAR(std::fabs(roll(*tilted)), tilt, 1e-6);
    EXPECT_NEAR(pitch(*tilted), 0.0, 1e-6);
    EXPECT_NEAR(yaw(*tilted), kPi / 2.0, 1e-6);
}

}  // namespace
