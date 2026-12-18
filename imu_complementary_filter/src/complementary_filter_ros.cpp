/*
  @author Roberto G. Valenti <robertogl.valenti@gmail.com>

  @section LICENSE
  Copyright (c) 2015, City University of New York
  CCNY Robotics Lab <http://robotics.ccny.cuny.edu>
  All rights reserved.

  Redistribution and use in source and binary forms, with or without
  modification, are permitted provided that the following conditions are met:

      * Redistributions of source code must retain the above copyright
        notice, this list of conditions and the following disclaimer.
      * Redistributions in binary form must reproduce the above copyright
        notice, this list of conditions and the following disclaimer in the
        documentation and/or other materials provided with the distribution.
      * Neither the name of the copyright holder nor the names of its
        contributors may be used to endorse or promote products derived from
        this software without specific prior written permission.

  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
  ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
  LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
  CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
  SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
  INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
  CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
  ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
  POSSIBILITY OF SUCH DAMAGE.
*/

#include "imu_complementary_filter/complementary_filter_ros.h"

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/convert.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/LinearMath/Vector3.hpp>

#include <cmath>
#include <functional>
#include <string>

namespace imu_tools {

namespace {

constexpr double kPi = 3.14159265358979323846;

// Gains of the filter that must belong in [0, 1].
bool isUnitIntervalParameter(const std::string& name)
{
    return name == "gain_acc" || name == "gain_mag" || name == "bias_alpha";
}

rcl_interfaces::msg::ParameterDescriptor describe(
    const std::string& description,
    const std::string& additional_constraints = "")
{
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    descriptor.additional_constraints = additional_constraints;
    return descriptor;
}

}  // namespace

ComplementaryFilterROS::ComplementaryFilterROS()
    : Node("ComplementaryFilterROS"),
      tf_broadcaster_(*this),
      initialized_filter_(false)
{
    RCLCPP_INFO(this->get_logger(), "Starting ComplementaryFilterROS");
    initializeParams();

    last_ros_time_ = this->get_clock()->now();

    int queue_size = 5;

    // Register publishers:
    // TODO: Check why ros::names::resolve is need here
    imu_publisher_ = this->create_publisher<ImuMsg>("imu/data", queue_size);

    if (publish_debug_topics_)
    {
        rpy_publisher_ =
            this->create_publisher<geometry_msgs::msg::Vector3Stamped>(
                "imu/rpy/filtered", queue_size);

        if (filter_.getDoBiasEstimation())
        {
            state_publisher_ = this->create_publisher<std_msgs::msg::Bool>(
                "imu/steady_state", queue_size);
        }
    }

    // Register IMU raw data subscriber.
    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.qos_overriding_options = rclcpp::QosOverridingOptions{{
        rclcpp::QosPolicyKind::Depth,
        rclcpp::QosPolicyKind::Durability,
        rclcpp::QosPolicyKind::History,
        rclcpp::QosPolicyKind::Reliability,
    }};

    imu_subscriber_.reset(new ImuSubscriber(this, "imu/data_raw",
                                            rclcpp::QoS(queue_size), sub_opts));

    // Register magnetic data subscriber.
    if (use_mag_)
    {
        mag_subscriber_.reset(new MagSubscriber(
            this, "imu/mag", rclcpp::QoS(queue_size), sub_opts));

        sync_.reset(new Synchronizer(SyncPolicy(queue_size), *imu_subscriber_,
                                     *mag_subscriber_));
        sync_->registerCallback(&ComplementaryFilterROS::imuMagCallback, this);
    } else
    {
        imu_subscriber_->registerCallback(&ComplementaryFilterROS::imuCallback,
                                          this);
    }
}

ComplementaryFilterROS::~ComplementaryFilterROS()
{
    RCLCPP_INFO(this->get_logger(), "Destroying ComplementaryFilterROS");
}

void ComplementaryFilterROS::initializeParams()
{
    double gain_acc;
    double gain_mag;
    bool do_bias_estimation;
    double bias_alpha;
    bool do_adaptive_gain;
    double gravity;
    double orientation_stddev;
    double time_jump_threshold;

    // set "Not Dynamically Reconfigurable Parameters"
    auto descriptor = rcl_interfaces::msg::ParameterDescriptor();
    descriptor.read_only = true;

    const bool world_frame_set =
        this->get_node_parameters_interface()->get_parameter_overrides().count(
            "world_frame") > 0;

    fixed_frame_ =
        this->declare_parameter<std::string>("fixed_frame", "odom", descriptor);
    const std::string world_frame =
        this->declare_parameter<std::string>("world_frame", "nwu", descriptor);
    if (world_frame == "nwu")
    {
        world_frame_ = WorldFrame::NWU;
    } else if (world_frame == "enu")
    {
        world_frame_ = WorldFrame::ENU;
    } else
    {
        RCLCPP_WARN(this->get_logger(),
                    "The parameter world_frame was set to invalid value '%s'. "
                    "Valid values are 'nwu' and 'enu'. Using 'nwu'.",
                    world_frame.c_str());
        world_frame_ = WorldFrame::NWU;
    }
    if (!world_frame_set)
    {
        // The default is planned to change to "enu" in a future release
        // after the Lyrical distribution split (see issue #91).
        RCLCPP_WARN(
            this->get_logger(),
            "world_frame was not set; using the current default \"nwu\". "
            "Note: the default will change to \"enu\" in a future release "
            "after the Lyrical distribution (see issue #91). Set world_frame "
            "explicitly (\"nwu\" or \"enu\") to be robust against this "
            "change.");
    }
    use_mag_ = this->declare_parameter<bool>("use_mag", false, descriptor);
    publish_tf_ =
        this->declare_parameter<bool>("publish_tf", false, descriptor);
    reverse_tf_ =
        this->declare_parameter<bool>("reverse_tf", false, descriptor);
    constant_dt_ =
        this->declare_parameter<double>("constant_dt", 0.0, descriptor);
    publish_debug_topics_ = this->declare_parameter<bool>(
        "publish_debug_topics", false, descriptor);

    // set "Dynamically Reconfigurable Parameters"
    gain_acc = this->declare_parameter<double>(
        "gain_acc", 0.01,
        describe("Gain of the accelerometer correction.",
                 "Belongs in [0, 1]."));
    gain_mag = this->declare_parameter<double>(
        "gain_mag", 0.01,
        describe("Gain of the magnetometer correction.", "Belongs in [0, 1]."));
    do_bias_estimation = this->declare_parameter<bool>(
        "do_bias_estimation", true,
        describe("Whether to estimate the angular velocity bias. When "
                 "disabled, the last estimate keeps being applied."));
    bias_alpha = this->declare_parameter<double>(
        "bias_alpha", 0.01,
        describe("Gain of the bias estimation.", "Belongs in [0, 1]."));
    do_adaptive_gain = this->declare_parameter<bool>(
        "do_adaptive_gain", true,
        describe("Whether to reduce the accelerometer gain under linear "
                 "acceleration."));
    gravity = this->declare_parameter<double>(
        "gravity", 9.81,
        describe("Magnitude of gravity in m/s^2 used for steady-state "
                 "detection and adaptive gain, e.g. 1.62 for the Moon or "
                 "to simulate lighter gravity.",
                 "Must be > 0."));

    orientation_stddev = this->declare_parameter<double>(
        "orientation_stddev", 0.0,
        describe("Standard deviation of the orientation estimate."));
    orientation_variance_ = orientation_stddev * orientation_stddev;

    time_jump_threshold =
        this->declare_parameter<double>("time_jump_threshold", 0.0);
    time_jump_threshold_duration_ =
        rclcpp::Duration::from_seconds(time_jump_threshold);

    filter_.setDoBiasEstimation(do_bias_estimation);
    filter_.setDoAdaptiveGain(do_adaptive_gain);

    if (!filter_.setGainAcc(gain_acc))
        RCLCPP_WARN(this->get_logger(),
                    "Invalid gain_acc passed to ComplementaryFilter.");
    // gain_mag and bias_alpha are applied even when they are not used yet,
    // since bias estimation can be enabled at runtime.
    if (!filter_.setGainMag(gain_mag) && use_mag_)
        RCLCPP_WARN(this->get_logger(),
                    "Invalid gain_mag passed to ComplementaryFilter.");
    if (!filter_.setBiasAlpha(bias_alpha) && do_bias_estimation)
        RCLCPP_WARN(this->get_logger(),
                    "Invalid bias_alpha passed to ComplementaryFilter.");
    if (!filter_.setGravity(gravity))
        RCLCPP_WARN(this->get_logger(),
                    "Invalid gravity passed to ComplementaryFilter.");

    // check for illegal constant_dt values
    if (constant_dt_ < 0.0)
    {
        // if constant_dt_ is 0.0 (default), use IMU timestamp to determine dt
        // otherwise, it will be constant
        RCLCPP_WARN(
            this->get_logger(),
            "constant_dt parameter is %f, must be >= 0.0. Setting to 0.0",
            constant_dt_);
        constant_dt_ = 0.0;
    }

    // register dynamic reconfigure
    on_set_parameters_callback_handle_ = this->add_on_set_parameters_callback(
        std::bind(&ComplementaryFilterROS::onSetParametersCallback, this,
                  std::placeholders::_1));
    post_set_parameters_callback_handle_ =
        this->add_post_set_parameters_callback(
            std::bind(&ComplementaryFilterROS::postSetParametersCallback, this,
                      std::placeholders::_1));
}

rcl_interfaces::msg::SetParametersResult
ComplementaryFilterROS::onSetParametersCallback(
    const std::vector<rclcpp::Parameter>& parameters)
{
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    for (const auto& parameter : parameters)
    {
        if (isUnitIntervalParameter(parameter.get_name()) &&
            parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
        {
            const double value = parameter.as_double();
            if (!(value >= 0.0 && value <= 1.0))
            {
                result.successful = false;
                result.reason = parameter.get_name() + " must be in [0, 1]";
                break;
            }
        }
        if (parameter.get_name() == "gravity" &&
            parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
        {
            const double value = parameter.as_double();
            if (!(std::isfinite(value) && value > 0.0))
            {
                result.successful = false;
                result.reason = parameter.get_name() +
                                " must be a finite value > 0";
                break;
            }
        }
    }

    return result;
}

void ComplementaryFilterROS::postSetParametersCallback(
    const std::vector<rclcpp::Parameter>& parameters)
{
    std::lock_guard<std::mutex> lock(mutex_);

    for (const auto& parameter : parameters)
    {
        const auto& name = parameter.get_name();

        if (name == "gain_acc")
        {
            filter_.setGainAcc(parameter.as_double());
        } else if (name == "gain_mag")
        {
            filter_.setGainMag(parameter.as_double());
        } else if (name == "bias_alpha")
        {
            filter_.setBiasAlpha(parameter.as_double());
        } else if (name == "gravity")
        {
            filter_.setGravity(parameter.as_double());
        } else if (name == "do_bias_estimation")
        {
            filter_.setDoBiasEstimation(parameter.as_bool());

            // The steady state debug topic is only advertised when bias
            // estimation is enabled.
            if (parameter.as_bool() && publish_debug_topics_ &&
                !state_publisher_)
            {
                state_publisher_ = this->create_publisher<std_msgs::msg::Bool>(
                    "imu/steady_state", 5);
            }
        } else if (name == "do_adaptive_gain")
        {
            filter_.setDoAdaptiveGain(parameter.as_bool());
        } else if (name == "orientation_stddev")
        {
            const double orientation_stddev = parameter.as_double();
            orientation_variance_ = orientation_stddev * orientation_stddev;
        } else
        {
            continue;
        }

        RCLCPP_INFO(this->get_logger(), "Parameter %s set to %s", name.c_str(),
                    parameter.value_to_string().c_str());
    }
}

void ComplementaryFilterROS::imuCallback(ImuMsg::ConstSharedPtr imu_msg_raw)
{
    std::lock_guard<std::mutex> lock(mutex_);

    checkTimeJump();

    const geometry_msgs::msg::Vector3& a = imu_msg_raw->linear_acceleration;
    const geometry_msgs::msg::Vector3& w = imu_msg_raw->angular_velocity;
    const rclcpp::Time& time = imu_msg_raw->header.stamp;

    // Initialize.
    if (!initialized_filter_)
    {
        time_prev_ = time;
        initialized_filter_ = true;
        return;
    }

    // determine dt: either constant, or from IMU timestamp
    double dt;
    if (constant_dt_ > 0.0)
        dt = constant_dt_;
    else
        dt = (time - time_prev_).nanoseconds() * 1e-9;

    time_prev_ = time;

    // Update the filter.
    filter_.update(a.x, a.y, a.z, w.x, w.y, w.z, dt);

    // Publish state.
    publish(imu_msg_raw);
}

void ComplementaryFilterROS::imuMagCallback(ImuMsg::ConstSharedPtr imu_msg_raw,
                                            MagMsg::ConstSharedPtr mag_msg)
{
    std::lock_guard<std::mutex> lock(mutex_);

    checkTimeJump();

    const geometry_msgs::msg::Vector3& a = imu_msg_raw->linear_acceleration;
    const geometry_msgs::msg::Vector3& w = imu_msg_raw->angular_velocity;
    const geometry_msgs::msg::Vector3& m = mag_msg->magnetic_field;
    const rclcpp::Time& time = imu_msg_raw->header.stamp;

    // Initialize.
    if (!initialized_filter_)
    {
        time_prev_ = time;
        initialized_filter_ = true;
        return;
    }

    // Calculate dt.
    double dt = (time - time_prev_).nanoseconds() * 1e-9;
    time_prev_ = time;
    // ros::Time t_in, t_out;
    // t_in = ros::Time::now();
    // Update the filter.
    if (std::isnan(m.x) || std::isnan(m.y) || std::isnan(m.z))
        filter_.update(a.x, a.y, a.z, w.x, w.y, w.z, dt);
    else
        filter_.update(a.x, a.y, a.z, w.x, w.y, w.z, m.x, m.y, m.z, dt);

    // t_out = ros::Time::now();
    // float dt_tot = (t_out - t_in).toSec() * 1000.0; // In msec.
    // printf("%.6f\n", dt_tot);
    // Publish state.
    publish(imu_msg_raw);
}

tf2::Quaternion ComplementaryFilterROS::hamiltonToTFQuaternion(double q0,
                                                               double q1,
                                                               double q2,
                                                               double q3) const
{
    // ROS uses the Hamilton quaternion convention (q0 is the scalar). However,
    // the ROS quaternion is in the form [x, y, z, w], with w as the scalar.
    return tf2::Quaternion(q1, q2, q3, q0);
}

void ComplementaryFilterROS::publish(ImuMsg::ConstSharedPtr imu_msg_raw)
{
    // Get the orientation:
    double q0, q1, q2, q3;
    filter_.getOrientation(q0, q1, q2, q3);
    tf2::Quaternion q = hamiltonToTFQuaternion(q0, q1, q2, q3);
    if (world_frame_ == WorldFrame::ENU)
    {
        tf2::Quaternion q_world;
        q_world.setRPY(0.0, 0.0, kPi / 2.0);
        q = q_world * q;
        q.normalize();
    }

    // Create and publish fitlered IMU message.
    ImuMsg::SharedPtr imu_msg = std::make_shared<ImuMsg>(*imu_msg_raw);
    imu_msg->orientation.x = q.x();
    imu_msg->orientation.y = q.y();
    imu_msg->orientation.z = q.z();
    imu_msg->orientation.w = q.w();

    imu_msg->orientation_covariance[0] = orientation_variance_;
    imu_msg->orientation_covariance[1] = 0.0;
    imu_msg->orientation_covariance[2] = 0.0;
    imu_msg->orientation_covariance[3] = 0.0;
    imu_msg->orientation_covariance[4] = orientation_variance_;
    imu_msg->orientation_covariance[5] = 0.0;
    imu_msg->orientation_covariance[6] = 0.0;
    imu_msg->orientation_covariance[7] = 0.0;
    imu_msg->orientation_covariance[8] = orientation_variance_;

    // Account for biases. They are zero unless bias estimation has been
    // enabled, and are kept when it is disabled at runtime, like the filter
    // keeps using them.
    imu_msg->angular_velocity.x -= filter_.getAngularVelocityBiasX();
    imu_msg->angular_velocity.y -= filter_.getAngularVelocityBiasY();
    imu_msg->angular_velocity.z -= filter_.getAngularVelocityBiasZ();

    imu_publisher_->publish(*imu_msg);

    if (publish_debug_topics_)
    {
        // Create and publish roll, pitch, yaw angles
        geometry_msgs::msg::Vector3Stamped rpy;
        rpy.header = imu_msg_raw->header;

        tf2::Matrix3x3 M;
        M.setRotation(q);
        M.getRPY(rpy.vector.x, rpy.vector.y, rpy.vector.z);
        rpy_publisher_->publish(rpy);

        // Publish whether we are in the steady state, when doing bias
        // estimation
        if (filter_.getDoBiasEstimation() && state_publisher_)
        {
            std_msgs::msg::Bool state_msg;
            state_msg.data = filter_.getSteadyState();
            state_publisher_->publish(state_msg);
        }
    }

    if (publish_tf_)
    {
        // Create and publish the ROS tf.
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = imu_msg_raw->header.stamp;
        transform.transform.rotation.x = q.x();
        transform.transform.rotation.y = q.y();
        transform.transform.rotation.z = q.z();
        transform.transform.rotation.w = q.w();

        if (reverse_tf_)
        {
            transform.header.frame_id = imu_msg_raw->header.frame_id;
            transform.child_frame_id = fixed_frame_;
            tf_broadcaster_.sendTransform(transform);
        } else
        {
            transform.child_frame_id = imu_msg_raw->header.frame_id;
            transform.header.frame_id = fixed_frame_;
            tf_broadcaster_.sendTransform(transform);
        }
    }
}

void ComplementaryFilterROS::checkTimeJump()
{
    const auto now = this->get_clock()->now();
    if (last_ros_time_ == rclcpp::Time(0, 0, last_ros_time_.get_clock_type()) ||
        last_ros_time_ <= now + time_jump_threshold_duration_)
    {
        last_ros_time_ = now;
        return;
    }

    RCLCPP_WARN(this->get_logger(),
                "Detected jump back in time of %.1f s. Resetting IMU filter.",
                (last_ros_time_ - now).seconds());

    if (time_jump_threshold_duration_ == rclcpp::Duration(0, 0) &&
        this->get_clock()->get_clock_type() == RCL_SYSTEM_TIME)
    {
        RCLCPP_INFO(this->get_logger(),
                    "To ignore short time jumps back, use ~time_jump_threshold "
                    "parameter of the filter.");
    }

    reset();
}

void ComplementaryFilterROS::reset()
{
    filter_.reset();
    time_prev_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
    last_ros_time_ = this->get_clock()->now();
    initialized_filter_ = false;
}

}  // namespace imu_tools
