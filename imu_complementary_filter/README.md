## Details

## Supported devices

The filter should be general enough to use with any IMU which publishes
angular velocities and linear accelerations (and optionally magnetic
field).

It has been tested with:

[Phidgets Spatial 3/3/3](http://www.phidgets.com/products.php?product_id=1056_0)

[Xsense MTx](https://www.xsens.com/products/mtx/)

## Example

Here's an example of the filter in operation:

[Youtube](https://www.youtube.com/watch?v=RmWpire__Zw)

## ROS API

The package provides the standalone node `complementary_filter_node`.
The launch file `launch/complementary_filter.launch.py` runs it under the
node name `complementary_filter_gain_node` and loads
`config/filter_config.yaml`.

#### Subscribed Topics

- `imu/data_raw`
  ([sensor_msgs/msg/Imu](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/Imu.html)):
  Message containing raw IMU data, including angular velocities and
  linear accelerations.
- `imu/mag`
  ([sensor_msgs/msg/MagneticField](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/MagneticField.html)):
  \[optional\] Magnetic field vector

#### Published Topics

- `imu/data`
  ([sensor_msgs/msg/Imu](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/Imu.html)):
  The fused Imu message, containing the orientation.
- `imu/rpy/filtered`
  ([geometry_msgs/msg/Vector3Stamped](https://docs.ros.org/en/rolling/p/geometry_msgs/msg/Vector3Stamped.html)):
  *Debug only:* The roll, pitch and yaw angles corresponding to the
  orientation published on the `imu/data` topic. Only published when
  `publish_debug_topics` is `true`.
- `imu/steady_state`
  ([std_msgs/msg/Bool](https://docs.ros.org/en/rolling/p/std_msgs/msg/Bool.html)):
  *Debug only:* Whether we are in the steady state when doing bias
  estimation. Only published when `publish_debug_topics` and
  `do_bias_estimation` are `true`.

#### Parameters

##### Parameters that can be set at runtime

The following parameters can be changed while the node is running, for
example with `ros2 param set /complementary_filter_gain_node do_bias_estimation false`.
Values of the gains outside \[0, 1\] are rejected.

- `gain_acc` (`double`, default: `0.01`): Gain for the complementary
  filter, belongs in \[0, 1\].
- `gain_mag` (`double`, default: `0.01`): Gain for the complementary
  filter, belongs in \[0, 1\].
- `bias_alpha` (`double`, default: `0.01`): Bias estimation gain,
  belongs in \[0, 1\].
- `do_bias_estimation` (`bool`, default: `true`): Whether to do bias
  estimation of the angular velocity (gyroscope readings) or not. When
  it is disabled at runtime, the last bias estimate is kept and still
  removed from the angular velocity, so that a bias estimated while
  stationary can be frozen during motion.
- `do_adaptive_gain` (`bool`, default: `true`): Scale the accelerometer
  gain according to how far the measured acceleration magnitude differs
  from gravity. The filter uses the full gain up to a 10% difference,
  reduces it linearly between 10% and 20%, and applies no accelerometer
  correction at 20% or above. For example, a reading of (6.5, 0, 9.81)
  m/s² leaves about 0.4% of the configured gain. The separate steady-state
  check for gyro bias estimation uses an absolute threshold of 0.1 m/s².
- `gravity` (`double`, default: `9.81`): Magnitude of gravity in m/s^2,
  must be a finite value greater than 0. Used for steady-state detection
  and adaptive gain, e.g. set to `1.62` for the Moon or to simulate
  lighter gravity.
- `orientation_stddev` (`double`, default: `0.0`): Standard deviation
  of the orientation estimate, used to fill the orientation covariance.

##### Read-only parameters (require restarting the node)

- `world_frame` (`string`, default: `nwu`): The world frame with
  respect to which the orientation is indicated (see
  [REP-145](https://github.com/paulbovbel/rep/blob/5b0c670130da8222ab28d5aba75dce5a26442ffe/rep-0145.rst)).
  Valid values: `nwu`, `enu`. The default is currently `nwu` for
  backwards compatibility and is planned to change to `enu` in a future
  release after the Lyrical distribution (see issue #91); set the
  parameter explicitly to avoid a behavior change when upgrading.
- `use_mag` (`bool`, default: `false`): Whether to use the magnetic
  field data in the data fusion.
- `fixed_frame` (`string`, default: `odom`): The parent frame to be
  used in `publish_tf`.
- `publish_tf` (`bool`, default: `false`): Whether to publish a TF
  transform that represents the orientation of the IMU, using the frame
  specified in `fixed_frame` as the parent frame and the frame given
  in the input imu message as the child frame.
- `reverse_tf` (`bool`, default: `false`): If set to `true`,
  publish transforms from `imu_frame` to `fixed frame` instead of
  the other way around.
- `constant_dt` (`double`, default: `0.0`): The dt to use; if 0.0
  (default), compute dt dynamically from message headers.
- `publish_debug_topics` (`bool`, default: `false`): If set to
  `true`, publish the debug topics `imu/rpy/filtered` and
  `imu/steady_state`.
- `time_jump_threshold` (`double`, default: `0.0`): Threshold in
  seconds for detecting jumps back in time. If the ROS time jumps back
  by more than this value, the filter is reset. With the default of
  `0.0`, any jump back in time resets the filter.

#### Provided tf Transforms

- `fixed_frame` → `imu_frame`: Only for debug purposes! This is a
  transform from the fixed frame (specified in the parameter
  `fixed_frame`, default: "odom") to the `header.frame_id` frame
  from the incoming imu messages. Only the rotation is valid.

## Bug Reports & Feature Requests

We appreciate the time and effort spent submitting bug reports and
feature requests.
