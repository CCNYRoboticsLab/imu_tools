## Details

The imu_filter_madgwick package is
used to filter and fuse raw data from IMU devices. It fuses angular
velocities, accelerations, and (optionally) magnetic readings from a
generic IMU device into an orientation quaternion, and publishes the
fused data on the `imu/data` topic. The package has been tested using
the raw data output of a Phidgets IMU (Spatial 3/3/3) device. The
package is a wrapper of Sebastian Madgwick's IMU filter \[1\].

## Supported devices

The filter should be general enough to use with any IMU which publishes
angular velocities and linear accelerations (and optionally magnetic
field).

It has been tested with:

[Phidgets Spatial 3/3/3](http://www.phidgets.com/products.php?product_id=1056_0)

## Example

Here's an example of the non-ROS version of the code, courtesy of
Sebastian Madgwick.

[Youtube](https://www.youtube.com/watch?v=BXsGWoOMtmU)

Todo: similar video from rviz.

## ROS API

Two drivers are available: the standalone node `imu_filter_node` and
the nodelet `imu_filter_madgwick/ImuFilterNodelet`. Their parameters
and topics are identical. The launch file
`launch/imu_filter_madgwick.launch` starts a nodelet manager
(`imu_manager`) and loads the `imu_filter_madgwick/ImuFilterNodelet`
nodelet into it.

#### Subscribed Topics

- `imu/data_raw`
  ([sensor_msgs/Imu](https://docs.ros.org/en/noetic/api/sensor_msgs/html/msg/Imu.html)):
  Message containing raw IMU data, including angular velocities and
  linear accelerations.
- `imu/mag`
  ([sensor_msgs/MagneticField](https://docs.ros.org/en/noetic/api/sensor_msgs/html/msg/MagneticField.html)):
  \[optional\] Magnetic field vector.

#### Published Topics

- `imu/data`
  ([sensor_msgs/Imu](https://docs.ros.org/en/noetic/api/sensor_msgs/html/msg/Imu.html)):
  The fused Imu message, containing the orientation.
- `imu/rpy/filtered`
  ([geometry_msgs/Vector3Stamped](https://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/Vector3Stamped.html)):
  *Debug only:* The roll, pitch and yaw angles corresponding to the
  filtered orientation. Only published when `~publish_debug_topics` is
  `true`.
- `imu/rpy/raw`
  ([geometry_msgs/Vector3Stamped](https://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/Vector3Stamped.html)):
  *Debug only:* The roll, pitch and yaw angles of the stateless
  orientation estimate computed from the latest accelerometer and
  magnetometer readings. Only published when `~publish_debug_topics` is
  `true` and magnetic field data is used (`~use_mag` is `true`).
- `imu/orientation_filtered`
  ([geometry_msgs/PoseStamped](https://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/PoseStamped.html)):
  *Debug only:* The filtered orientation as a pose in the fixed frame,
  together with the position looked up from TF. Only published when
  `~publish_debug_topics` is `true`.

#### Parameters

##### Dynamically Reconfigurable Parameters

See the
[dynamic_reconfigure](https://index.ros.org/p/dynamic_reconfigure)
package for details on dynamically reconfigurable parameters.

- `~gain` (`double`, default: `0.1`): Gain of the filter. Higher values
  lead to faster convergence but more noise. Lower values lead to slower
  convergence but smoother signal. Range: 0.0 to 1.0
- `~zeta` (`double`, default: `0.0`): Gyro drift gain (approx. rad/s).
  Range: -1.0 to 1.0
- `~mag_bias_x` (`double`, default: `0.0`): Magnetometer bias (hard iron
  correction), x component. Range: -10.0 to 10.0
- `~mag_bias_y` (`double`, default: `0.0`): Magnetometer bias (hard iron
  correction), y component. Range: -10.0 to 10.0
- `~mag_bias_z` (`double`, default: `0.0`): Magnetometer bias (hard iron
  correction), z component. Range: -10.0 to 10.0
- `~orientation_stddev` (`double`, default: `0.0`): Standard deviation
  of the orientation estimate. Range: 0.0 to 100.0

##### Not Dynamically Reconfigurable Parameters

- `~world_frame` (`string`, default: `enu`): The world frame with
  respect to which the orientation is indicated (see
  [REP-145](https://github.com/paulbovbel/rep/blob/5b0c670130da8222ab28d5aba75dce5a26442ffe/rep-0145.rst)).
  Valid values: `enu`, `nwu`, `ned`.
- `~use_mag` (`bool`, default: `true`): Whether to use the magnetic
  field data in the data fusion.
- `~fixed_frame` (`string`, default: `odom`): The parent frame to be
  used in `publish_tf`.
- `~publish_tf` (`bool`, default: `true`): Whether to publish a TF
  transform that represents the orientation of the IMU, using the frame
  specified in `fixed_frame` as the parent frame and the frame given
  in the input imu message as the child frame.
- `~reverse_tf` (`bool`, default: `false`): If set to `true`,
  publish transforms from `imu_frame` to `fixed frame` instead of
  the other way around.
- `~constant_dt` (`double`, default: `0.0`): The dt to use; if 0.0
  (default), compute dt dynamically from message headers.
- `~publish_debug_topics` (`bool`, default: `false`): If set to
  `true`, publish the debug topics `imu/rpy/filtered`, `imu/rpy/raw`
  and `imu/orientation_filtered`.
- `~stateless` (`bool`, default: `false`): If set to `true`, don't
  publish a filtered orientation. Instead, publish the stateless
  estimate of the orientation based on the latest accelerometer (and
  optionally magnetometer) readings alone. Useful for debugging.
- `~remove_gravity_vector` (`bool`, default: `false`): If set to
  `true`, subtract the gravity vector from the `acceleration` field
  in the published IMU message.
- `~time_jump_threshold` (`double`, default: `0.0`): Threshold in
  seconds for detecting jumps back in time. If the ROS time jumps back
  by more than this value, the filter is reset. With the default of
  `0.0`, any jump back in time resets the filter.
- `~yaw_offset` (`double`, default: `0.0`): Yaw offset in radians that
  is applied to the published orientation.
- `~declination` (`double`, default: `0.0`): Magnetic declination in
  radians. It is subtracted from `~yaw_offset` before the resulting yaw
  offset is applied to the published orientation.

## References

\[1\] <http://www.x-io.co.uk/open-source-imu-and-ahrs-algorithms/>

## Bug Reports & Feature Requests

We appreciate the time and effort spent submitting bug reports and
feature requests.
