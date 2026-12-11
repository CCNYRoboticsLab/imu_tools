## Details

The rviz_imu_plugin package is used to display
[sensor_msgs/Imu](https://docs.ros.org/en/noetic/api/sensor_msgs/html/msg/Imu.html)
messages in [rviz](https://index.ros.org/p/rviz). Once you install
the package, it is available as the `rviz_imu_plugin/Imu` display
plugin.

It displays the orientation of the IMU using a box as well as
coordinate axes; the acceleration can be visualized using a vector.
The coordinate axes are enabled by default, while the box and the
acceleration vector are disabled by default and can be enabled in the
display properties. The properties are grouped into "Box properties",
"Axes properties" and "Acceleration properties"; a top-level
`fixed_frame_orientation` option controls whether the display is
oriented to the fixed frame.

![attachment:rviz_imu_plugin.png](doc/rviz_imu_plugin.png)
