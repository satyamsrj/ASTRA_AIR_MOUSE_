# livox_ros_driver2 (vendored)

Upstream: https://github.com/Livox-SDK/livox_ros_driver2 at commit
`21445540f0d100dc86a7e6df312dd70bbdb4afdf` (2026-09-21), MIT licence (LICENSE.txt).

Local changes:
* `package.xml` is upstream's `package_ROS1.xml` (upstream's build.sh copies it in).
* `build.sh` removed: it deletes the catkin workspace's build/ and devel/.
* `CMakeLists.txt` defaults `ROS_EDITION` to ROS1.

Needs Livox-SDK2 in /usr/local (commit c0796f04, `cmake .. && make && sudo make install`;
the Docker image does this). Real Mid-360S: `roslaunch livox_ros_driver2 msg_MID360s.launch`
publishes `livox_ros_driver2/CustomMsg` on /livox/lidar and sensor_msgs/Imu on /livox/imu,
which is what the simulated sensor (nidar_livox_sim) publishes too.
