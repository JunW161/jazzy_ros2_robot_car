# Installation layout (not yet validated)

Target: Ubuntu 24.04, ROS 2 Jazzy. This is a path mapping, not a verified installer. Do not run a clean rebuild against a working robot until a separate test environment has been verified.

| Repository | Runtime location |
|---|---|
| ros2/src/* | ~/ros2_ws/src/ |
| web/* | ~/ros2_ws/src/ |
| micro_ros/espidf_component/* | ~/micro_ros_ws/micro_ros_espidf_component/ |
| firmware/robot_motor_control/* | ~/micro_ros_ws/micro_ros_espidf_component/examples/robot_motor_control/ |
| lidar/driver/* | ~/ldlidar_ros2_ws/src/ |
| lidar/wifi_bridge/* | ~/Downloads/LD14P_WIFI_BRIDGE_V1/ubuntu/ (current Web path) |
| firmware/lidar_esp32_wifi/* | Verify actual ESP-IDF project path before build/flash |

Required verification: Docker image digest and helper/service configuration, driver and component revisions/licenses, ESP-IDF version and sanitized SDK configuration, Web local configuration, active map and points, external paths, firmware actually flashed, and all source/install checksums. The motor source in the current Git workspace is a separate mirror; verify any host-side scripts or build dependencies that use that mirror before declaring the release complete. Do not flash firmware just to verify this repository layout.
