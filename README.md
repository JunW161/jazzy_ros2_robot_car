# Delivery Robot — ROS 2 Jazzy / V5.22 RC2

Structured source candidate from the running Ubuntu system. See INSTALL.md and docs/RC2_SOURCE_LAYOUT.md. This layout has not yet been rebuilt and verified from a clean clone.

- `ros2/src`: navigation, localization, robot description, interfaces, mission and command mux.
- `web`: Web ROS packages; install these into the ROS 2 workspace as well.
- `micro_ros`: ESP-IDF component and Docker Agent configuration notes.
- `firmware`: motor and LiDAR firmware candidates.
- `lidar`: ROS driver source and active host Wi-Fi bridge source.
- `maps`: existing repository maps; active local Web data is not automatically copied.
