# Micro-ROS Agent

Current runtime uses Docker image `microros/micro-ros-agent:jazzy`, host networking, and Agent arguments `udp4 --port 8888 -v6`. The Web package's `agent_service.py` implements the existing helper interface. Verify its actual helper, permissions and image digest before deploying. No container image is stored in Git.
