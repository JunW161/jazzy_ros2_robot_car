"""One controlled CLI entry for the integrated ROS stack (EXTERNAL LiDAR/Agent).

Do not run in parallel with the Web-managed process launcher. Starts Odom
bridge with TF disabled, EKF as sole odom TF owner, AMCL as map TF owner,
Nav2 collision monitor -> mux in STOP mode, Mission Manager and Web bridge.
No physical motion is initiated by launch; a goal still needs live preflight.
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _path(package, filename):
    return str(Path(get_package_share_directory(package)) / 'launch' / filename)


def _make_model(context):
    urdf_path = Path(get_package_share_directory('delivery_robot_description')) / 'urdf' / 'delivery_car_robot.urdf'
    if not urdf_path.is_file():
        raise RuntimeError('Missing installed delivery_robot_description URDF: ' + str(urdf_path))
    return [Node(package='robot_state_publisher', executable='robot_state_publisher',
                 name='robot_state_publisher', output='screen',
                 parameters=[{'robot_description': urdf_path.read_text(), 'use_sim_time': False}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Absolute saved map.yaml; required, not a SLAM preview.'),
        LogInfo(msg='INTEGRATED: external Agent/LiDAR must run. NO parallel Web-managed stack! Mux starts STOP.'),
        OpaqueFunction(function=_make_model),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            _path('delivery_robot_localization_v14', 'full_localization.launch.py')),
            launch_arguments={'map': LaunchConfiguration('map'), 'use_sim_time':'false'}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            _path('delivery_robot_nav2','navigation_integrated_mux.launch.py'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            _path('delivery_robot_mission','mission_manager.launch.py'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            _path('delivery_robot_web_bridge','web_bridge.launch.py'))),
    ])
