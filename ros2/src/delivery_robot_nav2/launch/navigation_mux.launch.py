import os

from launch import LaunchDescription
from launch.actions import LogInfo, TimerAction
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    share = get_package_share_directory('delivery_robot_nav2')
    params = os.path.join(
        share, 'config', 'navigation_delivery_v2.yaml'
    )

    def nav_node(package, executable, name, remappings=None, extra_parameters=None):
        return Node(
            package=package,
            executable=executable,
            name=name,
            output='screen',
            parameters=[params, extra_parameters] if extra_parameters else [params],
            remappings=remappings or [],
        )

    raw_velocity = [('cmd_vel', '/cmd_vel_nav_raw')]
    controller_velocity = [('cmd_vel', '/cmd_vel_nav_controller_raw')]
    semantic_node = Node(
        package='delivery_robot_semantic_obstacles',
        executable='semantic_obstacle_node',
        name='semantic_obstacle_node',
        output='screen',
        parameters=[{
            'clearance_m': 0.05,
            'map_wall_match_m': 0.10,
            'min_wall_length_m': 0.80,
            'max_scan_age_s': 0.60,
        }],
    )

    nodes = [
        nav_node(
            'nav2_planner', 'planner_server', 'planner_server'
        ),
        nav_node(
            'nav2_controller', 'controller_server',
            'controller_server', controller_velocity
        ),
        nav_node(
            'nav2_behaviors', 'behavior_server',
            'behavior_server', controller_velocity
        ),
        nav_node(
            'nav2_bt_navigator', 'bt_navigator', 'bt_navigator',
            extra_parameters={
                'default_nav_to_pose_bt_xml': os.path.join(
                    share, 'config', 'nav_to_pose_mission_v4.xml'
                ),
            },
        ),
        nav_node(
            'nav2_waypoint_follower', 'waypoint_follower',
            'waypoint_follower'
        ),
        nav_node(
            'nav2_velocity_smoother', 'velocity_smoother',
            'velocity_smoother', raw_velocity
        ),
        # Navigation-only curve correction BEFORE the velocity smoother, so the
        # original accel/decel limits AND Collision Monitor remain downstream.
        # Manual/Mapping do not enter this pipeline.
        Node(
            package='delivery_robot_nav_curve_guard',
            executable='nav_curve_guard',
            name='nav_curve_guard',
            output='screen',
            parameters=[{
                'wheel_radius_m': 0.044, 'track_width_m': 0.195,
                'min_inner_wheel_rpm': 18.0,
                'max_wheel_rpm': 49.0,
                'max_linear_mps': 0.18,
                'max_angular_radps': 0.94,
                'minimum_curve_linear_mps': 0.06,
                'enabled': True,
            }],
        ),
        Node(
            package='nav2_collision_monitor',
            executable='collision_monitor',
            name='collision_monitor',
            output='screen',
            parameters=[
                params,
                {'cmd_vel_out_topic': '/cmd_vel_nav'}
            ],
        ),
    ]

    lifecycle_nodes = [
        'controller_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower',
        'velocity_smoother',
        'collision_monitor',
    ]

    manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation_mux',
        output='screen',
        parameters=[{
            'autostart': True,
            'bond_timeout': 4.0,
            'node_names': lifecycle_nodes,
        }],
    )

    return LaunchDescription([
        LogInfo(
            msg='NAVIGATION MUX: output /cmd_vel_nav'
        ),
        semantic_node,
        Node(package='delivery_robot_semantic_obstacles',
             executable='nav_path_monitor', name='nav_path_monitor', output='screen'),
        *nodes,
        TimerAction(period=2.0, actions=[manager]),
    ])
