import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_slam = get_package_share_directory('rover_slam')
    default_keepout = os.path.join(pkg_slam, 'maps', 'apartment_keepout.yaml')
    default_speed = os.path.join(pkg_slam, 'maps', 'apartment_speed.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    keepout_mask = LaunchConfiguration('keepout_mask')
    speed_mask = LaunchConfiguration('speed_mask')

    nodes = [
        'keepout_filter_mask_server',
        'keepout_costmap_filter_info_server',
        'speed_filter_mask_server',
        'speed_costmap_filter_info_server',
    ]

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('keepout_mask', default_value=default_keepout),
        DeclareLaunchArgument('speed_mask', default_value=default_speed),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='keepout_filter_mask_server',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'frame_id': 'map',
                'topic_name': '/keepout_filter_mask',
                'yaml_filename': keepout_mask,
            }],
        ),
        Node(
            package='nav2_map_server',
            executable='costmap_filter_info_server',
            name='keepout_costmap_filter_info_server',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'type': 0,
                'filter_info_topic': '/costmap_filter_info',
                'mask_topic': '/keepout_filter_mask',
                'base': 0.0,
                'multiplier': 1.0,
            }],
        ),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='speed_filter_mask_server',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'frame_id': 'map',
                'topic_name': '/speed_filter_mask',
                'yaml_filename': speed_mask,
            }],
        ),
        Node(
            package='nav2_map_server',
            executable='costmap_filter_info_server',
            name='speed_costmap_filter_info_server',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'type': 1,
                'filter_info_topic': '/speed_filter_info',
                'mask_topic': '/speed_filter_mask',
                'base': 100.0,
                'multiplier': -1.0,
            }],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_costmap_filters',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': True,
                'node_names': nodes,
            }],
        ),
    ])
