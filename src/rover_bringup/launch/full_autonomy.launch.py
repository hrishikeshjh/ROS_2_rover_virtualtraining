# Copyright 2026 Hrishikesh Jha
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.
"""One-command v4 full autonomy demo: Gazebo + EKF + Nav2 + filters + mission + dashboard."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_bringup = get_package_share_directory('rover_bringup')
    pkg_description = get_package_share_directory('rover_description')
    pkg_mission = get_package_share_directory('rover_mission')

    default_rviz = os.path.join(pkg_description, 'rviz', 'nav_view.rviz')
    apt_waypoints = os.path.join(pkg_mission, 'config', 'waypoints.yaml')
    wh_waypoints = os.path.join(pkg_mission, 'config', 'warehouse_waypoints.yaml')
    apt_rooms = os.path.join(pkg_mission, 'config', 'semantic_rooms.yaml')
    wh_rooms = os.path.join(pkg_mission, 'config', 'warehouse_rooms.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    use_costmap_filters = LaunchConfiguration('use_costmap_filters')
    use_ros2_control = LaunchConfiguration('use_ros2_control')
    enable_person_detector = LaunchConfiguration('enable_person_detector')
    enable_mission = LaunchConfiguration('enable_mission')
    enable_semantic = LaunchConfiguration('enable_semantic')
    enable_recovery = LaunchConfiguration('enable_recovery')
    enable_dashboard = LaunchConfiguration('enable_dashboard')
    dashboard_host = LaunchConfiguration('dashboard_host')
    dashboard_port = LaunchConfiguration('dashboard_port')
    max_patrol_goals = LaunchConfiguration('max_patrol_goals')
    low_soc_threshold = LaunchConfiguration('low_soc_threshold')
    charge_target = LaunchConfiguration('charge_target')

    resolved_waypoints = PythonExpression([
        "'", wh_waypoints, "' if 'warehouse' in '", world, "' else '", apt_waypoints, "'",
    ])
    resolved_rooms = PythonExpression([
        "'", wh_rooms, "' if 'warehouse' in '", world, "' else '", apt_rooms, "'",
    ])
    resolved_dock_x = PythonExpression([
        "'-1.75' if 'warehouse' in '", world, "' else '-1.05'",
    ])
    resolved_dock_y = PythonExpression([
        "'0.0'",
    ])
    resolved_dock_yaw = PythonExpression([
        "'3.14159'",
    ])
    resolved_tag_id = PythonExpression([
        "'1' if 'warehouse' in '", world, "' else '0'",
    ])
    resolved_max_goals = PythonExpression([
        "'6' if ('warehouse' in '", world, "' and '", max_patrol_goals, "' == 'auto') else ",
        "('5' if '", max_patrol_goals, "' == 'auto' else '", max_patrol_goals, "')",
    ])

    autonomy_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bringup, 'launch', 'autonomous.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'world': world,
            'headless': headless,
            'use_rviz': use_rviz,
            'use_costmap_filters': use_costmap_filters,
            'use_ros2_control': use_ros2_control,
            'enable_person_detector': enable_person_detector,
            'rviz_config': default_rviz,
        }.items(),
    )

    mission_node = Node(
        package='rover_mission',
        executable='mission_executive',
        name='mission_executive',
        output='screen',
        condition=IfCondition(enable_mission),
        arguments=[
            '--waypoints', resolved_waypoints,
            '--dock-x', resolved_dock_x,
            '--dock-y', resolved_dock_y,
            '--dock-yaw', resolved_dock_yaw,
            '--tag-id', resolved_tag_id,
            '--low-soc-threshold', low_soc_threshold,
            '--charge-target', charge_target,
            '--max-patrol-goals', resolved_max_goals,
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    semantic_node = Node(
        package='rover_mission',
        executable='semantic_map_server',
        name='semantic_map_server',
        output='screen',
        condition=IfCondition(enable_semantic),
        arguments=['--rooms', resolved_rooms],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    recovery_node = Node(
        package='rover_mission',
        executable='amcl_recovery',
        name='amcl_recovery',
        output='screen',
        condition=IfCondition(enable_recovery),
        parameters=[{'use_sim_time': use_sim_time}],
    )

    dashboard_node = Node(
        package='rover_mission',
        executable='web_dashboard',
        name='web_dashboard',
        output='screen',
        condition=IfCondition(enable_dashboard),
        arguments=['--host', dashboard_host, '--port', dashboard_port],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (/clock) time',
        ),
        DeclareLaunchArgument(
            'world',
            default_value='apartment',
            description='World shorthand (apartment | warehouse) or SDF path',
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run Gazebo Harmonic server headless',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='false',
            description='Launch RViz2 (the web dashboard is the default operator UI)',
        ),
        DeclareLaunchArgument(
            'use_costmap_filters',
            default_value='true',
            description='Enable Nav2 KeepoutFilter and SpeedFilter mask servers',
        ),
        DeclareLaunchArgument(
            'use_ros2_control',
            default_value='false',
            description='Swap Gazebo DiffDrive for gz_ros2_control + diff_drive_controller',
        ),
        DeclareLaunchArgument(
            'enable_person_detector',
            default_value='true',
            description='Enable clothing-agnostic person detector + Nav2 /speed_limit gating',
        ),
        DeclareLaunchArgument(
            'enable_mission',
            default_value='true',
            description='Start the unified mission executive (patrol/low-battery/dock/resume)',
        ),
        DeclareLaunchArgument(
            'enable_semantic',
            default_value='true',
            description='Start semantic map markers and natural-language Nav2 goal server',
        ),
        DeclareLaunchArgument(
            'enable_recovery',
            default_value='true',
            description='Start kidnapped-robot AMCL covariance recovery monitor',
        ),
        DeclareLaunchArgument(
            'enable_dashboard',
            default_value='true',
            description='Start the aiohttp web operator dashboard',
        ),
        DeclareLaunchArgument(
            'dashboard_host',
            default_value='127.0.0.1',
            description='Web dashboard bind address',
        ),
        DeclareLaunchArgument(
            'dashboard_port',
            default_value='8080',
            description='Web dashboard HTTP/WebSocket port',
        ),
        DeclareLaunchArgument(
            'max_patrol_goals',
            default_value='auto',
            description='Patrol goals before mission COMPLETE (auto: 5 apartment, 6 warehouse)',
        ),
        DeclareLaunchArgument(
            'low_soc_threshold',
            default_value='0.20',
            description='Battery SOC fraction that triggers dock return',
        ),
        DeclareLaunchArgument(
            'charge_target',
            default_value='0.95',
            description='Battery SOC fraction that resumes patrol after charging',
        ),
        autonomy_launch,
        mission_node,
        semantic_node,
        recovery_node,
        dashboard_node,
    ])
