# Copyright 2026 Hrishikesh Jha
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.
"""
Real-robot bring-up launch (no Gazebo dependencies).

Runs the exact same autonomy stack as ``full_autonomy.launch.py`` against
physical hardware using wall-clock time (``use_sim_time:=false``):

- ``robot_state_publisher`` from the rover URDF/Xacro
- EKF localization (``/odom`` + ``/imu`` -> ``/odometry/filtered`` + TF)
- optional ``micro_ros_agent`` (serial link to the ESP32 firmware)
- Nav2 (AMCL, map_server, planner/controller, collision monitor, ...)
- mission executive, semantic room navigation, AMCL recovery, web dashboard
- optional person detector and Nav2 costmap filters

The physical base (ESP32 ``micro-ROS`` firmware in ``firmware/esp32_rover``)
and LiDAR driver are expected to publish ``/scan``, ``/imu``, ``/odom``,
``/joint_states``, ``/battery_state`` and the camera topics (if fitted) with
the same ROS 2 Jazzy topic contract as ``rover_gazebo``.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_description = get_package_share_directory('rover_description')
    pkg_localization = get_package_share_directory('rover_localization')
    pkg_navigation = get_package_share_directory('rover_navigation')
    pkg_slam = get_package_share_directory('rover_slam')
    pkg_mission = get_package_share_directory('rover_mission')

    default_map = os.path.join(pkg_slam, 'maps', 'apartment_map.yaml')
    default_waypoints = os.path.join(pkg_mission, 'config', 'waypoints.yaml')
    default_rooms = os.path.join(pkg_mission, 'config', 'semantic_rooms.yaml')
    default_xacro = os.path.join(pkg_description, 'urdf', 'rover.urdf.xacro')
    default_rviz = os.path.join(pkg_description, 'rviz', 'nav_view.rviz')
    default_nav_params = os.path.join(pkg_navigation, 'config', 'nav2_params.yaml')
    filter_nav_params = os.path.join(pkg_navigation, 'config', 'nav2_params_filters.yaml')
    default_keepout = os.path.join(pkg_slam, 'maps', 'apartment_keepout.yaml')
    default_speed = os.path.join(pkg_slam, 'maps', 'apartment_speed.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    xacro_file = LaunchConfiguration('xacro_file')
    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    use_costmap_filters = LaunchConfiguration('use_costmap_filters')
    keepout_mask = LaunchConfiguration('keepout_mask')
    speed_mask = LaunchConfiguration('speed_mask')
    enable_ekf = LaunchConfiguration('enable_ekf')
    enable_nav2 = LaunchConfiguration('enable_nav2')
    enable_person_detector = LaunchConfiguration('enable_person_detector')
    enable_mission = LaunchConfiguration('enable_mission')
    waypoints_file = LaunchConfiguration('waypoints')
    max_patrol_goals = LaunchConfiguration('max_patrol_goals')
    low_soc_threshold = LaunchConfiguration('low_soc_threshold')
    charge_target = LaunchConfiguration('charge_target')
    dock_x = LaunchConfiguration('dock_x')
    dock_y = LaunchConfiguration('dock_y')
    dock_yaw = LaunchConfiguration('dock_yaw')
    tag_id = LaunchConfiguration('tag_id')
    enable_semantic = LaunchConfiguration('enable_semantic')
    semantic_rooms = LaunchConfiguration('semantic_rooms')
    enable_recovery = LaunchConfiguration('enable_recovery')
    enable_dashboard = LaunchConfiguration('enable_dashboard')
    dashboard_host = LaunchConfiguration('dashboard_host')
    dashboard_port = LaunchConfiguration('dashboard_port')
    enable_microros_agent = LaunchConfiguration('enable_microros_agent')
    micro_ros_device = LaunchConfiguration('micro_ros_device')
    micro_ros_baud = LaunchConfiguration('micro_ros_baud')
    enable_rviz = LaunchConfiguration('enable_rviz')
    rviz_config = LaunchConfiguration('rviz_config')

    resolved_nav_params = PythonExpression([
        "'", params_file, "' if '", params_file, "' != 'auto' else ('",
        filter_nav_params, "' if '", use_costmap_filters, "'.lower() == 'true' else '",
        default_nav_params, "')",
    ])
    sim_time_flag = PythonExpression([
        "'--use-sim-time' if '", use_sim_time, "'.lower() == 'true' else '--no-use-sim-time'",
    ])
    filters_enabled = IfCondition(PythonExpression([
        "'", use_costmap_filters, "'.lower() == 'true' and '", enable_nav2, "'.lower() == 'true'",
    ]))

    robot_description = ParameterValue(
        Command([
            'xacro ', xacro_file,
            ' publish_odom_tf:=false enable_wheel_slip:=false use_ros2_control:=false',
        ]),
        value_type=str,
    )

    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_localization, 'launch', 'localization.launch.py')
        ),
        condition=IfCondition(enable_ekf),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_navigation, 'launch', 'navigation.launch.py')
        ),
        condition=IfCondition(enable_nav2),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'map': map_file,
            'params_file': resolved_nav_params,
            'autostart': autostart,
        }.items(),
    )

    costmap_filters_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_navigation, 'launch', 'costmap_filters.launch.py')
        ),
        condition=filters_enabled,
        launch_arguments={
            'use_sim_time': use_sim_time,
            'keepout_mask': keepout_mask,
            'speed_mask': speed_mask,
        }.items(),
    )

    mission_node = Node(
        package='rover_mission',
        executable='mission_executive',
        name='mission_executive',
        output='screen',
        condition=IfCondition(enable_mission),
        arguments=[
            '--waypoints', waypoints_file,
            '--max-patrol-goals', max_patrol_goals,
            '--low-soc-threshold', low_soc_threshold,
            '--charge-target', charge_target,
            '--dock-x', dock_x,
            '--dock-y', dock_y,
            '--dock-yaw', dock_yaw,
            '--tag-id', tag_id,
            sim_time_flag,
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    semantic_node = Node(
        package='rover_mission',
        executable='semantic_map_server',
        name='semantic_map_server',
        output='screen',
        condition=IfCondition(enable_semantic),
        arguments=['--rooms', semantic_rooms, sim_time_flag],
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

    person_detector_node = Node(
        package='rover_mission',
        executable='person_detector',
        name='person_detector',
        output='screen',
        condition=IfCondition(enable_person_detector),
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

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        condition=IfCondition(enable_rviz),
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Hardware runs on wall-clock time (override true only for bag replay)',
        ),
        DeclareLaunchArgument(
            'xacro_file',
            default_value=default_xacro,
            description='Path to rover.urdf.xacro',
        ),
        DeclareLaunchArgument(
            'map',
            default_value=default_map,
            description='Full path to saved occupancy grid map YAML',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value='auto',
            description=(
                'Nav2 params YAML, or auto '
                '(filters variant when use_costmap_filters:=true)'
            ),
        ),
        DeclareLaunchArgument(
            'autostart',
            default_value='true',
            description='Automatically transition Nav2 lifecycle nodes to active',
        ),
        DeclareLaunchArgument(
            'use_costmap_filters',
            default_value='false',
            description='Enable Nav2 KeepoutFilter and SpeedFilter mask servers',
        ),
        DeclareLaunchArgument(
            'keepout_mask',
            default_value=default_keepout,
            description='Keepout mask YAML (choose warehouse_keepout.yaml for warehouse maps)',
        ),
        DeclareLaunchArgument(
            'speed_mask',
            default_value=default_speed,
            description='Speed limit mask YAML (choose warehouse_speed.yaml for warehouse maps)',
        ),
        DeclareLaunchArgument(
            'enable_ekf',
            default_value='true',
            description='Run robot_localization EKF (odom + IMU -> /odometry/filtered + TF)',
        ),
        DeclareLaunchArgument(
            'enable_nav2',
            default_value='true',
            description='Run Nav2 localization and navigation stack',
        ),
        DeclareLaunchArgument(
            'enable_person_detector',
            default_value='false',
            description='Enable person detector when a hardware camera publishes /camera/image',
        ),
        DeclareLaunchArgument(
            'enable_mission',
            default_value='true',
            description='Start the unified mission executive',
        ),
        DeclareLaunchArgument(
            'waypoints',
            default_value=default_waypoints,
            description='Patrol waypoints YAML for mission_executive',
        ),
        DeclareLaunchArgument(
            'max_patrol_goals',
            default_value='5',
            description='Patrol goals before COMPLETE',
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
        DeclareLaunchArgument(
            'dock_x', default_value='-1.05', description='Charging dock X in map frame (m)',
        ),
        DeclareLaunchArgument(
            'dock_y', default_value='0.0', description='Charging dock Y in map frame (m)',
        ),
        DeclareLaunchArgument(
            'dock_yaw',
            default_value='3.14159',
            description='Charging dock yaw in map frame (rad)',
        ),
        DeclareLaunchArgument(
            'tag_id', default_value='0', description='AprilTag ID on the charging dock',
        ),
        DeclareLaunchArgument(
            'enable_semantic',
            default_value='true',
            description='Start semantic map markers and natural-language Nav2 goal server',
        ),
        DeclareLaunchArgument(
            'semantic_rooms',
            default_value=default_rooms,
            description='Semantic rooms YAML (choose warehouse_rooms.yaml for warehouse)',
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
            'dashboard_host', default_value='127.0.0.1',
            description='Web dashboard bind address',
        ),
        DeclareLaunchArgument(
            'dashboard_port', default_value='8080',
            description='Web dashboard HTTP/WebSocket port',
        ),
        DeclareLaunchArgument(
            'enable_microros_agent',
            default_value='false',
            description=(
                'Launch micro_ros_agent serial bridge for the ESP32 base '
                '(install ros-jazzy-micro-ros-agent)'
            ),
        ),
        DeclareLaunchArgument(
            'micro_ros_device', default_value='/dev/ttyUSB0',
            description='ESP32 serial device',
        ),
        DeclareLaunchArgument(
            'micro_ros_baud', default_value='115200',
            description='ESP32 serial baud rate',
        ),
        DeclareLaunchArgument(
            'enable_rviz',
            default_value='false',
            description='Launch RViz2 visualization',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=default_rviz,
            description='Path to RViz2 configuration file',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'robot_description': robot_description,
            }],
        ),
        Node(
            package='micro_ros_agent',
            executable='micro_ros_agent',
            name='micro_ros_agent',
            output='screen',
            condition=IfCondition(enable_microros_agent),
            arguments=['serial', '--dev', micro_ros_device, '-b', micro_ros_baud],
        ),
        localization_launch,
        navigation_launch,
        costmap_filters_launch,
        mission_node,
        semantic_node,
        recovery_node,
        person_detector_node,
        dashboard_node,
        rviz_node,
    ])
