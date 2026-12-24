# Copyright 2026 Hrishikesh Jha
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_gazebo = get_package_share_directory('rover_gazebo')
    pkg_localization = get_package_share_directory('rover_localization')
    pkg_navigation = get_package_share_directory('rover_navigation')
    pkg_slam = get_package_share_directory('rover_slam')
    pkg_description = get_package_share_directory('rover_description')

    default_map = os.path.join(pkg_slam, 'maps', 'apartment_map.yaml')
    warehouse_map = os.path.join(pkg_slam, 'maps', 'warehouse_map.yaml')
    default_rviz = os.path.join(pkg_description, 'rviz', 'nav_view.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    use_rviz = LaunchConfiguration('use_rviz')
    enable_person_detector = LaunchConfiguration('enable_person_detector')
    use_costmap_filters = LaunchConfiguration('use_costmap_filters')
    use_ros2_control = LaunchConfiguration('use_ros2_control')
    map_file = LaunchConfiguration('map')
    rviz_config = LaunchConfiguration('rviz_config')

    resolved_map = PythonExpression([
        "'", warehouse_map, "' if ('", map_file, "' == 'auto' and 'warehouse' in '",
        world, "') else ('", default_map, "' if '", map_file, "' == 'auto' else '",
        map_file, "')",
    ])

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo, 'launch', 'sim.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'world': world,
            'headless': headless,
            'use_ekf_tf': 'true',
            'use_ros2_control': use_ros2_control,
        }.items(),
    )

    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_localization, 'launch', 'localization.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    default_nav_params = os.path.join(pkg_navigation, 'config', 'nav2_params.yaml')
    filter_nav_params = os.path.join(pkg_navigation, 'config', 'nav2_params_filters.yaml')

    resolved_nav_params = PythonExpression([
        "'", filter_nav_params, "' if '", use_costmap_filters,
        "'.lower() == 'true' else '", default_nav_params, "'",
    ])

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_navigation, 'launch', 'navigation.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'map': resolved_map,
            'params_file': resolved_nav_params,
        }.items(),
    )

    apt_keepout = os.path.join(pkg_slam, 'maps', 'apartment_keepout.yaml')
    apt_speed = os.path.join(pkg_slam, 'maps', 'apartment_speed.yaml')
    wh_keepout = os.path.join(pkg_slam, 'maps', 'warehouse_keepout.yaml')
    wh_speed = os.path.join(pkg_slam, 'maps', 'warehouse_speed.yaml')

    resolved_keepout = PythonExpression([
        "'", wh_keepout, "' if 'warehouse' in '", world, "' else '", apt_keepout, "'",
    ])
    resolved_speed = PythonExpression([
        "'", wh_speed, "' if 'warehouse' in '", world, "' else '", apt_speed, "'",
    ])

    costmap_filters_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_navigation, 'launch', 'costmap_filters.launch.py')
        ),
        condition=IfCondition(use_costmap_filters),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'keepout_mask': resolved_keepout,
            'speed_mask': resolved_speed,
        }.items(),
    )

    person_detector_node = Node(
        package='rover_mission',
        executable='person_detector',
        name='person_detector',
        output='screen',
        condition=IfCondition(enable_person_detector),
        parameters=[{'use_sim_time': use_sim_time}],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        condition=IfCondition(use_rviz),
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
            default_value='true',
            description='Launch RViz2 visualization',
        ),
        DeclareLaunchArgument(
            'use_costmap_filters',
            default_value='false',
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
            'map',
            default_value='auto',
            description='Full path to saved occupancy grid map YAML, or auto per world',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=default_rviz,
            description='Path to RViz2 configuration file',
        ),
        sim_launch,
        localization_launch,
        navigation_launch,
        costmap_filters_launch,
        person_detector_node,
        rviz_node,
    ])
