# Copyright 2026 Hrishikesh Jha
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _spawn_rover_nodes(ns: str, x: str, y: str, yaw: str, xacro_path: str, use_sim_time):
    desc = ParameterValue(
        Command([
            'xacro ', xacro_path,
            ' publish_odom_tf:=true',
            ' enable_camera:=false',
            f' topic_prefix:=/{ns}',
            f' frame_prefix:={ns}/',
        ]),
        value_type=str,
    )
    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=ns,
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'frame_prefix': f'{ns}/',
                'robot_description': desc,
            }],
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            name=f'spawn_{ns}',
            output='screen',
            arguments=[
                '-world', 'warehouse',
                '-name', ns,
                '-topic', f'/{ns}/robot_description',
                '-x', x, '-y', y, '-z', '0.01', '-Y', yaw,
            ],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ]


def generate_launch_description():
    pkg_gazebo = get_package_share_directory('rover_gazebo')
    pkg_desc = get_package_share_directory('rover_description')
    pkg_ros_gz = get_package_share_directory('ros_gz_sim')

    world_path = os.path.join(pkg_gazebo, 'worlds', 'warehouse.sdf')
    xacro_path = os.path.join(pkg_desc, 'urdf', 'rover.urdf.xacro')
    bridge_cfg = os.path.join(pkg_gazebo, 'config', 'gz_bridge_multirobot.yaml')

    headless = LaunchConfiguration('headless')
    use_sim_time = LaunchConfiguration('use_sim_time')
    gz_args = PythonExpression([
        "'-r -s --headless-rendering " + world_path + "' if '", headless,
        "'.lower() == 'true' else '-r " + world_path + "'",
    ])

    actions = [
        AppendEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=os.path.dirname(pkg_gazebo)),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args}.items(),
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='multirobot_gz_bridge',
            output='screen',
            parameters=[{'config_file': bridge_cfg, 'use_sim_time': use_sim_time}],
        ),
    ]
    actions.extend(
        _spawn_rover_nodes('rover_1', '-6.5', '-4.5', '0.0', xacro_path, use_sim_time))
    actions.extend(
        _spawn_rover_nodes('rover_2', '6.5', '5.0', '3.14159', xacro_path, use_sim_time))
    return LaunchDescription(actions)
