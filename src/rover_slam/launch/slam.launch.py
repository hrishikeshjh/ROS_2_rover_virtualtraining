import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_rover_slam = get_package_share_directory('rover_slam')
    pkg_slam_toolbox = get_package_share_directory('slam_toolbox')

    default_params = os.path.join(
        pkg_rover_slam, 'config', 'mapper_params_online_async.yaml'
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    slam_params_file = LaunchConfiguration('slam_params_file')

    online_async_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_slam_toolbox, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': slam_params_file,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (/clock) time',
        ),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=default_params,
            description='Path to slam_toolbox parameter YAML file',
        ),
        online_async_launch,
    ])
