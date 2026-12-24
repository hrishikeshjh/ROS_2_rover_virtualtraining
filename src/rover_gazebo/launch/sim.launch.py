import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_gazebo = get_package_share_directory('rover_gazebo')
    pkg_description = get_package_share_directory('rover_description')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    gz_resource_root = os.path.dirname(pkg_gazebo)

    apartment_world = os.path.join(pkg_gazebo, 'worlds', 'indoor_apartment.sdf')
    warehouse_world = os.path.join(pkg_gazebo, 'worlds', 'warehouse.sdf')
    default_xacro = os.path.join(pkg_description, 'urdf', 'rover.urdf.xacro')
    bridge_ekf = os.path.join(pkg_gazebo, 'config', 'gz_bridge.yaml')
    bridge_no_ekf = os.path.join(pkg_gazebo, 'config', 'gz_bridge_no_ekf.yaml')

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    use_ekf_tf = LaunchConfiguration('use_ekf_tf')
    enable_wheel_slip = LaunchConfiguration('enable_wheel_slip')
    use_ros2_control = LaunchConfiguration('use_ros2_control')
    use_sim_time = LaunchConfiguration('use_sim_time')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    z_pose = LaunchConfiguration('z_pose')
    yaw_pose = LaunchConfiguration('yaw_pose')

    # Resolve shorthand world names ("apartment" / "warehouse") or explicit SDF paths.
    resolved_world = PythonExpression([
        "'", apartment_world, "' if '", world, "' == 'apartment' else (",
        "'", warehouse_world, "' if '", world, "' == 'warehouse' else '", world, "')",
    ])
    world_name = PythonExpression([
        "'warehouse' if 'warehouse' in '", resolved_world, "' else 'indoor_apartment'",
    ])
    resolved_x = PythonExpression([
        "'-6.5' if ('", x_pose, "' == 'auto' and 'warehouse' in '", resolved_world, "') else ('-4.2' if '", x_pose, "' == 'auto' else '", x_pose, "')",
    ])
    resolved_y = PythonExpression([
        "'-4.5' if ('", y_pose, "' == 'auto' and 'warehouse' in '", resolved_world, "') else ('-2.5' if '", y_pose, "' == 'auto' else '", y_pose, "')",
    ])
    publish_odom_tf = PythonExpression(
        ["'false' if '", use_ekf_tf, "'.lower() == 'true' else 'true'"]
    )
    bridge_config = PythonExpression(
        ["'", bridge_ekf, "' if '", use_ekf_tf, "'.lower() == 'true' else '", bridge_no_ekf, "'"]
    )
    gz_args = PythonExpression(
        ["'-r -s --headless-rendering ' + '", resolved_world, "' if '", headless, "'.lower() == 'true' else '-r ' + '", resolved_world, "'"]
    )

    robot_description = ParameterValue(
        Command([
            'xacro ', default_xacro,
            ' publish_odom_tf:=', publish_odom_tf,
            ' enable_wheel_slip:=', enable_wheel_slip,
            ' use_ros2_control:=', use_ros2_control,
        ]),
        value_type=str,
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    return LaunchDescription([
        AppendEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=gz_resource_root,
        ),
        DeclareLaunchArgument(
            'world',
            default_value='apartment',
            description='World shorthand (apartment | warehouse) or full path to SDF file',
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run Gazebo server headless (for CI or no-display runs)',
        ),
        DeclareLaunchArgument(
            'use_ekf_tf',
            default_value='true',
            description='Disable DiffDrive /tf broadcast so EKF owns odom->base_footprint',
        ),
        DeclareLaunchArgument(
            'enable_wheel_slip',
            default_value='false',
            description='Enable gz-sim-wheel-slip-system for slip/drift testing',
        ),
        DeclareLaunchArgument(
            'use_ros2_control',
            default_value='false',
            description='Swap Gazebo DiffDrive plugin for gz_ros2_control',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (/clock) time',
        ),
        DeclareLaunchArgument('x_pose', default_value='auto', description='Initial spawn X (m) or auto per world'),
        DeclareLaunchArgument('y_pose', default_value='auto', description='Initial spawn Y (m) or auto per world'),
        DeclareLaunchArgument('z_pose', default_value='0.01', description='Initial spawn Z (m)'),
        DeclareLaunchArgument('yaw_pose', default_value='0.0', description='Initial spawn yaw (rad)'),
        gz_sim,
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
            package='ros_gz_sim',
            executable='create',
            name='spawn_slam_rover',
            output='screen',
            arguments=[
                '-world', world_name,
                '-name', 'slam_rover',
                '-topic', 'robot_description',
                '-x', resolved_x,
                '-y', resolved_y,
                '-z', z_pose,
                '-Y', yaw_pose,
            ],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='ros_gz_bridge',
            output='screen',
            parameters=[{
                'config_file': bridge_config,
                'use_sim_time': use_sim_time,
            }],
        ),
        # ros2_control controllers + relay used only when use_ros2_control:=true
        Node(
            package='controller_manager',
            executable='spawner',
            name='spawn_joint_state_broadcaster',
            output='screen',
            condition=IfCondition(use_ros2_control),
            arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            name='spawn_diff_drive_controller',
            output='screen',
            condition=IfCondition(use_ros2_control),
            arguments=['diff_drive_controller', '--controller-manager', '/controller_manager'],
        ),
        Node(
            package='rover_control',
            executable='controller_relay.py',
            name='controller_relay',
            output='screen',
            condition=IfCondition(use_ros2_control),
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
