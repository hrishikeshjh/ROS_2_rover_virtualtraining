# rover_control

Optional **ros2_control** configuration for the rover, mirroring the real ESP32
motor driver + quadrature encoder interface:

- `config/rover_controllers.yaml` — `controller_manager` (50 Hz),
  `joint_state_broadcaster`, `diff_drive_controller` (wheel separation 0.34 m,
  wheel radius 0.06 m, odometry TF disabled because EKF owns `odom -> base_footprint`).
- `scripts/controller_relay.py` — bridges the stack's `/cmd_vel`
  (`geometry_msgs/msg/Twist`) to `/diff_drive_controller/cmd_vel`
  (`geometry_msgs/msg/TwistStamped`, required by current Jazzy `ros2_controllers >= 4.43`)
  and republishes `/diff_drive_controller/odom` on `/odom` for the EKF.

Activate in simulation with:

```bash
ros2 launch rover_bringup full_autonomy.launch.py use_ros2_control:=true
# or just the sim + controllers:
ros2 launch rover_gazebo sim.launch.py use_ros2_control:=true
```

The `gz_ros2_control` plugin replaces Gazebo's DiffDrive system via
`xacro rover.urdf.xacro use_ros2_control:=true`. `sim.launch.py` then spawns
`joint_state_broadcaster` + `diff_drive_controller` with the `controller_manager`
`spawner` and starts `controller_relay.py`.

> **Environment note:** installing `ros-jazzy-gz-ros2-control` into an env whose
> `libabseil` is pinned differently can hit an ABI mismatch with `ros_gz_bridge`.
> `envs/ros2-control-env/pixi.toml` pins the consistent RoboStack rebuilds
> (`libabseil 20260526.*`, `ros2-gz-ros2-control *_33`, `ros2-ros-gz-bridge *_32`).
