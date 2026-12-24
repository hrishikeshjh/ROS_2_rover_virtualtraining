# ESP32 `micro-ROS` Firmware Scaffold

Drop-in physical hardware bridge for `ros2_rover_virtualtraining` — implements the exact same ROS 2 Jazzy topic contract as `rover_gazebo`:

| Topic | Type | Rate | Direction |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Event (500 ms watchdog) | Pi → ESP32 |
| `/odom` | `nav_msgs/msg/Odometry` | 50 Hz | ESP32 → Pi (`ekf_filter_node`) |
| `/imu` | `sensor_msgs/msg/Imu` | 50 Hz | ESP32 → Pi (`ekf_filter_node`) |
| `/joint_states` | `sensor_msgs/msg/JointState` | 50 Hz | ESP32 → Pi (`robot_state_publisher`) |
| `/battery_state` | `sensor_msgs/msg/BatteryState` | 1 Hz | ESP32 → Pi (`mission_executive`) |

## Build & Flash (PlatformIO)

```bash
cd firmware/esp32_rover
pio run -t upload
```

## Run `micro_ros_agent` on Raspberry Pi

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
```

Then run the existing autonomy stack unchanged with `use_sim_time:=false` (`--no-use-sim-time` for Python mission nodes).

> **Note:** On real hardware, wire the I2C MPU6050/BNO055 driver into `publish_odometry_and_joints()` and assign `frame_id` / `child_frame_id` string buffers (`odom`, `base_footprint`, `imu_link`, `left_wheel_joint`, `right_wheel_joint`) via `micro_ros_utilities_string_utilities_set`.
