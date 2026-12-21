# `ros2-slam-rover`

A hardware-free **autonomous mobile robot (AMR)** simulation built with **ROS 2 Jazzy + Gazebo Harmonic**. Every autonomy node interacts strictly through the same ROS 2 topics and TF tree that a real Raspberry Pi + ESP32 + 2D LiDAR rover exposes, so hardware can replace `rover_gazebo` later without rewriting SLAM, localization, navigation, or mission code.

| Live SLAM Mapping | 10-Goal Autonomous Patrol | Dynamic Obstacle Avoidance |
| :---: | :---: | :---: |
| ![SLAM Mapping](assets/slam_mapping.gif) | ![Autonomous Patrol](assets/autonomous_patrol.gif) | ![Dynamic Obstacle Avoidance](assets/dynamic_avoidance.gif) |

---

## Stack

| Component | Version / Tool |
|---|---|
| Target OS (native or Docker) | Ubuntu 24.04 LTS (`noble`) |
| Middleware | ROS 2 Jazzy Jalisco |
| Simulator | Gazebo Harmonic (`gz sim`) + `ros_gz_bridge` |
| Sensor Fusion | `robot_localization` (EKF: wheel odometry + IMU) |
| SLAM | `slam_toolbox` (online async mode, loop closure enabled) |
| Navigation | Nav2 (AMCL, `SmacPlanner2D`, `MPPIController`) |
| Mission Control | Python 3 (`rclpy`, `nav2_simple_commander`, `pytest`) |
| Build Tool | `colcon` |

---

## System Architecture

```mermaid
flowchart LR
    GZ["Gazebo Harmonic\n(World, Physics, DiffDrive, GPU LiDAR, IMU)"]
    BR["ros_gz_bridge\n(parameter_bridge YAML)"]
    RSP["robot_state_publisher\n(URDF/Xacro TF)"]
    EKF["robot_localization\n(EKF: odom + imu)"]
    SLAM["slam_toolbox\n(Online Async SLAM)"]
    NAV["Nav2 Stack\n(AMCL, SmacPlanner2D, MPPI)"]
    MSN["rover_mission\n(Waypoint Patrol + Metrics Logger)"]
    RVIZ["RViz2\n(Map, Scan, Costmaps, Path)"]

    GZ <-->|"/clock, /cmd_vel, /odom,\n/scan, /imu, /joint_states"| BR
    BR -->|"/joint_states"| RSP
    BR -->|"/odom, /imu"| EKF
    BR -->|"/scan"| SLAM
    BR -->|"/scan"| NAV
    EKF -->|"/odometry/filtered + TF: odom->base_footprint"| SLAM
    EKF -->|"/odometry/filtered"| NAV
    SLAM -->|"/map + TF: map->odom"| NAV
    NAV -->|"/cmd_vel"| BR
    MSN <-->|"NavigateToPose"| NAV
    RSP --> RVIZ
    SLAM --> RVIZ
    NAV --> RVIZ
```

### TF Tree

```text
map
 └── odom                 (slam_toolbox in mapping mode, or AMCL in autonomous mode)
      └── base_footprint  (ekf_filter_node by default; DiffDrive only when use_ekf_tf:=false)
           └── base_link
                ├── left_wheel_link
                ├── right_wheel_link
                ├── caster_wheel_link
                ├── rear_caster_wheel_link
                ├── lidar_link
                └── imu_link
```

### Topic Contract

| Topic | Type | Direction | Notes |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | Sim → ROS | Drives `use_sim_time: true` everywhere |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Nav2/Teleop → Base | `enable_stamped_cmd_vel: false` across all Nav2 nodes |
| `/odom` | `nav_msgs/msg/Odometry` | Base → EKF | Raw differential-drive wheel odometry |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | EKF → SLAM/Nav2 | Fused wheel odom + IMU (30 Hz) |
| `/scan` | `sensor_msgs/msg/LaserScan` | LiDAR → SLAM/Nav2 | 360° planar scan (`0.15–12.0 m`, 10 Hz, `lidar_link`) |
| `/imu` | `sensor_msgs/msg/Imu` | IMU → EKF | 50 Hz, Gaussian noise, `imu_link` |
| `/joint_states` | `sensor_msgs/msg/JointState` | Base → RSP | Wheel joint angles |
| `/map` | `nav_msgs/msg/OccupancyGrid` | SLAM / Map Server → Nav2 | Saved as `apartment_map.{yaml,pgm}` |

---

## Repository Layout

```text
ros2-slam-rover/
├── plan.md
├── README.md
├── .github/workflows/ci.yml
├── assets/
├── docker/
│   ├── Dockerfile
│   └── docker-compose.yml
└── src/
    ├── rover_description/   # Xacro model, inertia macros, sensors, RViz configs
    ├── rover_gazebo/        # 12x10 m 4-room SDF world, bridge YAMLs, sim launch
    ├── rover_localization/  # EKF config & launch
    ├── rover_slam/          # slam_toolbox config, launch, saved maps directory
    ├── rover_navigation/    # Nav2 params (AMCL, Smac2D, MPPI) & lifecycle launch
    ├── rover_mission/       # Patrol commander, metrics tracker/logger, unit tests
    └── rover_bringup/       # Top-level mapping & autonomous launch files
```

---

## Quickstart (Docker — recommended on Ubuntu 26.04 or any non-24.04 host)

Because **ROS 2 Jazzy + Gazebo Harmonic** natively target **Ubuntu 24.04**, hosts running Ubuntu 26.04 should run the stack inside the included Docker environment.

### 1. Install Docker (host, one-time)

```bash
sudo apt update && sudo apt install -y docker.io docker-compose-v2
sudo usermod -aG docker "$USER"
# Log out and back in (or run `newgrp docker`)
```

### 2. Run headless build, URDF check, and unit tests

```bash
docker compose -f docker/docker-compose.yml --profile ci run --rm ci
```

### 3. Open an interactive GUI container

```bash
xhost +local:docker
docker compose -f docker/docker-compose.yml run --rm sim
```

Inside the container, build once:

```bash
colcon build --symlink-install
source install/setup.bash
```

### 4. Phase-by-phase launch commands (inside container)

**Inspect URDF model in RViz2:**
```bash
ros2 launch rover_description description.launch.py
```

**Drive standalone in Gazebo (DiffDrive owns TF, no EKF):**
```bash
ros2 launch rover_gazebo sim.launch.py use_ekf_tf:=false
# Second shell:
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

**SLAM mapping (Gazebo + EKF + `slam_toolbox` + RViz2):**
```bash
ros2 launch rover_bringup mapping.launch.py
# Second shell: drive through all 4 rooms and revisit the Living Room for loop closure
ros2 run teleop_twist_keyboard teleop_twist_keyboard
# Third shell: save map once crisp
ros2 run nav2_map_server map_saver_cli -f src/rover_slam/maps/apartment_map
colcon build --packages-select rover_slam --symlink-install
```

**Autonomous navigation (Gazebo + EKF + Nav2 + RViz2):**
```bash
ros2 launch rover_bringup autonomous.launch.py
```

**Multi-waypoint patrol mission + metrics export:**
```bash
ros2 run rover_mission patrol_waypoints --laps 1 --output-prefix mission_metrics_run1
```

---

## Coordinate Frame Note (Spawn vs. Map Origin)

In `indoor_apartment.sdf`, the rover spawns in the SW Living Room at Gazebo `(-4.2, -2.5, 0.01)` facing East (`yaw = 0.0`). When `slam_toolbox` begins mapping from that pose, `map (0.0, 0.0, 0.0)` equals Gazebo `(-4.2, -2.5, 0.0)`. Both `amcl.initial_pose` in `nav2_params.yaml` and `src/rover_mission/config/waypoints.yaml` use that `map` frame convention.

All four interior doorways are **1.40 m wide** (well above `2×` the rover's ~0.50 m circumscribed diameter).

---

## Verification & Metrics

All simulation metrics below were measured live in **ROS 2 Jazzy + Gazebo Harmonic 8.16.0** (`headless:=true --headless-rendering` via Pixi + RoboStack on Linux x86\_64).

| Metric | Target | Actual |
|---|---|---|
| `colcon build` (7 packages) | 0 errors | **Pass** (7/7 packages, 0 warnings, 1.80 s) |
| URDF validation (`check_urdf`) | Pass (0 errors) | **Pass** (both `publish_odom_tf:=false` and `true`) |
| SDF validation (`gz sdf -k`) | Valid | **Pass** (`indoor_apartment.sdf` and converted robot SDF) |
| Sensor rates (`/scan`, `/imu`, `/odom`) | ~10 Hz / 50 Hz / 50 Hz | **10.0 Hz / 50.0 Hz / 50.0 Hz** (`lidar_link`, `imu_link`) |
| Single TF owner (`odom → base_footprint`) | 1 broadcaster | **Pass** (`ekf_filter_node` + `robot_state_publisher` only) |
| Wheel-IMU rotation calibration | Minimal yaw drift | **0.001 rad** agreement (`odom=2.399`, `imu=2.398`, LiDAR truth=`2.415 rad`) |
| SLAM map loop-closure quality | No visible double walls | **Pass** — crisp `239 × 199 @ 0.05 m/px` map ([preview](assets/apartment_map_preview.png)) |
| Multi-room goal success rate (10 goals, 2 laps) | ≥ 90% | **10/10 (100.0%)**, 0 retries, 174.1 s, 55.06 m total |
| Dynamic obstacle avoidance (3 runs, live `ros_gz_sim create`) | 3/3 pass, 0 collisions | **3/3 pass, 0 collisions** (`4,703` LiDAR hits on spawned boxes) |
| Min obstacle clearance (10-goal patrol / dynamic) | ≥ 0.15 m | **0.427 m** (patrol) / **0.437 m** (dynamic) |
| Path efficiency (actual / planned length) | ≤ 1.25 | **1.014** (8 clean patrol goals¹) / **1.040** (3 dynamic runs) |
| `rover_mission` unit tests | Pass | **5/5 pass** (`colcon test` & `pytest`) |
| GitHub Actions CI | Green | _Pending push to GitHub_ |

¹ During the 10-goal run, a stale `0.10–0.12 m` tail `/plan` from the previous goal arrived right after `start_goal()` on the final 2 goals, skewing the raw aggregate to `1.297`. `MissionTracker.record_plan` was subsequently fixed to retain the longest active plan per goal (with a regression test) and verified live on the 3-run dynamic avoidance benchmark (`1.040`).

### Saved Map Preview

![Saved Indoor Apartment Map](assets/apartment_map_preview.png)

### Key Live-Testing Fixes

- **Wheel collision geometry (`rover_core.xacro`):** Flat `0.04 m` cylinder wheel collision pivoted near the inner wheel edges (`~0.30 m` effective track vs `0.34 m`), causing raw `/odom` to under-report a 3 s rotation by `-0.348 rad` (`-20°`). Switching wheel collision to a crowned `<sphere radius="0.06">` (visual stays a rubber cylinder) reduced odom–IMU error to `0.001 rad`.
- **MPPI footprint setting (`nav2_params.yaml`):** Set `CostCritic.consider_footprint: false` to match circular `robot_radius: 0.26`.
- **Metrics tracker stale plan guard (`metrics_core.py`):** Updated `record_plan()` to track the longest plan per active goal instead of locking a stale tail replan.
- **Build cleanliness (`CMakeLists.txt`, `setup.py`, `ci.yml`):** Bumped `cmake_minimum_required` to `3.10`, dropped deprecated `tests_require`, added `test/__init__.py`, and passed `--python-testing pytest` in CI/Docker.

---

## Future Hardware Upgrade Path

Swap only `rover_gazebo` when moving to physical hardware:

| Simulation | Hardware Equivalent |
|---|---|
| `gz-sim-diff-drive-system` | ESP32 motor controller + quadrature encoders + PID (`micro-ROS` / serial bridge) |
| Gazebo `gpu_lidar` | RPLIDAR A1/A2/C1 or LD06 (`rplidar_ros` / `ldlidar_stl_ros2`) |
| Gazebo `imu` | MPU6050 / BNO055 on ESP32 or Raspberry Pi I2C |
| `/clock` (`use_sim_time: true`) | Wall clock (`use_sim_time: false`, pass `--no-use-sim-time` to `patrol_waypoints`) |

---

## Troubleshooting Checklist

- **No motion from Nav2:** Verify `enable_stamped_cmd_vel: false` matches `geometry_msgs/msg/Twist` in `gz_bridge.yaml`.
- **TF jitter or jumping pose:** Never run `use_ekf_tf:=false` alongside `localization.launch.py`; check `ros2 topic info /tf --verbose`.
- **Blank/slow LiDAR in Docker without GPU:** Run with `LIBGL_ALWAYS_SOFTWARE=1`.
- **Waypoints rejected after re-mapping:** If you start mapping from a different spawn pose, update `initial_pose` and `waypoints.yaml` accordingly.
