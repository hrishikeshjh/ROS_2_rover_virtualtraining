<div align="center">

# 🤖 `ros2_rover_virtualtraining`

**Hardware-free Autonomous Mobile Robot (AMR) Simulation — ROS 2 Jazzy & Gazebo Harmonic**

*Built with the exact same ROS 2 topic contract, TF tree, and navigation interfaces as a physical Raspberry Pi + ESP32 + 2D LiDAR rover — so simulation seamlessly transfers to real hardware.*

![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy_Jalisco-22314E?style=flat-square&logo=ros&logoColor=white)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic_8.16-F58113?style=flat-square)
![Nav2](https://img.shields.io/badge/Navigation-Nav2_MPPI_%2B_Smac2D-2563EB?style=flat-square)
![SLAM Toolbox](https://img.shields.io/badge/SLAM-slam__toolbox-10B981?style=flat-square)
![Status](https://img.shields.io/badge/Status-Active_Development-F59E0B?style=flat-square)
![License](https://img.shields.io/badge/License-MIT-slate?style=flat-square)

<br/>

<img src="assets/gazebo_apartment_3d.png" alt="Indoor Apartment 3D Gazebo Harmonic World" width="90%"/>

<sub>Isometric 3D render of the custom 12 m × 10 m 4-room indoor apartment world in Gazebo Harmonic (`ogre2`), with the differential-drive rover spawned in the SW Living Room.</sub>

</div>

---

## 📖 Development Story & Ongoing Work

This project has taken a **long, iterative stretch of development** to bring from an initial architecture plan to a fully verified, end-to-end autonomous robotics simulation stack. Every layer had to be designed, integrated, debugged against real simulator physics, and quantitatively tested rather than left as untested config files:

- Getting clean **differential-drive URDF/Xacro modeling** with proper inertia tensors, dual low-friction casters, preserved fixed sensor joints, and zero self-occlusion on the 360° GPU LiDAR.
- Handling **OS & version compatibility** (ROS 2 Jazzy + Gazebo Harmonic natively target Ubuntu 24.04; Docker and user-space Pixi/RoboStack setups were built to keep runs reproducible on Ubuntu 26.04 too).
- Diagnosing subtle **real-world physics and integration bugs** during live runs — including flat cylinder wheel collision causing a **−20° rotation error** in DART physics and skewing the northern SLAM rooms, YAML 1.1 parsing `1e-9` as a string in EKF covariance matrices, `MPPIController` footprint/radius mismatch crashing `controller_server`, stale tail `/plan` messages skewing efficiency metrics, and `ros_gz_sim create` overriding SDF `<pose>` defaults.
- Building and validating **live multi-room SLAM loop closure**, **10-goal autonomous patrol benchmarks**, and **LiDAR-verified dynamic obstacle avoidance runs**.

> **🚧 This project is far from finished — development will continue actively.**
> Planned next milestones include:
> - **Physical hardware bring-up** (ESP32 motor driver + quadrature encoders + PID via micro-ROS / serial, Raspberry Pi, RPLIDAR/LD06, and MPU6050/BNO055 IMU).
> - **Front RGB / Depth camera integration** for perception, obstacle classification, and visual telemetry.
> - **Autonomous frontier exploration** so the rover maps unknown environments without scripted driving loops.
> - **Moving dynamic agents** (walking pedestrians / crossing obstacles) and larger multi-room worlds.
> - **Expanded CI automation**, automated Nav2 regression tests, and continuous controller/costmap tuning.

---

## 🎬 Live Simulations & Visual Gallery

### Animated Simulation Runs

| Live SLAM Mapping (4-Room Loop) | 10-Goal Autonomous Patrol (2 Laps) | Dynamic Obstacle Avoidance (3 Boxes) |
| :---: | :---: | :---: |
| <img src="assets/slam_mapping.gif" alt="Live SLAM Mapping GIF" width="300"/> | <img src="assets/autonomous_patrol.gif" alt="Autonomous Patrol GIF" width="300"/> | <img src="assets/dynamic_avoidance.gif" alt="Dynamic Obstacle Avoidance GIF" width="300"/> |
| Online async `slam_toolbox` mapping with loop closure across all 4 rooms (`239 × 199 @ 0.05 m/px`). | `MPPIController` + `SmacPlanner2D` hitting **10/10 goals (100%)** through 1.40 m doorways. | Live `ros_gz_sim` obstacles detected by `/scan` (red dots) and bypassed with **0 collisions**. |

### Rover Close-Up & Saved Occupancy Grid Map

| Differential-Drive Rover (Gazebo `ogre2` Close-Up) | Saved SLAM Map (`apartment_map.pgm`) |
| :---: | :---: |
| <img src="assets/gazebo_rover_closeup.png" alt="Rover Close-Up in Gazebo Harmonic" width="460"/> | <img src="assets/apartment_map_preview.png" alt="Saved Indoor Apartment Map" width="410"/> |
| `0.40 × 0.28 × 0.12 m` chassis, cyan heading strip & wheel hub bars, crowned sphere wheel collision, dual casters, elevated 360° LiDAR turret (`z = 0.19 m`), and center-mounted IMU. | Clean 4-room occupancy grid with crisp perimeter walls, interior dividers, 1.40 m doorways, and all furniture landmarks — zero double walls. |

### Quantitative Benchmark Dashboard

<div align="center">
  <img src="assets/benchmark_dashboard.png" alt="Benchmark Dashboard" width="95%"/>
</div>

---

## 📊 Verification & Metrics

All metrics below were measured live in **ROS 2 Jazzy + Gazebo Sim 8.16.0 (Harmonic)** (`headless:=true --headless-rendering`).

| Metric | Target | Actual |
|---|---|---|
| `colcon build` (7 packages) | 0 errors | **Pass** (7/7 packages, 0 warnings, 1.80 s) |
| URDF validation (`check_urdf`) | Pass (0 errors) | **Pass** (both `publish_odom_tf:=false` and `true`) |
| SDF validation (`gz sdf -k`) | Valid | **Pass** (`indoor_apartment.sdf` and converted robot SDF) |
| Sensor rates (`/scan`, `/imu`, `/odom`) | ~10 Hz / 50 Hz / 50 Hz | **10.0 Hz / 50.0 Hz / 50.0 Hz** (`lidar_link`, `imu_link`) |
| Single TF owner (`odom → base_footprint`) | 1 broadcaster | **Pass** (`ekf_filter_node` + `robot_state_publisher` only) |
| Turn calibration (3 s @ `0.8 rad/s`) | Minimal yaw drift | **0.001 rad** odom–IMU diff (`odom=2.399`, `imu=2.398`, LiDAR=`2.415 rad`) |
| SLAM loop-closure quality | No double walls | **Pass** — crisp `239 × 199 @ 0.05 m/px` map |
| Multi-room patrol (10 goals, 2 laps) | ≥ 90% | **10/10 (100.0%)**, 0 retries, `174.1 s`, `55.06 m` total |
| Dynamic obstacle avoidance (3 boxes) | 3/3 pass, 0 collisions | **3/3 pass, 0 collisions** (`4,703` LiDAR hits on spawned boxes) |
| Min obstacle clearance | ≥ 0.15 m | **`0.427 m`** (patrol) / **`0.437 m`** (dynamic) |
| Path efficiency (actual / planned) | ≤ 1.25 | **`1.014`** (8 clean patrol goals¹) / **`1.040`** (3 dynamic runs) |
| `rover_mission` unit tests | Pass | **5/5 pass** (`colcon test` & `pytest`) |
| GitHub Actions CI | Green | Configured in [`.github/workflows/ci.yml`](.github/workflows/ci.yml) |

<sub>¹ On the final 2 goals of the 10-goal run, a stale `0.10–0.12 m` tail `/plan` from the previous goal arrived immediately after `start_goal()`, skewing the raw aggregate to `1.297`. `MissionTracker.record_plan()` was updated to retain the longest active plan per goal (with a regression test) and verified live in the 3-run dynamic avoidance benchmark (`1.040`).</sub>

---

## 🏗️ System Architecture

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

### Topic Contract (Simulation ↔ Future Hardware)

| Topic | Message Type | Direction | Notes |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | Sim → ROS | Drives `use_sim_time: true` everywhere |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Nav2/Teleop → Base | `enable_stamped_cmd_vel: false` across all Nav2 nodes |
| `/odom` | `nav_msgs/msg/Odometry` | Base → EKF | Raw differential-drive wheel odometry (50 Hz) |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | EKF → SLAM/Nav2 | Fused wheel odom + IMU (30 Hz) |
| `/scan` | `sensor_msgs/msg/LaserScan` | LiDAR → SLAM/Nav2 | 360° planar scan (`0.15–12.0 m`, 10 Hz, `lidar_link`) |
| `/imu` | `sensor_msgs/msg/Imu` | IMU → EKF | 50 Hz, Gaussian noise, `imu_link` |
| `/joint_states` | `sensor_msgs/msg/JointState` | Base → RSP | Driven wheel joint states |
| `/map` | `nav_msgs/msg/OccupancyGrid` | SLAM / Map Server → Nav2 | Saved as `apartment_map.{yaml,pgm}` |

---

## 📁 Repository Layout

```text
ros2_rover_virtualtraining/
├── assets/                   # 3D Gazebo renders, live GIFs, saved map preview, dashboard
├── docker/                   # Reproducible Ubuntu 24.04 + Jazzy + Harmonic container
│   ├── Dockerfile
│   └── docker-compose.yml
├── .github/workflows/ci.yml  # colcon build + URDF check + pytest workflow
├── plan.md                   # Original phased engineering plan
├── README.md
└── src/
    ├── rover_description/    # URDF/Xacro model, inertia macros, sensors, RViz configs
    ├── rover_gazebo/         # 12x10 m 4-room SDF world, bridge YAMLs, sim launch
    ├── rover_localization/   # EKF sensor fusion config & launch
    ├── rover_slam/           # slam_toolbox params, launch, saved apartment_map.{yaml,pgm}
    ├── rover_navigation/     # Nav2 params (AMCL, Smac2D, MPPI) & lifecycle launch
    ├── rover_mission/        # Patrol commander, metrics tracker/logger, unit tests
    └── rover_bringup/        # Top-level mapping & autonomous launch files
```

---

## 🚀 Quickstart

### Option A — Docker (recommended on Ubuntu 26.04 or any non-24.04 host)

```bash
# One-time host setup
sudo apt update && sudo apt install -y docker.io docker-compose-v2
sudo usermod -aG docker "$USER"
newgrp docker

# Headless build, URDF validation, and pytest
docker compose -f docker/docker-compose.yml --profile ci run --rm ci

# Interactive GUI container (Gazebo + RViz2)
xhost +local:docker
docker compose -f docker/docker-compose.yml run --rm sim
```

### Option B — Native Ubuntu 24.04 (or RoboStack/Pixi user-space env)

```bash
colcon build --symlink-install   # Omit --symlink-install on Python 3.14 / setuptools >= 82
source install/setup.bash
```

### Launch Modes

```bash
# 1. Inspect rover URDF model in RViz2
ros2 launch rover_description description.launch.py

# 2. Standalone Gazebo driving (DiffDrive owns TF, no EKF)
ros2 launch rover_gazebo sim.launch.py use_ekf_tf:=false
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 3. Live SLAM mapping (Gazebo + EKF + slam_toolbox + RViz2)
ros2 launch rover_bringup mapping.launch.py
ros2 run nav2_map_server map_saver_cli -f src/rover_slam/maps/apartment_map

# 4. Autonomous navigation on the saved map (Gazebo + EKF + Nav2 + RViz2)
ros2 launch rover_bringup autonomous.launch.py

# 5. Multi-waypoint patrol mission + JSON/CSV metrics export
ros2 run rover_mission patrol_waypoints --laps 2 --output-prefix mission_metrics_run1
```

> **Coordinate origin note:** The rover spawns at Gazebo `(-4.2, -2.5, 0.01)`, `yaw = 0.0` (SW Living Room). When `slam_toolbox` starts from that pose, `map (0.0, 0.0, 0.0)` maps to Gazebo `(-4.2, -2.5, 0.0)`. Both `amcl.initial_pose` and `config/waypoints.yaml` follow that convention.

---

## 🛠️ Key Bugs Caught & Fixed During Development

| Area | Issue Discovered | Fix Applied |
|---|---|---|
| **Gazebo DART physics** | Flat `0.04 m` cylinder wheel collision pivoted near the inner wheel edges (`~0.30 m` effective track), causing `-0.348 rad` (`-20°`) turn error and skewing northern SLAM rooms. | Switched wheel `<collision>` to a crowned `<sphere radius="0.06">` (cylinder visual kept) → odom–IMU error dropped to **`0.001 rad`**. |
| **EKF YAML parsing** | `1e-9` parses as a string in YAML 1.1 (`PyYAML`/`yaml-cpp`), risking `ekf_filter_node` load errors. | Changed all scientific floats to `1.0e-9`. |
| **LiDAR clearance** | Initial `lidar_z = 0.11` left only `0.01 m` above the front indicator strip. | Raised to `0.13` (`z = 0.19 m` world) on a flush mounting riser. |
| **Nav2 MPPI config** | `CostCritic.consider_footprint: true` aborted `controller_server` because costmaps use circular `robot_radius: 0.26`. | Set `consider_footprint: false` for circular footprint checking. |
| **Mission metrics** | Stale `0.10–0.12 m` tail `/plan` arrived right after `start_goal()`, skewing aggregate path efficiency. | Updated `MissionTracker.record_plan()` to keep the longest active plan per goal (+ unit regression test). |
| **Build & test runner** | CMake `< 3.10` warning, deprecated `tests_require`, and `colcon test` discovering 0 tests without `test/__init__.py`. | Bumped CMake min to `3.10`, removed `tests_require`, added `test/__init__.py`, passed `--python-testing pytest` in CI/Docker. |
| **Dynamic obstacle harness** | `ros_gz_sim create` overrides SDF `<pose>` with default `0,0,0` when `-x/-y/-z` are omitted. | Always pass `-world`, `-x`, `-y`, `-z` and assert `box_lidar_hits > 0`. |

---

## 🔌 Future Hardware Upgrade Path

Because every autonomy package speaks only the ROS 2 topic/TF contract above, moving to real hardware only replaces `rover_gazebo`:

| Simulation Component | Physical Hardware Equivalent |
|---|---|
| `gz-sim-diff-drive-system` | ESP32 motor controller + quadrature encoders + PID (`micro-ROS` / serial bridge) |
| Gazebo `gpu_lidar` | RPLIDAR A1/A2/C1 or LD06 (`rplidar_ros` / `ldlidar_stl_ros2`) |
| Gazebo `imu` | MPU6050 / BNO055 on ESP32 or Raspberry Pi I2C |
| `/clock` (`use_sim_time: true`) | System wall clock (`use_sim_time: false`, pass `--no-use-sim-time` to `patrol_waypoints`) |

---

## 📄 License

Released under the [MIT License](LICENSE).
