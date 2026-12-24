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

> **🚧 This project continues to evolve actively.**
> Completed since the initial simulation milestone: **front stereo RGB-D camera (`640×360` RGB + depth)**, **2 moving dynamic pedestrians**, **seamless procedural PBR textures**, **DART 1 kHz physics**, and the full **v4 autonomy stack** — frontier exploration, battery auto-docking, visual AprilTag docking, unified mission executive FSM, semantic room navigation, AMCL kidnapped-robot recovery, Nav2 keepout/speed filters, ground-truth ATE/RPE benchmarking, an `aiohttp` web operator dashboard, namespaced dual-rover warehouse simulation, and an ESP32 micro-ROS firmware scaffold.
> The main remaining milestone is **physical hardware bring-up** (ESP32 motor driver + quadrature encoders + PID, Raspberry Pi, RPLIDAR/LD06, and MPU6050/BNO055 IMU) while preserving this repo's ROS 2 topic contract and TF tree.

---

## 🎬 Live Simulations & Visual Gallery

### Animated Simulation Runs

| Live SLAM Mapping (4-Room Loop) | v3 Patrol (VoxelLayer + CM + Peds) | Dynamic Obstacle Avoidance (3 Boxes) |
| :---: | :---: | :---: |
| <img src="assets/slam_mapping.gif" alt="Live SLAM Mapping GIF" width="300"/> | <img src="assets/pedestrian_patrol.gif" alt="v3 Pedestrian Patrol GIF" width="300"/> | <img src="assets/dynamic_avoidance.gif" alt="Dynamic Obstacle Avoidance GIF" width="300"/> |
| Online async `slam_toolbox` mapping with loop closure across all 4 rooms (`239 × 199 @ 0.05 m/px`). | `MPPIController` + RGB-D `VoxelLayer` + `collision_monitor` hitting **5/5 goals (100%)** in `86.8 s`. | Live `ros_gz_sim` obstacles detected by `/scan` (red dots) and bypassed with **0 collisions**. |

### v3 Autonomy, Multi-World & Physics Showcase

| Autonomous Frontier Exploration | Warehouse World (`world:=warehouse`) | Living Room Charging Dock & Wheel-Slip Drift |
| :---: | :---: | :---: |
| <img src="assets/frontier_explored_map.png" alt="Frontier Explored Map" width="290"/> | <img src="assets/gazebo_warehouse_3d.png" alt="Warehouse World 3D Render" width="290"/> | <img src="assets/gazebo_charging_dock.png" alt="Charging Dock 3D Render" width="290"/> |
| `frontier_explorer`: **6/6 frontiers**, 0 blacklisted, `1,615 → 38,895` free cells (`83.2%`). | Second test world with racks, pallets, lanes, bollards & freight crates (`gz sdf -k` valid). | `LinearBatteryPlugin` (`<fix_issue_225>true</fix_issue_225>`) + dock tower & emerald LED. |

<div align="center">
  <img src="assets/ekf_vs_odom_drift.png" alt="EKF vs Raw Odometry Drift Under WheelSlip" width="80%"/>
  <br/>
  <sub>Live oak (<code>mu=0.95</code>) → kitchen tile (<code>mu=0.62</code>) drift comparison: baseline DART (<code>final_dyaw=0.00°</code>) vs <code>gz-sim-wheel-slip-system</code> (<code>final_dyaw=3.00°</code>).</sub>
</div>

### Live Front RGB-D Camera (Rover First-Person View)

<div align="center">
  <img src="assets/rover_fpv_rgbd.gif" alt="Live Front RGB-D Camera Stream During Patrol" width="88%"/>
  <br/>
  <sub>Real synchronized side-by-side <b>RGB (640×360)</b> and <b>metric Depth (0.2–6.0 m)</b> streams from <code>camera_link</code> during autonomous multi-room patrol past the moving pedestrians.</sub>
</div>

| Rover FPV RGB (`camera_link`) | Rover FPV Depth (`32FC1`) |
| :---: | :---: |
| <img src="assets/rover_fpv_rgb.png" alt="Rover Front RGB Camera" width="430"/> | <img src="assets/rover_fpv_depth.png" alt="Rover Front Depth Camera" width="430"/> |

### Room-by-Room PBR Interior Views (`ogre2`)

| Kitchen (Marble, Tile, Sink & Espresso) | Study / Office (Walnut Desk, Lamp & Column) | Bedroom (Platform Bed & Stocked Bookshelf) |
| :---: | :---: | :---: |
| <img src="assets/gazebo_kitchen_pov.png" alt="Kitchen PBR Render" width="300"/> | <img src="assets/gazebo_study_pov.png" alt="Study PBR Render" width="300"/> | <img src="assets/gazebo_bedroom_pov.png" alt="Bedroom PBR Render" width="300"/> |
| Veined marble island & counter, fruit bowl, stainless sink, espresso machine & dynamic parcel. | Architectural plinth column, walnut desk, glowing lamp, widescreen monitor & wall art. | Walnut platform bed, sage duvet, 45-book stocked bookshelf & oak floorboards. |

### Rover Close-Up & Saved Occupancy Grid Map

| Multi-Deck Rover (Gazebo `ogre2` Close-Up) | Saved SLAM Map (`apartment_map.pgm`) |
| :---: | :---: |
| <img src="assets/gazebo_rover_closeup.png" alt="Rover Close-Up in Gazebo Harmonic" width="460"/> | <img src="assets/apartment_map_preview.png" alt="Saved Indoor Apartment Map" width="410"/> |
| Dual-deck chassis with brass standoffs, recessed electronics bay, front rubber bumper, **stereo RGB-D camera** flanked by dual cyan LEDs, alloy rims + cyan spokes, elevated 360° optical LiDAR turret (`z = 0.19 m`), and center-mounted IMU PCB. | Clean 4-room occupancy grid with crisp perimeter walls, interior dividers, 1.40 m doorways, and all furniture landmarks — zero double walls. |

### v4 Autonomy, Perception, Fleet & Evaluation Showcase

| RGB-D `VoxelLayer` vs 2D LiDAR Proof | AprilTag 36h11 Visual Docking | Ground-Truth ATE/RPE Benchmark |
| :---: | :---: | :---: |
| <img src="assets/rgbd_vs_lidar_proof.png" alt="RGB-D VoxelLayer vs 2D LiDAR Proof" width="295"/> | <img src="assets/apriltag_docking_pov.png" alt="AprilTag Visual Docking POV" width="295"/> | <img src="assets/ate_rpe_benchmark.png" alt="ATE and RPE Benchmark" width="295"/> |
| `0.14 m` low box missed by LiDAR (`4.14 m`) and caught by RGB-D `VoxelLayer` (`0 → 24` lethal cells). | Detected ID 0 from `+20.4°` off-axis and servoed to **`0.0 cm` lateral error** (`-0.00°`). | Closed-loop `WheelSlip` test vs `/ground_truth/odom`: raw `4.1 mm`, EKF `7.8 mm` ATE RMSE. |

| Warehouse SLAM Map (`warehouse_map.pgm`) | Nav2 Keepout & Speed Filter Zones |
| :---: | :---: |
| <img src="assets/warehouse_map_preview.png" alt="Warehouse SLAM Map" width="440"/> | <img src="assets/costmap_filter_zones.png" alt="Nav2 Costmap Filter Zones" width="420"/> |
| Loop-closed `359 × 279 @ 0.05 m/px` map of `18 × 14 m` warehouse (24 steel uprights, bollards, crates). | `KeepoutFilter` (`+461` lethal cells) and `SpeedFilter` (50% cap across ceramic kitchen tile). |

| Warehouse Filter Zones (auto-selected) | Web Operator Dashboard (`web_dashboard`) |
| :---: | :---: |
| <img src="assets/warehouse_filter_zones.png" alt="Warehouse Costmap Filter Zones" width="420"/> | <img src="assets/web_operator_dashboard.png" alt="Web Operator Dashboard Live Screenshot" width="440"/> |
| `world:=warehouse` auto-loads `warehouse_keepout` (forklift bay) and `warehouse_speed` (50% main aisle): `+4,519` lethal keepout cells. | Live `aiohttp` screenshot: occupancy map + pose, front RGB camera, battery SOC, mission state, and semantic navigation buttons. |

<div align="center">
  <img src="assets/multirobot_warehouse.png" alt="Namespaced Dual-Rover Warehouse Live Trajectories" width="72%"/>
  <br/>
  <sub>Namespaced dual-rover warehouse run (<code>multirobot_warehouse.launch.py</code>): <code>rover_1</code> driven via <code>/rover_1/cmd_vel</code> for <code>1.39 m</code> net (<code>1.81 m</code> path), while isolated <code>rover_2</code> remained at <code>0.000 m</code> drift.</sub>
</div>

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
| Turn calibration (3 s @ `0.8 rad/s`, DART) | Minimal yaw drift | **`+0.0000 rad`** odom–IMU diff (`odom=2.320`, `imu=2.320`, LiDAR=`2.345 rad`) |
| SLAM loop-closure quality | No double walls | **Pass** — crisp `239 × 199 @ 0.05 m/px` map |
| Multi-room patrol (10 goals, 2 laps, v2 world) | ≥ 90% | **10/10 (100.0%)**, 0 retries, `179.6 s`, `54.75 m` total |
| v3 patrol (VoxelLayer + CM + 2 moving peds) | ≥ 90% | **5/5 (100.0%)**, 0 retries, `86.8 s`, `eff = 1.019`, `min_clr = 0.473 m` |
| Autonomous frontier exploration | Reach frontiers & save | **6/6 reached**, 0 blacklisted, `1,615 → 38,895` free cells (`83.2%`), map saved |
| Battery + auto-dock return (`battery_dock_manager`) | Dock cleanly | **Pass** — `98.1% / 12.46 V` → `RETURNING_TO_DOCK` → `DOCKED_CHARGING` (`7.8 s`) |
| Wheel-slip EKF vs raw odom drift | Measure slip impact | Baseline `0.00°` final vs `WheelSlip` `3.00°` final across oak→tile transition |
| Front RGB-D camera (`/camera/*`) | Live RGB + Depth + Points | **`640×360 rgb8` + `32FC1` depth + `/camera/points_nav` (80×45 strided)** |
| Dynamic obstacle avoidance (3 boxes) | 3/3 pass, 0 collisions | **3/3 pass, 0 collisions** (`4,703` LiDAR hits on spawned boxes) |
| Min obstacle clearance | ≥ 0.15 m | **`0.473 m`** (v3 patrol) / **`0.440 m`** (v2) / **`0.444 m`** (dynamic) |
| Path efficiency (actual / planned) | ≤ 1.25 | **`1.019`** (v3) / **`1.013`** (v2) / **`1.040`** (3 dynamic runs) |
| `rover_mission` unit tests | Pass | **25/25 pass** (`colcon test --python-testing pytest`) |
| Warehouse multi-world patrol (`world:=warehouse`) | ≥ 90% | **6/6 (100.0%)**, 0 retries, `45.46 m`, `eff = 1.016`, `min_clr = 0.593 m` |
| Person detector (`ONNX` + `HOG` fallback) | Clothing-agnostic | **Pass** — `/speed_limit` active (`46 msgs`), `people_max = 1` (0 floor FPs) |
| Costmap filters (`use_costmap_filters:=true`) | Active masks | **Pass** — `KeepoutFilter` (`+461` lethal cells), `SpeedFilter` `(1, 100, -1)` |
| RGB-D low-clutter proof (`0.14 m` box) | VoxelLayer catches | **Pass** — 2D LiDAR `4.14 m` (miss) vs VoxelLayer `0 → 24` lethal cells |
| Kidnapped-robot auto-recovery (`amcl_recovery`) | Relocalize | **Pass** — `HEALTHY → RECOVERING → RECOVERED` |
| AprilTag visual docking (`apriltag_docking`) | ≤ 3 cm lat. err. | **Pass** — `0.389 m`, **`-0.00°`**, **`0.0 cm` lateral error** |
| Unified mission executive (`mission_executive`) | Full FSM cycle | **Pass** — `PATROL → PREEMPT → RETURN → VISUAL_DOCK → CHARGING → PATROL → COMPLETE` |
| Semantic room nav (`semantic_map_server`) | Text → Nav2 | **Pass** — 10 RViz markers, `"kitchen then dock"` → `COMPLETE` |
| Ground-truth ATE/RPE (`WheelSlip` loop) | Quantify drift | Raw `4.1 mm` / EKF `7.8 mm` ATE RMSE, `0.31°` / `0.64°` yaw RMSE |
| Web operator dashboard (`web_dashboard`) | HTTP + WS + MJPEG | **Pass** — `/`, `/api/state`, `/api/camera.jpg` (`20.5 KB`), `/api/map`, `POST /api/command`, `WS /ws` |
| Multi-robot warehouse (`rover_1` + `rover_2`) | Isolated topics | **Pass** — live capture: `rover_1` `1.386 m` net (`1.814 m` path), `rover_2` `0.000 m` drift |
| Warehouse costmap filters (`world:=warehouse`) | Auto-selected masks | **Pass** — `+4,519` lethal keepout cells, `SpeedFilter` `(1, 100, -1)` |
| Warehouse semantic rooms | Aliases + markers | **Pass** — 6 named warehouse zones, 12 RViz markers, multi-stop text command parsed |
| One-command full autonomy (`full_autonomy.launch.py`) | All v4 nodes up | **Pass** — apartment: `PATROL`, `5.43 m` moved, 10 markers, dashboard HTTP OK; warehouse: 12 markers, `warehouse_waypoints.yaml`, dock `-1.75 m`, tag `1`, `max_patrol_goals=6` |
| Live verification harness (`tools/live_verify.py`) | Checked-in live tests | **Pass** — `apartment_stack` (10 markers, dashboard API/map/command), `warehouse_stack` (12 markers), `multirobot` (`rover_1` 0.68 m, `rover_2` 0.00 m then 0.43 m own command) |
| Fleet task dispatcher (`fleet_dispatcher`) | Assign + drive + separate | **Pass** — `r1_lane` + `r2_lane` completed (`rover_1` 2.79 m, `rover_2` 2.78 m; goal err ≤ 0.22 m), `min_separation = 15.19 m`, `always_safe = true`, 37 `/fleet_status` msgs |
| `use_ros2_control:=true` (`gz_ros2_control` + `diff_drive_controller`) | Controllers active, EKF + Nav2 compatible | **Pass** — `joint_state_broadcaster` + `diff_drive_controller` active, `282` `/joint_states` msgs (wheel vel `7.48 rad/s`), `/odom` + `/odometry/filtered` moved `0.807 m`, EKF `odom→base_footprint` TF live, mission `PATROL` |
| ESP32 `micro-ROS` scaffold (`firmware/esp32_rover`) | Contract parity | Added (`platformio.ini`, `rover_config.h`, `main.cpp`, `README.md`) |
| GitHub Actions CI | Green | Build, `check_urdf` (5 modes), `gz sdf -k` (3 SDFs), pytest (`26/26`), headless smoke test |

<sub>Note: v2 upgrades run on explicit **DART physics** (`dantzig` solver, `ode` collision detector, 1 kHz step), anisotropic rubber/hardwood contact parameters (`minDepth=0.001`, `maxVel=0.1`), dynamic IMU random-walk bias drift (MPU6050/BNO055-class), 7 seamless procedural PBR textures, cutaway walls with baseboards/door jambs/thresholds, multi-part furniture, and 3 rigid-body dynamic props (`static=false`).</sub>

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
| `/imu` | `sensor_msgs/msg/Imu` | IMU → EKF | 50 Hz, Gaussian noise + dynamic bias drift, `imu_link` |
| `/camera/image` | `sensor_msgs/msg/Image` | RGB-D → ROS/RViz | `640×360 rgb8`, 10 Hz, `camera_link` |
| `/camera/depth_image` | `sensor_msgs/msg/Image` | RGB-D → ROS | `640×360 32FC1` (`0.2–6.0 m`), 10 Hz, `camera_link` |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | RGB-D → ROS | Camera intrinsics (`fx = 457.0`), `camera_link` |
| `/joint_states` | `sensor_msgs/msg/JointState` | Base → RSP | Driven wheel joint states |
| `/map` | `nav_msgs/msg/OccupancyGrid` | SLAM / Map Server → Nav2 | Saved as `apartment_map.{yaml,pgm}` |

---

## 📁 Repository Layout

```text
ros2_rover_virtualtraining/
├── assets/                   # 3D Gazebo renders, live GIFs, saved map preview, dashboard
├── docker/                   # Reproducible Ubuntu 24.04 + Jazzy + Harmonic container
├── envs/ros2-control-env/    # Pixi manifest for gz_ros2_control validation env
├── firmware/esp32_rover/     # micro-ROS ESP32 scaffold + host kinematics tests
├── tools/                    # Checked-in live verification harness (tools/live_verify.py)
├── .github/workflows/ci.yml  # colcon build + URDF/SDF check + pytest + live smoke workflow
├── plan.md                   # Original phased engineering plan
├── README.md
└── src/
    ├── rover_description/    # URDF/Xacro model, inertia macros, sensors, RViz configs
    ├── rover_gazebo/         # 12x10 m 4-room SDF world, bridge YAMLs, sim launch
    ├── rover_localization/   # EKF sensor fusion config & launch
    ├── rover_slam/           # slam_toolbox params, launch, saved apartment_map.{yaml,pgm}
    ├── rover_navigation/     # Nav2 params (AMCL, Smac2D, MPPI) & lifecycle launch
    ├── rover_mission/        # Patrol/fleet/mission nodes, semantic map, dashboard, tests
    ├── rover_control/        # ros2_control YAML + Twist/TwistStamped + odom relay
    └── rover_bringup/        # Top-level mapping, autonomous, full-autonomy & hardware launch files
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

# 6. Warehouse world (auto-selects spawn pose & warehouse_map.yaml)
ros2 launch rover_bringup autonomous.launch.py world:=warehouse

# 7. Opt-in Nav2 KeepoutFilter + SpeedFilter zones
ros2 launch rover_bringup autonomous.launch.py use_costmap_filters:=true

# 8. Unified mission executive (patrol <-> low battery <-> AprilTag dock <-> resume)
ros2 run rover_mission mission_executive

# 9. Semantic room navigation & web operator dashboard (http://127.0.0.1:8080)
ros2 run rover_mission semantic_map_server
ros2 run rover_mission web_dashboard --host 127.0.0.1 --port 8080

# 10. Dual namespaced rovers in warehouse.sdf + fleet task dispatcher
ros2 launch rover_bringup multirobot_warehouse.launch.py
ros2 run rover_mission fleet_dispatcher   # subscribes /fleet_task JSON, drives /rover_X/cmd_vel
ros2 topic pub --once /fleet_task std_msgs/msg/String "{data: '{\"x\": 0.0, \"y\": 3.5}'}"
# Task JSON accepts {"tasks": [...]} or a list; default world frame; add "rover" and "frame": "local" to pin

# 11. Ground-truth ATE/RPE benchmark under WheelSlip
ros2 run rover_mission ate_rpe_benchmark --plot-out assets/ate_rpe_benchmark.png

# 12. One-command full v4 autonomy stack (Gazebo + EKF + Nav2 + keepout/speed filters
#     + person detector + mission executive + semantic nav + AMCL recovery + dashboard)
ros2 launch rover_bringup full_autonomy.launch.py                  # http://127.0.0.1:8080
ros2 launch rover_bringup full_autonomy.launch.py world:=warehouse  # auto: map, waypoints, dock (tag 1), rooms, masks

# Optional full-stack toggles
ros2 launch rover_bringup full_autonomy.launch.py enable_mission:=false enable_dashboard:=false

# 13. ros2_control mode (gz_ros2_control + diff_drive_controller instead of Gazebo DiffDrive;
#     needs a ROS 2 env with ros-jazzy-gz-ros2-control, see envs/ros2-control-env/pixi.toml)
ros2 launch rover_bringup full_autonomy.launch.py use_ros2_control:=true
# controller_relay converts /cmd_vel (Twist) -> /diff_drive_controller/cmd_vel (TwistStamped)
# and republishes /diff_drive_controller/odom on /odom for EKF + Nav2.
```

### Live Verification Harness (`tools/`)

Checked-in, headless regression scenarios — each launches the real Gazebo + ROS 2 stack, asserts live telemetry/HTTP behavior, writes a JSON report + log under `artifacts/`, and tears down the full process group (no orphaned `gz sim`):

```bash
python3 tools/live_verify.py apartment_stack   # full_autonomy apartment: PATROL, move, markers, camera, battery, dashboard
python3 tools/live_verify.py warehouse_stack   # full_autonomy warehouse: 12 semantic markers, PATROL, dashboard
python3 tools/live_verify.py multirobot        # namespaced dual-rover isolation + bidirectional /rover_*/cmd_vel
python3 tools/live_verify.py fleet             # JSON /fleet_task dispatch to both rovers + separation telemetry
python3 tools/live_verify.py ros2_control      # full_autonomy with use_ros2_control:=true (needs gz_ros2_control env)
python3 tools/live_verify.py all --report-dir artifacts
```

> The `ros2_control` scenario needs an environment with `ros-jazzy-gz-ros2-control` (the default Pixi env omits it to avoid the libabseil ABI conflict with its pinned `libabseil`). A validated manifest is checked in at `envs/ros2-control-env/pixi.toml`.

For custom scripts, `tools/run_with_sim.py` runs JSON-specified background launches and foreground steps with the same process-group cleanup.

> **Twist vs TwistStamped compatibility note:**
> This repo standardizes on `geometry_msgs/msg/Twist` across ROS 2 Jazzy (`enable_stamped_cmd_vel: false` in `nav2_params.yaml`, `geometry_msgs/msg/Twist` in `gz_bridge.yaml`). Current Jazzy `ros2_controllers` (>= 4.43) subscribe to `~/cmd_vel` as `TwistStamped`, so in `use_ros2_control:=true` mode `rover_control/controller_relay.py` converts `/cmd_vel` (Twist) → `/diff_drive_controller/cmd_vel` (TwistStamped) and republishes `/diff_drive_controller/odom` on `/odom`. On ROS 2 Kilted / Lyrical / Rolling (which default Nav2 to `TwistStamped`), also flip `enable_stamped_cmd_vel` to `true` and update `gz_bridge.yaml` accordingly.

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
| **Gazebo `LinearBatteryPlugin`** | Without `<fix_issue_225>true</fix_issue_225>`, `percentage` went negative (`-5.48e-06`) after `0.02 Ah` drain and zeroed `JointVelocityCmd`, freezing both wheels. | Added `<fix_issue_225>true</fix_issue_225>` in `gazebo_plugins.xacro` and computed SOC from `charge / capacity` in `battery_dock_manager.py`. |
| **`VoxelLayer` + `collision_monitor`** | Raw `640×360` `PointCloud2` (`230k` pts @ 10 Hz) overloaded `VoxelLayer` raytracing, and `behavior_server` fought `collision_monitor` on `/cmd_vel`. | Added strided numpy `pointcloud_downsample` (`80×45` → `/camera/points_nav`) and routed `behavior_server` through `cmd_vel_nav`. |

---

## 🔌 Hardware Bring-Up (Sim-to-Real)

Because every autonomy package speaks only the ROS 2 topic/TF contract above, moving to real hardware replaces only `rover_gazebo`. The real-robot bring-up launch starts the **same autonomy stack** with `use_sim_time:=false` and **no Gazebo/bridge nodes**:

```bash
ros2 launch rover_bringup hardware.launch.py
# optional: launch the ESP32 micro-ROS serial agent from the same launch
ros2 launch rover_bringup hardware.launch.py enable_microros_agent:=true micro_ros_device:=/dev/ttyUSB0
# inspect every launch argument
ros2 launch rover_bringup hardware.launch.py --show-args
```

| Simulation Component | Physical Hardware Equivalent |
|---|---|
| `gz-sim-diff-drive-system` | ESP32 motor controller + quadrature encoders + watchdog (`firmware/esp32_rover`, `micro-ROS` serial bridge) |
| Gazebo `gpu_lidar` | RPLIDAR A1/A2/C1 or LD06 (`rplidar_ros` / `ldlidar_stl_ros2`) publishing `/scan` on `lidar_link` |
| Gazebo `imu` | MPU6050 / BNO055 on ESP32 or Raspberry Pi I2C publishing `/imu` on `imu_link` |
| Gazebo DiffDrive `/odom` | ESP32 quadrature odometry on `/odom`; EKF publishes `odom → base_footprint` TF |
| `/clock` (`use_sim_time: true`) | System wall clock (`use_sim_time: false`) |

What `hardware.launch.py` starts:

- `robot_state_publisher` from `rover.urdf.xacro` (plus optional `micro_ros_agent` serial bridge)
- EKF localization (`/odom` + `/imu` → `/odometry/filtered`, `odom → base_footprint` TF)
- Nav2 (`map_server`, AMCL, planner/controller, collision monitor, ...)
- `mission_executive`, `semantic_map_server`, `amcl_recovery`, `web_dashboard` (`http://127.0.0.1:8080`)
- Optional `person_detector` (when a camera publishes `/camera/image`) and Nav2 `KeepoutFilter`/`SpeedFilter`

Bring-up checklist on the robot (Raspberry Pi + ESP32):

1. Flash `firmware/esp32_rover` (`./firmware/esp32_rover/README.md`), then start `micro_ros_agent` or pass `enable_microros_agent:=true`.
2. Start the LiDAR driver so `/scan` is published with `frame_id: lidar_link` (and camera driver if used).
3. Confirm `/scan`, `/imu`, `/odom`, `/joint_states`, `/battery_state` and `/tf` are live, then launch `hardware.launch.py`.
4. For a warehouse map, override `map:=.../warehouse_map.yaml`, `waypoints:=.../warehouse_waypoints.yaml`, `semantic_rooms:=.../warehouse_rooms.yaml` and enable `use_costmap_filters:=true` with warehouse masks.

The launch is covered by unit tests in `src/rover_bringup/test/test_hardware_launch.py` asserting wall-clock defaults and that no `ros_gz_*` / bridge nodes are included.

---

## 📄 License

Released under the [MIT License](LICENSE).
