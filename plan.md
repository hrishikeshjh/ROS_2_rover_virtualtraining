# `ros2-slam-rover` — Full Software Simulation Plan

A complete, hardware-free **autonomous mobile robot (AMR)** built with **ROS 2 Jazzy + Gazebo Harmonic**. The simulation exposes the exact same topics, TF tree, and interfaces a real Raspberry Pi + ESP32 + 2D LiDAR rover uses, so real hardware can be swapped in later without rewriting SLAM or navigation.

---

## 1. Goals & Scope

- Build a **differential-drive rover** model in URDF/Xacro with accurate collision shapes, inertia tensors, wheel joints, 2D LiDAR, and IMU.
- Simulate the rover inside a **custom indoor environment** (walls, rooms, doorways, furniture/obstacles) in Gazebo Harmonic (`gz sim`).
- Run **2D SLAM** (`slam_toolbox`) to map the environment and export a reusable occupancy grid map.
- Run **autonomous navigation** (Nav2 + AMCL) for point-to-point goals and dynamic obstacle avoidance.
- Write a **Python mission controller** (`nav2_simple_commander`) for multi-waypoint patrol and log quantitative navigation metrics.
- Package everything cleanly with documentation, demo GIFs/screenshots, launch files, automated checks, and optional Docker support.

---

## 2. Tech Stack & Prerequisites

| Component | Target Version / Tool |
|---|---|
| OS | Ubuntu 24.04 LTS (native, VM, WSL2, or Docker) |
| Middleware | **ROS 2 Jazzy Jalisco** |
| Simulator | **Gazebo Harmonic** (`gz sim`) + `ros_gz_bridge` |
| Visualization | RViz2 + `rqt_graph` + `tf2_tools` |
| Mapping | `slam_toolbox` (online async mode) |
| Localization & Navigation | `navigation2` (`nav2_bringup`, AMCL, NavFn/Smac, MPPI or DWB) |
| Sensor Fusion (Phase 3) | `robot_localization` (EKF: wheel odom + IMU) |
| Scripting & Tests | Python 3 (`rclpy`, `nav2_simple_commander`, `pytest`), `xacro`, `check_urdf` |
| Build Tool | `colcon` |

> **Compatibility note:** Ubuntu 22.04 + ROS 2 Humble works too, using `ros-humble-*` packages. Avoid mixing Gazebo Classic (`gazebo_ros` / `libgazebo_ros_*.so`) plugins with Gazebo Harmonic (`gz-sim-*-system`) syntax.

### Core Packages to Install (Ubuntu 24.04 / Jazzy)

```bash
sudo apt update && sudo apt install -y \
  ros-jazzy-desktop \
  ros-jazzy-ros-gz \
  ros-jazzy-slam-toolbox \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-robot-localization \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-xacro \
  ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-tf2-tools \
  python3-colcon-common-extensions \
  python3-pytest
```

---

## 3. System Architecture

```mermaid
flowchart LR
    GZ["Gazebo Harmonic\n(World, Physics, DiffDrive, GPU LiDAR, IMU)"]
    BR["ros_gz_bridge\n(parameter_bridge YAML)"]
    RSP["robot_state_publisher\n(URDF/Xacro TF)"]
    EKF["robot_localization\n(EKF: odom + imu)"]
    SLAM["slam_toolbox\n(Online Async SLAM)"]
    NAV["Nav2 Stack\n(AMCL, Planner, Controller, Costmaps)"]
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
    MSN <-->|"NavigateToPose / FollowWaypoints"| NAV
    RSP --> RVIZ
    SLAM --> RVIZ
    NAV --> RVIZ
```

### TF Tree Contract

```text
map
 └── odom                 (published by slam_toolbox or amcl)
      └── base_footprint  (published by DiffDrive in Phase 2, or EKF in Phase 3)
           └── base_link
                ├── left_wheel_link
                ├── right_wheel_link
                ├── caster_wheel_link
                ├── lidar_link
                └── imu_link
```

### Topic Contract (Simulation ↔ Future Hardware)

| Topic | Message Type | Direction | Notes |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | Sim → ROS | Drives `use_sim_time: true` everywhere |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Nav2/Teleop → Base | Keep `Twist` vs `TwistStamped` consistent across all configs |
| `/odom` | `nav_msgs/msg/Odometry` | Base → ROS | Raw wheel odometry |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | EKF → ROS | Fused odom + IMU (Phase 3+) |
| `/scan` | `sensor_msgs/msg/LaserScan` | LiDAR → SLAM/Nav2 | 360° planar scan in `lidar_link` |
| `/imu` | `sensor_msgs/msg/Imu` | IMU → EKF | Angular velocity + linear acceleration |
| `/joint_states` | `sensor_msgs/msg/JointState` | Base → RSP | Wheel joint angles for visualization |
| `/map` | `nav_msgs/msg/OccupancyGrid` | SLAM/Map Server → Nav2 | Saved as `.yaml` + `.pgm` |

---

## 4. Repository Structure

```text
ros2-slam-rover/
├── plan.md
├── README.md
├── LICENSE
├── .gitignore
├── .github/
│   └── workflows/
│       └── ci.yml                   # colcon build + URDF/launch/pytest checks
├── assets/                          # Demo GIFs, screenshots, architecture diagrams
├── docker/                          # Optional reproducible Jazzy + Gazebo container
│   ├── Dockerfile
│   └── docker-compose.yml
└── src/
    ├── rover_description/           # Robot URDF/Xacro, inertia macros, meshes, RViz config
    │   ├── urdf/
    │   │   ├── rover.urdf.xacro
    │   │   ├── rover_core.xacro
    │   │   ├── sensors.xacro
    │   │   ├── gazebo_plugins.xacro
    │   │   └── inertial_macros.xacro
    │   ├── rviz/
    │   │   ├── model_view.rviz
    │   │   └── nav_view.rviz
    │   └── launch/
    │       └── description.launch.py
    ├── rover_gazebo/                # SDF worlds, bridge YAML, sim launch
    │   ├── worlds/
    │   │   └── indoor_apartment.sdf
    │   ├── config/
    │   │   └── gz_bridge.yaml
    │   └── launch/
    │       └── sim.launch.py
    ├── rover_localization/          # EKF sensor fusion config & launch (Phase 3)
    │   ├── config/
    │   │   └── ekf.yaml
    │   └── launch/
    │       └── localization.launch.py
    ├── rover_slam/                  # slam_toolbox params, saved maps
    │   ├── config/
    │   │   └── mapper_params_online_async.yaml
    │   ├── maps/
    │   │   └── apartment_map.{yaml,pgm}
    │   └── launch/
    │       └── slam.launch.py
    ├── rover_navigation/            # Nav2 params & launch
    │   ├── config/
    │   │   └── nav2_params.yaml
    │   └── launch/
    │       └── navigation.launch.py
    ├── rover_mission/               # Python autonomy scripts + metrics logger
    │   ├── rover_mission/
    │   │   ├── patrol_waypoints.py
    │   │   └── metrics_logger.py
    │   └── test/
    │       └── test_mission_metrics.py
    └── rover_bringup/               # Top-level launch files combining everything
        └── launch/
            ├── mapping.launch.py    # Gazebo + EKF + SLAM + RViz2
            └── autonomous.launch.py # Gazebo + EKF + Nav2 (saved map) + RViz2
```

---

## 5. Phased Implementation Roadmap

### Phase 0 — Environment & Clean Repo Setup
**Goal:** Verify ROS 2 Jazzy, Gazebo Harmonic, and an empty `colcon` workspace build cleanly.

- Initialize a clean Git repository (`git init`, `LICENSE`, `.gitignore` ignoring `build/`, `install/`, `log/`).
- Confirm installations:
  - `ros2 --version` / `echo $ROS_DISTRO` (`jazzy`)
  - `gz sim --version` (Gazebo Harmonic 8.x)
- Create workspace skeleton under `src/` and run initial `colcon build --symlink-install`.

**Exit Criteria:**
- `colcon build` exits 0 with zero errors.
- `gz sim shapes.sdf` opens smoothly (confirms GPU/rendering works).

---

### Phase 1 — Robot Model (`rover_description`)
**Goal:** Build a clean, physically plausible differential-drive rover in Xacro.

- Define dimensions in `rover_core.xacro`:
  - Chassis box (e.g., `0.40 m × 0.30 m × 0.12 m`, mass `4.0 kg`)
  - Two driven wheels (radius `0.06 m`, width `0.04 m`, wheel separation `0.34 m`, mass `0.4 kg`)
  - Front/rear passive low-friction caster wheel(s)
  - `base_footprint` placed strictly at ground level (`z = 0.0`)
- Add proper box/cylinder/sphere inertia macros in `inertial_macros.xacro` (never zero or arbitrary `1.0`).
- Mount sensors in `sensors.xacro`:
  - 360° 2D LiDAR (`lidar_link`, elevated above chassis with unobstructed view)
  - IMU (`imu_link`, near center of mass)
  - *(Optional bonus)* Front RGB camera (`camera_link`)
- Create `description.launch.py` launching `robot_state_publisher`, `joint_state_publisher_gui`, and RViz2.

**Verification:**
- `xacro rover.urdf.xacro > /tmp/rover.urdf && check_urdf /tmp/rover.urdf` passes cleanly.
- All links/wheels sit properly on the ground plane and spin around the correct axes in RViz2.

---

### Phase 2 — Gazebo Harmonic World & Bridge (`rover_gazebo`)
**Goal:** Spawn the rover in a rich indoor world and drive it with keyboard teleop.

- Create `indoor_apartment.sdf` (around `12 m × 10 m`):
  - Outer perimeter walls + 3–4 interconnected rooms with doorways (`≥ 1.1 m` wide so the rover fits comfortably)
  - Static obstacles (tables, pillars, boxes) creating interesting SLAM features and non-trivial Nav2 paths
  - Include core system plugins: `Physics`, `UserCommands`, `SceneBroadcaster`, `Sensors` (`ogre2`), and `Imu`
- Add Gazebo Harmonic plugins in `gazebo_plugins.xacro`:
  - `gz-sim-diff-drive-system` (wheel joints, wheel separation/radius matching URDF, `/cmd_vel`, `/odom`, `/tf`)
  - `gz-sim-joint-state-publisher-system`
  - `gpu_lidar` sensor (e.g., 360 samples, `0.15 m–12.0 m`, `10 Hz`) with explicit `<gz_frame_id>lidar_link</gz_frame_id>`
  - `imu` sensor (`50–100 Hz`) with explicit `<gz_frame_id>imu_link</gz_frame_id>` and Gaussian noise
- Configure `gz_bridge.yaml` to bridge `/clock`, `/cmd_vel`, `/odom`, `/tf`, `/scan`, `/imu`, and `/joint_states`.
- Write `sim.launch.py` (sets `use_sim_time: true`, launches `gz sim`, spawns URDF via `ros_gz_sim create`, starts `ros_gz_bridge parameter_bridge`).

**Verification:**
- `ros2 run teleop_twist_keyboard teleop_twist_keyboard` drives the rover smoothly (forward, reverse, rotate in place).
- `ros2 topic hz /scan` ≈ 10 Hz; `ros2 topic hz /odom` stable; no bouncing/tipping on spawn.
- `ros2 run tf2_tools view_frames` produces a clean, connected tree.

---

### Phase 3 — Sensor Fusion with EKF (`rover_localization`)
**Goal:** Fuse wheel odometry + IMU for cleaner odometry estimates (and mirror real-world rover architecture).

- Configure `ekf.yaml` for `robot_localization` (`ekf_filter_node`):
  - Fuse `x, y, vx, vyaw` from `/odom`
  - Fuse `yaw, vyaw` (and optionally `ax`) from `/imu`
  - Set `two_d_mode: true`, `publish_tf: true`, `world_frame: odom`, `base_link_frame: base_footprint`
- **Important:** Disable TF broadcast on the Gazebo DiffDrive plugin (or bridge config) when EKF is active so two nodes do not fight over `odom → base_footprint`.

**Verification:**
- Drive a closed rectangular loop in Gazebo; compare drift between raw `/odom` and `/odometry/filtered`.
- Confirm only one publisher owns `odom → base_footprint` (`ros2 topic info /tf --verbose`).

---

### Phase 4 — 2D SLAM Mapping (`rover_slam`)
**Goal:** Generate an accurate occupancy grid map of the indoor world.

- Configure `mapper_params_online_async.yaml` (`slam_toolbox`):
  - `odom_frame: odom`, `map_frame: map`, `base_frame: base_footprint`, `scan_topic: /scan`
  - `mode: mapping`, `resolution: 0.05`
  - Enable loop closure (`do_loop_closing: true`)
- Create `rover_bringup/launch/mapping.launch.py` (Gazebo + EKF + `slam_toolbox` + RViz2).
- Drive slowly through every room, revisit the starting area to trigger loop closure.
- Save the map:
  ```bash
  ros2 run nav2_map_server map_saver_cli -f src/rover_slam/maps/apartment_map
  ```

**Verification:**
- Saved `apartment_map.yaml` and `apartment_map.pgm` show crisp, aligned walls with no double-wall ghosting.
- Capture a mapping screenshot/GIF for `assets/`.

---

### Phase 5 — Autonomous Navigation (`rover_navigation`)
**Goal:** Localize on the saved map and navigate autonomously around static and dynamic obstacles.

- Tune `nav2_params.yaml`:
  - `robot_radius` matching actual rover footprint (`~0.26 m`)
  - Local & global costmap inflation layers (`inflation_radius`, `cost_scaling_factor`)
  - Planner: `SmacPlanner2D` or `NavfnPlanner`
  - Controller: `RegulatedPurePursuitController` or `MPPIController` (great demo smoothness)
  - Recovery behaviors: spin, backup, wait
  - `use_sim_time: true` across every Nav2 node
- Create `rover_bringup/launch/autonomous.launch.py` launching Gazebo + EKF + `nav2_bringup` + RViz2 (`nav_view.rviz`).
- Test:
  1. Set `2D Pose Estimate` (or configure AMCL initial pose in YAML).
  2. Send `Nav2 Goal` points across multiple rooms.
  3. Drag/spawn a dynamic obstacle box in Gazebo directly across the planned path and confirm local replanning/avoidance.

**Verification:**
- Rover reaches 5/5 cross-room goals with zero collisions.
- Replans smoothly when blocked by a newly placed obstacle.
- Capture autonomous navigation + obstacle avoidance GIF for `assets/`.

---

### Phase 6 — Autonomous Mission & Metrics (`rover_mission`)
**Goal:** Go beyond clicking RViz goals — run scripted multi-waypoint missions and measure performance.

- Build `patrol_waypoints.py` using `nav2_simple_commander.robot_navigator.BasicNavigator`:
  - Loads waypoints from a YAML file (`config/waypoints.yaml`)
  - Sets initial pose, waits for Nav2 active state, executes continuous or N-lap patrol
  - Handles failed goals cleanly (logs reason, skips/retries)
- Build `metrics_logger.py` subscribing to `/odometry/filtered`, `/plan`, and `/scan`:
  - Total distance traveled vs. straight-line / planned path length (path efficiency ratio)
  - Minimum obstacle clearance (`min(ranges)` from `/scan`)
  - Mission completion time & success rate across waypoints
  - Exports summary JSON/CSV
- Add unit tests in `test/test_mission_metrics.py` for distance calculation, clearance clamping (`inf`/`nan`), and efficiency metrics.

**Verification:**
- One command runs an autonomous multi-room patrol and outputs a clean metrics report.
- `colcon test --packages-select rover_mission` passes.

---

### Phase 7 — Portfolio Polish, CI & Documentation
**Goal:** Make the repository clean, reproducible, and easy for reviewers to inspect and run.

- **GitHub Actions (`.github/workflows/ci.yml`):**
  - Build container on `ros:jazzy`
  - Run `colcon build`
  - Validate Xacro → URDF with `check_urdf`
  - Run `pytest` unit tests & `ament_lint`
- **Optional Docker (`docker/`):** Single command to launch headless or GUI simulation with reproducible dependencies.
- **`README.md`:**
  - Short overview + hero demo GIF (RViz2 + Gazebo side-by-side)
  - System architecture diagram & TF tree
  - Quickstart commands (build, mapping mode, autonomous mode, patrol mission)
  - Quantitative benchmark table (populated from actual Phase 6 runs)
  - Hardware upgrade notes (mapping `rover_gazebo` → real ESP32/Pi drivers)
- **Clean screenshots/GIFs in `assets/`:** keep GIFs compressed (`< 5–8 MB` each) so the README loads fast.

---

## 6. Common Pitfalls Checklist

- [ ] **`use_sim_time: true`** set on *every* ROS node, including RViz2 and Python mission scripts.
- [ ] **`Twist` vs `TwistStamped`:** Nav2 and `ros_gz_bridge` must agree on the exact message type for `/cmd_vel`.
- [ ] **Duplicate TF publisher:** If using `robot_localization` EKF, disable DiffDrive plugin's `/tf` broadcast on `odom → base_footprint`.
- [ ] **Frame ID mismatch:** Gazebo Harmonic prefixes scoped frame IDs unless `<gz_frame_id>` is explicitly set on LiDAR and IMU sensors.
- [ ] **Sensor plugin rendering:** `gpu_lidar` requires the `ogre2` render engine in `gz-sim-sensors-system`; headless CI/VMs without GPU may need software rendering (`LIBGL_ALWAYS_SOFTWARE=1`).
- [ ] **Inertia sanity:** Tiny, zero, or negative inertia values cause explosions or jitter in Gazebo physics.
- [ ] **Wheel/doorway clearance:** Keep doorways at least `2×` the rover's diameter (`≥ 1.1 m`) or costmap inflation will block paths through narrow rooms.
- [ ] **Zero-velocity stop behavior:** Test `Ctrl+C` and goal cancellation to verify the rover stops cleanly.

---

## 7. Verification & Metrics to Record in `README.md`

| Metric | Target | Actual (fill after Phase 6) |
|---|---|---|
| URDF validation (`check_urdf`) | Pass (0 errors) | _TBD_ |
| LiDAR scan rate (`/scan`) | ~10 Hz | _TBD_ |
| SLAM map loop-closure quality | No visible double walls | _TBD_ |
| Multi-room goal success rate (10 goals) | ≥ 90% | _TBD_ |
| Dynamic obstacle avoidance (3 runs) | 3/3 pass, 0 collisions | _TBD_ |
| Min obstacle clearance | ≥ 0.15 m | _TBD_ |
| Path efficiency (actual / planned length) | ≤ 1.25 | _TBD_ |
| CI build + tests | Green | _TBD_ |

---

## 8. Future Hardware Upgrade Path

Because every autonomy node depends only on the topic/TF contract in Section 3, moving to real hardware later only replaces `rover_gazebo`:

| Simulation Component | Real Hardware Equivalent |
|---|---|
| `gz-sim-diff-drive-system` | ESP32 motor driver with quadrature encoders + PID (`micro-ROS` or serial bridge) |
| Gazebo `gpu_lidar` | RPLIDAR A1/A2/C1 or LD06 (`rplidar_ros` / `ldlidar_stl_ros2`) |
| Gazebo `imu` | MPU6050 / BNO055 on ESP32 or Raspberry Pi I2C |
| `/clock` (`use_sim_time: true`) | System wall clock (`use_sim_time: false`) |

`rover_localization`, `rover_slam`, `rover_navigation`, and `rover_mission` stay unchanged (only sensor noise/costmap tuning parameters adjust).

---

## 9. Suggested Real Commit Milestones

Keep commits atomic and chronological as you actually build each phase:

1. `chore: initialize ros2-slam-rover workspace and plan`
2. `feat(description): add differential-drive URDF/Xacro model and RViz config`
3. `feat(gazebo): add indoor apartment world, plugins, and ros_gz_bridge config`
4. `feat(localization): add EKF config fusing wheel odometry and IMU`
5. `feat(slam): add slam_toolbox config and saved indoor apartment map`
6. `feat(navigation): configure Nav2 stack with tuned costmaps and AMCL`
7. `feat(mission): add waypoint patrol commander, metrics logger, and unit tests`
8. `ci: add GitHub Actions workflow for colcon build, URDF check, and pytest`
9. `docs: add README, demo GIFs, architecture diagram, and benchmark results`

---

## 10. Phase 10 — v4 Autonomy, Perception, Fleet & Sim-to-Real Roadmap

Building on `main` (`0521ff7`, which completed Phases 0–9 plus initial v3 modules: RGB-D `VoxelLayer`, `collision_monitor`, `LinearBatteryPlugin` + charging dock, `WheelSlip`, `frontier_explorer`, `person_detector`, `warehouse.sdf`, and `rover_control`), every item below ships on **its own dedicated feature branch**, passes unit and/or live Gazebo verification, merges `--no-ff` into `main`, and pushes immediately after each step.

| Step | Branch | Feature Scope | Verification & Artifacts |
|---|---|---|---|
| 0 | `docs/v4-roadmap-plan` | Document Phase 10 roadmap, branch workflow, and exit criteria in `plan.md` | Diff check, merged & pushed |
| 1 | `feat/v3-live-verification-docs` | Live end-to-end checks for Nav2 v3 (`VoxelLayer` + `collision_monitor`), `battery_dock_manager`, `frontier_explorer`, and `person_detector`; update `README.md` with v3 features & `Twist`/`TwistStamped` notes | `assets/frontier_explored_map.png`, `assets/pedestrian_patrol.gif`, updated `assets/benchmark_dashboard.png` |
| 2 | `feat/warehouse-map-multiworld` | Auto-map `warehouse.sdf` via `frontier_explorer`, save `warehouse_map.{yaml,pgm}` + `warehouse_waypoints.yaml`, auto-select map & AMCL pose from `world:=warehouse` | Live `world:=warehouse` Nav2 patrol + `assets/warehouse_map_preview.png` |
| 3 | `feat/person-detector-onnx-gating` | Upgrade `person_detector.py` from HSV thresholding to `onnxruntime` / `cv2` person detection (HOG fallback when offline model unavailable) + wire `/cmd_vel_safe` speed gating into the active Nav2 → Gazebo pipeline | Unit tests + live slowdown verification around moving pedestrians |
| 4 | `feat/nav2-keepout-speed-zones` | Add `KeepoutFilter` + `SpeedFilter` mask layers (`costmap_filter_info_server`) with opt-in `use_costmap_filters:=true` | Live Nav2 test confirming keepout detours & kitchen slowdown |
| 5 | `feat/rgbd-voxel-proof` | Add low-clutter / overhanging-edge test scenario invisible to `z = 0.19 m` 2D LiDAR; compare LiDAR-only vs LiDAR+RGB-D `VoxelLayer` avoidance | Live proof run + `assets/rgbd_vs_lidar_proof.png` |
| 6 | `feat/kidnapped-robot-recovery` | Add `amcl_recovery.py` watching `/amcl_pose` covariance spikes → calls `/reinitialize_global_localization` + spin-in-place recovery | Unit tests + live pose-perturbation recovery verification |
| 7 | `feat/apriltag-visual-docking` | Add generated `DICT_APRILTAG_36h11` texture to charging dock tower + `apriltag_docking.py` visual servoing (`cv2.aruco`) | Unit tests + live Gazebo dock alignment check (`≤ 3 cm` lateral error) |
| 8 | `feat/unified-mission-executive` | Unify patrol, low-battery preemption, visual docking, charging, and resume into `mission_executive.py` FSM | Full FSM transition unit tests + live Gazebo preemption cycle |
| 9 | `feat/semantic-room-nav` | Add `semantic_rooms.yaml`, `semantic_map_server.py` (RViz `MarkerArray` + natural-language goal parser) | Unit tests + live text-command goal execution |
| 10 | `feat/ground-truth-ate-rpe` | Add `gz-sim-odometry-publisher-system` ground truth (`/ground_truth/odom`) + `ate_rpe_benchmark.py` (evo-style ATE/RPE under `WheelSlip`) | Live closed-loop slip benchmark + `assets/ate_rpe_benchmark.png` |
| 11 | `feat/web-operator-dashboard` | Lightweight `aiohttp` HTTP + WebSocket operator dashboard (live map, pose, camera feed, battery SOC, detected people, room buttons, mission state) | API/unit test + live HTTP/WS smoke test |
| 12 | `feat/multirobot-warehouse` | Namespace rover Xacro & bringup (`rover_1`, `rover_2`) in `warehouse.sdf` + `fleet_dispatcher.py` | `check_urdf` + live isolated dual-rover topics/scans/odom |
| 13 | `feat/esp32-microros-firmware` | Add `firmware/esp32_rover/` PlatformIO + `micro-ROS` C++ scaffold matching `/cmd_vel`, `/odom`, `/imu`, `/joint_states`, `/battery_state`; check local `gz_ros2_control` availability (note honestly if CDN blocks install) | Static checks + final README update tying v4 release together |

### v4 Branch & Merge Contract

```bash
git checkout main
git checkout -b feat/<step-name>
# implement, build, run unit + live Gazebo tests
git add -A && git commit -m "feat(...): ..."
git push -u origin feat/<step-name>
git checkout main
git merge --no-ff feat/<step-name> -m "merge: integrate feat/<step-name>"
git push origin main
```

### Runtime Notes (User-Space Pixi Environment)
- Available natively in `ros2-env`: `cv2 5.0.0` (with `aruco` `DICT_APRILTAG_36h11` & `HOGDescriptor`), `onnxruntime 1.32.0`, `aiohttp 3.14.5`, `nav2_map_server/costmap_filter_info_server`, `KeepoutFilter`, `SpeedFilter`, `libgz-sim8-odometry-publisher-system.so`, and `libgz-sim8-pose-publisher-system.so`.
- Keep `libabseil = "20260817.*"` pinned in `ros2-env/pixi.toml` to match `libros_gz_bridge.so`.
- Use plain `colcon build` under Python 3.14 / `setuptools >= 82` (Docker/CI Ubuntu 24.04 continues using `--symlink-install`).

### Phase 10 Post-Completion Polish

| Branch | Scope | Verification |
|---|---|---|
| `fix/ci-docker-and-cleanups` | Add missing Python deps (`aiohttp`, `matplotlib`, `numpy`, `pillow`) to CI/Docker; extend CI to all 5 Xacro modes + `low_clutter_box.sdf` + `/battery_state` + `/ground_truth/odom`; silence aiohttp deprecation warnings; add `--keep-nav2-active` to `patrol_waypoints` | `rover_mission` 25/25 pytest, valid YAML |
| `feat/warehouse-keepout-and-dock` | AprilTag 36h11 ID 1 warehouse charging dock in `warehouse.sdf`; `warehouse_keepout` + `warehouse_speed` masks auto-selected in `autonomous.launch.py`; `assets/warehouse_filter_zones.png` | `gz sdf -k` valid; live warehouse filters: `+4,519` lethal keepout cells, `SpeedFilter` `(1, 100, -1)` |
| `feat/launch-all-in-one-demo` | `full_autonomy.launch.py` one-command v4 stack; `warehouse_rooms.yaml` + `semantic_map_server --rooms`; dashboard and dual-rover live visuals | `rover_mission` 26/26 pytest; live apartment + warehouse stack verification, dashboard screenshot, multi-robot trajectory capture |

---

## 11. Phase 11 — v5 Sim-to-Real & Field Readiness Roadmap

This phase moves `ros2-slam-rover` from "feature-complete simulation" toward **field-deployable hardware parity** and **repeatable regression verification**. As in Phase 10, every step ships on its own feature branch, is verified locally (unit + live where applicable), merges `--no-ff` into `main`, and is pushed immediately.

| Step | Branch | Feature Scope | Verification & Artifacts |
|---|---|---|---|
| 0 | `docs/v5-roadmap-plan` | Document Phase 11 roadmap and exit criteria | Diff check, merged & pushed |
| 1 | `feat/live-verification-harness` | Check in `tools/run_with_sim.py` + `tools/live_verify.py` so live headless regressions (apartment stack, warehouse stack, multi-robot isolation) are one command and CI-ready | Live `python3 tools/live_verify.py apartment_stack` / `warehouse_stack` / `multirobot` all pass; `--json` report |
| 2 | `feat/fleet-task-allocation` | Upgrade `fleet_dispatcher` from status-only to waypoint task dispatcher: JSON `/fleet_task` input, closest-idle-rover assignment, proportional heading controller, separation guard, `/fleet_status` telemetry | Unit tests + live two-rover task execution (both rovers drive assigned goals, separation kept) |
| 3 | `feat/esp32-firmware-build` | Compile `firmware/esp32_rover` with PlatformIO; extract pure `rover_kinematics.h` (wheel mixing, tick→pose integration, watchdog, battery SoC); add host-side C++ unit tests + CI step | `pio run` succeeds; host g++ tests pass; CI runs kin tests |
| 4 | `feat/ros2-control-live` | Separate `ros2-control-env` Pixi manifest with `gz_ros2_control`; spawn `joint_state_broadcaster` + `diff_drive_controller` in sim launch under `use_ros2_control:=true`; fix controller YAML / URDF | Live `use_ros2_control:=true` run: `/joint_states`, `/odom`, wheel motion, EKF + Nav2 compatible |
| 5 | `feat/hardware-bringup-launch` | Real-robot bringup launch (`hardware.launch.py`) with `use_sim_time:=false`: robot_state_publisher, EKF, optional micro-ROS agent, Nav2, mission nodes, dashboard, with zero Gazebo dependencies | `--show-args` parse check + unit test that no gz/bridge nodes are included; hardware README updated |
| 6 | `docs/v5-final-visuals` | Final README/docs pass, v5 visual & metrics table, cleanup | Docs check, clean `main`, pushed |

### v5 Exit Criteria
- A new contributor can run `python3 tools/live_verify.py all` and see deterministic pass/fail with artifact paths.
- `use_ros2_control:=true` is validated live (not just `check_urdf`).
- ESP32 firmware compiles and its kinematic/watchdog math is unit-tested on the host.
- A real hardware robot can be launched with the exact same autonomy stack via `hardware.launch.py` and `use_sim_time:=false`.
