# Daily Robustness Sweep Log

## 2026-12-26 (seed `20261226`, base `605df7a`)
- **Winner:** `conservative_clearance` (score **98.107**, promoted: `True`)
- **Success rate:** `100.0%`, collisions: `0`, mean min clearance: `0.516 m`, mean EKF ATE RMSE: `0.003 m`, mean path eff: `1.108`

| Candidate | Score | Success | Collisions | Min Clear (m) | EKF ATE (m) | Path Eff |
|---|---|---|---|---|---|---|
| `baseline` | 97.221 | 100.0% | 0 | 0.476 | 0.003 | 1.095 |
| `conservative_clearance` | 98.107 | 100.0% | 0 | 0.516 | 0.003 | 1.108 |

## 2027-01-01 (seed `20270101`, base `aa42eed`)
- **Winner:** `smooth_corridor_ekf` (score **99.981**, promoted: `True`)
- **Promotion summary:** Promoted `smooth_corridor_ekf` into `src/rover_navigation/config/nav2_params.yaml` (`inflation_radius: 0.52`, `cost_scaling_factor: 3.0`, `CostCritic.cost_weight: 5.5`, `PathAlignCritic.cost_weight: 16.0`, `cost_travel_multiplier: 2.5`) and `src/rover_localization/config/ekf.yaml` (`frequency: 40.0`, `odom0_nodelay: true`, `imu0_nodelay: true`). It achieved 6/6 goals (`100.0%`), `0` collisions, `0.6003 m` mean min clearance, `0.0019 m` mean EKF ATE RMSE, and `1.0617` mean path efficiency across `apartment_nominal`, `apartment_slip`, and `warehouse_slip`, beating `baseline` (`80.793`, 4/6 goals) and `damped_mppi_slip` (`98.998`, 6/6 goals).
- **Success rate:** `100.0%`, collisions: `0`, mean min clearance: `0.600 m`, mean EKF ATE RMSE: `0.002 m`, mean path eff: `1.062`
- **Verification:** `py_compile` PASS; `pytest tools/test_robustness_sweep.py` 3/3 PASS; YAML syntax check PASS; `colcon build --symlink-install --packages-skip rover_mission` 7/7 PASS; `colcon test --packages-select rover_mission --python-testing pytest` 33/33 PASS; `live_verify.py apartment_stack` PASS (`max_displacement_m=0.813`, `markers=10`, `odom_msgs=308`, `battery_msgs=414`, `camera_msgs=51`, dashboard API/HTML/map/ack OK).
- **Blocker (not merged to `main`):** Full `colcon build --symlink-install` fails on unmodified `rover_mission` in external `ros2-env` (`setuptools 84.2.1` dropped `--editable`, `error: option --editable not recognized`).

| Candidate | Score | Success | Collisions | Min Clear (m) | EKF ATE (m) | Path Eff |
|---|---|---|---|---|---|---|
| `baseline` | 80.793 | 66.7% | 0 | 0.561 | 0.002 | 0.918 |
| `smooth_corridor_ekf` | 99.981 | 100.0% | 0 | 0.600 | 0.002 | 1.062 |
| `damped_mppi_slip` | 98.998 | 100.0% | 0 | 0.556 | 0.002 | 1.057 |

