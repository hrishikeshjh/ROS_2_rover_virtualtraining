# Daily Robustness Sweep Log

## 2026-12-26 (seed `20261226`, base `605df7a`)
- **Winner:** `conservative_clearance` (score **98.107**, promoted: `True`)
- **Success rate:** `100.0%`, collisions: `0`, mean min clearance: `0.516 m`, mean EKF ATE RMSE: `0.003 m`, mean path eff: `1.108`

| Candidate | Score | Success | Collisions | Min Clear (m) | EKF ATE (m) | Path Eff |
|---|---|---|---|---|---|---|
| `baseline` | 97.221 | 100.0% | 0 | 0.476 | 0.003 | 1.095 |
| `conservative_clearance` | 98.107 | 100.0% | 0 | 0.516 | 0.003 | 1.108 |

## 2026-12-31 (seed `20261231`, base `aa42eed`)
- **Winner:** `baseline` (score **99.949**, promoted: `False`)
- **Retention reason:** Existing `conservative_clearance` champion in `src/rover_navigation/config/nav2_params.yaml` + `src/rover_localization/config/ekf.yaml` achieved 6/6 goals (`100.0%`), `0` collisions, `0.600 m` mean min clearance, `0.004 m` mean EKF ATE RMSE, and `1.065` mean path efficiency across `apartment_nominal`, `apartment_slip`, and `warehouse_slip`. `adaptive_ekf_mppi` also achieved 6/6 goals with lower EKF ATE RMSE (`0.0014 m` vs `0.0040 m`) but slightly lower clearance (`0.580 m` vs `0.600 m`, `-0.413` score). `wide_margin_mppi` scored `81.656` (`4/6` goals; `apartment_slip` failed `bt_navigator` activation within `45s`).
- **Success rate:** `100.0%`, collisions: `0`, mean min clearance: `0.600 m`, mean EKF ATE RMSE: `0.004 m`, mean path eff: `1.065`
- **Verification:** `py_compile` PASS; `pytest tools/test_robustness_sweep.py` 3/3 PASS; `colcon build --symlink-install --packages-skip rover_mission` 7/7 PASS; `colcon test --packages-select rover_mission --python-testing pytest` 33/33 PASS; `live_verify.py apartment_stack` PASS (`max_displacement_m=0.817`, `markers=10`, `odom_msgs=184`, `battery_msgs=446`, `camera_msgs=37`, dashboard API/HTML/map/ack OK).
- **Blocker (not merged to `main`):** Full `colcon build --symlink-install` fails on unmodified `rover_mission` in external `ros2-env` (`setuptools 84.2.1` dropped `--editable`, `error: option --editable not recognized`).

| Candidate | Score | Success | Collisions | Min Clear (m) | EKF ATE (m) | Path Eff |
|---|---|---|---|---|---|---|
| `baseline` | 99.949 | 100.0% | 0 | 0.600 | 0.004 | 1.065 |
| `adaptive_ekf_mppi` | 99.536 | 100.0% | 0 | 0.580 | 0.001 | 1.061 |
| `wide_margin_mppi` | 81.656 | 66.7% | 0 | 0.609 | 0.001 | 1.052 |

