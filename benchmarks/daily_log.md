# Daily Robustness Sweep Log

## 2026-12-26 (seed `20261226`, base `605df7a`)
- **Winner:** `conservative_clearance` (score **98.107**, promoted: `True`)
- **Success rate:** `100.0%`, collisions: `0`, mean min clearance: `0.516 m`, mean EKF ATE RMSE: `0.003 m`, mean path eff: `1.108`

| Candidate | Score | Success | Collisions | Min Clear (m) | EKF ATE (m) | Path Eff |
|---|---|---|---|---|---|---|
| `baseline` | 97.221 | 100.0% | 0 | 0.476 | 0.003 | 1.095 |
| `conservative_clearance` | 98.107 | 100.0% | 0 | 0.516 | 0.003 | 1.108 |

## 2026-12-29 (seed `20261229`, base `aa42eed`)
- **Winner:** `baseline` (score **99.974**, promoted: `False`)
- **Champion retention:** Retained `conservative_clearance` (`nav2_params.yaml` + `ekf.yaml` unchanged); beat `wide_margin_mppi` by `+0.020` and `tight_path_tracker` by `+0.272` with lowest mean EKF ATE RMSE (`0.0026 m`) across `apartment_slip` and `warehouse_slip`.
- **Success rate:** `100.0%`, collisions: `0`, mean min clearance: `0.630 m`, mean EKF ATE RMSE: `0.003 m`, mean path eff: `1.052`
- **Verification:** `py_compile` PASS; `pytest tools/test_robustness_sweep.py` 3/3 PASS; `colcon test --packages-select rover_mission --python-testing pytest` 33/33 PASS; `colcon build --packages-skip rover_mission` 7/7 PASS; `live_verify.py apartment_stack` PASS (`max_displacement_m=0.804`, `markers=10`, dashboard API/HTML/map/ack OK).
- **Blocker (not merged to `main`):** Unmodified `rover_mission` fails `colcon build` in external `ros2-env` (`setuptools 84.2.1` dropped `--uninstall`/`--editable` options expected by `ament_python`). Restored `install/rover_mission` `0.2.0` package symlink and egg-info from `build/rover_mission/` so runtime verification passed.

| Candidate | Score | Success | Collisions | Min Clear (m) | EKF ATE (m) | Path Eff |
|---|---|---|---|---|---|---|
| `baseline` | 99.974 | 100.0% | 0 | 0.630 | 0.003 | 1.052 |
| `tight_path_tracker` | 99.702 | 100.0% | 0 | 0.588 | 0.004 | 1.057 |
| `wide_margin_mppi` | 99.954 | 100.0% | 0 | 0.636 | 0.005 | 1.052 |

