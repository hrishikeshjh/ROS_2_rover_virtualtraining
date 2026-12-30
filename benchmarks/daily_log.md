# Daily Robustness Sweep Log

## 2026-12-26 (seed `20261226`, base `605df7a`)
- **Winner:** `conservative_clearance` (score **98.107**, promoted: `True`)
- **Success rate:** `100.0%`, collisions: `0`, mean min clearance: `0.516 m`, mean EKF ATE RMSE: `0.003 m`, mean path eff: `1.108`

| Candidate | Score | Success | Collisions | Min Clear (m) | EKF ATE (m) | Path Eff |
|---|---|---|---|---|---|---|
| `baseline` | 97.221 | 100.0% | 0 | 0.476 | 0.003 | 1.095 |
| `conservative_clearance` | 98.107 | 100.0% | 0 | 0.516 | 0.003 | 1.108 |

## 2026-12-30 (seed `20261230`, base `aa42eed`)
- **Winner:** `wide_margin_mppi` (score **81.644**, promoted: `True`)
- **Promotion:** Promoted into `src/rover_navigation/config/nav2_params.yaml` (`vx_max: 0.42`, `CostCritic.cost_weight: 6.0`, `GoalCritic.cost_weight: 4.5`, `PreferForwardCritic.cost_weight: 5.5`, local/global `inflation_radius: 0.54`, `cost_scaling_factor: 3.2`); beat `slip_resilient_ekf` (`+0.172`) and `baseline` (`+0.505`) with higher clearance (`0.6212 m` vs `0.5797 m`) and lower mean EKF ATE RMSE (`0.0022 m` vs `0.0076 m`) at equal success rate and `0` collisions.
- **Success rate:** `66.7%` (4/6 goals; `bedroom` timed out at `55.0s` for all 3 candidates in both `apartment_nominal` and `apartment_slip`), collisions: `0`, mean min clearance: `0.621 m`, mean EKF ATE RMSE: `0.002 m`, mean path eff: `1.052`
- **Verification:** `py_compile` PASS; `pytest tools/test_robustness_sweep.py` 3/3 PASS; `colcon build --symlink-install --packages-skip rover_mission` 7/7 PASS; `colcon test --packages-select rover_mission --python-testing pytest` 33/33 PASS; `live_verify.py apartment_stack` PASS (`max_displacement_m=0.814`, `markers=10`, `odom_msgs=159`, dashboard API/HTML/map/ack OK).
- **Blocker (not merged to `main`):** Full `colcon build --symlink-install` fails on unmodified `rover_mission` in external `ros2-env` (`setuptools 84.2.1` dropped `--editable`, `error: option --editable not recognized`).

| Candidate | Score | Success | Collisions | Min Clear (m) | EKF ATE (m) | Path Eff |
|---|---|---|---|---|---|---|
| `baseline` | 81.139 | 66.7% | 0 | 0.580 | 0.008 | 0.935 |
| `slip_resilient_ekf` | 81.472 | 66.7% | 0 | 0.594 | 0.006 | 1.048 |
| `wide_margin_mppi` | 81.644 | 66.7% | 0 | 0.621 | 0.002 | 1.052 |

