# M10 — 2D Simulator Test

**Date:** 2026-12-06 · **Tester:** Pial Hasan · **Result:** ✅ PASS

## What was built (`sim/`)
| File | Contents |
|---|---|
| `grid_world.py` | Occupancy grid (row, col), 4-neighbours. Kept as the A\* map for M11. |
| `robot.py` | Differential-drive robot: pose (x, y in m, θ in rad), (v, ω) commands, speed limits 0.25 m/s / 2 rad/s, accel limits 0.5 m/s² / 3 rad/s², wheel ↔ body speed conversion (r = 0.0325 m, track 0.13 m, configurable). |
| `world.py` | 3 m × 3 m arena with walls, 3 static boxes, 1 moving obstacle (≤ 0.2 m/s, bounces), circle collision checks (walls, boxes, moving obstacle, other robots), conversion to a 10 cm `GridWorld`. |
| `sensors.py` | 3× VL53L0X model (0°, +45°, −45°): exact ray-cast, range 0.03–1.2 m, Gaussian noise σ = 1.5 cm, 2 % dropouts, seeded RNG. |
| `simulator.py` | Main loop: control/odometry 50 Hz, sensors + planner 10 Hz, planner interface `controller(observation) -> (v, omega)`, crash = robot stops, CSV log. |
| `viewer.py` | matplotlib live view, keyboard driving (arrows / WASD), scripted square drive, clean stop (Q / close / Ctrl+C). |

## Unit tests (`python -m unittest -v` in `sim/`)
| Test file | Tests | Result |
|---|---|---|
| `test_grid_world.py` | 10 | ✅ OK |
| `test_robot.py` | 11 | ✅ OK |
| `test_world.py` | 14 | ✅ OK |
| `test_sensors.py` | 15 | ✅ OK |
| `test_simulator.py` | 12 | ✅ OK |
| **Total** | **62** | ✅ |

## Run checks (on the laptop, Python 3.15.2, numpy 2.5.5, matplotlib 3.11.2)
| Check | Expected | Measured | Pass |
|---|---|---|---|
| Straight line 0.2 m/s × 2 s (no accel limit) | 0.400 m | 0.400 m | ✅ |
| Curve demo `robot.py` (v 0.2, ω 0.5, 3 s) | smooth left arc | x 0.374, y 0.356, θ 83.8° | ✅ |
| ToF geometry (`sensors.py`) | true 0.250 / 0.607 / 0.400 m | identical; noisy within ±3 cm | ✅ |
| Scripted square, 16 s (`simulator.py`) | back at start (0.30, 1.50), no collision | (0.30, 1.50), θ 7°, no collision, 800 rows | ✅ |
| Scripted square live view | stops after 16 s, clean exit | 800 rows, no error | ✅ |
| Keyboard drive (`viewer.py`) | forward/back/turn, crash detected, CSV saved | 29.2 s, v −0.25…0.25 m/s, ω −1.5…1.5 rad/s; hit box at (1.70, 1.72) at t = 19.9 s → robot stopped; front ToF 0.03 m at contact; 1462 rows | ✅ |

**Pass criteria (brief):** robot drives with keyboard and scripted commands ✅; rays look right ✅.

## Logs
- `experiments/m10/scripted_square.csv`, `scripted_square_live.csv`, `keyboard_run.csv`
- Columns: `t, robot_id, x, y, theta, v, omega, v_cmd, omega_cmd, d_front, d_left, d_right, collided`

## Notes
- First `viewer.py --script` run looped forever and printed a `KeyboardInterrupt` trace when stopped with Ctrl+C. Fixed: one square then stop, Ctrl+C closes the window cleanly (2 tests added).
- Sim pose is exact (ground truth). Odometry drift / encoder noise is not modelled yet; add if the MLP must be robust to it.
- Track width 0.13 m and robot radius 0.10 m are estimates; update `RobotConfig` after measuring the chassis.
