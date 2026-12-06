# M11 — A* + Pure-Pursuit Test

**Date:** 2026-12-06 · **Tester:** Pial Hasan · **Result:** ✅ PASS

## What was built (`sim/`)
| File | Contents |
|---|---|
| `planners/astar.py` | 10 cm planning grid from the world, obstacles inflated by 0.15 m (robot radius 0.10 + 0.05 margin); 8-connected A* (octile heuristic, no corner cutting); nearest-free start; collinear simplification + shortcutting checked against the real walls/boxes (clearance 0.13 m). |
| `planners/pure_pursuit.py` | Pure-pursuit follower, `controller(obs) -> (v, omega)`: lookahead 0.25 m, v_max 0.2 m/s, turn in place if \|alpha\| > 30°, slow down within 0.30 m, stop within 0.05 m, lower v instead of exceeding ω_max. Uses only odometry pose + path. |
| `run_trials.py` | Seeded batch runner: N random start/heading/goal tasks (start/goal ≥ 1 m apart, ≥ 0.15 m from walls/boxes), CSV per batch + summary. Reused for DWA/ORCA/MLP later. |
| `viewer.py --astar` | Click a point → A* path (green), goal star + 20 cm circle, robot follows. |

## Unit tests (`python -m unittest -v` in `sim/`)
| Test file | Tests | Result |
|---|---|---|
| M10 files (grid, robot, world, sensors, simulator) | 62 | ✅ OK |
| `test_astar.py` | 14 | ✅ OK |
| `test_pure_pursuit.py` | 12 | ✅ OK |
| `test_run_trials.py` | 5 | ✅ OK |
| **Total** | **93** | ✅ |

## Results (laptop, Python 3.15.2)
| Check | Pass criterion | Measured | Pass |
|---|---|---|---|
| A* corner → corner (0.3, 0.3) → (2.7, 2.7) | collision-free path | 33 cells → 3 waypoints, 3.55 m (straight line 3.39 m) | ✅ |
| Pure pursuit on that path | goal ≤ 20 cm, no contact | 19.7 s, 4.5 cm from goal, max 2.8 cm off path | ✅ |
| 100 random trips, static map (`run_trials.py`, seed 0) | goal ≤ 20 cm (FR5) | **100 / 100**, 0 collisions, error mean 4.5 cm / max 4.8 cm, time mean 11.2 s / max 17.9 s | ✅ |
| Robustness (dev machine) | — | seeds 0–9: **1000 / 1000**, 0 collisions | ✅ |
| Click-to-goal viewer | robot drives to clicked goals; goals in boxes refused | 11 goals reached in 180 s, no collision; clicks inside inflated zones → "No path" | ✅ |

## Problems found and fixed
1. First batch: 99/100. A wide pure-pursuit arc (turn-in-place threshold 60°) clipped a box at the start. Threshold lowered to 30°: max path deviation 5.7 → 2.8 cm.
2. Seeds 3 and 4 had 1 collision each: shortcut lines were checked only on grid cells, and a point near a free cell's edge can be < 0.10 m from a box; starts could also be sampled 2 cm from a box. Fixed: shortcuts also checked against the real geometry (clearance 0.13 m) and starts/goals need ≥ 0.15 m clearance.
3. Click-run CSV was saved under `experiments/m10/`; moved to `experiments/m11/` and the viewer now logs A* runs there.

## Logs
- `experiments/m11/astar_pp_trials_seed0.csv` (one row per trip)
- `experiments/m11/astar_click_run.csv` (step log, same columns as M10)

## Notes / limitations
- Static map only (moving obstacle removed). Moving obstacles are handled by DWA (M12–M13).
- Goals very close to a wall are accepted if their cell is free (e.g. 0.12 m clearance); the front ToF then reads ~0.03 m at the goal. The FR7 safety stop (< 0.10 m) will be added with the safety layer.
- Pose is ground truth (no odometry drift yet).
