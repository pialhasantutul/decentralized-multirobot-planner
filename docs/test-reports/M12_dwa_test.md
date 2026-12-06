# M12 — DWA Local Planner Test

**Date:** 2026-12-06 · **Tester:** Pial Hasan · **Result:** ✅ PASS (88 % ≥ 80 %, AIR4 in sim)

## What was built (`sim/`)
| File | Contents |
|---|---|
| `planners/local_map.py` | Obstacle memory from the 3 ToF sensors only: hit points in world frame (odometry pose), cleared when a later ray passes through them, forgotten after 3 s, max 400 points. |
| `planners/dwa.py` | Dynamic Window Approach, `controller(obs) -> (v, omega)`: window = speeds reachable in 0.3 s (0.5 m/s², 3 rad/s²); 7 × 21 = 147 candidate (v, ω); 2 s arc rollout (numpy); reject arcs closer than 0.14 m (radius 0.10 + margin 0.04) to a remembered point or unable to stop in time; score = 0.6·heading + 1.0·progress + 1.0·clearance + 0.3·speed; no safe arc → turn on the spot toward the freer side; **stuck detection** (no 5 cm progress in 3 s) → detour waypoint 0.7 m to the freer side (alternating). |
| `run_trials.py --planner dwa` | 100 random arenas: 3–5 unknown boxes (0.2–0.4 m, ≥ 0.3 m apart, ≥ 0.35 m from start/goal), start/goal on opposite sides, only solvable arenas (A* check). Robot is given only start → goal (straight line). |
| `viewer.py --dwa` | Live view of DWA: remembered points (red), chosen arc (gold), path/detour (green); click = new DWA goal. |

## Unit tests
| Test file | Tests | Result |
|---|---|---|
| M10 + M11 files | 94 | ✅ |
| `test_local_map.py` | 10 | ✅ |
| `test_dwa.py` | 9 | ✅ |
| `test_run_trials.py` (M11 + M12) | 10 | ✅ |
| **Total** | **117** (incl. 2 regression tests for the click bug) | ✅ |

## Results (laptop, `python run_trials.py --planner dwa`, seed 0)
| Metric | Value |
|---|---|
| Success (goal ≤ 20 cm, no contact, ≤ 60 s) | **88 / 100 (88 %)** — pass criterion ≥ 80 % ✅ |
| Collisions | 1 |
| Timeouts (no contact, not at goal in 60 s) | 11 |
| Final error (successful runs) | mean 7.8 cm, max 7.9 cm |
| Time (successful runs) | mean 23.5 s, max 56.5 s (A* with known map in M11: mean 11.2 s) |
| Closest gap robot body ↔ box | min 0.7 cm, mean 8.0 cm |

Extra runs on the development machine: seed 1 → 88 / 100, 3 collisions, 9 timeouts. During tuning (separate generator): 95 % and 93 % on 200 unseen arenas.

Single-box demo (`python -m planners.dwa`, box straight across the line): goal reached in 20.1 s, 7.8 cm from goal, 7.8 cm closest gap, no contact.

## Development notes
1. First version: 75 % on 40 arenas. Failures were **local minima**: robot stopped in front of a box because standing still scored better than turning away. Fixes: clearance score drops to 0 at the safety limit (scale 0.3 m), window 0.3 s, and stuck detection with a detour waypoint → 88–95 %.
2. Remaining **collisions (1–3 %) are all side contacts**: the robot clips a box corner while driving past it. The sensors look at 0° and ±45°, so ±90° is a blind spot, and memory points expire after 3 s. A 6 s memory halved collisions but lowered success to 85 % (old points block more often), so 3 s was kept.
3. Viewer bug found by the tester: clicking very close to the robot made a 1-point A* path → `ValueError`. Fixed in `plan_path` (always ≥ 2 points); in DWA mode a click now gives DWA a new goal instead of switching to A*; DWA mode no longer stops after 60 s.

## Limitations / next steps
- FR7 safety stop (< 0.10 m) is not in the planner yet; it should remove most side contacts.
- Consider side sensors at ±60° (configurable in `ToFArray`).
- Pose is ground truth (no odometry drift yet).
- Logs: `experiments/m12/dwa_random_boxes_seed0.csv`, `experiments/m12/dwa_seed3.csv`.
