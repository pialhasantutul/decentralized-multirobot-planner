# M13 — Moving-Obstacle Prediction Test

**Date:** 2026-12-06 · **Tester:** Pial Hasan · **Result:** ⚠️ NOT MET (best ≈ 66 % vs. target ≥ 70 %, AIR6 in sim) — documented, project continues with M16/M17 (decision 2026-12-06)

## What was built (`sim/`)
| File | Contents |
|---|---|
| `run_trials.py --moving 1 / 2-3` | M12 random arenas + k moving obstacles (r = 0.10 m, 0.1–0.2 m/s, random direction, half aimed across the route, bounce off walls/boxes, ≥ 0.6 m from start/goal). Counts contacts with moving obstacles separately. |
| `planners/tracker.py` | Moving-obstacle detection from the 3 ToF rays only: a hit point lying on (≤ 2 cm from) a ray that passed there in the last 2 s, well before that ray's end, was empty a moment ago → moving. Max-range readings prove nothing (dropouts); hits ≤ 6 cm from the known arena wall are never moving. Tracks: nearest-neighbour association (gate 0.35 m), velocity by least-squares fit over 1.5 s, capped 0.3 m/s, dropped after 0.7 s. |
| `planners/dwa_moving.py` | `DWAMoving` = DWA (M12) + tracker: moving hits are not stored as fixed obstacles; each arc is checked against predicted obstacle positions (centre + v·(age + τ)); extra score for keeping away from moving obstacles (w = 1.0, scale 0.6 m); margin 6 cm; if no arc is safe while a moving obstacle is near, take the arc that stays furthest away. |
| `planners/dwa.py`, `local_map.py` | Hooks for the above (`_perceive`, `_dynamic_clearance`, `_dynamic_score`; `ObstacleMemory.update(skip=...)`). Plain DWA behaviour unchanged. |

## Unit tests
`python -m unittest` in `sim/`: **132 tests, all OK** (13 new in `test_tracker.py`, 2 new in `test_run_trials.py`).

## Results (100 runs each, success = goal ≤ 20 cm, no contact, ≤ 60 s)
| Scenario | Plain DWA (M12) | DWAMoving (M13) |
|---|---|---|
| 0 moving, seed 0 | 88 % (1 collision) | 87 % (0 collisions) |
| **1 moving, seed 0** | 61 % (30 coll., 28 with moving) | **67 %** (21 coll., 19 with moving) |
| 1 moving, seed 1 | 67 % (23 coll., 21 with moving) | 65 % (24 coll., 22 with moving) |
| 1 moving, 200 runs total | 128 / 200 = **64 %** | 132 / 200 = **66 %** |
| 2–3 moving, seed 0 | 59 % (36 coll., 32 with moving) | 53 % (37 coll., 37 with moving) |

Plain DWA rows for seed 0 were reproduced on the laptop (61 % / 59 %).

## Why the target was not reached (analysis)
1. **Most moving-obstacle contacts happen while the robot is standing still** (11 of 18 analysed): waiting in front of a box (DWA local minimum, 3 s stuck timer) or turning on the spot; the obstacle then drives into the robot.
2. **Most contacts come from the side or behind** (side 8, back 4, front 6 of 18): sensors at 0° and ±45° cannot see ±90° or the rear.
3. **Velocity is barely observable with 3 single-point rays.** One ray only measures range, so sideways motion across a ray is invisible. Measured on 25 runs: only 18–39 % of hits on the moving obstacle were flagged as moving, and the velocity error was ≈ 0.11–0.15 m/s (as large as the speed itself).
4. Tried and rejected (200-run tests): growing uncertainty radius (robot freezes → 36–52 %), side sensors at ±60° / ±90° (more box collisions → 41–58 %), 5 sensors 0/±45/±90 (58 %), v_max 0.25, shorter stuck timer, extra margins (all 61–68 %, within noise).

## Recommendations
- FR7/FR8 safety layer (stop < 0.10 m, slow down without neighbour messages).
- A rear or wide-angle sensor would directly address points 1–2 (hardware change; not in budget/time now).
- In the multi-robot case (M16/M17) other robots **broadcast their position and velocity**, so their motion is known exactly — the observability problem in point 3 does not apply to them.
- Report the 1-moving-obstacle result honestly as ≈ 66 % (AIR6 not met in sim) with this analysis.

## Logs
`experiments/m13/dwa_moving1_seed0.csv`, `dwa_moving2-3_seed0.csv` (plain DWA baseline), `dwa_moving_moving1_seed0.csv`, `dwa_moving_moving2-3_seed0.csv` (DWAMoving).
