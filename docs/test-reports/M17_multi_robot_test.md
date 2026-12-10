# M16–M17: Decentralized Multi-Robot Planning Test

**Date:** 2026-12-09 (v2, same day) · **Tester:** Pial Hasan · **Result:** ✅ all targets met: 10 robots in the 3 × 3 m arena **95.9 %** (seed 1: 95.6 %) · 5 robots 98.0 % · 10 robots in 4 × 4 m 99.5 % · target ≥ 95 % · 0 collisions in all 4,000 robot runs of v2

## Why M13 stopped at 53 % (and why that is not a multi-robot result)
M13 was **one robot** against 2–3 **unknown moving obstacles**. Those obstacles send no messages, never get out of the way, and the robot only sees them with 3 single-point ToF rays (0°, ±45°). Most hits came from the side or from behind, while the robot was standing still, and the obstacle's velocity could hardly be measured (M13 report, points 1–3).

Other robots are different. Every robot broadcasts its position, heading, speed, turn rate and goal 10 times a second (`comm.py`, M16), and every robot avoids the others. So the neighbour's motion is **known**, not guessed, and avoidance is **shared**. The improvement comes from that.

## What was built (`sim/`)
| File | Contents |
|---|---|
| `planners/orca.py` | ORCA half-planes (van den Berg et al. 2011): for each neighbour, the set of velocities that keeps both robots apart for τ = 2 s if both take half of the avoidance. A neighbour parked at its goal will not react, so we take the full share. |
| `planners/dwa_multi.py` | `DWAMulti` = DWA (M12) + neighbour messages: (1) arcs are checked against each neighbour's predicted path (constant v, ω, moved forward by the message age); (2) ORCA penalty on arcs whose velocity leaves the ORCA half-planes; (3) **keep right**: a robot coming towards us shifts our carrot point to the right, so both robots pass left-to-left; (4) ToF hits on a known robot are not stored as walls; (5) the known arena map (walls + boxes) is used for clearance, 2 cm margin; (6) the carrot point must be visible on the map (it is not placed behind a box corner); (7) **A\* re-planning** around standing robots instead of blind detours; (8) **parked robots make way**: a robot already at its goal drives 0.35–0.5 m aside for a robot that is stuck next to it, waits until it has passed, then returns. |
| `planners/safety.py` | `SafetyLayer` (wraps any planner): **FR7** front ToF < 0.10 m → no forward motion (turning still allowed); **FR7b** a neighbour's broadcast position is < 5 cm from our body and within ±60° of our heading → no forward motion (covers the blind sides); **FR8** no neighbour message for > 1 s → max 50 % speed. |
| `multi_trials.py` | N robots drive **at the same time** in a random arena (3–5 boxes). Each robot = `Agent`: radio (`InProcessBus`, 10 Hz, 20 ms delay, optional loss) + `NeighbourTable` (1 s timeout) + own planner + own safety layer. No central computer. |
| `run_trials.py --robots N` | Batch mode (`--arena`, `--loss`, `--workers` for several CPU cores; results are the same for any number of workers). |
| `viewer.py --multi N` | Live view of N robots, one colour per robot, star = its goal. |
| `planners/dwa.py`, `grid_world.py` | Small hooks only (`_map_clearance`, `dyn_in_clearance`, `goal_relax`, `flee_moving`, `GridWorld.copy`). With the defaults, DWA / DWAMoving behave exactly as before (all old tests pass). |

## Test setup
- Arena 3 × 3 m (or 4 × 4 m), 3–5 random boxes 0.2–0.4 m, at least 0.3 m apart. Boxes are in the known map (like M11); other robots are not.
- N robots, each with its own random start and goal: starts ≥ 0.5 m apart, goals ≥ 0.5 m apart, every trip ≥ 1.0 m with an A\* path, start/goal ≥ 0.2 m from boxes and walls.
- Robot: r = 0.10 m, v_max 0.2 m/s, 3 ToF sensors with noise and dropouts, 50 Hz control, 10 Hz planner and radio.
- v2 additions (see "v2" below): `at_home`, settle radius, faster waits, fallback fix.
- **A robot succeeds** if it ends ≤ 0.20 m from its goal (FR5), never touched anything, and arrived within 60 s.
- **Robot success** = successful robots / all robots (main number). **Trial success** = trials where every robot succeeded (much stricter).
- 100 trials per row, seed 0.

## Unit tests
`python -m unittest` in `sim/`: **172 tests, all OK** (24 new in `test_multi.py`, including v2's settle test: ORCA geometry, safety layer FR7/FR7b/FR8, neighbour prediction, robot hits not stored as walls, re-planning around a parked robot, visible carrot, parking next to a box, parked robot makes way / ignores a passing robot, two robots swapping head-on, four robots crossing in the middle, broadcasting, batch + summary).

## Results (100 trials each)
| Robots | Arena | Planner | Robot success | Every robot OK | Collisions | Timeouts | Mean time |
|---|---|---|---|---|---|---|---|
| 5 | 3 × 3 m | plain DWA, no messages (M12) | 84.4 % | 54 % | 9 | 69 | 18.5 s |
| 5 | 3 × 3 m | DWAMoving, ToF tracking only (M13) | 83.2 % | 45 % | 10 | 74 | 19.2 s |
| 5 | 3 × 3 m | M17 v1 | 98.6 % | 96 % | 0 | 7 | 16.4 s |
| **5** | **3 × 3 m** | **M17 v2** | **98.0 %** | **94 %** | **0** | 10 | 15.7 s |
| 5 | 3 × 3 m | M17 v2, **20 % packet loss** | 98.2 % | 94 % | 0 | 9 | 15.4 s |
| 10 | 3 × 3 m | plain DWA, no messages (M12) | 68.3 % | 11 % | 21 | 296 | 22.9 s |
| 10 | 3 × 3 m | M17 v1 | 93.2 % | 62 % | 0 | 66 | 23.8 s |
| **10** | **3 × 3 m** | **M17 v2** | **95.9 %** | **78 %** | **0** | 41 | 21.2 s |
| 10 | 3 × 3 m | M17 v2, other arenas (seed 1) | 95.6 % | 77 % | 0 | 44 | 21.1 s |
| 10 | 4 × 4 m | M17 v1 | 99.3 % | 94 % | 0 | 7 | 17.5 s |
| **10** | **4 × 4 m** | **M17 v2** | **99.5 %** | **97 %** | **0** | 5 | 17.2 s |

5 robots v1 → v2 (98.6 → 98.0 %) is within run-to-run noise (± about 1 % for 500 robot runs). CSV logs: `experiments/m17/*.csv` (one row per robot per trial; the v1 CSVs were replaced by v2).

## v2: 10 robots in 3 × 3 m from 93.2 % to 95.9 %
What the v1 failures were (all 66 were timeouts, no crashes):
- About half were robots that HAD arrived, stepped aside for another robot, and were away from their goal when the run ended. The batch even stopped early, because a robot waiting at its make-way spot counted as "done".
- Several were 10–17 cm from the goal (inside the 20 cm FR5 radius) but could not get the last few cm to the planner's 8 cm stop radius, for example with a parked robot right next to the goal.
- The rest were jams that do clear, just slowly: with a 120 s limit instead of 60 s, the same version reached 99.4 % (50 trials). So the robots were not stuck forever. They waited too long before reacting.

Changes in v2 (`planners/dwa_multi.py`, `multi_trials.py`):
1. `at_home`: a robot only counts as finished when it is back at its REAL goal, not at a spot where it is making way.
2. Better make-way spot: 16 directions × 0.35/0.5/0.7 m, never towards the stuck robot or onto its goal, reachable in a straight line on the map. The robot drives there and back with A\*.
3. Settle: within 15 cm of the goal for 2 s → stop there (still inside FR5's 20 cm). Other robots treat a robot that is stopped within 18 cm of its goal as parked.
4. Faster reactions: wait 3 s (was 6 s) next to a robot before re-planning, and make way after 1.5 s (was 3 s).
5. Fallback fix: when no arc is safe, robot clearance and box clearance are now compared with the same safety margin. Before, a robot squeezed against a box could turn into a neighbour. This was the cause of every crash seen with the shorter waits.
6. A proactive re-plan around a standing robot is refused if the new path is more than 1 m longer: it is better to wait, because that robot will make way.

Measured on the same 100 arenas (10 robots, 3 × 3 m): v1 93.2 % → after 1–3: 94.8 % (0 crashes) → shorter waits alone: 96.4 % on 50 trials but 4 crashes → with fix 5: **95.9 %, 0 crashes**. Tried and rejected: priority by robot id in ORCA (lower id gets the right of way): 95.1 % but 6 crashes; v_max 0.25 m/s: 94.8 % (no gain).

## Analysis (v1)
1. **The messages are what matter.** With the same arenas and tasks, robots that ignore the messages reach 83–84 % with 5 robots (9–10 crashes) and 68 % with 10 robots (21 crashes). With the messages and ORCA they reach 98.6 % and 93.2 % (v2: 98.0 % and 95.9 %), with no crashes.
2. **Every failure that is left is a timeout, not a crash.** Most are robots that are stuck next to a parked robot or in a narrow gap between two boxes when the 60 s run ends.
3. **10 robots in 3 × 3 m is very crowded.** 10 robots + 3–5 boxes in 9 m², with goals only 0.5 m apart and box gaps of 0.3 m, where only one robot fits. Robots wait for each other (mean time 23.8 s vs 16.4 s), and 66 of 1,000 robots run out of time. With the same 10 robots in 4 × 4 m (the same density as about 5–6 robots in 3 × 3 m), the result is 99.3 %.
4. **Packet loss up to 20 % does not hurt** (98.8 %), because messages come 10 times a second and the neighbour position is predicted forward by the message age.
5. Tuning steps that were measured (40 trials × 5 robots unless noted): first version 78 % (10 trials) → keep-right + re-planning 89 % → clearance score counts robots only once 91.5 % → clearance fades near the goal 97 % → keep-right only for robots coming towards us; 10 robots 86 % → 95 % (12 trials) → parked robots make way + FR7b side stop: 10-robot crashes 4 → 0 → map margin 2 cm: 98.5 %. Tried and rejected (12 trials × 10 robots): stopping and turning on the spot when no arc is safe, instead of M13's "move away", gave many deadlocks: 62 % with a wide FR7b (10 cm, ±90°) and 83 % with the final FR7b (5 cm, ±60°).

## Requirement check
| Req. | Status |
|---|---|
| ≥ 95 % with 5 robots (target from the 2026-12-09 discussion) | ✅ 98.0 % |
| ≥ 95 % with 10 robots | ✅ 95.9 % in 3 × 3 m (seed 1: 95.6 %), 99.5 % in 4 × 4 m |
| FR7 safety stop < 0.10 m | ✅ in sim, `SafetyLayer` (same rule goes into firmware M09) |
| FR8 slow down without neighbour messages | ✅ in sim |
| Decentralized: no central computer | ✅ each robot only uses its own sensors + broadcast messages |

## Next steps
- 10 robots in 3 × 3 m: the remaining 4 % are slow jams in narrow gaps (0.3 m, only one robot fits). A one-lane "who goes first" rule for narrow gaps would help next.
- M13 extra (unknown moving obstacles together with robots) is not part of this test. Those obstacles still need the M13 tracker and stay the hard case.
- Hardware: the same `SafetyLayer` rules go into the ESP32 firmware (M09), and the same JSON message is used over UDP (M18).
