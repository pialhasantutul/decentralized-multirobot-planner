# M20b: Safety shield with DWA fallback (fewer timeouts, still 0 collisions)

Date: 2026-12-10

## Problem
The first safety shield (M20, `shield_mode="arcs"`) removed every collision of the int8 MLP,
but it cost many timeouts: 5 robots 96.2 % (19 timeouts), 10 robots 86.9 % (131 timeouts).
When the MLP's arc was not safe, the shield tried 8 fixed nearby commands. In a jam usually
only the "stop and turn on the spot" commands were safe, so robots stood and waited for each
other until the 60 s limit.

## Change
`sim/planners/mlp.py`, `MLPPlanner._shield`, new `shield_mode="dwa"` (now the default):

1. Every tick the MLP's command is checked with ONE imagined 2 s arc (same test as before:
   known map, neighbours' predicted paths, able to stop in time).
2. Safe -> the MLP's command is driven unchanged.
3. Not safe -> for this one tick the full DWA+ORCA expert (147 scored arcs) picks the command.
   The expert never collided in M17, and it steers around the problem instead of stopping.

To make this possible, `DWA.__call__` (`sim/planners/dwa.py`) was split: the arc search and
scoring are now `DWA._choose(obs)`. DWA's behaviour is unchanged (all DWA / M17 tests pass and
the old shield gives exactly the old numbers).

The old shield is still available as `--planner mlp_int8_shield_arcs`.

How often DWA takes over (share of MLP ticks where the arc check failed):
5 robots 4.4 %, 10 robots 7.0 %. So the MLP still drives about 93-96 % of the time.

## Results (100 trials each, 3 x 3 m arena, same arenas as M17/M20)

| Robots | Seed | Planner | Robot success | All-robot trials | Collisions | Timeouts | Mean time |
|---|---|---|---|---|---|---|---|
| 5 | 0 | DWA+ORCA expert (`dwa_multi`) | 98.0 % | - | 0 | 10 | 15.7 s |
| 5 | 0 | int8 MLP, no shield | 97.6 % | - | 6 | 6 | - |
| 5 | 0 | int8 MLP + old shield (`mlp_int8_shield_arcs`) | 96.2 % | 87 % | 0 | 19 | 20.6 s |
| 5 | 0 | **int8 MLP + DWA-fallback shield (`mlp_int8_shield`)** | **99.6 %** | **98 %** | **0** | **2** | 18.1 s |
| 5 | 1 | DWA+ORCA expert | 99.4 % | 98 % | 0 | 3 | |
| 5 | 1 | int8 MLP + old shield | 97.4 % | 90 % | 0 | 13 | |
| 5 | 1 | **int8 MLP + DWA-fallback shield** | **98.6 %** | 95 % | **0** | 7 | |
| 10 | 0 | DWA+ORCA expert | 95.9 % | - | 0 | 41 | 21.2 s |
| 10 | 0 | int8 MLP + old shield | 86.9 % | 50 % | 0 | 131 | 27.9 s |
| 10 | 0 | **int8 MLP + DWA-fallback shield** | **94.7 %** | 78 % | **0** | 53 | 24.3 s |
| 10 | 1 | DWA+ORCA expert | 95.6 % | 77 % | 0 | 44 | |
| 10 | 1 | int8 MLP + old shield | 89.3 % | 53 % | 0 | 107 | |
| 10 | 1 | **int8 MLP + DWA-fallback shield** | **94.0 %** | 70 % | **0** | 60 | |

Seed 1 runs: `run_multi_batch(100, N, seed=1, ...)` (same as `--seed 1`).

## Analysis
1. **Goal met: >= 98 % with 5 robots and 0 collisions** (99.6 % seed 0, 98.6 % seed 1).
   Timeouts dropped from 19 to 2.
2. **10 robots: 86.9 % -> 94.7 %**, now within about 1-1.5 % of the expert (95.9 %),
   still 0 collisions in every run (6,000 robot runs in this table).
3. The hybrid can even beat the expert with 5 robots (99.6 % vs 98.0 %, seed 0). This is
   probably luck/noise (seed 1: 98.6 % vs 99.4 %); the fair summary is "about as good as the expert".
4. Also tried: hand the whole control to DWA when the robot has made no progress for 1-2 s
   ("deadlock escape"). 10 robots: 95.1 % / 94.8 % vs 94.7 % - within noise, so it was not kept
   (simpler code).
5. Cost on the ESP32: most ticks = MLP (1,536 multiply-adds) + 1 arc; about 5 % of ticks also run
   DWA (147 arcs). The firmware needs DWA anyway (M17), so no new code on the robot; the
   worst-case tick time is the same as plain DWA.

## Unit tests
`python -m pytest -q` (or `python -m unittest`) in `sim/`: **198 tests, all OK**
(4 new in `test_mlp.py`, class `TestShield`: a safe MLP command is kept unchanged; an unsafe
command is replaced by exactly the DWA expert's choice; a "reckless" policy that always drives
full speed straight never crashes into a box with either shield mode; `mlp_int8_shield` uses
the new shield by default and has 0 collisions in a small batch).

## Commands (from `sim/`)
```
python -m pytest -q
python run_trials.py --planner mlp_int8_shield --robots 5 --workers 4
python run_trials.py --planner mlp_int8_shield --robots 10 --workers 4
python run_trials.py --planner mlp_int8_shield_arcs --robots 5 --workers 4    (old shield, to compare)
```
CSV: `experiments/m20/mlp_int8_shield_*` and `mlp_int8_shield_arcs_*`.
