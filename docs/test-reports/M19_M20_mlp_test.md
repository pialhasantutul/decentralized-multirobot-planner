# M19–M20: Expert Dataset + MLP Imitation Learning Test

**Date:** 2026-12-09 · **Tester:** Pial Hasan · **Result:** ✅ M19 and M20 pass criteria met. The int8 MLP reaches **97.6 %** with 5 robots (expert DWA+ORCA 98.0 %, rule-based baseline 84.8 %) and **90.2 %** with 10 robots in 3 × 3 m (expert 95.9 %, baseline 62.5 %). The model is 1.8 KB (TFLite file 5.5 KB). With the 9-arc safety check, the MLP has **0 collisions** (96.2 % / 86.9 %).

## What the MLP does (and what it does not)
The MLP replaces only the **local planner**: the DWA arc search with ORCA scoring, which is the heavy part (147 arcs × 20 points × every obstacle and neighbour, every 0.1 s). Everything around it stays the same as M17: the A\* path on the robot's 10 cm map, the carrot point 0.6 m ahead on that path (with the keep-right shift), re-planning around standing robots, settle, parked robots making way, and the FR7/FR8 safety layer. So the "goal" the MLP sees is the **carrot point**: going around boxes is A\*'s job, and avoiding things close by is the MLP's job. The expert, the MLP and the rule-based baseline all use this same frame (`planners/policy_base.py`), so the comparison is fair.

## Why numpy, not TensorFlow/PyTorch
Checked on PyPI on 2026-12-09: the newest TensorFlow (2.22) has wheels for Python 3.10–3.14 only, and so does `ai-edge-litert` (the TFLite converter). No Python 3.15 wheels exist. PyTorch 2.15 does support 3.15, but turning a PyTorch model into `.tflite` again needs TensorFlow tools. The network is tiny (1,602 weights), so:
- **Training** in plain numpy (`planners/mlp.py`, Adam, about 20 s for 30 epochs on 880,000 samples). No new dependency: the project still needs only numpy + matplotlib on Python 3.15.
- **int8 quantization** done by us, with the same arithmetic as a TFLite Micro int8 fully-connected layer (`Int8MLP`), and exported as a C header.
- **`.tflite` file** made once with TensorFlow 2.20 under Python 3.13 (`ai/export_tflite.py`). It is already in `ai/models/`, so the PC does not need TensorFlow. To rebuild it, use a separate Python 3.12/3.13 venv (commands in the script).

## What was built
| File | Contents |
|---|---|
| `sim/planners/features.py` | The MLP inputs. **base14** = the 14 inputs from SIMULATION_BRIEF: 3 ToF now, 3 ToF from the previous tick, carrot distance + bearing, own v, ω, nearest neighbour (from its broadcast) x, y, relative vx, vy in the robot frame. Every value is scaled to about −1…1. **ext30** (an experiment) adds the final goal distance, a 2nd neighbour, "parked" flags and 8 rays on the known map. |
| `sim/planners/policy_base.py` | `LocalSwap`: DWAMulti with only the local controller swapped out. |
| `sim/planners/mlp.py` | `MLP` (numpy network + Adam), `Int8MLP` (int8 quantization + integer inference + C header), `MLPPlanner` (planner; `teacher=True` also runs the expert and records samples; `shield=True` = safety check, see below). |
| `sim/planners/rule_based.py` | `RuleBased`: the fixed-threshold baseline (steer to carrot; front < 0.35 m slow, < 0.20 m stop and turn to the freer side; side < 0.20 m steer away; neighbour ahead < 0.6 m slow + keep right, < 0.35 m stop). |
| `sim/make_dataset.py` | M19: expert dataset → `ai/dataset/round0.npz`. |
| `sim/train_mlp.py` | M20: training, int8, export, `--dagger K`. |
| `ai/export_tflite.py` | Optional `.tflite` export (Python 3.12/3.13 + TensorFlow). |
| `sim/multi_trials.py`, `sim/run_trials.py` | New `--planner rule / mlp / mlp_int8 / mlp_shield / mlp_int8_shield`, `--model`. Results go to `experiments/m20/`. |

## M19: dataset
- 200 random multi-robot arenas (the M17 generator: 3 × 3 m, 3–5 boxes), half with 5 robots and half with 10. Arena seeds start at 100, so they never overlap the test arenas (seed 0).
- Every robot logs, every 0.1 s while driving, its features (with ToF noise and dropouts, 20 ms message delay, 1 s timeout) and the expert's (v, ω) command.
- **319,361 samples** (AIR3 target ≥ 100,000 ✅). The expert drove at 97.1 % success. v: mean 0.117 m/s (12 % are stops). A neighbour is within 2 m in 99 % of samples. The front ToF sees something < 0.5 m in 24 %.
- Every sample stores the 30 ext30 features. The first 14 columns are base14, so one dataset serves both.

## M20: training, and why plain behaviour cloning was not enough
- Network **14 → 32 → 32 → 2** (as in SIMULATION_BRIEF), ReLU, 1,602 parameters. Loss = mean squared error on (v / 0.2, ω / 2.0). Adam, batch 512, 30 epochs, learning rate halved every 10. Validation = the last 10 % of each data file (separate arenas).
- **Behaviour cloning** (expert data only): validation error is small (mean |error| v 1.1 cm/s, ω 0.069 rad/s). In closed loop, though, it reached only **74.0 %** with 5 robots, with 124 crashes. This is the classic problem of imitation learning: small errors take the robot into states the expert never visited (a bit off the path, closer to a box), and there the MLP has never seen an example.
- **DAgger** (Ross et al. 2011), 4 rounds × 100 trials: the MLP drives, the expert runs in the background on the same state and labels it, and the expert takes over with probability β = 0.5, 0.25, 0.125, 0.0625. The new data is added and the network is trained again. Final training set: 882,186 samples (+98,024 validation).
- After DAgger the offline validation error is HIGHER (v 1.9 cm/s, ω 0.125 rad/s), because the validation data now includes the hard states. Closed-loop success went from 74.0 % to **97.2 %**, though. Offline error is not a good measure of a driving policy. Closed-loop trials are.
- ext30 (with map rays, 2 neighbours) with behaviour cloning only: 74–77.5 % on 40 trials (base14: 72.5 %). That was not enough gain to give up the 14-input design from the proposal, so DAgger was done on base14 only.
- Training curves: `ai/models/mlp_policy_training_curve.png`, `ai/models/mlp_bc_training_curve.png`.

## int8 quantization (AIR2)
| | Size | v error vs expert | ω error vs expert |
|---|---|---|---|
| float MLP | 1,602 × 4 B = 6.4 KB | 1.9 cm/s | 0.125 rad/s |
| our `Int8MLP` (C header) | **1,856 bytes** | 1.9 cm/s | 0.130 rad/s |
| TFLite int8 (`mlp_policy_int8.tflite`) | **5,488 bytes** (with flatbuffer overhead) | int8 vs float: 0.13 cm/s, 0.010 rad/s | |

AIR2 (≤ 100 KB) ✅. TFLite int8 and our Int8MLP differ by 0.23 cm/s and 0.032 rad/s on average (TFLite picks its scales slightly differently).

**Inference time (AIR1, ≤ 50 ms):** one inference = 14·32 + 32·32 + 32·2 = **1,536 multiply-adds**. Even plain C on the ESP32-S3 at 240 MHz needs well under 1 ms. The real measurement on the board is M21. On the PC (Python, one robot tick, including features): expert DWA+ORCA 1.7 ms, MLP int8 0.2 ms.

## Closed-loop results (100 trials each, the same arenas as M17, seed 0)
| Robots | Local planner | Robot success | Every robot OK | Collisions (robot / box-wall) | Timeouts | Mean time |
|---|---|---|---|---|---|---|
| 5 | **Expert DWA + ORCA (M17)** | **98.0 %** | 94 % | 0 | 10 | 15.7 s |
| 5 | Rule-based baseline | 84.8 % | 57 % | 57 (15 / 42) | 19 | 12.9 s |
| 5 | MLP, behaviour cloning only | 74.0 % | 30 % | 124 (36 / 88) | 6 | 15.1 s |
| 5 | MLP float (DAgger) | 97.2 % | 90 % | 4 (2 / 2) | 10 | 18.3 s |
| 5 | **MLP int8 (DAgger)** | **97.6 %** | 92 % | 6 (0 / 6) | 6 | 19.3 s |
| 5 | **MLP int8 + safety check** | **96.2 %** | 87 % | **0** | 19 | 20.6 s |
| 10 | **Expert DWA + ORCA (M17)** | **95.9 %** | 78 % | 0 | 41 | 21.2 s |
| 10 | Rule-based baseline | 62.5 % | 6 % | 303 (122 / 181) | 72 | 16.7 s |
| 10 | MLP, behaviour cloning only | 55.5 % | 7 % | 409 (212 / 197) | 36 | 18.3 s |
| 10 | MLP float (DAgger) | 91.5 % | 64 % | 12 (3 / 9) | 73 | 24.1 s |
| 10 | **MLP int8 (DAgger)** | **90.2 %** | 52 % | 21 (2 / 19) | 77 | 26.1 s |
| 10 | **MLP int8 + safety check** | **86.9 %** | 50 % | **0** | 131 | 27.9 s |

The expert rows were run again with the changed `multi_trials.py`: the CSVs are byte-for-byte identical to M17, so the new code did not change the expert.

Commands: `python run_trials.py --robots 5 --planner <name> --workers 4` (names: `dwa_multi`, `rule`, `mlp`, `mlp_int8`, `mlp_int8_shield`; behaviour cloning: `--planner mlp --model ..\ai\models\mlp_bc.npz`). CSV: `experiments/m20/`.

### Safety check (`--planner mlp_int8_shield`)
The MLP has never "seen" the boxes: base14 contains only the 3 ToF rays, so its rare crashes are mostly box corners in the blind spots between the rays. The safety check imagines the MLP's command for 2 s, exactly like one DWA arc, and tests it against the known map and the neighbours' broadcast paths. If the arc is not safe, it tries 8 nearby commands (slower, turning more) and takes the first safe one. That is 9 arcs instead of DWA's 147, with no scoring: the MLP still decides where to go. Result: **0 collisions** in 1,500 robot runs, at the cost of more timeouts (robots wait more). For the real robot this is the recommended setting: a timeout is a failed trial, a crash can break the robot.

**Update (M20b, 2026-12-10):** the shield now hands an unsafe tick to the full DWA expert instead of trying 8 fixed commands. 5 robots 99.6 %, 10 robots 94.7 %, still 0 collisions. See [M20b](M20b_shield_dwa_fallback_test.md). The old shield is `--planner mlp_int8_shield_arcs` and gives the numbers in the table above.

## Analysis
1. **The MLP learned the expert's behaviour.** With 5 robots the int8 MLP is within 0.4 % of the expert (97.6 % vs 98.0 %, ±1 % noise) and far above the rule-based baseline (84.8 %).
2. **DAgger is what made it work:** 74.0 % → 97.2 % with 5 robots, 55.5 % → 91.5 % with 10. Behaviour cloning alone is even worse than the simple rules.
3. **int8 costs nothing measurable** (97.6 % vs 97.2 % float with 5 robots; 90.2 % vs 91.5 % with 10, both within noise).
4. **10 robots in 3 × 3 m is where the MLP is weaker** (90.2 % vs 95.9 %). It sees only the NEAREST neighbour, while the expert considers all of them. In a crowd, a second robot right behind the first one is invisible to the MLP. Most failures are timeouts in jams. Possible next steps (not needed for the pass criteria): a 2nd neighbour slot (ext30), more DAgger rounds with 10 robots only, or a larger network.
5. **Speed:** the MLP is slower to the goal (19 s vs 16 s with 5 robots). It is more careful near other robots (it slows down earlier than the expert).

## Unit tests
`python -m unittest` in `sim/`: **194 tests, all OK** (22 new in `test_mlp.py`: feature scaling and robot frame, nearest neighbour first, message age, map rays, gradient check against finite differences, training learns a known function, save/load, int8 zero point, int8 close to float, int8 ≤ 100 KB, C header layout, teacher without a model drives exactly like the expert, samples recorded, MLP output clipped + slows at the goal, rule baseline stops / keeps right / reaches the goal, collect → train → drive pipeline).

## Requirement check
| Req. | Status |
|---|---|
| M19 / AIR3: ≥ 100,000 expert samples with sensor noise | ✅ 319,361 (+ 661,000 DAgger) |
| M20: MLP 14 → 32 → 32 → 2, train/val error reported | ✅ |
| AIR2: model ≤ 100 KB | ✅ 1.8 KB (C header), 5.5 KB (.tflite) |
| M20: runs in the simulator, compared with DWA + baseline | ✅ table above |
| AIR1: ≤ 50 ms inference | ⏳ measured on the ESP32 in M21 (1,536 multiply-adds, expected < 1 ms) |
