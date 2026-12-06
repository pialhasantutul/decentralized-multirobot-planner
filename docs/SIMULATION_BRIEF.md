# Simulation Track — Handoff Brief (for the dedicated simulation chat)

> Created 2026-12-06. Hardware work continues in the original chat; **this brief is for the chat that does ONLY the Python simulation / planning / AI work.** Read `docs/ROADMAP.md` (v3 section) too. (Master copies of both files live in the Claude project "Path planning robot" as `claude/SIMULATION_BRIEF.md` and `claude/ROADMAP.md`.)

## 0. Important note on the simulator design
The robot in the simulator must move **continuously** (x, y in metres, heading θ in radians) with **differential-drive kinematics**, exactly like the real robot. A grid/occupancy map is fine and useful, but **only as the map for A\* path planning (10 cm cells)** — not as the way the robot moves. A grid-world built first can be kept as the A\* map module.

## 1. Who / how to teach
- Student: **Pial Hasan**, BSc SE final year (Robotics & Embedded). Working **alone** (teammate Hashemi ill). Beginner-level explanations wanted.
- Language: **Bangla** explanations, code/comments in English.
- Rules: step-by-step, What / Why / How for each step; **one module at a time, do not move on until it is tested and passes**; after each step tell him exactly what to run and what output to expect, then wait for his result.
- Claude writes the code; Pial runs it and reports output. If the session is linked to his PC (Claude desktop app), files can be written directly into the repo folder (E:\ drive access must be requested again in a new chat).

## 2. Environment (verified 2026-12-06)
- Windows, PowerShell. Git 2.56.1, VS Code + PlatformIO (Core 6.2.0), **Python 3.15.2**.
- ⚠️ Python 3.15 is very new: if numpy / matplotlib / torch / tensorflow wheels fail to install, install **Python 3.12** side-by-side and use `py -3.12 -m venv .venv`.
- Repo: https://github.com/pialhasantutul/decentralized-multirobot-planner — local `E:\SE-331 Project\decentralized-multirobot-planner`. Sim code goes in `sim/`, AI in `ai/`, results in `experiments/`. Update `PROGRESS.md` and add a test report in `docs/test-reports/` after each module; commit + tag (`m10-done` …).

## 3. Deadline and scope
- **~7 days total from 2026-12-06.** Simulation track must be done in ~2–3 days so the AI model can be deployed on the robot by day 5.
- **No camera** in the project (ArUco/vision dropped). Pose = encoder + gyro odometry on the real robot.
- One physical robot + simulated robots. No central controller: each simulated robot runs its own planner and only exchanges state messages.

## 4. Robot model (must match the physical robot)
| Parameter | Value |
|---|---|
| Drive | Differential drive, 2× TT gear motor, 65 mm wheels (r = 0.0325 m) |
| Track width | ≈ 0.13 m (to be measured on the real chassis; keep configurable) |
| Robot radius (for collision) | ≈ 0.10 m |
| Max linear speed | 0.25 m/s (NFR1) |
| Max angular speed | ≈ 2.0 rad/s (configurable) |
| Accel limits | ≈ 0.5 m/s², 3 rad/s² (configurable) |
| Distance sensors | 3× VL53L0X: front (0°), left (+45°), right (−45°) — angles configurable; range 0.03–1.2 m, Gaussian noise σ ≈ 1.5 cm + occasional dropouts |
| Rates | Planner 10 Hz, control/odometry 50 Hz |
| Safety rule | Stop if any distance < 0.10 m (FR7); halve max speed if no neighbour message for 1 s (FR8) |

## 5. Environment
- Arena **3 m × 3 m** with walls; static box obstacles (cardboard, ~0.2–0.4 m); **one moving obstacle ≤ 0.2 m/s**.
- Goal reached = within **0.20 m** (FR5). Contact = robot circle overlaps obstacle / other robot.

## 6. Modules to build (in order) and pass criteria
| Module | Deliverable | Pass |
|---|---|---|
| M10 | 2D simulator: diff-drive kinematics, walls/boxes/moving obstacle, ToF ray-cast with noise, matplotlib live view + CSV log | Robot drives with keyboard/scripted commands; rays look right |
| M11 | A* on 10 cm grid + pure-pursuit path following | Reaches goal ≤ 20 cm in empty/static map |
| M12 | DWA local planner (expert) | ≥ 80% of 100 static-obstacle runs succeed (AIR4 in sim) |
| M13 | Moving-obstacle prediction in DWA | ≥ 70% of 100 runs with moving obstacle (AIR6 in sim) |
| M16 | State message format + UDP-ready comm interface (in-process for now) | Messages ≥ 5 Hz, 1 s timeout works |
| M17 | ORCA for 2–4 robots, each robot runs its own planner | ≥ 80% of 100 runs, 4 robots swapping positions (AIR5 sim) |
| baseline | Rule-based fixed-threshold avoidance | Results table vs DWA |
| M19 | Expert dataset from DWA+ORCA with sensor noise | ≥ 100,000 samples (AIR3) |
| M20 | MLP 14→32→32→2, imitation learning, int8 quantization (TFLite) | Train/val error reported; model ≤ 100 KB (AIR2); runs in the simulator and is compared with DWA + baseline |

**MLP inputs (14):** 3 current distances, 3 previous-cycle distances, goal distance, goal bearing, current v, current ω, nearest neighbour relative x, y, vx, vy (zeros when no neighbour). **Outputs (2):** v, ω commands. Normalize inputs; same preprocessing must be reproducible in C++ on the ESP32-S3 (TFLite Micro + ESP-NN, ≤ 50 ms per inference — AIR1).

**State message (per robot, 10 Hz):** `id, t, x, y, theta, v, omega, goal_x, goal_y` — keep it a small dataclass/JSON so the same format can be sent over UDP to the real robot later (mixed-reality step M18, optional if time).

## 7. Design principles
- Modular: `sim/` packages such as `world.py`, `robot.py`, `sensors.py`, `planners/astar.py`, `planners/dwa.py`, `planners/orca.py`, `planners/rule_based.py`, `planners/mlp.py`, `comm.py`, `run_trials.py`. Every planner has the same interface: `plan(observation) -> (v, omega)` using only what the real robot could know (own odometry, 3 distances, goal, neighbour messages).
- Reproducible: random seeds, config files, CSV logs per run, batch trial runner producing a results table and plots in `experiments/`.
- Simple dependencies: numpy, matplotlib, pandas; torch or tensorflow only for M20.

## 8. Status at handoff
- M00 ✅, M01 ✅ (board: YD-ESP32-S3, ESP32-S3-N16R8, 16 MB flash, 8 MB PSRAM, WiFi OK).
- Hardware pending: 3S BMS and 2× LM393 IR slot speed-sensor modules being bought; battery is 3S (11.1–12.6 V) → motor PWM will be capped ≈ 45% in firmware.
- Simulation: M10 started in the simulation chat (grid_world.py + tests) — keep it as the A\* map, then build the continuous diff-drive simulator.
