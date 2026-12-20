# Decentralized Autonomous Multi-Robot Path Planning

Low-cost (≤ BDT 6,000) decentralized multi-robot navigation:
one physical ESP32-S3 robot + simulated robots, no central controller.
Each robot runs its own planner (A* + DWA/ORCA, or a 1.8 KB int8 neural network with a safety shield).

- **Course:** SE-331 (final presentation 15 Dec 2026)
- **Team:** Pial Hasan (AI/software), Md. Sibgatullah Hashemi (hardware)
- **Status:** see [PROGRESS.md](PROGRESS.md)

## Versions
| Version | Git | What it is |
|---|---|---|
| **Robot v1** | tag `robot-v1.0`, branch `robot-v1` | First complete robot, firmware **v3.11-route**: goal and drawn-route missions, obstacle avoidance, auto return home, web dashboard, OTA updates, brain bridge. [Release notes](docs/RELEASE_v1.md) |
| Robot v2 | `main` | Work in progress |

## Folder structure
| Folder | Contents |
|---|---|
| `firmware/` | PlatformIO projects for the ESP32-S3 (C++); the robot firmware is `firmware/m08_tof` (env `ota` = upload over WiFi) |
| `tools/` | Brain bridge, robot finder, OTA upload, dashboard tests |
| `brain/` | Bridge files; `brain/runs/` keeps the CSV log of every real run |
| `sim/` | Python simulator, planners, 3D demos |
| `ai/` | Dataset, training, quantization |
| `experiments/` | Trial logs (CSV), analysis, plots |
| `docs/` | Architecture, test reports, figures, media; `docs/v1-submission/` = final course documents and slides |
| `hardware/` | Wiring diagrams, photos |
| `vision/` | ArUco markers (dropped in v1, no camera) |
