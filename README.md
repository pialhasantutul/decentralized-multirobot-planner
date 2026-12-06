# Decentralized Autonomous Multi-Robot Path Planning

Low-cost (≤ BDT 6,000) decentralized multi-robot navigation:
1 physical ESP32-S3 N16R8 CAM robot + simulated robots, no central controller.

- **Course:** SE-331
- **Team:** Pial Hasan (AI/software), Md. Sibgatullah Hashemi (hardware)
- **Status:** see [PROGRESS.md](PROGRESS.md)

## Folder structure
| Folder | Contents |
|---|---|
| `docs/` | Architecture, BOM, pin map, test reports |
| `hardware/` | Wiring diagrams, photos |
| `firmware/` | PlatformIO project for the ESP32-S3 (C++) |
| `sim/` | Python simulator and planning algorithms |
| `vision/` | ArUco markers, camera calibration |
| `ai/` | Dataset, training, quantization |
| `experiments/` | Trial logs (CSV), analysis, plots |
