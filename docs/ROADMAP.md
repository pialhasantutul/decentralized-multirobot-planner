# Decentralized Autonomous Multi-Robot Path Planning — Master Roadmap

> ১টি physical robot (ESP32-S3 N16R8, **camera ছাড়া**) + N টি simulated robot · বাজেট ≤ ৳৬,০০০ · Modular, research-oriented
> Last updated: 2026-12-06 (v3: camera বাদ, ৭ দিনের plan, Pial একা কাজ করছে)
> Master copy: Claude project "Path planning robot" → `claude/ROADMAP.md`

---

## 🚨 v4 (2026-12-13): Final presentation মঙ্গলবার 15 Dec — শেষ ২.৫ দিনের plan

**Status (13 Dec 00:30):** M00, M01, M06, M07 ✅ · M03/M04/M05 🟡 (Cell 2 = 2.5 V, VM wiring drop) · M08 ToF next · Simulation/AI = sim chat।

| কখন | কাজ | Fallback |
|---|---|---|
| রবি (13) | M08 3× ToF + safety stop → on-robot go-to-goal (odometry) + obstacle avoidance (rule-based baseline, তারপর DWA-lite) | DWA না হলে rule-based দিয়েই demo |
| রবি রাত | Power for demo: power bank (VM) বা Cell 2 ঠিক করে battery | 5 V adapter + লম্বা তার |
| সোম (14) | MLP (sim chat থেকে) ESP32-এ deploy; trials: static obstacle ×10, moving obstacle ×10, AI vs baseline; demo video | AI শুধু simulation-এ দেখানো, robot-এ DWA/rule |
| সোম রাত | Slides + report (results, video, proposal-এর পরিবর্তন: camera বাদ, ১ physical robot) | — |
| মঙ্গল (15) | Rehearsal + presentation | — |

Mixed-reality (M18) আর camera বাদ। Must-have: robot goal-এ যায় + বাধা এড়ায় (video), sim-এ multi-robot + MLP, results table।

---

## ⚡ v3 (2026-12-06): Camera বাদ, হাতে ৭ দিন — এটাই এখনকার চালু plan

**সিদ্ধান্ত:** Camera (OV2640) কেনা হয়নি। পুরো project camera ছাড়া হবে। সব শেষ হওয়ার পর সময় থাকলে camera (ArUco) optional extension হিসেবে যোগ হবে। Teammate Hashemi অসুস্থ, তাই Pial একাই কাজ করছে।

**যা বাদ/বদলাল:** M02 (Camera), M14–M15 (ArUco) বাদ। Pose = encoder + gyro odometry only, প্রতিটা run marked start position থেকে reset। Camera-র GPIO এখন free। Proposal-এর FR10, NFR5-এর camera অংশ, Table 1-এর camera লাইন আর Figure 1-এর "corrected by ArUco" পরে update করতে হবে।

**দুটো chat:** Hardware/firmware = মূল chat। Simulation/planning/AI = আলাদা simulation chat (`docs/SIMULATION_BRIEF.md`)।

**Status:** M00 ✅ (Git 2.56.1, PlatformIO Core 6.2.0, Python 3.15.2) · M01 ✅ (YD-ESP32-S3, 16 MB flash, 8 MB PSRAM, WiFi OK)। Repo: github.com/pialhasantutul/decentralized-multirobot-planner (local: `E:\SE-331 Project\decentralized-multirobot-planner`)।

**Hardware অবস্থা:** Battery 3S (3× 18650 2500 mAh, 11.1–12.6 V) → motor PWM firmware-এ ≈45%-এ cap। কেনা বাকি: 3S BMS, 2× LM393 IR slot speed-sensor module, heat-shrink। Capacitor 470 µF 25 V আছে। Multimeter, soldering iron আছে।

### ৭ দিনের plan (Pial একা)

| দিন | কাজ |
|-----|-----|
| 1 | Board test ✅, LM2596 = 5.0 V, motor + TB6612 · (sim chat: M10 simulator) |
| 2 | Encoder, wheel PID, IMU odometry, 3× ToF, safety stop · (sim: A* + DWA) |
| 3 | Robot-এ goal-এ যাওয়া (DWA) + rule-based baseline · (sim: moving obstacle + ORCA) |
| 4 | (sim) dataset + MLP training |
| 5 | MLP ESP32-এ deploy; সময় থাকলে real + virtual robot UDP |
| 6 | Experiments: physical 10–15 trial/scenario, sim 100 trial |
| 7 | Report, video, demo |

Rule: প্রতিটা module test pass না করলে পরেরটায় যাব না।

---

## Architecture (camera অংশ বাদে)

- **Firmware dual-core FreeRTOS:** Core 1 (50 Hz) = encoder + gyro odometry, 3× ToF, planner (A* → DWA/MLP → ORCA), safety layer, wheel PID, TB6612। Core 0 = WiFi/UDP comm (10 Hz, 1 s timeout), logger।
- **Mixed-reality multi-robot:** Laptop-এর Python simulator-এ virtual robot 2…N, প্রতিটা নিজের planner চালায়; real robot UDP-তে state broadcast করে। Laptop কোনো command দেয় না → decentralized।
- **Algorithms:** A* (10 cm grid) global; DWA + obstacle velocity prediction local; baseline = fixed-threshold rule; ORCA multi-robot; MLP imitation learning, int8, TFLite Micro + ESP-NN।
- **Board pins (YD-ESP32-S3):** এড়িয়ে চলো 0, 45, 46 (strapping), 19/20 (USB), 35–37 (octal PSRAM), 48 (on-board RGB LED)। Final pin map M04-এ ঠিক হবে।

## Module list — pass criteria

| Module | Pass criteria |
|--------|---------------|
| M00 Dev env + GitHub | ✅ |
| M01 ESP32-S3 board test | ✅ |
| M03 Power | LM2596 = 5.0 V; load-এ brownout reset নেই |
| M04 Motors | দুই চাকা ঠিক দিকে |
| M05 Encoders | ১ চক্কর = 20 tick (±1) |
| M06 Wheel PID | Target ±10% |
| M07 IMU + Odometry | ১ m-এ error < 8 cm, 360°-এ < 10° |
| M08 3× ToF | ৩টা address, ±3 cm |
| M09 Safety + Logger | FR7, FR9 |
| M10–M13, M16–M17, M19–M20 | Simulation chat (SIMULATION_BRIEF.md) |
| M18 Mixed-reality | Optional |
| M21 Deploy MLP | ≤ 50 ms inference (AIR1) |
| M22 Experiments | AIR4–AIR7 |
| M23 Report/demo | — |

## Risks

| Risk | Mitigation |
|------|-----------|
| WiFi/motor-এ brownout | LM2596 3 A, 470 µF, মোটা ছোট তার |
| LM393 কম resolution, direction বোঝে না | Direction command থেকে, gyro fusion, ছোট run + start reset |
| ৩টা ToF-এর একই address | XSHUT sequencing |
| 3S battery-তে TT motor overvoltage | PWM ≈45% cap |
| ৭ দিনে সময় কম | MLP দেরি হলে DWA vs baseline দিয়ে result |
