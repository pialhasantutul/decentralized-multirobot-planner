# Progress

| Module | Status | Date | Test report |
|--------|--------|------|-------------|
| M00 Dev env + repo | ✅ Done | 2026-12-06 | Git 2.56.1, PlatformIO Core 6.2.0, Python 3.15.2 |
| M01 ESP32-S3 board test | ✅ Done | 2026-12-06 | [M01](docs/test-reports/M01_board_test.md): 16 MB flash, 8 MB PSRAM, WiFi OK |
| M03 Power system | 🟡 Partial | 2026-12-07 | BMS wired OK; LM2596 = 5.0 V. Cell 2 at 2.5 V (needs TP4056 recovery); charger needs 5 V ≥4 A or 12.6 V 2 A |
| M04 Motors + TB6612 | 🟡 Conditional pass | 2026-12-12 | Both wheels spin forward; VM only 2.9 V under load (jumper-wire drop from 5.2 V at jack) → solder short thick wires later |
| M05 Encoders | 🟡 Conditional pass | 2026-12-12 | Both LM393 sensors count; disc = 20 slots. Hand-turn counts unstable (25–40/turn, slow-edge chatter) → use rising edge + 4 ms debounce, 20 ticks/rev; final calibration by 1 m floor drive in M06/M07 |
| M06 Wheel speed PID | ✅ Done | 2026-12-12 | [M06](docs/test-reports/M06_pid.md): FF (sweep table) + PI, all 4 targets within 2% (wheels lifted, 5 V adapter) |
| M07 IMU + odometry | ✅ Done | 2026-12-12 | [M07](docs/test-reports/M07_odometry.md): 360° hand turn → 364.7° (1.3 %), no drift; 1.00 m odometry drive → 0.99 m real (1 %), slight curve |
| ⚠️ Incident | 🔥 | 2026-12-13 | 8.2 V battery wired to TB6612 **VCC** (logic) instead of VM → 8.2 V on the 3.3 V rail; ESP32-S3 board smoked and now heats up when powered (dead). TB6612 likely dead. Sensors (MPU, 3× ToF, encoders) to be re-tested on a new board. Rule: battery goes ONLY via switch to TB6612 VM. |
| M08 Full re-test on new ESP32-S3 | ✅ Done | 2026-12-14 | 3× ToF OK (0x30/0x31/0x32, loose LEFT header fixed); MPU OK after re-seating wires (+91.8° for 90° left, −93° for 90° right, 0 drift still); motor test: each wheel fwd/back isolated, ~150 ticks/2 s each (5 V adapter on VM); TB6612 survived. Backups: `m08_tof_only.cpp.txt`, `m08b_syscheck.cpp.txt` |
| M09 Obstacle-avoidance demo | 🟡 In progress | 2026-12-14 | `firmware/m08_tof/src/main.cpp` (M09). Motor-forward drives AWAY from sensors → FWD = −1. Run 2: stopped at 24.7 cm from box ✅, heading-hold sign bug fixed (no L/R swap). Run 3: 1 obstacle, 1 turn, 2.0 m. Paused: USB/adapter cables snag → re-test on battery |
| Power for untethered demo | ⏳ | 2026-12-14 | LM2596 dead → buy new. Plan: battery + → switch → TB6612 VM and LM2596 IN+; LM2596 OUT+ (5.0 V) → ESP32 5V pin; all GND common; never battery to VCC/3V3 |
| M10 WiFi dashboard + brain | ✅ Done | 2026-12-14 | `firmware/m10_dashboard` (built from `m08_tof` folder). Live map, collisions, diagnosis+fix hints, WiFi serial console, black box, self-learning (params adapt after hits/avoids, saved in flash). Robot on home WiFi `stdio.h` 192.168.10.16, hotspot Robot-01 always on. |
| Cable-free upload (OTA) | ✅ Done | 2026-12-14 | PlatformIO env `ota` → curl POST to `/update-robot1234` (+ `-H "Expect:"`). v2.4 flashed over WiFi in 21 s, robot rebooted (reset reason: software/update). |
| Brain bridge | 🟡 Ready | 2026-12-14 | `start_brain_bridge.bat` → `tools/robot_bridge.py` writes `brain/live_state.json`, `brain/robot_log.txt`, `brain/runs/*.csv`; reads `brain/commands.txt`. |

| M09 Obstacle avoidance (final) | ✅ Done | 2026-12-15 | One box: avoided, goal reached 7 cm, 0 collisions (there and back). Goal on top of a box → `GOAL BLOCKED`, stops 19 cm before it. Two close boxes in a narrow room: no collision but goal not reached (known limit, see docs/RELEASE_v1.md) |
| Power (untethered) | ✅ Done | 2026-12-14 | New TB6612 + LM2596; battery → switch → VM and LM2596; robot runs on battery |
| Any-hotspot WiFi | ✅ Done | 2026-12-15 | `tools/robot_finder.py` finds the robot on any WiFi / phone hotspot; WiFi sleep off (v3.6); OTA uses the found address (`tools/ota_upload.py`) |
| Goal, route and Home | ✅ Done | 2026-12-15 | v3.4–v3.11: `mission x y`, route drawn on the dashboard map, auto return home + face start direction, manual arrows. Goal 6–7 cm, Home 7 cm |
| **Robot v1 release** | 🏁 | 2026-12-20 | Tag `robot-v1.0`, branch `robot-v1`, firmware **v3.11-route**. Notes: [docs/RELEASE_v1.md](docs/RELEASE_v1.md) |
