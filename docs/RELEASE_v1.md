# Robot v1 — release notes

**Date:** 20 Dec 2026 · **Git:** tag `robot-v1.0`, branch `robot-v1` · **Firmware:** v3.11-route

The first complete robot of the SE-331 project, as shown at the final presentation on 15 Dec 2026.

## Hardware
- YD-ESP32-S3 N16R8, TB6612FNG motor driver, 2 × TT gear motors (65 mm wheels) with LM393 slot encoders (left GPIO 10, right GPIO 18)
- 3 × VL53L0X distance sensors (left / front / right, I2C 0x30 / 0x31 / 0x32), MPU6050 gyro (0x68)
- 2S Li-ion → switch → TB6612 VM and LM2596 (5.0 V → ESP32), 5 V fan
- Motor direction: `set fwd -1` (forward = away from the sensors), turn speed 0.08

## Firmware (`firmware/m08_tof`, same file in `firmware/m10_dashboard`)
- Odometry from encoders + gyro; gyro calibration retries if the robot moves (v3.5)
- Missions: `mission` (drive with obstacle avoidance), `mission x y` (go to goal), `route x1 y1 x2 y2 …` (up to 40 points), `home`
- Obstacle avoidance: front stop at 250 mm, corner rule at 140 mm, side kept until the obstacle is passed, same side for nearby obstacles, never more than 100° away from the goal
- Goal blocked / not reachable detection instead of circling; auto return home after a goal or route, then turns to face the start direction (`autohome on/off`, saved)
- Web dashboard on the robot: live map with route planner (click points or draw a path), manual arrow control, STOP, mission result, sensors, wheels, diagnosis with fix hints, serial console, WiFi setup (up to 5 networks + always-on hotspot `Robot-01`)
- OTA update over WiFi; self-learning of speed and distances (off for the demo); black box of the previous run

## Tools
- `start_brain_bridge.bat` → `tools/robot_bridge.py`: finds the robot on any WiFi or phone hotspot (`tools/robot_finder.py`), logs every run to `brain/runs/*.csv`, sends commands from `brain/commands.txt`
- `tools/ota_upload.py`: used by PlatformIO env `ota`

## Measured on the floor (15 Dec 2026)
| Test | Result |
|---|---|
| Straight 1.5 m to a goal | stopped 6–7 cm from the goal, straight |
| Return home | 7 cm from the start, facing the start direction |
| One box in the path | avoided, goal 7 cm, 0 collisions (there and back) |
| Box on the goal | `GOAL BLOCKED`, stopped 19 cm before it |
| Drawn route ending at an obstacle | reported, returned home 7 cm from the start |
| Two close boxes in a narrow room | no collision, but goal not reached |

## Known limits (input for v2)
- Purely reactive avoidance with 3 forward sensors: a slalom between two close boxes in a narrow space can fail
- Position from odometry only: drift grows with distance and turns (no camera / marker correction)
- Blind spots at the sides and rear; dark or shiny objects are seen late
- Phone hotspot must be 2.4 GHz and WPA2 for the ESP32
