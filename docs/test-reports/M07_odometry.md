# M07 — IMU heading + wheel odometry

**Date:** 2026-12-12 · **Result:** ✅ PASS

## Setup
- IMU board GY-521, chip WHO_AM_I = 0x70 (MPU6500-compatible), I2C address 0x68.
- Wiring as found by an automatic I2C pin search: **SDA = GPIO 9, SCL = GPIO 8** (SDA/SCL were swapped vs. plan; fixed in software, `docs/pinmap.md` updated).
- Gyro ±500 °/s, DLPF ≈ 44 Hz, 3 s bias calibration at start, dead-band 0.3 °/s, 50 Hz integration.
- Odometry: encoder distance (20 ticks/rev, 65 mm wheel) + gyro heading.

## Part A — heading (robot turned by hand on a table)
| Step | Expected | Measured | |
|---|---|---|---|
| 90° left | +90° | +93 … +96° (short hold) | ✅ |
| back to start | 0° | +2.2° | ✅ |
| 360° left | +360° | 2.2° → 366.9° = **364.7°** (1.3 % error) | ✅ (< 10°) |
| still for > 1 min | no drift | stayed at 366.9° | ✅ |

Turning left increases heading → `GYRO_SIGN = +1` is correct.

## Part B — 1 m straight drive on the floor
- Command: 0.15 m/s, heading-hold (K = 0.4), stop when odometry = 1.00 m. Motors on 5 V adapter, ESP32 on laptop USB.
- **Real distance (tape): 39 in ≈ 0.99 m → odometry error ≈ 1 %** (pass criterion < 8 cm).
- Path: nearly straight, slight curve (exact sideways offset not measured).
- Encoder scale kept at 20 ticks/rev (correction factor 0.99 is within measurement accuracy).

## Notes
- The serial log of Part B was lost (board restarted after the run, scroll-back overwritten). Next firmware: print the result repeatedly and log less often.
