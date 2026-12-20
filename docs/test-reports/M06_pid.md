# M06 — Wheel speed control (feed-forward + PI)

**Date:** 2026-12-12 · **Result:** ✅ PASS (wheels lifted, motors on 5 V adapter via jumper wires)

## Method
- Speed from encoder tick period (20 ticks/rev, 4 ms debounce), low-pass filtered, sign from command.
- Phase 1: open-loop PWM sweep → per-wheel speed table → feed-forward PWM by interpolation.
- Phase 2: PI (gains scaled by motor slope), anti-windup ±80 PWM, 150 ms kick-start from standstill, 50 Hz loop.

## Phase 1 — open-loop sweep
| PWM | 40–100 | 130 | 160 | 190 | 220 | 255 |
|---|---|---|---|---|---|---|
| Left m/s | 0 | 0.024 | 0.186 | 0.227 | 0.265 | 0.310 |
| Right m/s | 0 | 0.123 | 0.184 | 0.218 | 0.257 | 0.296 |

Motors need PWM ≈ 120–130 to start (low VM voltage + static friction).

## Phase 2 — step test (mean of last 2 s of each 4 s step)
| Target (m/s) | Left mean | Error | Right mean | Error | Result |
|---|---|---|---|---|---|
| +0.12 | +0.123 | 2 % | +0.119 | 1 % | PASS |
| +0.18 | +0.179 | 0 % | +0.180 | 0 % | PASS |
| +0.25 | +0.250 | 0 % | +0.250 | 0 % | PASS |
| −0.15 | −0.153 | 2 % | −0.150 | 0 % | PASS |
| 0 | stops in ≈ 0.5 s | | | | ✅ |

Pass criterion (target ± 10 %) met for all steps. Settling ≈ 1–1.5 s.

## Notes
- Earlier runs failed: (1) straight-line feed-forward from the start PWM overshot; replaced with table interpolation. (2) A 200 Hz PWM experiment plus placing the robot on the floor gave much lower speeds — reverted to the default PWM frequency.
- Reliable speed range lifted: ≈ 0.10–0.30 m/s. Lower speeds need a stronger motor supply (VM ≈ 2.9 V under load through jumper wires).
- Re-check on the floor in M07 (load reduces speed; feed-forward table will be re-measured).
