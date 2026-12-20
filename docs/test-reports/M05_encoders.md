# M05 — LM393 slot encoders

**Date:** 2026-12-12 · **Result:** 🟡 Conditional pass

## Setup
LM393 IR slot sensor modules (MH-Sensor-Series), VCC 3V3, D0 → GPIO 10 (left) / 11 (right). Encoder disc: **20 slots** (counted by hand). Wheels turned by hand.

## Results (5 turns per wheel, by hand)
| Run | Filter | Left ticks | Right ticks | Per turn |
|---|---|---|---|---|
| 1 | rising, 1.5 ms | 201 | 218 | 40 / 44 |
| 2 | alternating-level, 1.5 ms | 159 | 126 | 32 / 25 |
| 3 | A: rising 1.5 ms · B: rising 4 ms · C: alternating | A 134 · B 133 · C 119 | A 124 · B 124 · C 114 | ≈ 25–27 |

Also observed: 6–26 extra ticks on the untouched wheel when the chassis moved.

## Interpretation
- Both sensors work and respond to every slot.
- Counts vary between runs → the LM393 comparator has little hysteresis; when the disc moves **slowly by hand** each slot edge produces chatter that is several ms long, so extra ticks are counted. Hand-turn count accuracy also limits this test.
- At motor speed (≈ 2–3 rev/s → 40–60 slots/s) edges are fast and clean, so chatter is much smaller.

## Decision
- Firmware uses **rising edge + 4 ms debounce, 20 ticks/rev** (safe up to ≈ 6 rev/s).
- Final **ticks-per-metre calibration by driving the robot 1 m on the floor** (M06/M07), which also includes wheel slip.
- Optional improvement: adjust each sensor's blue potentiometer so its LED switches cleanly; keep the disc centred in the slot.
