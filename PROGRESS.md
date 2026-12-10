# Progress

| Module | Status | Date | Test report |
|--------|--------|------|-------------|
| M00 Dev env + repo | ✅ Done | 2026-12-06 | Git 2.56.1, PlatformIO Core 6.2.0, Python 3.15.2 |
| M01 ESP32-S3 board test | ✅ Done | 2026-12-06 | [M01](docs/test-reports/M01_board_test.md): 16 MB flash, 8 MB PSRAM, WiFi OK |
| M03 Power system (LM2596 → 5.0 V) | ⏳ Next | | |
| M10 2D simulator (diff-drive, ToF, live view) | ✅ Done | 2026-12-06 | [M10](docs/test-reports/M10_simulator_test.md): 62 unit tests pass, keyboard + scripted drive, crash detected |
| M11 A* + pure pursuit | ✅ Done | 2026-12-06 | [M11](docs/test-reports/M11_astar_pure_pursuit_test.md): 100/100 random trips reach goal ≤ 20 cm (mean 4.5 cm), 0 collisions, 93 tests pass |
| M12 DWA local planner | ✅ Done | 2026-12-06 | [M12](docs/test-reports/M12_dwa_test.md): 88/100 random arenas with unknown boxes (≥ 80 %), 1 collision, 117 tests pass |
| M13 Moving-obstacle prediction | ⚠️ Target not met | 2026-12-06 | [M13](docs/test-reports/M13_moving_obstacles_test.md): 1 moving obstacle 66 % over 200 runs (target 70 %, plain DWA 64 %); 2–3 moving 53 %; cause: 3-ray blind spots, analysed; 132 tests pass |
| M16 Robot-to-robot comm (10 Hz broadcast, 1 s timeout) | ✅ Done | 2026-12-06 | `comm.py`: in-process bus + UDP, 148 tests pass |
| M17 Multi-robot planning (DWA + ORCA + safety layer) | ✅ Done | 2026-12-09 | [M17](docs/test-reports/M17_multi_robot_test.md): 100 trials each, 0 collisions: 10 robots in 3×3 m 95.9 % (seed 1: 95.6 %; robots ignoring messages: 68 %), 5 robots 98.0 % (ignoring messages: 84 %), 10 robots in 4×4 m 99.5 %, 20 % packet loss 98.2 %; 172 tests pass |
| M19 Expert dataset (DWA+ORCA, sensor noise) | ✅ Done | 2026-12-09 | [M19–M20](docs/test-reports/M19_M20_mlp_test.md): 319,361 samples from 200 multi-robot trials (+ 660,849 from 4 DAgger rounds) |
| M20 MLP imitation learning + int8 | ✅ Done | 2026-12-09 | [M19–M20](docs/test-reports/M19_M20_mlp_test.md): 14→32→32→2, int8 1.8 KB (.tflite 5.5 KB); 100 trials: 5 robots int8 MLP 97.6 % (expert 98.0 %, rule baseline 84.8 %), 10 robots 90.2 % (expert 95.9 %, baseline 62.5 %); with 9-arc safety check 0 collisions (96.2 % / 86.9 %); 194 tests pass |
| M20b Safety shield with DWA fallback | ✅ Done | 2026-12-10 | [M20b](docs/test-reports/M20b_shield_dwa_fallback_test.md): unsafe MLP tick → DWA expert decides (≈5 % of ticks); 0 collisions; 5 robots 96.2 % → 99.6 % (timeouts 19 → 2), 10 robots 86.9 % → 94.7 % (expert 95.9 %); 198 tests pass |
