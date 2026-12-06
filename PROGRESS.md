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
