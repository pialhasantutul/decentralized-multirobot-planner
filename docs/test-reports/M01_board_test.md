# M01 — ESP32-S3 Board Test

**Date:** 2026-12-06 · **Tester:** Pial Hasan · **Result:** ✅ PASS

## Setup
- Board: YD-ESP32-S3 (back label "YD-ESP32-23 2022-V1.3"), module ESP32-S3-N16R8
- Connection: USB-C "COM" port (CH343 USB-UART) → laptop, appeared as COM6
- Firmware: `firmware/m01_hello` (PlatformIO, Arduino framework, `qio_opi` memory type)
- No external wiring, no battery

## Results
| Check | Expected | Measured | Pass |
|---|---|---|---|
| Chip | ESP32-S3, 2 cores, 240 MHz | ESP32-S3 rev 2, 2 cores, 240 MHz | ✅ |
| Flash | 16 MB | 16,777,216 bytes (16.0 MB) | ✅ |
| PSRAM | ≈ 8 MB | 8,388,608 bytes (8.00 MB) | ✅ |
| PSRAM 1 MB write/read | PASS | PASS | ✅ |
| Free heap | > 200 KB | 319,716 bytes | ✅ |
| WiFi scan | ≥ 1 network | 28 networks, strongest −46 dBm | ✅ |
| Boot / run loop | Counter increments | `alive 1, 2, 3, 4…` | ✅ |

## Notes
- WiFi MAC printed as 00:00:00:00:00:00 because it was read before the WiFi driver started. Fixed in code (printed after `WiFi.mode(WIFI_STA)`); not a hardware fault.
- GPIO 35, 36, 37 are used by the octal PSRAM and must not be wired.
