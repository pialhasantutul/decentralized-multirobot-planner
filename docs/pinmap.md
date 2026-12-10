# Pin map — YD-ESP32-S3 (ESP32-S3-N16R8), no camera

| Function | GPIO | Notes |
|---|---|---|
| TB6612 PWMA / AIN1 / AIN2 (left motor) | 4 / 5 / 6 | |
| TB6612 PWMB / BIN1 / BIN2 (right motor) | 7 / 15 / 16 | |
| TB6612 STBY | 17 | HIGH = driver enabled |
| I2C SDA / SCL (3× VL53L0X + MPU6050) | 8 / 9 | ESP32-S3 default I2C pins |
| Encoder left / right (LM393 D0) | 10 / 11 | M05 |
| VL53L0X XSHUT left / front | 12 / 13 | M08 (third sensor keeps 0x29) |
| Spare | 1, 2, 14, 18, 21, 38–42, 47 | |

**Do not use:** 0, 3, 45, 46 (strapping) · 19, 20 (USB) · 35, 36, 37 (octal PSRAM) · 43, 44 (UART0 / Serial) · 48 (on-board RGB LED)

**Power:** TB6612 VCC ← ESP32 3V3 · TB6612 VM ← motor supply (+) with 470 µF 25 V capacitor across VM–GND · all GNDs common.
