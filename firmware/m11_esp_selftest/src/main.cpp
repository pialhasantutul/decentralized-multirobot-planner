// M11: ESP32-S3 SELF-TEST (board alone on USB, nothing else connected)
//  1. chip / flash / PSRAM info
//  2. internal chip temperature every second (is the chip overheating?)
//  3. GPIO test: each robot pin is driven HIGH then LOW and read back.
//     A pin that cannot follow (stuck LOW/HIGH) is damaged or shorted.
//  4. WiFi radio test (scan)
#include <Arduino.h>
#include <WiFi.h>
#include "driver/gpio.h"

const int PINS[] = {4, 5, 6, 7, 15, 16, 17, 10, 11, 8, 9, 12, 13};
const char *NAMES[] = {"PWMA", "AIN1", "AIN2", "PWMB", "BIN1", "BIN2", "STBY", "ENC_L", "ENC_R", "SCL", "SDA", "XSHUT_L", "XSHUT_F"};
const int N = sizeof(PINS) / sizeof(PINS[0]);

int gpioTest() {
  int bad = 0;
  Serial.println("\n--- GPIO test (drive HIGH/LOW and read back) ---");
  for (int i = 0; i < N; i++) {
    gpio_num_t p = (gpio_num_t)PINS[i];
    gpio_reset_pin(p);
    gpio_set_direction(p, GPIO_MODE_INPUT_OUTPUT);
    gpio_set_level(p, 1); delay(5); int h = gpio_get_level(p);
    gpio_set_level(p, 0); delay(5); int l = gpio_get_level(p);
    gpio_set_direction(p, GPIO_MODE_INPUT);
    gpio_pulldown_en(p); delay(5); int pd = gpio_get_level(p);
    gpio_pulldown_dis(p); gpio_pullup_en(p); delay(5); int pu = gpio_get_level(p); gpio_pullup_dis(p);
    bool ok = h == 1 && l == 0 && pd == 0 && pu == 1;
    if (!ok) bad++;
    Serial.printf("  GPIO %2d %-8s  out HIGH->%d  out LOW->%d  pull-down->%d  pull-up->%d   %s\n",
                  PINS[i], NAMES[i], h, l, pd, pu, ok ? "OK" : "<< DAMAGED / SHORTED");
  }
  Serial.printf("GPIO result: %d of %d pins OK\n", N - bad, N);
  return bad;
}

void setup() {
  Serial.begin(115200);
  delay(3000);
  Serial.println("\n===== M11 ESP32-S3 SELF-TEST =====");
  Serial.printf("Chip: %s rev %d, %d cores, %d MHz\n", ESP.getChipModel(), ESP.getChipRevision(), ESP.getChipCores(), ESP.getCpuFreqMHz());
  Serial.printf("Flash: %u MB   PSRAM: %u KB (free %u KB)   Heap free: %u KB\n",
                ESP.getFlashChipSize() / (1024 * 1024), ESP.getPsramSize() / 1024, ESP.getFreePsram() / 1024, ESP.getFreeHeap() / 1024);
  Serial.printf("Chip temperature now: %.1f C\n", temperatureRead());
  gpioTest();
  Serial.println("\n--- WiFi radio test ---");
  WiFi.mode(WIFI_STA);
  int n = WiFi.scanNetworks();
  Serial.printf("WiFi scan: %d networks found%s\n", n, n > 0 ? " -> radio OK" : " -> radio problem?");
  for (int i = 0; i < n && i < 5; i++) Serial.printf("   %-24s %d dBm\n", WiFi.SSID(i).c_str(), WiFi.RSSI(i));
  WiFi.mode(WIFI_OFF);
  Serial.println("\n--- temperature every 2 s (normal idle: about 35-55 C). Unplug if it keeps rising above 70 C ---");
}

void loop() {
  static float first = -1;
  float t = temperatureRead();
  if (first < 0) first = t;
  Serial.printf("[%5lu s] chip temperature %.1f C  (change since start %+.1f C)%s\n", millis() / 1000, t, t - first,
                t > 70 ? "   << TOO HOT - UNPLUG" : "");
  rgbLedWrite(48, t > 70 ? 60 : 0, t > 70 ? 0 : 40, 0);
  delay(2000);
}
