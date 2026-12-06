// M01: ESP32-S3 board test
// Checks: chip info, 16 MB flash, 8 MB PSRAM, WiFi scan, RGB LED (GPIO48).
// Upload through the "COM" USB-C port, then open Serial Monitor (115200).
#include <Arduino.h>
#include <WiFi.h>

const int RGB_PIN = 48;   // on-board WS2812 RGB LED of the YD-ESP32-S3

void printReport() {
  Serial.println();
  Serial.println("========== M01 BOARD TEST ==========");
  Serial.printf("Chip model     : %s (rev %d)\n", ESP.getChipModel(), ESP.getChipRevision());
  Serial.printf("CPU cores      : %d\n", ESP.getChipCores());
  Serial.printf("CPU frequency  : %d MHz\n", ESP.getCpuFreqMHz());
  Serial.printf("Flash size     : %u bytes (%.1f MB)\n", ESP.getFlashChipSize(), ESP.getFlashChipSize() / 1048576.0);
  Serial.printf("PSRAM size     : %u bytes (%.2f MB)\n", ESP.getPsramSize(), ESP.getPsramSize() / 1048576.0);
  Serial.printf("Free PSRAM     : %u bytes\n", ESP.getFreePsram());
  Serial.printf("Free heap      : %u bytes\n", ESP.getFreeHeap());

  // PSRAM write/read test: allocate 1 MB in PSRAM and verify the data
  bool psramOk = false;
  if (psramFound()) {
    const size_t N = 1024 * 1024;
    uint8_t *buf = (uint8_t *)ps_malloc(N);
    if (buf) {
      for (size_t i = 0; i < N; i++) buf[i] = (uint8_t)(i * 7);
      psramOk = true;
      for (size_t i = 0; i < N; i++) if (buf[i] != (uint8_t)(i * 7)) { psramOk = false; break; }
      free(buf);
    }
  }
  Serial.printf("PSRAM 1MB test : %s\n", psramOk ? "PASS" : "FAIL");

  // WiFi scan
  Serial.println("Scanning WiFi...");
  WiFi.mode(WIFI_STA);
  Serial.printf("WiFi MAC       : %s\n", WiFi.macAddress().c_str());
  int n = WiFi.scanNetworks();
  Serial.printf("WiFi networks  : %d found\n", n);
  for (int i = 0; i < n && i < 5; i++)
    Serial.printf("   %d. %s (%d dBm)\n", i + 1, WiFi.SSID(i).c_str(), WiFi.RSSI(i));

  bool pass = ESP.getPsramSize() > 7 * 1048576 && ESP.getFlashChipSize() >= 16 * 1048576 && psramOk && n >= 0;
  Serial.printf("RESULT         : %s\n", pass ? "M01 PASS" : "M01 FAIL - send this output to Claude");
  Serial.println("====================================");
}

void setup() {
  Serial.begin(115200);
  delay(2000);            // time to open the Serial Monitor
  printReport();
}

void loop() {
  // Cycle the RGB LED: red -> green -> blue (brightness 20/255)
  neopixelWrite(RGB_PIN, 20, 0, 0); delay(500);
  neopixelWrite(RGB_PIN, 0, 20, 0); delay(500);
  neopixelWrite(RGB_PIN, 0, 0, 20); delay(500);
  static uint32_t count = 0;
  Serial.printf("alive %lu\n", ++count);
}
