// M05: LM393 IR slot encoder test — turn the wheels BY HAND.
// Wiring (each sensor): VCC -> ESP32 3V3, GND -> GND, D0 -> GPIO below, A0 not used.
//   Left encoder D0  -> GPIO 10
//   Right encoder D0 -> GPIO 11
//
// This version counts the SAME signal with three different noise filters at once,
// so one hand test tells us which filter gives a clean, repeatable count:
//   A = rising edges, 1.5 ms debounce   (first version: gave ~40/turn)
//   B = rising edges, 4 ms debounce     (should remove double counts -> ~20/turn?)
//   C = alternating-level filter, 1.5 ms (second version)
#include <Arduino.h>

const int ENC_L = 10, ENC_R = 11;

struct Enc {
  int pin;
  volatile uint32_t a = 0, b = 0, c = 0;
  volatile uint32_t lastA = 0, lastB = 0, lastC = 0;
  volatile int stateC = -1;
};
Enc L, R;

static inline void IRAM_ATTR handle(Enc &e) {
  uint32_t now = micros();
  int lv = digitalRead(e.pin);
  if (lv == HIGH) {
    if (now - e.lastA > 1500) { e.a++; e.lastA = now; }
    if (now - e.lastB > 4000) { e.b++; e.lastB = now; }
  }
  if (lv != e.stateC && now - e.lastC > 1500) {
    e.stateC = lv; e.lastC = now;
    if (lv == HIGH) e.c++;
  }
}
void IRAM_ATTR isrL() { handle(L); }
void IRAM_ATTR isrR() { handle(R); }

void setup() {
  Serial.begin(115200);
  L.pin = ENC_L; R.pin = ENC_R;
  pinMode(ENC_L, INPUT_PULLUP);
  pinMode(ENC_R, INPUT_PULLUP);
  L.stateC = digitalRead(ENC_L); R.stateC = digitalRead(ENC_R);
  attachInterrupt(digitalPinToInterrupt(ENC_L), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R), isrR, CHANGE);
  delay(2000);
  Serial.println("\n===== M05 ENCODER TEST (3 filters) =====");
  Serial.println("Turn LEFT wheel exactly 5 turns, then RIGHT wheel exactly 5 turns.");
}

void loop() {
  static uint32_t prev = 0;
  uint32_t sum = L.a + L.b + L.c + R.a + R.b + R.c;
  if (sum != prev) {
    Serial.printf("LEFT  A=%4lu B=%4lu C=%4lu  |  RIGHT  A=%4lu B=%4lu C=%4lu\n",
                  L.a, L.b, L.c, R.a, R.b, R.c);
    prev = sum;
  }
  delay(100);
}
