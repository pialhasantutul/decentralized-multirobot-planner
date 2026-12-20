// M06: Wheel speed control (feed-forward + PI) for the YD-ESP32-S3 robot.
// Wheels LIFTED off the table. Runs automatically after reset:
//   Phase 1  open-loop PWM sweep  -> measures each wheel's speed vs PWM (motor "map")
//   Phase 2  closed-loop step test -> targets 0.10, 0.15, 0.05 m/s, then reverse 0.10, then stop
// Press RST to run again.
#include <Arduino.h>

// ---------- pins (docs/pinmap.md) ----------
const int PWMA = 4, AIN1 = 5, AIN2 = 6;      // left motor
const int PWMB = 7, BIN1 = 15, BIN2 = 16;    // right motor
const int STBY = 17;
const int ENC_L = 10, ENC_R = 11;

// ---------- robot constants ----------
const float WHEEL_D = 0.065f;                 // m
const int   TICKS_PER_REV = 20;               // disc slots (M05); final value from 1 m floor test
const float M_PER_TICK = 3.14159265f * WHEEL_D / TICKS_PER_REV;   // ~0.0102 m
const int   MAX_PWM = 180;   // 2S NP-F750 battery (7.4-8.4 V) on VM -> max ~6 V for TT motors
const uint32_t DEBOUNCE_US = 4000;            // M05 filter B
const float CTRL_DT = 0.02f;                  // 50 Hz control loop

// ---------- encoder (rising edge + debounce, period measurement) ----------
struct Wheel {
  int pwmPin, in1, in2, encPin;
  volatile uint32_t ticks = 0, lastTickUs = 0, periodUs = 0;
  int dir = 1;                 // sign of last command (encoder has one channel)
  float speed = 0;             // filtered measured speed, m/s (signed)
  // feed-forward model from the sweep table (speed measured at each PWM)
  float dead = 60, slope = 0.002f;   // summary numbers for printing / gains
  float tblV[8] = {0}; int tblP[8] = {0}; int tblN = 0;
  float integ = 0;
  int pwmOut = 0;
  uint32_t kickUntil = 0;
  Wheel(int p, int a, int b, int e) : pwmPin(p), in1(a), in2(b), encPin(e) {}
};
Wheel L(PWMA, AIN1, AIN2, ENC_L), R(PWMB, BIN1, BIN2, ENC_R);

static inline void IRAM_ATTR onTick(Wheel &w) {
  uint32_t now = micros();
  if (digitalRead(w.encPin) == HIGH && now - w.lastTickUs > DEBOUNCE_US) {
    w.periodUs = now - w.lastTickUs;
    w.lastTickUs = now;
    w.ticks++;
  }
}
void IRAM_ATTR isrL() { onTick(L); }
void IRAM_ATTR isrR() { onTick(R); }

// measured speed from time between ticks; decays to 0 when no ticks arrive
float measureSpeed(Wheel &w) {
  noInterrupts(); uint32_t last = w.lastTickUs, per = w.periodUs; interrupts();
  uint32_t since = micros() - last;
  float v = 0;
  if (per > 0 && since < 300000) {
    uint32_t t = per > since ? per : since;            // if it's slowing down, use the longer time
    v = M_PER_TICK / (t * 1e-6f);
  }
  v *= w.dir;
  w.speed = 0.8f * w.speed + 0.2f * v;       // low-pass filter
  return w.speed;
}

void drive(Wheel &w, int pwm) {               // pwm: -MAX_PWM..MAX_PWM
  pwm = constrain(pwm, -MAX_PWM, MAX_PWM);
  if (pwm > 0)      { digitalWrite(w.in1, HIGH); digitalWrite(w.in2, LOW);  w.dir = 1;  }
  else if (pwm < 0) { digitalWrite(w.in1, LOW);  digitalWrite(w.in2, HIGH); w.dir = -1; }
  else              { digitalWrite(w.in1, LOW);  digitalWrite(w.in2, LOW); }
  analogWrite(w.pwmPin, abs(pwm));
  w.pwmOut = pwm;
}

// PWM needed for speed v (linear interpolation in the sweep table)
float ffPwm(Wheel &w, float v) {
  if (w.tblN < 2) return w.dead + v / w.slope;
  for (int i = 1; i < w.tblN; i++)
    if (v <= w.tblV[i]) {
      float f = (v - w.tblV[i - 1]) / (w.tblV[i] - w.tblV[i - 1] + 1e-6f);
      return w.tblP[i - 1] + f * (w.tblP[i] - w.tblP[i - 1]);
    }
  return MAX_PWM;
}

// feed-forward + PI speed controller, called every CTRL_DT
void control(Wheel &w, float target) {
  float v = measureSpeed(w);
  if (fabs(target) < 0.005f) { w.integ = 0; drive(w, 0); return; }
  float sgn = target > 0 ? 1 : -1;
  float ff = sgn * ffPwm(w, fabs(target));
  float kp = 0.5f / w.slope, ki = 2.5f / w.slope;      // gains scale with the motor model
  float err = target - v;
  w.integ += err * CTRL_DT;
  w.integ = constrain(w.integ, -80.0f / ki, 80.0f / ki); // anti-windup: I term max +-80 PWM
  // kick-start: a stopped TT motor needs extra push to overcome static friction
  if (fabs(v) < 0.02f && w.kickUntil == 0) w.kickUntil = millis() + 150;
  if (fabs(v) >= 0.02f) w.kickUntil = 0;
  float kick = (w.kickUntil && millis() < w.kickUntil) ? sgn * 60 : 0;
  drive(w, (int)(ff + kp * err + ki * w.integ + kick));
}

// run both wheels for `ms` milliseconds at a fixed PWM or target speed, return average speeds
void runOpen(int pwm, int ms, float &avgL, float &avgR) {
  drive(L, pwm); drive(R, pwm);
  float sL = 0, sR = 0; int n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < (uint32_t)ms) {
    float vl = measureSpeed(L), vr = measureSpeed(R);
    if (millis() - t0 > (uint32_t)ms / 2) { sL += vl; sR += vr; n++; }   // average 2nd half only
    delay(20);
  }
  avgL = n ? sL / n : 0; avgR = n ? sR / n : 0;
}

void fitModel(Wheel &w, const int *pwms, const float *v, int n, const char *name) {
  int i0 = -1;
  for (int i = 0; i < n; i++) if (v[i] > 0.02f) { i0 = i; break; }
  if (i0 < 0) { Serial.printf("  %s: wheel never moved! check wiring/power\n", name); return; }
  w.dead = pwms[i0] - 10;
  w.tblN = 0;
  w.tblP[w.tblN] = pwms[i0] - 10; w.tblV[w.tblN++] = 0;       // just below start
  for (int i = i0; i < n && w.tblN < 8; i++)
    if (v[i] > w.tblV[w.tblN - 1]) { w.tblP[w.tblN] = pwms[i]; w.tblV[w.tblN++] = v[i]; }
  w.slope = (v[n - 1] - v[i0]) / (float)(pwms[n - 1] - pwms[i0]);
  if (w.slope < 1e-4f) w.slope = 1e-4f;
  Serial.printf("  %s: starts at PWM ~%d, max %.3f m/s, slope %.5f (m/s per PWM)\n",
                name, (int)w.dead, v[n - 1], w.slope);
}

void setup() {
  Serial.begin(115200);
  int outs[] = {PWMA, AIN1, AIN2, PWMB, BIN1, BIN2, STBY};
  for (int p : outs) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  pinMode(ENC_L, INPUT_PULLUP); pinMode(ENC_R, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R), isrR, CHANGE);
  digitalWrite(STBY, HIGH);
  delay(2000);

  Serial.println("\n===== M06 WHEEL SPEED PID =====  (wheels must be lifted)");
  // ---------- Phase 1: open-loop sweep ----------
  Serial.println("\n--- Phase 1: PWM sweep (open loop) ---");
  Serial.println(" PWM | LEFT m/s | RIGHT m/s");
  const int N = 8;
  int pwms[N] = {40, 70, 100, 130, 160, 190, 220, 255};
  float vL[N], vR[N];
  for (int i = 0; i < N; i++) {
    runOpen(pwms[i], 1500, vL[i], vR[i]);
    Serial.printf(" %3d |  %.3f   |  %.3f\n", pwms[i], vL[i], vR[i]);
  }
  drive(L, 0); drive(R, 0); delay(1000);
  Serial.println("Motor model:");
  fitModel(L, pwms, vL, N, "LEFT ");
  fitModel(R, pwms, vR, N, "RIGHT");

  // ---------- Phase 2: closed-loop steps ----------
  Serial.println("\n--- Phase 2: PID step test ---");
  Serial.println(" time  target |  LEFT v   pwm |  RIGHT v  pwm");
  const float targets[] = {0.12f, 0.18f, 0.25f, -0.15f, 0.0f};
  uint32_t tStart = millis();
  for (float tgt : targets) {
    float mL = 0, mR = 0; int n = 0;
    uint32_t t0 = millis(), lastPrint = 0;
    while (millis() - t0 < 4000) {
      uint32_t loopStart = millis();
      control(L, tgt); control(R, tgt);
      if (millis() - t0 > 2000) { mL += L.speed; mR += R.speed; n++; }
      if (millis() - lastPrint >= 250) {
        lastPrint = millis();
        Serial.printf("%5.2f  %+.2f  | %+.3f %4d | %+.3f %4d\n", (millis() - tStart) / 1000.0f,
                      tgt, L.speed, L.pwmOut, R.speed, R.pwmOut);
      }
      while (millis() - loopStart < (uint32_t)(CTRL_DT * 1000)) {}
    }
    if (fabs(tgt) > 0.001f && n) {
      mL /= n; mR /= n;
      float pl = 100 * fabs(mL - tgt) / fabs(tgt), pr = 100 * fabs(mR - tgt) / fabs(tgt);
      Serial.printf(">> target %+.2f: mean LEFT %+.3f (%.0f%%)  RIGHT %+.3f (%.0f%%) -> %s\n",
                    tgt, mL, pl, mR, pr, (pl <= 10 && pr <= 10) ? "PASS" : "not yet");
    }
  }
  drive(L, 0); drive(R, 0);
  Serial.println("\n===== done. Press RST to run again =====");
}

void loop() {}
