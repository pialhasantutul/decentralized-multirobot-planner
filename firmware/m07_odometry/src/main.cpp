// M07: MPU6050 gyro heading + wheel odometry (x, y, theta) for the YD-ESP32-S3 robot.
//
// PART A (automatic after reset):  I2C scan, IMU check, gyro calibration (KEEP ROBOT STILL 3 s),
//                                  then live heading: rotate the robot by hand 90 / 360 degrees.
// PART B (press the BOOT button):  robot on the FLOOR drives straight 1.0 m at 0.15 m/s,
//                                  stops and prints odometry. Measure the real distance with a tape.
#include <Arduino.h>
#include <Wire.h>

// ---------- pins (docs/pinmap.md) ----------
const int PWMA = 4, AIN1 = 5, AIN2 = 6;      // left motor
const int PWMB = 7, BIN1 = 15, BIN2 = 16;    // right motor
const int STBY = 17;
const int ENC_L = 10, ENC_R = 11;
const int SDA_PIN = 9, SCL_PIN = 8;          // as wired on the robot (found by I2C pin search)
const int BOOT_BTN = 0;                      // on-board BOOT button (LOW when pressed)

// ---------- robot constants ----------
const float WHEEL_D = 0.065f;
const int   TICKS_PER_REV = 20;
const float M_PER_TICK = 3.14159265f * WHEEL_D / TICKS_PER_REV;   // ~0.0102 m (calibrate in Part B)
const int   MAX_PWM = 180;   // 2S NP-F750 battery (7.4-8.4 V) on VM -> max ~6 V for TT motors
const uint32_t DEBOUNCE_US = 4000;
const float DT = 0.02f;                      // 50 Hz loop
const float GYRO_SIGN = +1.0f;               // set to -1 if turning LEFT makes the heading go DOWN
const float DRIVE_DIST = 1.0f, DRIVE_V = 0.15f, K_HEAD = 0.4f;

// ---------- MPU6050 (raw registers, no library) ----------
uint8_t mpuAddr = 0x68;
float gyroBias = 0;                          // deg/s
float heading = 0;                           // rad, CCW positive

void mpuWrite(uint8_t reg, uint8_t val) { Wire.beginTransmission(mpuAddr); Wire.write(reg); Wire.write(val); Wire.endTransmission(); }
uint8_t mpuRead8(uint8_t reg) {
  Wire.beginTransmission(mpuAddr); Wire.write(reg); Wire.endTransmission(false);
  Wire.requestFrom((int)mpuAddr, 1); return Wire.available() ? Wire.read() : 0xFF;
}
float gyroZdps() {                           // raw Z rate in deg/s (+-500 dps range -> 65.5 LSB/dps)
  Wire.beginTransmission(mpuAddr); Wire.write(0x47); Wire.endTransmission(false);
  Wire.requestFrom((int)mpuAddr, 2);
  int16_t raw = (Wire.read() << 8) | Wire.read();
  return raw / 65.5f;
}
bool mpuInit() {
  Wire.begin(SDA_PIN, SCL_PIN, 400000);
  Serial.println("I2C scan:");
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.printf("  device at 0x%02X\n", a); found++; if (a == 0x68 || a == 0x69) mpuAddr = a; }
  }
  if (!found) {
    Serial.println("  NOTHING found on SDA=8/SCL=9. Searching every pin pair for the MPU6050 ...");
    const int cand[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 12, 13, 14, 15, 16, 18, 21, 38, 39, 40, 41, 42, 46, 47};
    const int N = sizeof(cand) / sizeof(cand[0]);
    digitalWrite(STBY, LOW);                       // keep motors off while pins are tried
    bool hit = false;
    for (int i = 0; i < N && !hit; i++)
      for (int j = 0; j < N && !hit; j++) {
        if (i == j) continue;
        Wire.end(); Wire.begin(cand[i], cand[j], 100000);
        for (uint8_t a = 0x68; a <= 0x69; a++) {
          Wire.beginTransmission(a);
          if (Wire.endTransmission() == 0) {
            Serial.printf("  >>> FOUND MPU at 0x%02X with SDA=GPIO%d, SCL=GPIO%d <<<\n", a, cand[i], cand[j]);
            hit = true; break;
          }
        }
      }
    Wire.end(); Wire.begin(SDA_PIN, SCL_PIN, 400000);
    if (!hit) Serial.println("  Not found on ANY pin pair -> MPU has no power, a broken wire/solder joint, or a dead module.");
    else Serial.println("  -> Move the wires to GPIO8 (SDA) and GPIO9 (SCL), or tell Claude the pins found.");
    return false;
  }
  uint8_t who = mpuRead8(0x75);
  Serial.printf("WHO_AM_I = 0x%02X  (0x68 = MPU6050; 0x70/0x71/0x72/0x98 = compatible clone, also OK)\n", who);
  mpuWrite(0x6B, 0x00);   // wake up
  mpuWrite(0x1A, 0x03);   // DLPF ~44 Hz
  mpuWrite(0x1B, 0x08);   // gyro +-500 dps
  delay(100);
  return true;
}
void calibrateGyro() {
  Serial.println("Calibrating gyro: KEEP THE ROBOT STILL for 3 s ...");
  delay(500);
  float sum = 0; int n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 3000) { sum += gyroZdps(); n++; delay(5); }
  gyroBias = sum / n;
  Serial.printf("Gyro bias = %.3f deg/s (%d samples)\n", gyroBias, n);
}
void updateHeading() {
  float rate = GYRO_SIGN * (gyroZdps() - gyroBias);
  if (fabs(rate) < 0.3f) rate = 0;                    // ignore tiny noise when still
  heading += rate * DT * 3.14159265f / 180.0f;
}

// ---------- wheels: encoder + feed-forward/PI (from M06) ----------
struct Wheel {
  int pwmPin, in1, in2, encPin;
  volatile uint32_t ticks = 0, lastTickUs = 0, periodUs = 0;
  uint32_t ticksPrev = 0;
  int dir = 1; float speed = 0, integ = 0, slope; int pwmOut = 0; uint32_t kickUntil = 0;
  const int *tP; const float *tV; int tN;
  Wheel(int p, int a, int b, int e, const int *P, const float *V, int N, float s)
    : pwmPin(p), in1(a), in2(b), encPin(e), slope(s), tP(P), tV(V), tN(N) {}
};
// speed tables measured in M06 (wheels lifted)
const int   PL[] = {120, 130, 160, 190, 220, 255};  const float VL[] = {0, 0.024f, 0.186f, 0.227f, 0.265f, 0.310f};
const int   PR[] = {110, 130, 160, 190, 220, 255};  const float VR[] = {0, 0.123f, 0.184f, 0.218f, 0.257f, 0.296f};
Wheel L(PWMA, AIN1, AIN2, ENC_L, PL, VL, 6, 0.00229f), R(PWMB, BIN1, BIN2, ENC_R, PR, VR, 6, 0.00138f);

static inline void IRAM_ATTR onTick(Wheel &w) {
  uint32_t now = micros();
  if (digitalRead(w.encPin) == HIGH && now - w.lastTickUs > DEBOUNCE_US) {
    w.periodUs = now - w.lastTickUs; w.lastTickUs = now; w.ticks++;
  }
}
void IRAM_ATTR isrL() { onTick(L); }
void IRAM_ATTR isrR() { onTick(R); }

float measureSpeed(Wheel &w) {
  noInterrupts(); uint32_t last = w.lastTickUs, per = w.periodUs; interrupts();
  uint32_t since = micros() - last; float v = 0;
  if (per > 0 && since < 300000) { uint32_t t = per > since ? per : since; v = M_PER_TICK / (t * 1e-6f); }
  w.speed = 0.8f * w.speed + 0.2f * v * w.dir;
  return w.speed;
}
void drive(Wheel &w, int pwm) {
  pwm = constrain(pwm, -MAX_PWM, MAX_PWM);
  if (pwm > 0)      { digitalWrite(w.in1, HIGH); digitalWrite(w.in2, LOW);  w.dir = 1;  }
  else if (pwm < 0) { digitalWrite(w.in1, LOW);  digitalWrite(w.in2, HIGH); w.dir = -1; }
  else              { digitalWrite(w.in1, LOW);  digitalWrite(w.in2, LOW); }
  analogWrite(w.pwmPin, abs(pwm)); w.pwmOut = pwm;
}
float ffPwm(Wheel &w, float v) {
  for (int i = 1; i < w.tN; i++)
    if (v <= w.tV[i]) { float f = (v - w.tV[i-1]) / (w.tV[i] - w.tV[i-1] + 1e-6f); return w.tP[i-1] + f * (w.tP[i] - w.tP[i-1]); }
  return MAX_PWM;
}
void control(Wheel &w, float target) {
  float v = measureSpeed(w);
  if (fabs(target) < 0.005f) { w.integ = 0; drive(w, 0); return; }
  float sgn = target > 0 ? 1 : -1;
  float kp = 0.5f / w.slope, ki = 2.5f / w.slope, err = target - v;
  w.integ = constrain(w.integ + err * DT, -80.0f / ki, 80.0f / ki);
  if (fabs(v) < 0.02f && w.kickUntil == 0) w.kickUntil = millis() + 150;
  if (fabs(v) >= 0.02f) w.kickUntil = 0;
  float kick = (w.kickUntil && millis() < w.kickUntil) ? sgn * 60 : 0;
  drive(w, (int)(sgn * ffPwm(w, fabs(target)) + kp * err + ki * w.integ + kick));
}

// ---------- odometry ----------
float odoX = 0, odoY = 0, odoDist = 0;
void updateOdometry() {
  noInterrupts(); uint32_t tl = L.ticks, tr = R.ticks; interrupts();
  float dL = (tl - L.ticksPrev) * M_PER_TICK * L.dir, dR = (tr - R.ticksPrev) * M_PER_TICK * R.dir;
  L.ticksPrev = tl; R.ticksPrev = tr;
  float ds = 0.5f * (dL + dR);
  odoX += ds * cosf(heading); odoY += ds * sinf(heading); odoDist += ds;
}

bool partBDone = false;
void setup() {
  Serial.begin(115200);
  int outs[] = {PWMA, AIN1, AIN2, PWMB, BIN1, BIN2, STBY};
  for (int p : outs) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  pinMode(ENC_L, INPUT_PULLUP); pinMode(ENC_R, INPUT_PULLUP); pinMode(BOOT_BTN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R), isrR, CHANGE);
  digitalWrite(STBY, HIGH);
  delay(2000);
  Serial.println("\n===== M07 IMU + ODOMETRY =====");
  Serial.println("--- PART A: IMU check ---");
  if (!mpuInit()) { Serial.println("IMU FAIL - fix wiring and press RST"); while (true) delay(1000); }
  calibrateGyro();
  Serial.println("\nNow ROTATE the robot by hand on the table: 90 deg LEFT, back, then a full 360.");
  Serial.println("Turning LEFT (counter-clockwise, seen from above) must make the heading go UP.");
  Serial.println("When done, put the robot on the FLOOR and press BOOT (or type g in this terminal) to start PART B.\n");
}

void loop() {
  static uint32_t last = 0, lastPrint = 0;
  while (millis() - last < (uint32_t)(DT * 1000)) {}
  last = millis();
  updateHeading();

  bool startB = false;
  if (digitalRead(BOOT_BTN) == LOW) { Serial.println(">> BOOT button pressed"); startB = true; }
  while (Serial.available()) { char c = Serial.read(); if (c == 'g' || c == 'G') { Serial.println(">> 'g' received"); startB = true; } }
  if (!partBDone && startB) {                                // ---------- PART B ----------
    Serial.println("\n--- PART B: driving 1.0 m straight in 3 s (step back!) ---");
    delay(3000);
    calibrateGyro();                                        // robot is still on the floor now
    heading = 0; odoX = odoY = odoDist = 0;
    noInterrupts(); L.ticksPrev = L.ticks; R.ticksPrev = R.ticks; interrupts();
    uint32_t t0 = millis(), tp = 0;
    while (odoDist < DRIVE_DIST && millis() - t0 < 15000) {
      uint32_t ls = millis();
      updateHeading(); updateOdometry();
      float corr = K_HEAD * heading;                        // turned left (heading>0) -> speed up left wheel
      control(L, DRIVE_V + corr); control(R, DRIVE_V - corr);
      if (millis() - tp >= 250) {
        tp = millis();
        Serial.printf("t=%.2f  x=%.3f y=%+.3f th=%+.1f deg | vL=%.3f vR=%.3f\n", (millis() - t0) / 1000.0f,
                      odoX, odoY, heading * 57.2958f, L.speed, R.speed);
      }
      while (millis() - ls < (uint32_t)(DT * 1000)) {}
    }
    drive(L, 0); drive(R, 0);
    delay(500); updateOdometry();
    noInterrupts(); uint32_t tl = L.ticks, tr = R.ticks; interrupts();
    Serial.println("\n===== PART B RESULT =====");
    Serial.printf("Odometry: distance %.3f m, x=%.3f m, y=%+.3f m, heading %+.1f deg\n",
                  odoDist, odoX, odoY, heading * 57.2958f);
    Serial.printf("Ticks total since reset: L=%lu R=%lu\n", tl, tr);
    Serial.println("Now MEASURE the real distance the robot travelled (tape) and its sideways drift.");
    partBDone = true;
    return;
  }

  if (millis() - lastPrint >= 300) {                         // ---------- PART A live heading ----------
    lastPrint = millis();
    if (!partBDone) Serial.printf("heading = %+7.1f deg   (gyro rate %+6.1f deg/s)   [BOOT or g = start 1 m drive]\n",
                                  heading * 57.2958f, GYRO_SIGN * (gyroZdps() - gyroBias));
  }
}
