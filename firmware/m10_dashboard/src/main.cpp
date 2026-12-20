// M10 v2: ROBOT DASHBOARD FIRMWARE
//  - Web dashboard over WiFi: live map (path, obstacles seen, collisions), stats, diagnosis + fix hints
//  - WiFi console = Serial monitor in the browser (all output + type commands)
//  - Collision detection (accel spike / wheels blocked / contact) with automatic back-up and turn
//  - Black-box: last log lines saved in flash, shown after a reboot (e.g. after a brown-out)
//  - Firmware update over WiFi: PlatformIO env "ota" or http://<robot>/update
//
// WiFi:  robot hotspot "Robot-01" / robot1234 -> http://192.168.4.1 (always on)
//        + up to 5 saved networks (add them in the dashboard) -> http://robot01.local
// Power: battery -> switch -> LM2596 (5.0 V) -> TB6612 VM and ESP32 5V pin. All GND common.
#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>
#include <WiFi.h>
#include <WiFiMulti.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <esp_system.h>

// ================= pins =================
const int PWMA = 4, AIN1 = 5, AIN2 = 6, PWMB = 7, BIN1 = 15, BIN2 = 16, STBY = 17;
const int ENC_L = 10, ENC_R = 18;         // 14 Dec: GPIO 11 damaged (stuck LOW); GPIO 2 read LOW too -> right encoder on GPIO 18
const int SDA_PIN = 9, SCL_PIN = 8;
const int XSHUT_LEFT = 12, XSHUT_FRONT = 13;
const int LED_PIN = 48;

// ================= tuning (changeable from the dashboard / console: "set <name> <value>") =================
const float DT = 0.02f;                 // 50 Hz control loop
int   MAX_PWM = 180;                    // VM straight from battery (7.4-8.4 V): 180/255 keeps TT motors <= ~6 V
float CRUISE_V = 0.15f;                 // m/s
float TURN_V = 0.15f;                   // m/s per wheel, turning in place
int   OBST_MM = 250;                    // obstacle ahead -> avoid
int   SIDE_MM = 120;                    // too close to a side -> steer away
float BUMP_G = 0.7f;                    // accel jump (g) that counts as a collision
float MISSION_DIST = 3.0f;              // m
const int EMERG_MM = 60;                // FR7 hard stop
const float K_HEAD = 0.4f;
const uint32_t MISSION_TIME = 90000;
const float M_PER_TICK_BASE = 3.14159265f * 0.065f / 20;
float ODO_K = 1.0f, M_PER_TICK = M_PER_TICK_BASE;   // "set odo <k>": distance calibration (real / measured), saved
const uint32_t DEBOUNCE_US = 4000;
const char *FW_VERSION = "v3.11-route";
bool autoHome = true;                                     // v3.11: return to the start by itself after a goal or route ("autohome on/off", saved)
const char *AP_SSID = "Robot-01", *AP_PASS = "robot1234", *HOSTNAME = "robot01";
// sensor geometry in the robot frame (x forward, y left), angle in degrees (left +)
const float SENS_X[3] = {0.07f, 0.08f, 0.07f}, SENS_Y[3] = {0.05f, 0.0f, -0.05f}, SENS_A[3] = {50, 0, -50};

// ================= console / log (Serial + browser) =================
const int LOG_N = 80;
char logBuf[LOG_N][112]; uint32_t logCount = 0;
String prevLog = "";                    // black box from the previous run
void logEv(const char *fmt, ...) {
  char tmp[100]; va_list ap; va_start(ap, fmt); vsnprintf(tmp, sizeof(tmp), fmt, ap); va_end(ap);
  snprintf(logBuf[logCount % LOG_N], 112, "[%7.1f] %s", millis() / 1000.0f, tmp);
  Serial.println(logBuf[logCount % LOG_N]);
  logCount++;
}
Preferences prefs;
void saveBlackBox() {                   // last 30 lines -> flash (survives power loss / brown-out)
  String s; uint32_t from = logCount > 30 ? logCount - 30 : 0;
  for (uint32_t i = from; i < logCount; i++) { s += logBuf[i % LOG_N]; s += '\n'; }
  prefs.begin("bbox", false); prefs.putString("log", s); prefs.end();
}

void led(uint8_t r, uint8_t g, uint8_t b) { rgbLedWrite(LED_PIN, r, g, b); }

// ================= ToF =================
VL53L0X tofL, tofF, tofR;
bool okL = false, okF = false, okR = false;
int dL = -1, dF = -1, dR = -1;
bool tofMove(uint8_t a) {
  Wire.beginTransmission(0x29); if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(0x29); Wire.write(0x8A); Wire.write(a); Wire.endTransmission(); delay(5);
  Wire.beginTransmission(a); return Wire.endTransmission() == 0;
}
bool tofStart(VL53L0X &t, uint8_t a, bool found, const char *n) {
  bool ok = false;
  if (found) { t.setAddress(a); t.setTimeout(60); ok = t.init(); if (ok) { t.setMeasurementTimingBudget(33000); t.startContinuous(); } }
  logEv("ToF %s: %s", n, ok ? "OK" : "FAIL");
  return ok;
}
void tofInit() {
  pinMode(XSHUT_LEFT, OUTPUT); pinMode(XSHUT_FRONT, OUTPUT);
  digitalWrite(XSHUT_LEFT, LOW); digitalWrite(XSHUT_FRONT, LOW); delay(20);
  bool r = tofMove(0x30); if (!r) { Wire.beginTransmission(0x30); r = Wire.endTransmission() == 0; }
  digitalWrite(XSHUT_FRONT, HIGH); delay(20); bool f = tofMove(0x31);
  digitalWrite(XSHUT_LEFT, HIGH); delay(20); bool l = tofMove(0x32);
  okR = tofStart(tofR, 0x30, r, "RIGHT"); okF = tofStart(tofF, 0x31, f, "FRONT"); okL = tofStart(tofL, 0x32, l, "LEFT");
}
void tofPoll(VL53L0X &t, bool ok, int &out) {
  if (!ok) return;
  if ((t.readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) == 0) return;
  int d = t.readRangeContinuousMillimeters();
  out = (t.timeoutOccurred() || d >= 1500) ? -1 : d;
}
void pollAll() { tofPoll(tofL, okL, dL); tofPoll(tofF, okF, dF); tofPoll(tofR, okR, dR); }
int far(int d) { return d < 0 ? 2000 : d; }

// ================= IMU =================
uint8_t imuAddr = 0x68; bool imuOK = false; uint8_t imuWho = 0;
float gyroBias = 0, heading = 0, gzNow = 0;            // heading rad, CCW (left) positive
float axyBase = 0, bumpNow = 0, bumpMax = 0; int accZ = 0;
float gyroZdps() {
  Wire.beginTransmission(imuAddr); Wire.write(0x47);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((int)imuAddr, 2) != 2) return 0;
  int16_t raw = (Wire.read() << 8) | Wire.read();
  return raw / 65.5f;
}
void readAccel() {                                       // bumpNow = sudden change of horizontal accel (g)
  Wire.beginTransmission(imuAddr); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((int)imuAddr, 6) != 6) return;
  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  accZ = (int16_t)((Wire.read() << 8) | Wire.read());
  float axy = sqrtf((float)ax * ax + (float)ay * ay) / 16384.0f;
  bumpNow = fabsf(axy - axyBase);
  axyBase = 0.95f * axyBase + 0.05f * axy;
}
void imuInit() {
  Wire.beginTransmission(0x68); imuOK = Wire.endTransmission() == 0;
  if (!imuOK) { imuAddr = 0x69; Wire.beginTransmission(0x69); imuOK = Wire.endTransmission() == 0; }
  if (imuOK) {
    Wire.beginTransmission(imuAddr); Wire.write(0x75); Wire.endTransmission(false);
    Wire.requestFrom((int)imuAddr, 1); imuWho = Wire.read();
    Wire.beginTransmission(imuAddr); Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission(); delay(50);
    Wire.beginTransmission(imuAddr); Wire.write(0x1A); Wire.write(0x03); Wire.endTransmission();
    Wire.beginTransmission(imuAddr); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission();
  }
  logEv("IMU: %s (WHO_AM_I 0x%02X)", imuOK ? "OK" : "NOT FOUND", imuWho);
}
void calibrateGyro() {
  if (!imuOK) return;
  led(40, 30, 0);
  // v3.5: the robot must be still. If it moves (bias jumps), try again; if it never is still, use the last good bias.
  for (int tryN = 1; tryN <= 4; tryN++) {
    float s = 0, mn = 1e9, mx = -1e9; int n = 0;
    for (uint32_t t0 = millis(); millis() - t0 < 2000; delay(5)) { float g = gyroZdps(); s += g; n++; mn = min(mn, g); mx = max(mx, g); readAccel(); }
    float b = s / n;
    if (mx - mn < 6.0f && fabsf(b) < 8.0f) {
      gyroBias = b; heading = 0;
      prefs.begin("imu", false); prefs.putFloat("bias", b); prefs.end();
      logEv("Gyro calibrated, bias %.2f dps (try %d)", gyroBias, tryN); led(0, 0, 0); return;
    }
    logEv("Gyro calibration: robot moved (bias %.1f, spread %.1f dps) - keep it still, trying again", b, mx - mn);
    delay(500);
  }
  prefs.begin("imu", true); gyroBias = prefs.getFloat("bias", 0); prefs.end(); heading = 0;
  logEv("Gyro calibration FAILED (robot kept moving) -> using the last good bias %.2f dps. Type calib with the robot still.", gyroBias);
}
void updateHeading() {
  if (!imuOK) return;
  gzNow = gyroZdps() - gyroBias;
  float r = fabsf(gzNow) < 0.3f ? 0 : gzNow;
  heading += r * DT * 0.0174533f;
}

// ================= wheels: feed-forward + PI =================
struct Wheel {
  int pwmPin, in1, in2, encPin;
  volatile uint32_t ticks = 0, lastTickUs = 0, periodUs = 0;
  uint32_t ticksPrev = 0;
  int dir = 1, pwmOut = 0; float speed = 0, integ = 0, slope; uint32_t kickUntil = 0;
  const int *tP; const float *tV; int tN;
  Wheel(int p, int a, int b, int e, const int *P, const float *V, int N, float s)
    : pwmPin(p), in1(a), in2(b), encPin(e), slope(s), tP(P), tV(V), tN(N) {}
};
const int PL[] = {120, 130, 160, 190, 220, 255};  const float VL[] = {0, 0.024f, 0.186f, 0.227f, 0.265f, 0.310f};
const int PR[] = {110, 130, 160, 190, 220, 255};  const float VR[] = {0, 0.123f, 0.184f, 0.218f, 0.257f, 0.296f};
Wheel HL(PWMA, AIN1, AIN2, ENC_L, PL, VL, 6, 0.00229f), HR(PWMB, BIN1, BIN2, ENC_R, PR, VR, 6, 0.00138f);
static inline void IRAM_ATTR onTick(Wheel &w) {
  uint32_t now = micros();
  if (digitalRead(w.encPin) == HIGH && now - w.lastTickUs > DEBOUNCE_US) { w.periodUs = now - w.lastTickUs; w.lastTickUs = now; w.ticks++; }
}
void IRAM_ATTR isrL() { onTick(HL); }
void IRAM_ATTR isrR() { onTick(HR); }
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
  if (fabsf(target) < 0.005f) { w.integ = 0; w.kickUntil = 0; drive(w, 0); return; }
  float sgn = target > 0 ? 1 : -1;
  float kp = 0.5f / w.slope, ki = 2.5f / w.slope, err = target - v;
  w.integ = constrain(w.integ + err * DT, -80.0f / ki, 80.0f / ki);
  if (fabsf(v) < 0.02f && (w.kickUntil == 0 || millis() > w.kickUntil + 400)) w.kickUntil = millis() + 150;
  if (fabsf(v) >= 0.02f) w.kickUntil = 0;
  float kick = (w.kickUntil && millis() < w.kickUntil) ? sgn * 40 : 0;   // smaller start-up kick = smaller current surge
  drive(w, (int)(sgn * ffPwm(w, fabsf(target)) + kp * err + ki * w.integ + kick));
}
// robot frame: FRONT = sensor end. Measured 14 Dec: motor-forward drives away from sensors -> FWD = -1, no L/R swap.
int FWD = 1;                                  // 14 Dec evening: new TB6612 wiring -> motor-forward drives towards the sensors. Change with "set fwd -1" (saved).
Wheel *WL = &HL, *WR = &HR;
float tgtL = 0, tgtR = 0;
void setRobot(float vL, float vR) { tgtL = vL; tgtR = vR; control(*WL, FWD * vL); control(*WR, FWD * vR); }
void stopAll() { tgtL = tgtR = 0; drive(HL, 0); drive(HR, 0); HL.integ = HR.integ = 0; HL.speed = HR.speed = 0; }
float robotV() { return 0.5f * FWD * (WL->speed + WR->speed); }

// ================= map: path, obstacle hits, events =================
float odoX = 0, odoY = 0, odoDist = 0;
const int PATH_N = 400; float pathX[PATH_N], pathY[PATH_N]; uint32_t pathCount = 0;
const int HIT_N = 500;  float hitX[HIT_N], hitY[HIT_N]; uint32_t hitCount = 0;
struct Ev { float x, y; char type; char side; float t; };   // type: O obstacle, A avoided, C collision, S stall, X emergency
const int EV_N = 60; Ev evs[EV_N]; uint32_t evCount = 0;
int nObst = 0, nAvoided = 0, nFailed = 0, nColl = 0, nStall = 0, nCollFront = 0, nCollSide = 0, nCollBlind = 0;
float maxTurnErr = 0, sumHeadErr = 0; int nHeadErr = 0;
void addEvent(char type, char side) { Ev e = {odoX, odoY, type, side, millis() / 1000.0f}; evs[evCount % EV_N] = e; evCount++; }
void updateOdo() {
  noInterrupts(); uint32_t tl = HL.ticks, tr = HR.ticks; interrupts();
  float dl = (tl - HL.ticksPrev) * M_PER_TICK * HL.dir, dr = (tr - HR.ticksPrev) * M_PER_TICK * HR.dir;
  HL.ticksPrev = tl; HR.ticksPrev = tr;
  float ds = FWD * 0.5f * (dl + dr);
  odoX += ds * cosf(heading); odoY += ds * sinf(heading); odoDist += fabsf(ds);
  static float lx = 1e9, ly = 1e9;
  if (fabsf(odoX - lx) + fabsf(odoY - ly) > 0.02f) { pathX[pathCount % PATH_N] = odoX; pathY[pathCount % PATH_N] = odoY; pathCount++; lx = odoX; ly = odoY; }
}
void recordHits() {                                        // where the sensors see something, in the world frame
  int d[3] = {dL, dF, dR};
  for (int i = 0; i < 3; i++) {
    if (d[i] < 0 || d[i] > 1200) continue;
    float a = heading + SENS_A[i] * 0.0174533f, r = d[i] / 1000.0f;
    float sx = odoX + SENS_X[i] * cosf(heading) - SENS_Y[i] * sinf(heading);
    float sy = odoY + SENS_X[i] * sinf(heading) + SENS_Y[i] * cosf(heading);
    hitX[hitCount % HIT_N] = sx + r * cosf(a); hitY[hitCount % HIT_N] = sy + r * sinf(a); hitCount++;
  }
}
void resetMap() {
  odoX = odoY = odoDist = 0; heading = 0; pathCount = hitCount = evCount = 0;
  nObst = nAvoided = nFailed = nColl = nStall = nCollFront = nCollSide = nCollBlind = 0;
  maxTurnErr = sumHeadErr = 0; nHeadErr = 0; bumpMax = 0;
}

// ================= self-learning: adapt the behaviour from its own mistakes (saved in flash) =================
bool learnOn = true;
const float DEF_SPEED = 0.15f, DEF_TURNV = 0.15f; const int DEF_OBST = 250, DEF_SIDE = 120;
uint32_t xpMissions = 0, xpObst = 0, xpAvoided = 0, xpColl = 0, xpLessons = 0; int okStreak = 0;
const int LH_N = 20; char learnHist[LH_N][96]; uint32_t learnCount = 0;
void learnSave() {
  prefs.begin("learn", false);
  prefs.putBool("on", learnOn); prefs.putFloat("speed", CRUISE_V); prefs.putFloat("turnv", TURN_V);
  prefs.putInt("obst", OBST_MM); prefs.putInt("side", SIDE_MM); prefs.putInt("fwd", FWD); prefs.putBool("ahome", autoHome); prefs.putFloat("odo", ODO_K);
  prefs.putUInt("mis", xpMissions); prefs.putUInt("obs", xpObst); prefs.putUInt("avo", xpAvoided); prefs.putUInt("col", xpColl); prefs.putUInt("les", xpLessons);
  prefs.end();
}
void learnLoad() {
  prefs.begin("learn", true);
  learnOn = prefs.getBool("on", true); CRUISE_V = prefs.getFloat("speed", DEF_SPEED); TURN_V = prefs.getFloat("turnv", DEF_TURNV);
  OBST_MM = prefs.getInt("obst", DEF_OBST); SIDE_MM = prefs.getInt("side", DEF_SIDE); FWD = prefs.getInt("fwd", 1) < 0 ? -1 : 1; autoHome = prefs.getBool("ahome", true);
  ODO_K = prefs.getFloat("odo", 1.0f); M_PER_TICK = M_PER_TICK_BASE * ODO_K;
  xpMissions = prefs.getUInt("mis", 0); xpObst = prefs.getUInt("obs", 0); xpAvoided = prefs.getUInt("avo", 0); xpColl = prefs.getUInt("col", 0); xpLessons = prefs.getUInt("les", 0);
  prefs.end();
}
void lesson(const char *fmt, ...) {
  char tmp[90]; va_list ap; va_start(ap, fmt); vsnprintf(tmp, sizeof(tmp), fmt, ap); va_end(ap);
  snprintf(learnHist[learnCount % LH_N], 96, "%s", tmp); learnCount++; xpLessons++;
  logEv("LEARN: %s", tmp); learnSave();
}
void learnFromCollision(char side) {
  xpColl++; okStreak = 0;
  if (!learnOn) { learnSave(); return; }
  if (side == 'F') { int o = OBST_MM; float v = CRUISE_V; OBST_MM = min(OBST_MM + 40, 450); CRUISE_V = max(CRUISE_V - 0.01f, 0.08f);
    lesson("front hit -> react earlier: obstacle %d->%d mm, speed %.2f->%.2f", o, OBST_MM, v, CRUISE_V); }
  else if (side == 'L' || side == 'R') { int o = SIDE_MM; SIDE_MM = min(SIDE_MM + 30, 250); lesson("side hit -> keep wider gap: side %d->%d mm", o, SIDE_MM); }
  else { float v = CRUISE_V; CRUISE_V = max(CRUISE_V - 0.02f, 0.08f); lesson("unseen hit -> drive slower: speed %.2f->%.2f", v, CRUISE_V); }
}
void learnFromAvoid() {
  xpAvoided++; okStreak++;
  if (learnOn && okStreak >= 3) {                       // 3 clean avoidances in a row -> be a bit braver
    okStreak = 0; float v = CRUISE_V; int o = OBST_MM;
    CRUISE_V = min(CRUISE_V + 0.01f, 0.22f); OBST_MM = max(OBST_MM - 10, 200);
    lesson("3 clean avoids -> faster: speed %.2f->%.2f, obstacle %d->%d mm", v, CRUISE_V, o, OBST_MM);
  } else learnSave();
}
void learnFromTurn(float errDeg) {
  if (learnOn && errDeg > 12 && TURN_V > 0.08f) { float v = TURN_V; TURN_V = max(TURN_V - 0.02f, 0.08f); lesson("turn missed by %.0f deg -> turn slower: %.2f->%.2f", errDeg, v, TURN_V); }
}
void learnReset() {
  CRUISE_V = DEF_SPEED; TURN_V = DEF_TURNV; OBST_MM = DEF_OBST; SIDE_MM = DEF_SIDE;
  xpMissions = xpObst = xpAvoided = xpColl = xpLessons = 0; learnCount = 0; okStreak = 0; learnSave();
  logEv("LEARN: memory erased, back to factory settings");
}

// ================= modes =================
enum Mode { M_IDLE, M_ESTOP, M_MOTORTEST, M_DRIVE, M_TURN, M_MISSION, M_PINTEST, M_MANUAL };
const char *modeName[] = {"IDLE", "STOPPED", "MOTOR TEST", "DRIVE", "TURN", "MISSION", "PIN TEST", "MANUAL"};
enum Sub { S_CRUISE, S_PAUSE, S_TURN, S_BACKUP };
const char *subName[] = {"cruise", "pause", "turning", "backing up"};
Mode mode = M_IDLE; Sub sub = S_CRUISE;
uint32_t modeT0 = 0, subT0 = 0, stallSince = 0, blockedSince = 0, lastHitT = 0;
float driveTarget = 0, driveStart = 0, turnTarget = 0, ref = 0, avoidCheckDist = 0, avoidClearDist = 0; bool pendingAvoid = false;
char avoidWatch = 0;
const int WP_MAX = 40;                                    // v3.11: route of waypoints drawn on the dashboard map
float wpX[WP_MAX], wpY[WP_MAX]; int wpN = 0, wpIdx = 0; bool routeMode = false; uint32_t missionDeadline = 0;
int stickSide = 0; float stickUntil = 0, sideExtra = 0;   // v3.9: keep passing obstacles on the same side, step further each time   // v3.5: which side sensor watches the obstacle while passing it ('L', 'R' or 0 = both)
bool goalMode = false, homeMode = false; float goalX = 0, goalY = 0; const float GOAL_TOL = 0.07f;   // go-to-goal mission (v3.1)
float bestGd = 1e9; int obstAtBest = 0;                  // v3.3: give up when the goal cannot be reached
float jogL = 0, jogR = 0; uint32_t jogT = 0;             // v3.3: manual control from the dashboard (hold a button)
float wrapPi(float a) { while (a > M_PI) a -= 2 * M_PI; while (a < -M_PI) a += 2 * M_PI; return a; }
int stallStreak = 0;
int mtPhase = 0; uint32_t mtPhaseT0 = 0, mtL0 = 0, mtR0 = 0;
const char *mtNames[] = {"LEFT forward", "LEFT backward", "RIGHT forward", "RIGHT backward", "BOTH forward"};
const float mtV[5][2] = {{0.18f, 0}, {-0.18f, 0}, {0, 0.18f}, {0, -0.18f}, {0.18f, 0.18f}};

void enterMode(Mode m) {
  stopAll(); mode = m; modeT0 = subT0 = millis(); stallSince = blockedSince = 0; sub = S_CRUISE;
  digitalWrite(STBY, m == M_IDLE || m == M_ESTOP ? LOW : HIGH);
}
void finish(const char *why) { logEv("%s finished: %s", modeName[mode], why); enterMode(M_IDLE); saveBlackBox(); }
// pin test: each motor-driver pin goes HIGH (3.3 V) alone for 6 s -> measure it with a multimeter
const int PT_PIN[] = {STBY, PWMA, AIN1, AIN2, PWMB, BIN1, BIN2};
const char *PT_NAME[] = {"STBY", "PWMA", "AIN1", "AIN2", "PWMB", "BIN1", "BIN2"};
int ptStep = -1; uint32_t ptT0 = 0;
void ptAllLow() { for (int p : PT_PIN) { pinMode(p, OUTPUT); digitalWrite(p, LOW); } }
void startPinTest() { enterMode(M_PINTEST); ptStep = -1; ptT0 = 0; logEv("PIN TEST: each pin HIGH for 6 s. Black probe on GND, red probe on the pin -> expect 3.3 V on the named pin, 0 V on the others"); }
void startMotorTest() { enterMode(M_MOTORTEST); mtPhase = 0; mtPhaseT0 = millis(); noInterrupts(); mtL0 = HL.ticks; mtR0 = HR.ticks; interrupts(); logEv("Motor test started (wheels must be in the air!)"); }
void startDrive(float d) { enterMode(M_DRIVE); driveTarget = fabsf(d); driveStart = odoDist; ref = heading; logEv("Drive %.2f m straight", d); }
void startTurn(float deg) { enterMode(M_TURN); turnTarget = heading + deg * 0.0174533f; logEv("Turn %+.0f deg", deg); }
void startMission(bool keepMap = false) { xpMissions++; learnSave(); if (!keepMap) { resetMap(); ref = 0; } else ref = heading; enterMode(M_MISSION); pendingAvoid = false; stallStreak = 0; goalMode = homeMode = routeMode = false; missionDeadline = millis() + MISSION_TIME; bestGd = 1e9; obstAtBest = 0; stickSide = 0; stickUntil = 0; sideExtra = 0; if (!keepMap) logEv("Mission started: %.1f m with obstacle avoidance", MISSION_DIST); }
void startHome() { startMission(true); goalMode = homeMode = true; goalX = goalY = 0; { float dh = sqrtf(odoX * odoX + odoY * odoY); missionDeadline = millis() + max(MISSION_TIME, (uint32_t)(30000 + dh / 0.15f * 2500)); } nObst = nAvoided = nFailed = 0; logEv("RETURN HOME: start point is %.2f m away (x=%.2f y=%.2f), avoid obstacles", sqrtf(odoX * odoX + odoY * odoY), odoX, odoY); }
void setSub(Sub s);
float routeLen() { float L = 0, px = odoX, py = odoY; for (int i = wpIdx; i < wpN; i++) { L += hypotf(wpX[i] - px, wpY[i] - py); px = wpX[i]; py = wpY[i]; } return L; }
void startRoute() {                                              // v3.11: follow the drawn waypoints in the current map frame (start = 0,0)
  startMission(true); nObst = nAvoided = nFailed = 0;
  goalMode = routeMode = true; wpIdx = 0; goalX = wpX[0]; goalY = wpY[0];
  float L = routeLen(); missionDeadline = millis() + 30000 + (uint32_t)(L / 0.15f * 2500);
  logEv("ROUTE: %d point(s), %.2f m, auto return home %s", wpN, L, autoHome ? "ON" : "OFF");
}
void faceStart(float gd) {
  float tb = wrapPi(-heading);
  logEv("HOME reached: %.2f m from the start point -> turning %+.0f deg to face the start direction", gd, tb * 57.3f);
  saveBlackBox(); enterMode(M_TURN); turnTarget = heading + tb;
}
// v3.11: one place decides what happens when a goal is reached, blocked or not reachable
void goalDone(float gd, const char *why) {
  if (homeMode) { faceStart(gd); return; }
  if (routeMode && wpIdx < wpN - 1) {
    wpIdx++; goalX = wpX[wpIdx]; goalY = wpY[wpIdx];
    bestGd = 1e9; obstAtBest = nObst; stickSide = 0; sideExtra = 0;
    float d = hypotf(goalX - odoX, goalY - odoY);
    missionDeadline = millis() + 30000 + (uint32_t)(routeLen() / 0.15f * 2500);
    logEv("Waypoint %d/%d %s -> next point (%.2f, %.2f), %.2f m", wpIdx, wpN, why, goalX, goalY, d);
    setSub(S_CRUISE); return;
  }
  logEv("%s %s: %.2f m from the goal, path %.2f m, %d/%d obstacles avoided, %d collision(s)", routeMode ? "ROUTE" : "GOAL", why, gd, odoDist, nAvoided, nObst, nColl);
  if (autoHome) { logEv("AUTO RETURN HOME"); stopAll(); startHome(); return; }
  finish(why);
}
void startGoal(float gx, float gy) { startMission(); goalMode = true; goalX = gx; goalY = gy; logEv("GOAL mission: go to x=%.2f y=%.2f m (%.2f m away), avoid obstacles, stop within %.0f cm", gx, gy, sqrtf(gx * gx + gy * gy), GOAL_TOL * 100); }
// v3.10: while avoiding, never point more than 100 deg away from the goal (no driving back towards the start)
float clampToGoal(float target) {
  if (!goalMode) return target;
  float gb = atan2f(goalY - odoY, goalX - odoX);
  float d = constrain(wrapPi(target - gb), -1.75f, 1.75f);
  return heading + wrapPi(gb + d - heading);
}
void setSub(Sub s) { sub = s; subT0 = millis(); blockedSince = 0; stallSince = 0; }

bool turnStep(float target) {
  float e = target - heading;
  if (fabsf(e) < 0.06f) { stopAll(); return true; }
  float v = e > 0 ? TURN_V : -TURN_V;
  setRobot(-v, v);
  return false;
}
bool stalled(uint32_t ms) {                    // wheels commanded but not turning for ms
  bool cmd = fabsf(tgtL) > 0.01f || fabsf(tgtR) > 0.01f;
  bool moving = fabsf(HL.speed) > 0.02f || fabsf(HR.speed) > 0.02f;
  if (cmd && !moving) { if (!stallSince) stallSince = millis(); } else stallSince = 0;
  return stallSince && millis() - stallSince > ms;
}
// collision while driving forward: returns side 'F','L','R','?' or 0
char detectCollision() {
  if (millis() - subT0 < 600) return 0;                    // ignore the kick-start jolt
  bool fwd = tgtL + tgtR > 0.05f;
  char side = 0;
  if (fwd && dF > 0 && dF < 45) side = 'F';                // touching the front sensor
  if (!side && fwd && imuOK && bumpNow > BUMP_G) side = '?';
  if (!side && fwd && robotV() < 0.02f) { if (!blockedSince) blockedSince = millis(); if (millis() - blockedSince > 700) side = '?'; }
  else if (robotV() >= 0.02f) blockedSince = 0;
  if (side == '?') { if (dF > 0 && dF < 90) side = 'F'; else if (dL > 0 && dL < 70) side = 'L'; else if (dR > 0 && dR < 70) side = 'R'; }
  return side;
}
void onCollision(char side) {
  nColl++; stopAll();
  if (side == 'F') nCollFront++; else if (side == 'L' || side == 'R') nCollSide++; else nCollBlind++;
  addEvent('C', side);
  learnFromCollision(side);
  logEv("COLLISION (%s) x=%.2f y=%.2f bump %.2fg ToF L=%d F=%d R=%d",
        side == 'F' ? "front" : side == 'L' ? "left" : side == 'R' ? "right" : "unseen", odoX, odoY, bumpNow, dL, dF, dR);
  if (pendingAvoid) { nFailed++; pendingAvoid = false; logEv("-> last avoidance FAILED"); }
  saveBlackBox();
}

void runModes() {
  switch (mode) {
    case M_IDLE: case M_ESTOP: stopAll(); break;
    case M_MANUAL:
      if (millis() - jogT > 400) { stopAll(); if (millis() - jogT > 5000) { logEv("Manual control ended"); enterMode(M_IDLE); } break; }
      if (jogL + jogR > 0 && dF > 0 && dF < 120) { stopAll(); break; }      // never drive into something in front
      setRobot(jogL, jogR);
      break;
    case M_PINTEST:
      if (ptStep < 0 || millis() - ptT0 > 6000) {
        ptStep++; ptT0 = millis(); ptAllLow();
        if (ptStep >= 7) { ptAllLow(); finish("all 7 pins done"); break; }
        digitalWrite(PT_PIN[ptStep], HIGH);
        logEv("PIN TEST %d/7: %s (GPIO %d) is HIGH now - TB6612 pin %s should read 3.3 V", ptStep + 1, PT_NAME[ptStep], PT_PIN[ptStep], PT_NAME[ptStep]);
      }
      break;
    case M_MOTORTEST: {
      uint32_t t = millis() - mtPhaseT0;
      if (t < 2000) { control(HL, mtV[mtPhase][0]); control(HR, mtV[mtPhase][1]); tgtL = mtV[mtPhase][0]; tgtR = mtV[mtPhase][1]; }
      else if (t < 2100) {
        stopAll(); noInterrupts(); uint32_t l = HL.ticks, r = HR.ticks; interrupts();
        bool bad = (mtV[mtPhase][0] != 0 && l - mtL0 < 5) || (mtV[mtPhase][1] != 0 && r - mtR0 < 5);
        logEv("Motor test %d %s: ticks L=%lu R=%lu %s", mtPhase + 1, mtNames[mtPhase], (unsigned long)(l - mtL0), (unsigned long)(r - mtR0), bad ? "<< WHEEL DID NOT TURN" : "ok");
        mtPhaseT0 = millis() - 2100;
      } else if (t > 3000) {
        mtPhase++; mtPhaseT0 = millis(); noInterrupts(); mtL0 = HL.ticks; mtR0 = HR.ticks; interrupts();
        if (mtPhase >= 5) finish("all 5 steps done");
      } else stopAll();
      break;
    }
    case M_DRIVE: {
      if (dF > 0 && dF < OBST_MM) { logEv("Obstacle %d mm ahead", dF); addEvent('O', 'F'); finish("stopped before obstacle"); break; }
      char c = detectCollision(); if (c) { onCollision(c); finish("collision"); break; }
      if (odoDist - driveStart >= driveTarget) { finish("distance reached"); break; }
      float e = heading - ref; sumHeadErr += fabsf(e); nHeadErr++;
      setRobot(CRUISE_V + K_HEAD * e, CRUISE_V - K_HEAD * e);
      if (stalled(2000)) { nStall++; addEvent('S', '?'); logEv("STALL: wheels not turning (no motor power? stuck?)"); enterMode(M_ESTOP); saveBlackBox(); break; }
      if (millis() - modeT0 > 20000) finish("timeout");
      break;
    }
    case M_TURN:
      if (turnStep(turnTarget)) { finish("angle reached"); break; }
      if (stalled(2000)) { nStall++; addEvent('S', '?'); logEv("STALL while turning"); enterMode(M_ESTOP); saveBlackBox(); break; }
      if (millis() - modeT0 > 10000) finish("timeout");
      break;
    case M_MISSION:
      switch (sub) {
        case S_CRUISE: {
          if (pendingAvoid) {                                   // v3.5: keep going until the side sensor no longer sees the obstacle, +15 cm for the body
            int w = avoidWatch == 'L' ? far(dL) : avoidWatch == 'R' ? far(dR) : min(far(dL), far(dR));
            if (w < 400) avoidClearDist = odoDist + 0.15f;
          }
          if (pendingAvoid && odoDist >= max(avoidCheckDist, avoidClearDist) || pendingAvoid && odoDist >= avoidCheckDist + 0.60f) { nAvoided++; pendingAvoid = false; addEvent('A', 0); logEv("Obstacle avoided (%d/%d)", nAvoided, nObst); learnFromAvoid(); }
          char c = detectCollision();
          if (c) { onCollision(c); setSub(S_BACKUP); break; }
          float vc = CRUISE_V;
          if (goalMode) {
            float gdx = goalX - odoX, gdy = goalY - odoY, gd = sqrtf(gdx * gdx + gdy * gdy);
            bool inter = routeMode && wpIdx < wpN - 1;
            bool passed = gd < (inter ? 0.25f : 0.22f) && fabsf(wrapPi(atan2f(gdy, gdx) - heading)) > 1.4f;   // v3.5: drove just past it
            if (gd < (inter ? 0.12f : GOAL_TOL) || passed) {
              if (!inter) stopAll();
              goalDone(gd, "reached"); break;
            }
            vc = min(CRUISE_V, ((routeMode && wpIdx < wpN - 1) ? 0.10f : 0.07f) + 0.5f * gd);           // slow down near the goal
            if (!pendingAvoid) {
              float be = wrapPi(atan2f(gdy, gdx) - heading);
              if (fabsf(be) > 0.6f) { stopAll(); turnTarget = heading + be; logEv("Aim at goal: turn %+.0f deg (%.2f m to go)", be * 57.3f, gd); setSub(S_PAUSE); break; }
              ref = heading + be;
            }
          }
          // v3.5: something very close at a front corner (side sensors look 50 deg out) -> turn 35 deg away before the corner hits it
          if (millis() - subT0 > 400 && ((dL > 0 && dL < 140) || (dR > 0 && dR < 140))) {
            bool leftClose = dL > 0 && dL < 140 && (dR < 0 || dR >= 140 || dL <= dR);
            stopAll(); addEvent('O', leftClose ? 'L' : 'R');
            turnTarget = clampToGoal(heading + (leftClose ? -0.61f : 0.61f)); avoidWatch = leftClose ? 'L' : 'R';
            if (!pendingAvoid) { nObst++; xpObst++; pendingAvoid = true; }
            logEv("Close on the %s front corner (%d mm) -> turn 35 deg away", leftClose ? "LEFT" : "RIGHT", leftClose ? dL : dR);
            setSub(S_PAUSE); break;
          }
          if (dF > 0 && dF < OBST_MM) {
            stopAll(); nObst++; xpObst++; addEvent('O', 'F');
            if (goalMode) {
              float gdx = goalX - odoX, gdy = goalY - odoY, gd = sqrtf(gdx * gdx + gdy * gdy);
              float be = wrapPi(atan2f(gdy, gdx) - heading);
              if (gd < bestGd - 0.10f) { bestGd = gd; obstAtBest = nObst; }
              if (fabsf(be) < 0.5f && gd < dF / 1000.0f + 0.40f) {
                logEv("GOAL BLOCKED: an obstacle stands on/just before the goal (%.2f m away, obstacle at %d mm) - stopped here", gd, dF);
                goalDone(gd, "blocked by an obstacle"); break;
              }
              if (nObst - obstAtBest >= 6) {
                logEv("GOAL NOT REACHABLE: %d obstacles in a row without getting closer (still %.2f m away). A wall is probably in the way.", nObst - obstAtBest, gd);
                goalDone(gd, "not reachable"); break;
              }
            }
            bool goLeft = far(dL) >= far(dR);
            if (stickSide != 0 && odoDist < stickUntil) {        // v3.9: same obstacle group -> same side, and step out further
              bool want = stickSide > 0;
              if (far(want ? dL : dR) >= 250) goLeft = want;     // only if that side is not blocked
              sideExtra = min(sideExtra + 0.15f, 0.60f);
            } else sideExtra = 0;
            stickSide = goLeft ? 1 : -1; stickUntil = odoDist + 1.0f;
            turnTarget = clampToGoal(ref + (goLeft ? 1.5708f : -1.5708f)); avoidWatch = goLeft ? 'R' : 'L';
            logEv("Obstacle #%d at %d mm -> turn %s (L=%d R=%d)", nObst, dF, goLeft ? "LEFT" : "RIGHT", dL, dR);
            pendingAvoid = true; setSub(S_PAUSE); break;
          }
          float side = 0;
          if (dL > 0 && dL < SIDE_MM) side -= 0.05f;
          if (dR > 0 && dR < SIDE_MM) side += 0.05f;
          float e = heading - ref; sumHeadErr += fabsf(e); nHeadErr++;
          setRobot(vc + K_HEAD * e - side, vc - K_HEAD * e + side);
          break;
        }
        case S_PAUSE: stopAll(); if (millis() - subT0 > 300) setSub(S_TURN); break;
        case S_TURN:
          if (turnStep(turnTarget)) {
            float err = fabsf(turnTarget - heading) * 57.3f; if (err > maxTurnErr) maxTurnErr = err; learnFromTurn(err);
            ref = turnTarget; avoidCheckDist = odoDist + 0.30f + sideExtra; avoidClearDist = 0; stallStreak = 0; setSub(S_CRUISE);
          } else if (millis() - subT0 > 8000) { logEv("Turn took too long"); ref = heading; setSub(S_CRUISE); }
          break;
        case S_BACKUP:                                      // back off 0.6 s, then turn away from the hit
          setRobot(-0.12f, -0.12f);
          if (millis() - subT0 > 600) {
            stopAll();
            char last = evCount ? evs[(evCount - 1) % EV_N].side : '?';
            bool goLeft = last == 'R' ? true : last == 'L' ? false : far(dL) >= far(dR);
            turnTarget = heading + (goLeft ? 1.5708f : -1.5708f); avoidWatch = 0;
            logEv("Recovery: backed up, turning %s", goLeft ? "LEFT" : "RIGHT");
            setSub(S_PAUSE);
          }
          break;
      }
      if (mode == M_MISSION && sub != S_PAUSE && stalled(1500)) {
        nStall++; stallStreak++; addEvent('S', '?');
        logEv("STALL #%d: wheels commanded but not turning", stallStreak);
        if (stallStreak >= 3) { logEv("3 stalls in a row -> STOP (check motor power)"); enterMode(M_ESTOP); saveBlackBox(); break; }
        setSub(S_BACKUP);
      }
      if (mode == M_MISSION && !goalMode && odoDist >= MISSION_DIST) finish("mission distance reached");
      else if (mode == M_MISSION && (int32_t)(millis() - missionDeadline) > 0) finish("mission timeout");
      break;
  }
  if ((mode == M_DRIVE || (mode == M_MISSION && sub == S_CRUISE)) && dF > 0 && dF < EMERG_MM && tgtL + tgtR > 0) {
    logEv("EMERGENCY: object %d mm in front", dF); addEvent('X', 'F');
    if (mode == M_MISSION) setSub(S_BACKUP); else { enterMode(M_ESTOP); saveBlackBox(); }
  }
  if (mode != M_IDLE && mode != M_ESTOP && millis() - lastHitT > 150) { lastHitT = millis(); recordHits(); }
}

// ================= diagnosis: problems + how to fix =================
const char *resetName() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "power on"; case ESP_RST_SW: return "software / update"; case ESP_RST_PANIC: return "CRASH";
    case ESP_RST_INT_WDT: case ESP_RST_TASK_WDT: case ESP_RST_WDT: return "WATCHDOG";
    case ESP_RST_BROWNOUT: return "BROWN-OUT"; case ESP_RST_EXT: return "reset button"; default: return "other";
  }
}
uint32_t bootCount = 0, brownouts = 0; float loopHz = 0; float chipTemp = 0, chipTempMax = 0;
String jsonEsc(const String &s) {
  String o;
  for (unsigned i = 0; i < s.length(); i++) { char c = s[i]; if (c == '"' || c == '\\') o += '\\'; if (c == '\n') { o += "\\n"; continue; } if ((uint8_t)c >= 32) o += c; }
  return o;
}
String diagJson() {
  String o = "["; bool first = true;
  auto add = [&](const char *lvl, const String &problem, const String &fix) {
    if (!first) o += ","; first = false;
    o += "{\"l\":\"" + String(lvl) + "\",\"p\":\"" + jsonEsc(problem) + "\",\"f\":\"" + jsonEsc(fix) + "\"}";
  };
  if (!okF) add("bad", "FRONT ToF not working", "Check FRONT sensor wires: VIN-3V3, GND, SDA-GPIO9, SCL-GPIO8, XSHUT-GPIO13. Then press reset.");
  if (!okL) add("bad", "LEFT ToF not working", "Push the LEFT sensor header in firmly (XSHUT-GPIO12). Then press reset.");
  if (!okR) add("bad", "RIGHT ToF not working", "Check RIGHT sensor wires (its XSHUT stays unconnected). Unplug power for 10 s.");
  if (!imuOK) add("bad", "IMU (MPU6050) not found", "Re-seat MPU wires: VCC-3V3, GND, SDA-GPIO9, SCL-GPIO8. Heading hold is off without it.");
  if (esp_reset_reason() == ESP_RST_BROWNOUT || brownouts > 0)
    add("bad", "Brown-out: 5 V dipped " + String(brownouts) + " time(s) and the ESP32 restarted", "Motors pull too much from the LM2596. Put the 470uF capacitor on VM-GND, use short thick wires, or feed VM straight from the battery switch.");
  if (esp_reset_reason() == ESP_RST_PANIC || esp_reset_reason() == ESP_RST_TASK_WDT) add("bad", String("Last restart was a ") + resetName(), "Copy the log and send it to Claude - this is a software bug.");
  if (nStall > 0) add("bad", String(nStall) + " stall(s): wheels commanded but not turning", "Is the battery switch ON and VM = 5 V? Wheels blocked or chassis touching the floor? Battery low?");
  if (nCollFront > 0) add("warn", String(nCollFront) + " front collision(s)", "Obstacle seen too late: raise 'Obstacle mm' (300-350) or lower the speed (0.10-0.12 m/s).");
  if (nCollSide > 0) add("warn", String(nCollSide) + " side collision(s) while passing or turning", "Raise 'Side mm' (160) so it steers away earlier; check the corner sensors point outwards.");
  if (nCollBlind > 0) add("warn", String(nCollBlind) + " collision(s) the sensors did not see", "Obstacle is lower/higher than the ToF beam, thin, black or shiny. Use a taller matt obstacle or lower the sensors.");
  if (maxTurnErr > 10) add("warn", "Turns miss the target by up to " + String(maxTurnErr, 0) + " deg", "Lower 'Turn speed' (0.10) so the robot does not overshoot.");
  if (nHeadErr > 50 && sumHeadErr / nHeadErr * 57.3f > 6) add("warn", "Robot weaves while driving straight (avg " + String(sumHeadErr / nHeadErr * 57.3f, 1) + " deg off)", "Calibrate the gyro with the robot still; check that both wheels are tight on the shafts.");
  if (bumpMax > 1.5f) add("info", "Strong shocks up to " + String(bumpMax, 1) + " g", "Check that sensors and breadboard are firmly fixed.");
  if (chipTemp > 80) add("bad", "ESP32 chip is hot: " + String(chipTemp, 0) + " C (max " + String(chipTempMax, 0) + " C)", "This board was damaged by a short. Give it air, avoid long runs; at 90 C the robot stops by itself. Replace the ESP32 when possible.");
  if (loopHz > 0 && loopHz < 40) add("warn", "Control loop slow (" + String(loopHz, 0) + " Hz, want 50)", "Close extra dashboard tabs; a WiFi scan pauses the loop.");
  if (WiFi.status() == WL_CONNECTED && WiFi.RSSI() < -78) add("info", "Weak WiFi (" + String(WiFi.RSSI()) + " dBm)", "Move the hotspot/router closer, or use the robot hotspot Robot-01.");
  if (nObst > 0) add(nFailed == 0 && nColl == 0 ? "ok" : "info", "Avoidance: " + String(nAvoided) + " of " + String(nObst) + " obstacles avoided, " + String(nColl) + " collision(s)", nColl ? "The red X marks on the map show where it hit." : "All good.");
  if (first) add("ok", "No problems detected", "Everything looks fine.");
  return o + "]";
}

// ================= WiFi =================
WiFiMulti *wifiMulti = nullptr; WebServer server(80);
uint32_t otaBytes = 0; String otaErr = "";
const int NET_MAX = 5; String netS[NET_MAX], netP[NET_MAX]; int netN = 0;
void loadNets() {
  prefs.begin("wifi", true); netN = prefs.getInt("n", 0);
  for (int i = 0; i < netN; i++) { netS[i] = prefs.getString(("s" + String(i)).c_str(), ""); netP[i] = prefs.getString(("p" + String(i)).c_str(), ""); }
  prefs.end();
}
void saveNets() {
  prefs.begin("wifi", false); prefs.clear(); prefs.putInt("n", netN);
  for (int i = 0; i < netN; i++) { prefs.putString(("s" + String(i)).c_str(), netS[i]); prefs.putString(("p" + String(i)).c_str(), netP[i]); }
  prefs.end();
}
void rebuildMulti() { delete wifiMulti; wifiMulti = new WiFiMulti(); for (int i = 0; i < netN; i++) wifiMulti->addAP(netS[i].c_str(), netP[i].c_str()); }
uint32_t lastWifiTry = 0; bool wasConnected = false;
String addNet(const String &s, const String &p) {
  if (!s.length()) return "no WiFi name";
  int i; for (i = 0; i < netN; i++) if (netS[i] == s) break;
  if (i == netN) { if (netN >= NET_MAX) return "max 5 networks - delete one first"; netN++; }
  netS[i] = s; netP[i] = p; saveNets(); rebuildMulti(); lastWifiTry = 0;
  logEv("WiFi '%s' saved - joining...", s.c_str());
  return "saved - the robot will join in a few seconds";
}
void wifiTick() {
  bool c = WiFi.status() == WL_CONNECTED;
  if (c && !wasConnected) {
    logEv("WiFi joined '%s' -> http://%s or http://%s.local", WiFi.SSID().c_str(), WiFi.localIP().toString().c_str(), HOSTNAME);
    static bool md = false; if (!md) { md = MDNS.begin(HOSTNAME); if (md) MDNS.addService("http", "tcp", 80); }
  }
  if (!c && wasConnected) logEv("WiFi lost");
  wasConnected = c;
  if (!c && netN > 0 && (mode == M_IDLE || mode == M_ESTOP) && millis() - lastWifiTry > 15000) { lastWifiTry = millis(); wifiMulti->run(2500); }
}

// ================= console commands (browser console + USB Serial) =================
void i2cScan() { String s = "I2C:"; for (uint8_t a = 1; a < 127; a++) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) s += " 0x" + String(a, HEX); } logEv("%s", s.c_str()); }
String runCmd(String line) {
  line.trim(); if (!line.length()) return "";
  if (line.startsWith("wifi ") && line.lastIndexOf(' ') > 5) logEv("> %s ********", line.substring(0, line.lastIndexOf(' ')).c_str());
  else logEv("> %s", line.c_str());
  int sp = line.indexOf(' ');
  String c = sp < 0 ? line : line.substring(0, sp), a = sp < 0 ? String("") : line.substring(sp + 1);
  a.trim(); c.toLowerCase();
  if (c == "stop") { enterMode(M_ESTOP); logEv("STOP"); saveBlackBox(); return "ok"; }
  if (c == "ready" || c == "idle") { enterMode(M_IDLE); logEv("Ready"); return "ok"; }
  if (c == "help") {
    logEv("commands: stop | ready | motortest | pintest | drive <m> | turn <deg> | mission | mission <x> <y> (go to goal, m) | home (return to start) | route x1 y1 x2 y2 ... | autohome on/off | calib | reset | status | i2c | net | prevlog | reboot");
    logEv("wifi: wifi <name> <password>  |  wifi del <n>   learning: learn | learn on | learn off | learn reset");
    logEv("settings: set speed|obst|side|turnv|bump|mdist|fwd <value>");
    return "ok";
  }
  if (c == "status") { logEv("mode %s | ToF L=%d F=%d R=%d | head %.1f | x=%.2f y=%.2f | dist %.2f | %.0f Hz", modeName[mode], dL, dF, dR, heading * 57.3f, odoX, odoY, odoDist, loopHz); return "ok"; }
  if (c == "i2c") { i2cScan(); return "ok"; }
  if (c == "encwatch") {                               // 10 s: count raw level changes on both encoder pins
    int lastL = digitalRead(ENC_L), lastR = digitalRead(ENC_R), chL = 0, chR = 0, hiL = 0, hiR = 0, n = 0;
    logEv("encwatch: turn the wheels by hand for 10 s ... (left pin %d, right pin %d)", ENC_L, ENC_R);
    for (uint32_t t0 = millis(); millis() - t0 < 10000; delay(1)) {
      int l = digitalRead(ENC_L), r = digitalRead(ENC_R); n++; hiL += l; hiR += r;
      if (l != lastL) { chL++; lastL = l; } if (r != lastR) { chR++; lastR = r; }
      if (n % 200 == 0) server.handleClient();
    }
    logEv("encwatch: LEFT changes %d (HIGH %d%% of time) | RIGHT changes %d (HIGH %d%% of time)", chL, hiL * 100 / n, chR, hiR * 100 / n);
    return "ok";
  }
  if (c == "learn") {
    if (a == "on") { learnOn = true; learnSave(); logEv("Self-learning ON"); }
    else if (a == "off") { learnOn = false; learnSave(); logEv("Self-learning OFF (settings frozen)"); }
    else if (a == "reset") learnReset();
    else logEv("learning %s | speed %.2f obst %d side %d turnv %.2f | missions %lu obstacles %lu avoided %lu hits %lu lessons %lu",
               learnOn ? "ON" : "OFF", CRUISE_V, OBST_MM, SIDE_MM, TURN_V, (unsigned long)xpMissions, (unsigned long)xpObst, (unsigned long)xpAvoided, (unsigned long)xpColl, (unsigned long)xpLessons);
    return "ok";
  }
  if (c == "net") {
    logEv("Hotspot %s IP %s, %d device(s) connected, channel %d", AP_SSID, WiFi.softAPIP().toString().c_str(), (int)WiFi.softAPgetStationNum(), (int)WiFi.channel());
    logEv("Home WiFi: %s", WiFi.status() == WL_CONNECTED ? (WiFi.SSID() + " IP " + WiFi.localIP().toString() + " " + String(WiFi.RSSI()) + " dBm").c_str() : "not connected");
    for (int i = 0; i < netN; i++) logEv("saved %d: %s", i, netS[i].c_str());
    return "ok";
  }
  if (c == "wifi") {                                   // wifi <name> <password>   |  wifi del <n>
    if (a.startsWith("del ")) { int i = a.substring(4).toInt(); if (i < 0 || i >= netN) return "bad index";
      logEv("WiFi '%s' removed", netS[i].c_str()); for (int k = i; k < netN - 1; k++) { netS[k] = netS[k + 1]; netP[k] = netP[k + 1]; } netN--; saveNets(); rebuildMulti(); return "deleted"; }
    int k = a.lastIndexOf(' ');
    String r = k < 0 ? addNet(a, "") : addNet(a.substring(0, k), a.substring(k + 1));
    logEv("%s", r.c_str()); return r;
  }
  if (c == "prevlog") {
    int s = 0;
    while (s < (int)prevLog.length()) { int e = prevLog.indexOf('\n', s); if (e < 0) e = prevLog.length(); logEv("prev| %s", prevLog.substring(s, e).c_str()); s = e + 1; }
    return "ok";
  }
  if (c == "reboot") { logEv("Rebooting..."); saveBlackBox(); delay(300); ESP.restart(); }
  if (c == "set") {
    int s2 = a.indexOf(' '); if (s2 < 0) return "use: set <name> <value>";
    String k = a.substring(0, s2); float v = a.substring(s2 + 1).toFloat(); k.toLowerCase();
    if (k == "speed") CRUISE_V = constrain(v, 0.05f, 0.30f);
    else if (k == "obst") OBST_MM = constrain((int)v, 120, 600);
    else if (k == "side") SIDE_MM = constrain((int)v, 50, 300);
    else if (k == "turnv") TURN_V = constrain(v, 0.06f, 0.25f);
    else if (k == "bump") BUMP_G = constrain(v, 0.2f, 3.0f);
    else if (k == "mdist") MISSION_DIST = constrain(v, 0.3f, 20.0f);
    else if (k == "odo") { ODO_K = constrain(v, 0.5f, 2.0f); M_PER_TICK = M_PER_TICK_BASE * ODO_K; logEv("Distance calibration odo = %.3f", ODO_K); }
    else if (k == "fwd") { FWD = v < 0 ? -1 : 1; logEv("Motor direction FWD = %d", FWD); }
    else return "unknown setting";
    logEv("Settings: speed %.2f, obst %d, side %d, turnv %.2f, bump %.1f, mission %.1f m, odo %.3f", CRUISE_V, OBST_MM, SIDE_MM, TURN_V, BUMP_G, MISSION_DIST, ODO_K);
    learnSave();
    return "ok";
  }
  if (mode != M_IDLE && mode != M_ESTOP && mode != M_MANUAL) return "busy - press STOP first";
  if (c == "motortest") { startMotorTest(); return "ok"; }
  if (c == "pintest") { startPinTest(); return "ok"; }
  if (c == "drive") { startDrive(a.length() ? a.toFloat() : 0.5f); return "ok"; }
  if (c == "turn") { startTurn(a.length() ? a.toFloat() : 90); return "ok"; }
  if (c == "mission") { a.trim(); int sp = a.indexOf(' '); if (sp > 0) startGoal(a.substring(0, sp).toFloat(), a.substring(sp + 1).toFloat()); else startMission(); return "ok"; }
  if (c == "route") {                                         // route x1 y1 x2 y2 ... (metres, map frame: x forward, y left of the start)
    wpN = 0; a.trim();
    while (a.length() && wpN < WP_MAX) {
      int s1 = a.indexOf(' '); if (s1 < 0) break;
      float x = a.substring(0, s1).toFloat(); a = a.substring(s1 + 1); a.trim();
      int s2 = a.indexOf(' '); float y = (s2 < 0 ? a : a.substring(0, s2)).toFloat(); a = s2 < 0 ? String("") : a.substring(s2 + 1); a.trim();
      wpX[wpN] = constrain(x, -5.0f, 5.0f); wpY[wpN] = constrain(y, -5.0f, 5.0f); wpN++;
    }
    if (wpN < 1) return "usage: route x1 y1 [x2 y2 ...]";
    startRoute(); return "ok";
  }
  if (c == "autohome") { autoHome = !(a == "off" || a == "0"); learnSave(); logEv("Auto return home after a goal/route: %s", autoHome ? "ON" : "OFF"); return autoHome ? "on" : "off"; }
  if (c == "home") { if (sqrtf(odoX * odoX + odoY * odoY) < GOAL_TOL) { if (fabsf(wrapPi(-heading)) < 0.06f) { logEv("Already at the start point, facing forward"); return "already home"; } logEv("At the start point -> turning to face the start direction"); enterMode(M_TURN); turnTarget = heading + wrapPi(-heading); return "ok"; } startHome(); return "ok"; }
  if (c == "calib") { calibrateGyro(); return "ok"; }
  if (c == "reset") { resetMap(); logEv("Map and counters reset"); return "ok"; }
  logEv("unknown command '%s' - type help", c.c_str());
  return "unknown command";
}

// ================= web =================
extern const char PAGE[];
void handleState() {
  char b[1300];
  noInterrupts(); uint32_t tl = HL.ticks, tr = HR.ticks; interrupts();
  snprintf(b, sizeof(b),
    "{\"fw\":\"%s\",\"mode\":\"%s\",\"sub\":\"%s\",\"t\":%.1f,\"dL\":%d,\"dF\":%d,\"dR\":%d,\"okL\":%d,\"okF\":%d,\"okR\":%d,"
    "\"imu\":%d,\"head\":%.1f,\"gz\":%.1f,\"bump\":%.2f,\"bumpMax\":%.2f,\"accZ\":%d,\"vL\":%.3f,\"vR\":%.3f,\"tL\":%.3f,\"tR\":%.3f,\"pwmL\":%d,\"pwmR\":%d,"
    "\"ticksL\":%lu,\"ticksR\":%lu,\"x\":%.3f,\"y\":%.3f,\"dist\":%.3f,\"goal\":%d,\"gx\":%.2f,\"gy\":%.2f,\"route\":%d,\"wp\":%d,\"wpn\":%d,\"ahome\":%d,"
    "\"obst\":%d,\"avoided\":%d,\"failed\":%d,\"coll\":%d,\"stall\":%d,"
    "\"temp\":%.0f,\"eL\":%d,\"eR\":%d,\"reset\":\"%s\",\"boots\":%lu,\"brown\":%lu,\"heap\":%u,\"hz\":%.0f,"
    "\"sta\":%d,\"ssid\":\"%s\",\"ip\":\"%s\",\"rssi\":%d,\"apn\":%d,"
    "\"set\":{\"speed\":%.2f,\"obst\":%d,\"side\":%d,\"turnv\":%.2f,\"bump\":%.1f,\"mdist\":%.1f,\"odo\":%.3f}}",
    FW_VERSION, modeName[mode], mode == M_MISSION ? subName[sub] : "", millis() / 1000.0f, dL, dF, dR, okL, okF, okR,
    imuOK, heading * 57.2958f, gzNow, bumpNow, bumpMax, accZ, WL->speed * FWD, WR->speed * FWD, tgtL, tgtR, WL->pwmOut, WR->pwmOut,
    (unsigned long)tl, (unsigned long)tr, odoX, odoY, odoDist, (int)(goalMode && mode == M_MISSION), goalX, goalY, (int)(routeMode && mode == M_MISSION), wpIdx, wpN, (int)autoHome,
    nObst, nAvoided, nFailed, nColl, nStall,
    chipTemp, digitalRead(ENC_L), digitalRead(ENC_R), resetName(), (unsigned long)bootCount, (unsigned long)brownouts, (unsigned)ESP.getFreeHeap(), loopHz,
    WiFi.status() == WL_CONNECTED, jsonEsc(WiFi.SSID()).c_str(), WiFi.localIP().toString().c_str(), (int)WiFi.RSSI(), (int)WiFi.softAPgetStationNum(),
    CRUISE_V, OBST_MM, SIDE_MM, TURN_V, BUMP_G, MISSION_DIST, ODO_K);
  server.send(200, "application/json", b);
}
uint32_t clampSince(uint32_t since, uint32_t count, uint32_t n) { if (since > count) since = 0; return (count > n && since < count - n) ? count - n : since; }
void handleLog() {
  uint32_t s = clampSince(server.arg("since").toInt(), logCount, LOG_N);
  String o = "{\"next\":" + String(logCount) + ",\"lines\":[";
  for (uint32_t i = s; i < logCount; i++) { if (i > s) o += ","; o += "\"" + jsonEsc(String(logBuf[i % LOG_N])) + "\""; }
  server.send(200, "application/json", o + "]}");
}
void handleMap() {                                          // incremental: only new path points, hits and events
  uint32_t p = clampSince(server.arg("p").toInt(), pathCount, PATH_N);
  uint32_t h = clampSince(server.arg("h").toInt(), hitCount, HIT_N);
  uint32_t e = clampSince(server.arg("e").toInt(), evCount, EV_N);
  String o = "{\"p\":" + String(pathCount) + ",\"h\":" + String(hitCount) + ",\"e\":" + String(evCount) + ",\"path\":[";
  for (uint32_t i = p; i < pathCount; i++) { if (i > p) o += ","; o += "[" + String(pathX[i % PATH_N], 3) + "," + String(pathY[i % PATH_N], 3) + "]"; }
  o += "],\"hits\":[";
  for (uint32_t i = h; i < hitCount; i++) { if (i > h) o += ","; o += "[" + String(hitX[i % HIT_N], 3) + "," + String(hitY[i % HIT_N], 3) + "]"; }
  o += "],\"ev\":[";
  for (uint32_t i = e; i < evCount; i++) {
    Ev &v = evs[i % EV_N]; if (i > e) o += ",";
    o += "[" + String(v.x, 3) + "," + String(v.y, 3) + ",\"" + String(v.type) + "\",\"" + String(v.side ? v.side : '-') + "\"," + String(v.t, 1) + "]";
  }
  server.send(200, "application/json", o + "]}");
}
void handleScan() {
  if (mode != M_IDLE && mode != M_ESTOP) { server.send(409, "application/json", "[]"); return; }
  int n = WiFi.scanNetworks(); String o = "[";
  for (int i = 0; i < n; i++) { if (i) o += ","; o += "{\"s\":\"" + jsonEsc(WiFi.SSID(i)) + "\",\"r\":" + String(WiFi.RSSI(i)) + "}"; }
  WiFi.scanDelete(); server.send(200, "application/json", o + "]");
}
void handleNets() { String o = "["; for (int i = 0; i < netN; i++) { if (i) o += ","; o += "\"" + jsonEsc(netS[i]) + "\""; } server.send(200, "application/json", o + "]"); }
void handleAdd() {
  String r = addNet(server.arg("s"), server.arg("p"));
  server.send(r.startsWith("saved") ? 200 : 400, "text/plain", r);
}
void handleDel() {
  int i = server.arg("i").toInt();
  if (i < 0 || i >= netN) { server.send(400, "text/plain", "bad index"); return; }
  logEv("WiFi '%s' removed", netS[i].c_str());
  for (int k = i; k < netN - 1; k++) { netS[k] = netS[k + 1]; netP[k] = netP[k + 1]; }
  netN--; saveNets(); rebuildMulti(); server.send(200, "text/plain", "deleted");
}

// ================= setup / loop =================
void setup() {
  Serial.begin(115200);
  int outs[] = {PWMA, AIN1, AIN2, PWMB, BIN1, BIN2, STBY};
  for (int p : outs) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  pinMode(ENC_L, INPUT_PULLUP); pinMode(ENC_R, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_L), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_R), isrR, CHANGE);
  led(40, 30, 0);
  delay(1500);
  prefs.begin("sys", false);
  bootCount = prefs.getUInt("boots", 0) + 1; prefs.putUInt("boots", bootCount);
  brownouts = prefs.getUInt("brown", 0) + (esp_reset_reason() == ESP_RST_BROWNOUT ? 1 : 0); prefs.putUInt("brown", brownouts);
  prefs.end();
  prefs.begin("bbox", true); prevLog = prefs.getString("log", ""); prefs.end();
  logEv("===== M10 ROBOT DASHBOARD %s ===== boot #%lu, reset reason: %s", FW_VERSION, (unsigned long)bootCount, resetName());
  if (prevLog.length()) logEv("Black box of the previous run is saved (type prevlog or see the dashboard)");

  learnLoad();
  logEv("ESP32 chip temperature at boot: %.0f C", temperatureRead());
  logEv("Learned settings: speed %.2f, obstacle %d mm, side %d mm, turn %.2f (learning %s, %lu lessons so far)", CRUISE_V, OBST_MM, SIDE_MM, TURN_V, learnOn ? "ON" : "OFF", (unsigned long)xpLessons);
  Wire.begin(SDA_PIN, SCL_PIN, 400000);
  tofInit(); imuInit();
  calibrateGyro();

  WiFi.onEvent([](WiFiEvent_t ev, WiFiEventInfo_t info) {
    if (ev == ARDUINO_EVENT_WIFI_AP_STACONNECTED) logEv("Hotspot: a device connected");
    else if (ev == ARDUINO_EVENT_WIFI_AP_STAIPASSIGNED) logEv("Hotspot: device got IP %s -> open http://192.168.4.1", IPAddress(info.wifi_ap_staipassigned.ip.addr).toString().c_str());
    else if (ev == ARDUINO_EVENT_WIFI_AP_STADISCONNECTED) logEv("Hotspot: a device left");
  });
  WiFi.setHostname(HOSTNAME);
  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false);                                // v3.6: no WiFi power saving -> fast, steady replies on phone hotspots
  WiFi.softAP(AP_SSID, AP_PASS);
  logEv("Robot WiFi '%s' (password %s) -> http://%s", AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str());
  loadNets(); rebuildMulti();
  if (netN) { logEv("Trying %d saved WiFi network(s)...", netN); wifiMulti->run(8000); }
  else logEv("No saved WiFi yet - add one in the dashboard (WiFi card)");

  server.on("/", []() { server.send(200, "text/html", PAGE); });
  server.on("/api/state", handleState);
  server.on("/api/log", handleLog);
  server.on("/api/map", handleMap);
  server.on("/api/diag", []() { server.send(200, "application/json", diagJson()); });
  server.on("/api/learn", []() {
    String o = "{\"on\":" + String(learnOn) + ",\"speed\":" + String(CRUISE_V, 2) + ",\"obst\":" + String(OBST_MM) + ",\"side\":" + String(SIDE_MM) + ",\"turnv\":" + String(TURN_V, 2) +
      ",\"def\":{\"speed\":" + String(DEF_SPEED, 2) + ",\"obst\":" + String(DEF_OBST) + ",\"side\":" + String(DEF_SIDE) + ",\"turnv\":" + String(DEF_TURNV, 2) + "}" +
      ",\"missions\":" + String(xpMissions) + ",\"obstacles\":" + String(xpObst) + ",\"avoided\":" + String(xpAvoided) + ",\"hits\":" + String(xpColl) + ",\"lessons\":" + String(xpLessons) + ",\"hist\":[";
    uint32_t from = learnCount > LH_N ? learnCount - LH_N : 0;
    for (uint32_t i = from; i < learnCount; i++) { if (i > from) o += ","; o += "\"" + jsonEsc(String(learnHist[i % LH_N])) + "\""; }
    server.send(200, "application/json", o + "]}");
  });
  server.on("/api/prevlog", []() { server.send(200, "text/plain", prevLog); });
  server.on("/api/jog", []() {                       // manual control: d = f / b / l / r / s, resend every ~150 ms while held
    String d = server.arg("d");
    float v = CRUISE_V < 0.12f ? 0.12f : CRUISE_V, t = 0.10f;
    float l = 0, r = 0;
    if (d == "f") { l = r = v; } else if (d == "b") { l = r = -0.12f; } else if (d == "l") { l = -t; r = t; } else if (d == "r") { l = t; r = -t; }
    if (l == 0 && r == 0) { jogL = jogR = 0; if (mode == M_MANUAL) stopAll(); server.send(200, "text/plain", "stop"); return; }
    if (mode != M_MANUAL) { enterMode(M_MANUAL); logEv("Manual control (hold the arrow buttons)"); }
    jogL = l; jogR = r; jogT = millis();
    server.send(200, "text/plain", "ok");
  });
  server.on("/api/cli", []() { server.send(200, "text/plain", runCmd(server.arg("c"))); });
  server.on("/api/wifi/scan", handleScan);
  server.on("/api/wifi/list", handleNets);
  server.on("/api/wifi/add", HTTP_POST, handleAdd);
  server.on("/api/wifi/del", handleDel);
  // firmware upload over WiFi: POST a .bin to /update-robot1234 (PlatformIO env "ota" does this with curl)
  server.on("/update-robot1234", HTTP_GET, []() {
    server.send(200, "text/html", "<form method=POST enctype=multipart/form-data><input type=file name=firmware accept=.bin><input type=submit value=Upload></form>");
  });
  server.on("/update-robot1234", HTTP_POST, []() {
    bool ok = otaBytes > 0 && otaErr.length() == 0;
    server.sendHeader("Connection", "close");
    server.send(ok ? 200 : 500, "text/plain", ok ? String("OK ") + otaBytes + " bytes - rebooting\n" : "FAIL: " + otaErr + "\n");
    if (ok) { delay(500); ESP.restart(); }
  }, []() {
    HTTPUpload &u = server.upload();
    if (u.status == UPLOAD_FILE_START) {
      enterMode(M_ESTOP); otaBytes = 0; otaErr = "";
      logEv("OTA: receiving %s ...", u.filename.c_str());
      if (!Update.begin(UPDATE_SIZE_UNKNOWN)) { otaErr = Update.errorString(); logEv("OTA begin failed: %s", otaErr.c_str()); }
    } else if (u.status == UPLOAD_FILE_WRITE) {
      if (!otaErr.length()) { if (Update.write(u.buf, u.currentSize) != u.currentSize) { otaErr = Update.errorString(); logEv("OTA write failed: %s", otaErr.c_str()); } else otaBytes += u.currentSize; }
    } else if (u.status == UPLOAD_FILE_END) {
      if (!otaErr.length()) { if (Update.end(true)) logEv("OTA: %lu bytes OK - restarting", (unsigned long)otaBytes); else { otaErr = Update.errorString(); logEv("OTA end failed: %s", otaErr.c_str()); } }
      saveBlackBox();
    } else if (u.status == UPLOAD_FILE_ABORTED) { Update.abort(); otaErr = "upload aborted"; logEv("OTA aborted"); }
  });
  server.begin();

  ArduinoOTA.setHostname(HOSTNAME);
  ArduinoOTA.setPassword(AP_PASS);
  ArduinoOTA.onStart([]() { enterMode(M_ESTOP); logEv("OTA update started - motors off"); saveBlackBox(); });
  ArduinoOTA.onError([](ota_error_t e) { logEv("OTA error %d", (int)e); });
  ArduinoOTA.begin();

  enterMode(M_IDLE);
  logEv("Ready. Type help in the console for commands.");
}

void loop() {
  static uint32_t t = millis(), n = 0, tHz = millis(), lastBB = 0;
  static String serialLine;
  server.handleClient();
  ArduinoOTA.handle();
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { if (serialLine.length()) runCmd(serialLine); serialLine = ""; } else serialLine += ch;
  }
  updateHeading(); pollAll(); updateOdo();
  if (imuOK) { readAccel(); if ((mode == M_DRIVE || mode == M_MISSION) && bumpNow > bumpMax) bumpMax = bumpNow; }
  runModes();
  wifiTick();
  if (mode == M_MISSION && millis() - lastBB > 10000) { lastBB = millis(); saveBlackBox(); }
  bool fault = !(okL && okF && okR && imuOK);
  if (mode == M_ESTOP) led(60, 0, 0);
  else if (mode == M_MISSION && sub != S_CRUISE) led(40, 0, 50);
  else if (mode != M_IDLE) led(0, 0, 60);
  else if (fault) led((millis() / 300) % 2 ? 60 : 0, 0, 0);
  else led(0, 40, 0);
  n++; if (millis() - tHz >= 1000) { loopHz = n * 1000.0f / (millis() - tHz); n = 0; tHz = millis();
    chipTemp = temperatureRead(); if (chipTemp > chipTempMax) chipTempMax = chipTemp;
    static uint32_t lastHotLog = 0;
    if (chipTemp > 90 && mode != M_ESTOP && mode != M_IDLE) { logEv("OVERHEAT %.0f C -> STOP to protect the ESP32", chipTemp); enterMode(M_ESTOP); saveBlackBox(); }
    else if (chipTemp > 85 && millis() - lastHotLog > 30000) { lastHotLog = millis(); logEv("WARNING: ESP32 chip %.0f C", chipTemp); }
  }
  while (millis() - t < (uint32_t)(DT * 1000)) server.handleClient();
  t = millis();
}

// ================= dashboard page =================
const char PAGE[] = R"HTML(<!DOCTYPE html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Robot-01 Dashboard</title><style>
:root{--bg:#0f1419;--card:#1a2129;--line:#2a333d;--txt:#e6edf3;--mut:#8b98a5;--ok:#3fb950;--bad:#f85149;--warn:#d29922;--acc:#58a6ff}
*{box-sizing:border-box}body{margin:0;font:14px system-ui,sans-serif;background:var(--bg);color:var(--txt)}
header{display:flex;align-items:center;gap:10px;padding:10px 14px;border-bottom:1px solid var(--line);flex-wrap:wrap;position:sticky;top:0;background:var(--bg);z-index:2}
h1{font-size:18px;margin:0}.pill{padding:3px 10px;border-radius:99px;font-size:12px;background:var(--line)}
.ok{color:var(--ok)}.bad{color:var(--bad)}.warn{color:var(--warn)}.info{color:var(--acc)}
main{display:grid;grid-template-columns:repeat(auto-fit,minmax(330px,1fr));gap:12px;padding:12px}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:12px}.wide{grid-column:1/-1}
.card h2{font-size:13px;color:var(--mut);margin:0 0 10px;text-transform:uppercase;letter-spacing:.05em}
.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
.kv{background:#11161c;border-radius:8px;padding:8px}.kv b{display:block;font-size:19px;font-variant-numeric:tabular-nums}.kv span{font-size:11px;color:var(--mut)}
canvas{width:100%;background:#11161c;border-radius:8px;display:block}
button{background:#21262d;color:var(--txt);border:1px solid var(--line);border-radius:8px;padding:9px 11px;font-size:14px;cursor:pointer;margin:3px}
button:hover{border-color:var(--acc)}.stop{background:#da3633;border-color:#da3633;font-weight:700;width:100%;font-size:18px;padding:13px}
.go{background:#238636;border-color:#238636}
input,select{background:#11161c;color:var(--txt);border:1px solid var(--line);border-radius:6px;padding:8px;width:100%;margin:3px 0}
.chips{display:flex;flex-wrap:wrap;gap:4px;margin-top:6px}.chips button{margin:0;padding:6px 10px;font-size:13px;border-radius:16px}.chips .red{background:#da3633;border-color:#da3633;font-weight:700}.chips .grn{border-color:#2ea043;color:#3fb950}.chips small{width:100%;color:#8b949e;margin-top:4px}
.pad{width:100%;margin:6px 0}.padg{display:grid;grid-template-columns:repeat(3,64px);gap:6px;margin:4px 0}.pb,.chips .pb{width:64px;height:52px;margin:0;font-size:22px;touch-action:none;user-select:none}.pb:active{background:#1f6feb}.pb.red{background:#da3633;border-color:#da3633}.home,.chips .home{background:#238636;border-color:#2ea043;font-weight:700;margin:4px 0}
.plan{display:flex;flex-wrap:wrap;align-items:center;gap:6px;margin:8px 0 4px}.plan button{margin:0}.plan .on{background:#1f6feb;border-color:#1f6feb}.ah{display:flex;align-items:center;gap:4px;font-size:14px}.ah input{width:auto;margin:0}#rinfo{color:#e3b341;font-size:13px}.mut{color:#8b98a5}
.con{height:260px;overflow:auto;font:12px ui-monospace,monospace;background:#0b0f14;border-radius:8px;padding:8px;white-space:pre-wrap}
.row{display:flex;gap:6px;align-items:center}.row>*{flex:1}small{color:var(--mut)}
.dg{border-left:4px solid var(--line);padding:6px 10px;margin:6px 0;background:#11161c;border-radius:6px}.dg b{display:block}
.dg.bad{border-color:var(--bad)}.dg.warn{border-color:var(--warn)}.dg.ok{border-color:var(--ok)}.dg.info{border-color:var(--acc)}
.legend span{margin-right:12px;font-size:12px}
</style></head><body>
<header><h1>🤖 Robot-01</h1><span class="pill" id="mode">-</span><span class="pill" id="conn">connecting…</span><span class="pill" id="up">-</span><span class="pill" id="wifi">-</span></header>
<main>
<div class="card wide"><h2>Live map</h2><canvas id="map" width="1000" height="520"></canvas>
<div class="plan"><b>Route planner</b><button id="pm_click" onclick="planMode('click')">📍 Click points</button><button id="pm_draw" onclick="planMode('draw')">✏️ Draw path</button><button onclick="routeUndo()">↶ Undo</button><button onclick="routeClear()">✖ Clear</button><button class="go" onclick="routeRun()">▶ Run route</button><label class="ah"><input type="checkbox" id="ahome" onchange="cli('autohome '+(this.checked?'on':'off'))"> Auto return home</label><button class="home" onclick="cli('home')">🏠 Home</button><span id="rinfo"></span></div>
<small class="mut">✛ = start point (0, 0), up = forward, 1 grid square = 0.5 m. Put the robot on the start mark and press <b>reset</b> first, then click points or draw a line (L, V, zig-zag…) and press Run route.</small>
<div class="legend"><span style="color:#58a6ff">━ path</span><span style="color:#8b98a5">● obstacle seen by sensors</span><span style="color:#d29922">▲ obstacle detected</span><span style="color:#3fb950">✔ avoided</span><span style="color:#f85149">✖ collision</span><span style="color:#bc8cff">■ stall</span><span>grid 0.5 m · ✛ start</span></div></div>
<div class="card"><h2>Control</h2><button class="stop" onclick="cli('stop')">■ STOP</button><div class="pad"><small>Manual control (hold a button · or arrow keys)</small><div class="padg"><span></span><button class="pb" onpointerdown="jogStart('f',event)">▲</button><span></span><button class="pb" onpointerdown="jogStart('l',event)">◀</button><button class="pb red" onclick="jogStop();cli('stop')">■</button><button class="pb" onpointerdown="jogStart('r',event)">▶</button><span></span><button class="pb" onpointerdown="jogStart('b',event)">▼</button><span></span></div><button class="home" onclick="cli('home')">🏠 Return to start (Home)</button></div>
<div><button onclick="cli('ready')">Ready</button><button onclick="cli('motortest')">Motor test (wheels in air)</button><button onclick="cli('pintest')">Pin test (multimeter)</button><button onclick="cli('drive 0.5')">Drive 50 cm</button>
<button onclick="cli('turn 90')">Turn 90° left</button><button onclick="cli('turn -90')">Turn 90° right</button><button class="go" onclick="cli('mission')">▶ Obstacle-avoid mission</button><button class="go" onclick="cli('mission '+$('gx').value+' '+$('gy').value)">★ Go to goal</button>
<button onclick="cli('calib')">Calibrate gyro</button><button onclick="cli('reset');clearMap()">Clear map</button></div>
<div class="row"><label><small>Speed m/s</small><input id="s_speed" type="number" step="0.01"></label><label><small>Obstacle mm</small><input id="s_obst" type="number" step="10"></label><label><small>Side mm</small><input id="s_side" type="number" step="10"></label></div>
<div class="row"><label><small>Turn speed</small><input id="s_turnv" type="number" step="0.01"></label><label><small>Bump g</small><input id="s_bump" type="number" step="0.1"></label><label><small>Mission m</small><input id="s_mdist" type="number" step="0.5"></label></div>
<div class="row"><label><small>Goal x m (ahead)</small><input id="gx" type="number" step="0.1" value="1.5"></label><label><small>Goal y m (left +)</small><input id="gy" type="number" step="0.1" value="0"></label></div>
<button onclick="saveSet()">Save settings</button> <small id="res"></small></div>
<div class="card"><h2>Mission result</h2><div class="grid">
<div class="kv"><span>Obstacles detected</span><b id="obst">0</b></div><div class="kv"><span>Avoided</span><b id="avoided" class="ok">0</b></div><div class="kv"><span>Failed</span><b id="failed">0</b></div>
<div class="kv"><span>Collisions</span><b id="coll">0</b></div><div class="kv"><span>Stalls</span><b id="stall">0</b></div><div class="kv"><span>Success rate</span><b id="rate">-</b></div>
<div class="kv"><span>Distance m</span><b id="dist">0</b></div><div class="kv"><span>Position x / y</span><b id="pos">-</b></div><div class="kv"><span>Heading °</span><b id="head">-</b></div></div></div>
<div class="card"><h2>Self-learning 🧠</h2><div id="learn"><small>-</small></div>
<button onclick="cli('learn on');setTimeout(getLearn,300)">Learning ON</button><button onclick="cli('learn off');setTimeout(getLearn,300)">Learning OFF</button><button onclick="if(confirm('Erase what the robot has learned?')){cli('learn reset');setTimeout(getLearn,300)}">Forget</button></div>
<div class="card"><h2>Diagnosis &amp; how to fix</h2><div id="diag"><small>-</small></div></div>
<div class="card"><h2>Sensors</h2><canvas id="top" width="400" height="230"></canvas><div class="grid" style="margin-top:8px">
<div class="kv"><span>LEFT</span><b id="dL">-</b></div><div class="kv"><span>FRONT</span><b id="dF">-</b></div><div class="kv"><span>RIGHT</span><b id="dR">-</b></div>
<div class="kv"><span>Gyro °/s</span><b id="gz">-</b></div><div class="kv"><span>Shock g (max)</span><b id="bump">-</b></div><div class="kv"><span>Ticks L / R</span><b id="ticks">-</b></div></div></div>
<div class="card"><h2>Wheels</h2><canvas id="speed" width="400" height="150"></canvas><small>blue = left, orange = right, dashed = target (m/s)</small>
<div class="grid" style="margin-top:8px"><div class="kv"><span>Left m/s</span><b id="vL">-</b></div><div class="kv"><span>Right m/s</span><b id="vR">-</b></div><div class="kv"><span>PWM L / R</span><b id="pwm">-</b></div></div></div>
<div class="card wide"><h2>Serial monitor (over WiFi)</h2><div class="con" id="log"></div>
<div class="row" style="margin-top:6px"><input id="cmdin" placeholder="type a command, e.g. help, status, drive 0.3, set obst 300" onkeydown="if(event.key=='Enter'){cli(this.value);this.value=''}"><button style="flex:0 0 90px" onclick="cli($('cmdin').value);$('cmdin').value=''">Send</button><button style="flex:0 0 110px" onclick="copyLog()">Copy log</button></div><div class="chips"><button class="red" onclick="cli('stop')">■ STOP</button><div class="pad"><small>Manual control (hold a button · or arrow keys)</small><div class="padg"><span></span><button class="pb" onpointerdown="jogStart('f',event)">▲</button><span></span><button class="pb" onpointerdown="jogStart('l',event)">◀</button><button class="pb red" onclick="jogStop();cli('stop')">■</button><button class="pb" onpointerdown="jogStart('r',event)">▶</button><span></span><button class="pb" onpointerdown="jogStart('b',event)">▼</button><span></span></div><button class="home" onclick="cli('home')">🏠 Return to start (Home)</button></div><small>Run</small><button class="grn" onclick="cli('home')">home</button><button onclick="cli('status')">status</button><button onclick="cli('reset')">reset</button><button onclick="cli('ready')">ready</button><button onclick="cli('mission')">mission</button><button class="grn" onclick="cli('mission 2.5 0')">mission 2.5 0</button><button class="grn" onclick="cli('mission 2 0.5')">mission 2 0.5</button><button class="grn" onclick="cli('mission 2 -0.5')">mission 2 -0.5</button><button class="grn" onclick="cli('mission 3 0')">mission 3 0</button><small>Move</small><button onclick="cli('drive 0.3')">drive 0.3</button><button onclick="cli('drive 0.5')">drive 0.5</button><button onclick="cli('drive 1')">drive 1</button><button onclick="cli('turn 90')">turn 90</button><button onclick="cli('turn -90')">turn -90</button><button onclick="cli('turn 180')">turn 180</button><small>Check</small><button onclick="cli('motortest')">motortest</button><button onclick="cli('calib')">calib</button><button onclick="cli('i2c')">i2c</button><button onclick="cli('net')">net</button><button onclick="cli('learn')">learn</button><button onclick="cli('learn on')">learn on</button><button onclick="cli('learn off')">learn off</button><button onclick="cli('prevlog')">prevlog</button><button onclick="cli('help')">help</button></div></div>
<div class="card"><h2>System health</h2><div class="grid">
<div class="kv"><span>ToF L/F/R</span><b id="tofok">-</b></div><div class="kv"><span>IMU</span><b id="imu">-</b></div><div class="kv"><span>Loop Hz</span><b id="hz">-</b></div>
<div class="kv"><span>Last restart</span><b id="reset" style="font-size:13px">-</b></div><div class="kv"><span>Boots / brown-outs</span><b id="boots">-</b></div><div class="kv"><span>Free RAM KB</span><b id="heap">-</b></div><div class="kv"><span>ESP32 chip °C</span><b id="temp">-</b></div></div>
<h2 style="margin-top:12px">Previous run (black box)</h2><div class="con" id="prev" style="height:140px"></div></div>
<div class="card"><h2>WiFi</h2><div id="wstat"><small>-</small></div>
<button onclick="scan()">Scan networks</button><select id="ssids"></select><input id="ss" placeholder="WiFi name"><input id="pw" type="password" placeholder="Password">
<button class="go" onclick="addw()">Save &amp; join</button><h2 style="margin-top:12px">Saved networks (max 5)</h2><div id="nets"><small>-</small></div>
<p><small>Robot hotspot is always on: <b>Robot-01</b> / robot1234 → http://192.168.4.1<br>Firmware over WiFi: PlatformIO env <b>ota</b>, or <a style="color:#58a6ff" href="/update-robot1234">/update-robot1234</a></small></p></div>
</main><script>
const $=id=>document.getElementById(id);let S={},cnt={log:0,p:0,h:0,e:0},hist=[],path=[],hits=[],evs=[],setLoaded=false,logText=[];
async function cli(c){if(!c)return;try{const r=await fetch('/api/cli?c='+encodeURIComponent(c));$('res').textContent=await r.text();getLog()}catch(e){$('res').textContent='no connection'}}
function saveSet(){['speed','obst','side','turnv','bump','mdist'].forEach(k=>cli('set '+k+' '+$('s_'+k).value))}
function clearMap(){path=[];hits=[];evs=[];cnt.p=cnt.h=cnt.e=0}
const mm=v=>v<0?'—':(v/10).toFixed(1)+' cm';
async function poll(){try{S=await (await fetch('/api/state')).json();draw()}catch(e){$('conn').textContent='no connection';$('conn').className='pill bad'}}
function draw(){$('conn').textContent='live';$('conn').className='pill ok';
$('mode').textContent=S.mode+(S.sub?' · '+S.sub:'');$('mode').className='pill '+(S.mode=='STOPPED'?'bad':S.mode=='IDLE'?'':'warn');
$('up').textContent=S.fw+' · up '+Math.round(S.t)+' s';$('wifi').textContent=S.sta?('WiFi '+S.ssid+' · '+S.ip):'hotspot only';
['dL','dF','dR'].forEach(k=>$(k).textContent=mm(S[k]));$('gz').textContent=S.gz.toFixed(1);$('bump').textContent=S.bump.toFixed(2)+' ('+S.bumpMax.toFixed(1)+')';
$('ticks').textContent=S.ticksL+' / '+S.ticksR;$('vL').textContent=S.vL.toFixed(3);$('vR').textContent=S.vR.toFixed(3);$('pwm').textContent=S.pwmL+' / '+S.pwmR;
$('obst').textContent=S.obst;$('avoided').textContent=S.avoided;$('failed').textContent=S.failed;$('failed').className=S.failed?'bad':'';
$('coll').textContent=S.coll;$('coll').className=S.coll?'bad':'';$('stall').textContent=S.stall;$('stall').className=S.stall?'bad':'';
$('rate').textContent=S.obst?Math.round(100*S.avoided/S.obst)+' %':'-';$('dist').textContent=S.dist.toFixed(2);$('pos').textContent=S.x.toFixed(2)+' / '+S.y.toFixed(2);$('head').textContent=S.head.toFixed(1);
$('tofok').innerHTML=[S.okL,S.okF,S.okR].map(o=>o?'<span class=ok>✔</span>':'<span class=bad>✖</span>').join(' ');
$('imu').innerHTML=S.imu?'<span class=ok>OK</span>':'<span class=bad>FAIL</span>';$('hz').textContent=S.hz;
$('reset').innerHTML=/BROWN|CRASH|WATCH/.test(S.reset)?'<span class=bad>'+S.reset+'</span>':S.reset;$('boots').innerHTML=S.boots+' / '+(S.brown?'<span class=bad>'+S.brown+'</span>':'0');$('heap').textContent=Math.round(S.heap/1024);$('temp').innerHTML=S.temp>80?'<span class=bad>'+S.temp+'</span>':S.temp;
$('wstat').innerHTML=S.sta?'<span class=ok>● Connected to <b>'+S.ssid+'</b></span><br>IP <b>'+S.ip+'</b> · http://robot01.local · '+S.rssi+' dBm':'<span class=warn>● Not on any WiFi</span> – hotspot only ('+S.apn+' device)';
if(!setLoaded){for(const k in S.set){const el=$('s_'+k);if(el)el.value=S.set[k]}setLoaded=true}
hist.push([S.vL,S.vR,S.tL,S.tR]);if(hist.length>120)hist.shift();if(document.activeElement!==$('ahome'))$('ahome').checked=!!S.ahome;rInfo();drawTop();drawSpeed();drawMap()}
function drawTop(){const c=$('top'),x=c.getContext('2d'),W=c.width,H=c.height,cx=W/2,cy=H-30,k=(H-50)/1500;x.clearRect(0,0,W,H);x.strokeStyle='#2a333d';x.fillStyle='#8b98a5';
for(let r=500;r<=1500;r+=500){x.beginPath();x.arc(cx,cy,r*k,Math.PI,2*Math.PI);x.stroke();x.fillText(r/10+' cm',cx+r*k-30,cy+12)}
[[S.dL,-50,S.okL],[S.dF,0,S.okF],[S.dR,50,S.okR]].forEach(([d,a,ok])=>{const L=(d<0?1500:d)*k,g=(a-90)*Math.PI/180;
x.strokeStyle=!ok?'#f85149':d<0?'#2f81f7':d<S.set.obst?'#f85149':d<500?'#d29922':'#3fb950';x.lineWidth=d<0?2:6;x.setLineDash(d<0?[6,6]:[]);
x.beginPath();x.moveTo(cx,cy);x.lineTo(cx+L*Math.cos(g),cy+L*Math.sin(g));x.stroke();x.setLineDash([])});x.lineWidth=1;x.fillStyle='#58a6ff';x.fillRect(cx-16,cy-6,32,30)}
function drawSpeed(){const c=$('speed'),x=c.getContext('2d'),W=c.width,H=c.height,s=v=>H/2-v*H/0.8;x.clearRect(0,0,W,H);x.strokeStyle='#2a333d';x.beginPath();x.moveTo(0,H/2);x.lineTo(W,H/2);x.stroke();
[[0,'#58a6ff',[]],[1,'#f0883e',[]],[2,'#58a6ff',[4,4]],[3,'#f0883e',[4,4]]].forEach(([i,col,d])=>{x.strokeStyle=col;x.setLineDash(d);x.beginPath();hist.forEach((h,j)=>{const px=j*W/120,py=s(h[i]);j?x.lineTo(px,py):x.moveTo(px,py)});x.stroke()});x.setLineDash([])}
async function getMap(){try{const j=await (await fetch('/api/map?p='+cnt.p+'&h='+cnt.h+'&e='+cnt.e)).json();
if(j.p<cnt.p||j.h<cnt.h||j.e<cnt.e){clearMap();return}path=path.concat(j.path).slice(-2000);hits=hits.concat(j.hits).slice(-3000);evs=evs.concat(j.ev).slice(-200);cnt.p=j.p;cnt.h=j.h;cnt.e=j.e}catch(e){}}
let route=[],pmode='',drawing=false,MT=null;
function planMode(m){pmode=pmode==m?'':m;$('pm_click').className=pmode=='click'?'on':'';$('pm_draw').className=pmode=='draw'?'on':'';$('map').style.touchAction=pmode?'none':'auto';$('map').style.cursor=pmode?'crosshair':'default';rInfo();drawMap()}
function rLen(){let L=0,a=[0,0];route.forEach(p=>{L+=Math.hypot(p[0]-a[0],p[1]-a[1]);a=p});return L}
function rInfo(){let t=route.length?route.length+' point(s), '+rLen().toFixed(2)+' m':(pmode?(pmode=='click'?'click on the map to add points':'press and drag on the map to draw'):'');if(S.route)t+=' · going to point '+(S.wp+1)+'/'+S.wpn;$('rinfo').textContent=t}
function toW(e){const c=$('map'),r=c.getBoundingClientRect(),px=(e.clientX-r.left)*c.width/r.width,py=(e.clientY-r.top)*c.height/r.height;return[+((MT.oy-py)/MT.k).toFixed(2),+((MT.ox-px)/MT.k).toFixed(2)]}
function simplify(){while(route.length>40){route=route.filter((p,i)=>i%2==0||i==route.length-1)}}
function routeUndo(){route.pop();rInfo();drawMap()}
function routeClear(){route=[];rInfo();drawMap()}
function routeRun(){if(!route.length){$('rinfo').textContent='add points first';return}simplify();if(pmode)planMode(pmode);cli('route '+route.map(p=>p[0].toFixed(2)+' '+p[1].toFixed(2)).join(' '))}
addEventListener('load',()=>{const c=$('map');
c.addEventListener('pointerdown',e=>{if(!pmode||!MT)return;e.preventDefault();const p=toW(e);if(pmode=='click'){route.push(p)}else{drawing=true;c.setPointerCapture(e.pointerId);const l=route[route.length-1];if(!l||Math.hypot(l[0]-p[0],l[1]-p[1])>0.05)route.push(p)}rInfo();drawMap()});
c.addEventListener('pointermove',e=>{if(!drawing)return;const p=toW(e),l=route[route.length-1];if(Math.hypot(l[0]-p[0],l[1]-p[1])>=0.2){route.push(p);rInfo();drawMap()}});
const end=()=>{if(drawing){drawing=false;simplify();rInfo();drawMap()}};c.addEventListener('pointerup',end);c.addEventListener('pointercancel',end)});
function drawMap(){const c=$('map'),x=c.getContext('2d'),W=c.width,H=c.height;x.clearRect(0,0,W,H);
let pts=path.concat([[S.x||0,S.y||0]]),mnx=-0.5,mxx=pmode||route.length?2.5:1,mny=pmode||route.length?-1.3:-1,mxy=pmode||route.length?1.3:1;pts.concat(hits.slice(-800)).concat(route).concat(S.goal?[[S.gx,S.gy]]:[]).forEach(p=>{mnx=Math.min(mnx,p[0]);mxx=Math.max(mxx,p[0]);mny=Math.min(mny,p[1]);mxy=Math.max(mxy,p[1])});
mnx-=0.3;mxx+=0.3;mny-=0.3;mxy+=0.3;let k=Math.min(W/(mxy-mny),H/(mxx-mnx)),ox=W/2+(mxy+mny)/2*k,oy=H/2+(mxx+mnx)/2*k;if(drawing&&MT){k=MT.k;ox=MT.ox;oy=MT.oy}MT={k,ox,oy};const P=p=>[ox-p[1]*k,oy-p[0]*k];
x.strokeStyle='#1f2730';x.lineWidth=1;for(let g=Math.floor(mny*2)/2;g<=mxy;g+=0.5){const q=P([0,g]);x.beginPath();x.moveTo(q[0],0);x.lineTo(q[0],H);x.stroke()}
for(let g=Math.floor(mnx*2)/2;g<=mxx;g+=0.5){const q=P([g,0]);x.beginPath();x.moveTo(0,q[1]);x.lineTo(W,q[1]);x.stroke()}
x.fillStyle='rgba(139,152,165,.55)';hits.forEach(h=>{const q=P(h);x.fillRect(q[0]-2,q[1]-2,4,4)});
x.strokeStyle='#58a6ff';x.lineWidth=3;x.beginPath();pts.forEach((p,i)=>{const q=P(p);i?x.lineTo(q[0],q[1]):x.moveTo(q[0],q[1])});x.stroke();x.lineWidth=1;
const s0=P([0,0]);x.strokeStyle='#3fb950';x.beginPath();x.moveTo(s0[0]-8,s0[1]);x.lineTo(s0[0]+8,s0[1]);x.moveTo(s0[0],s0[1]-8);x.lineTo(s0[0],s0[1]+8);x.stroke();
x.font='bold 18px system-ui';evs.forEach(e=>{const q=P(e);const m={O:['▲','#d29922'],A:['✔','#3fb950'],C:['✖','#f85149'],S:['■','#bc8cff'],X:['!','#f85149']}[e[2]]||['?','#fff'];x.fillStyle=m[1];x.fillText(m[0],q[0]-7,q[1]-8)});
if(route.length){const done=S.route?S.wp:0;x.setLineDash([8,6]);x.strokeStyle='#e3b341';x.lineWidth=2;x.beginPath();const st=P(S.route?[S.x||0,S.y||0]:[0,0]);x.moveTo(st[0],st[1]);route.forEach((p,i)=>{if(i>=done){const q=P(p);x.lineTo(q[0],q[1])}});x.stroke();x.setLineDash([]);x.lineWidth=1;
route.forEach((p,i)=>{const q=P(p),last=i==route.length-1;x.fillStyle=i<done?'#3fb950':last?'#e3b341':'#d29922';x.beginPath();x.arc(q[0],q[1],last?8:6,0,7);x.fill();x.fillStyle='#0f1419';x.font='bold 11px system-ui';x.fillText(String(i+1),q[0]-(i>8?6:3),q[1]+4)});x.font='bold 18px system-ui'}
if(S.goal){const g=P([S.gx,S.gy]);x.fillStyle='#e3b341';x.font='bold 22px system-ui';x.fillText('★',g[0]-9,g[1]+8);x.strokeStyle='rgba(227,179,65,.5)';x.beginPath();x.arc(g[0],g[1],0.15*k,0,7);x.stroke();x.font='bold 18px system-ui'}
const r=P([S.x||0,S.y||0]),h=(S.head||0)*Math.PI/180;x.save();x.translate(r[0],r[1]);x.rotate(-h);
[[S.dL,50],[S.dF,0],[S.dR,-50]].forEach(([d,a])=>{if(d<0)return;const g=-Math.PI/2-a*Math.PI/180,L=d/1000*k;x.strokeStyle='rgba(248,81,73,.6)';x.beginPath();x.moveTo(0,0);x.lineTo(L*Math.cos(g),L*Math.sin(g));x.stroke()});
x.fillStyle='#e6edf3';x.fillRect(-0.06*k,-0.08*k,0.12*k,0.16*k);x.fillStyle='#58a6ff';x.beginPath();x.moveTo(0,-0.13*k);x.lineTo(-0.05*k,-0.08*k);x.lineTo(0.05*k,-0.08*k);x.fill();x.restore()}
async function getLog(){try{const j=await (await fetch('/api/log?since='+cnt.log)).json();cnt.log=j.next;const L=$('log'),atBottom=L.scrollTop+L.clientHeight>L.scrollHeight-30;
j.lines.forEach(l=>{logText.push(l);const d=document.createElement('div');d.textContent=l;if(/FAIL|STALL|EMERG|BROWN|COLLISION|NOT|error|CRASH/i.test(l))d.className='bad';else if(/LEARN/.test(l))d.className='warn';else if(/avoided|OK|Ready/.test(l))d.className='ok';else if(l.includes('] >'))d.className='info';L.appendChild(d)});
while(L.childNodes.length>500)L.removeChild(L.firstChild);if(j.lines.length&&atBottom)L.scrollTop=L.scrollHeight}catch(e){}}
function copyLog(){if(navigator.clipboard)navigator.clipboard.writeText(logText.join('\n'));$('res').textContent='log copied'}
async function getDiag(){try{const j=await (await fetch('/api/diag')).json();$('diag').innerHTML=j.map(d=>'<div class="dg '+d.l+'"><b>'+d.p+'</b><small>Fix: '+d.f+'</small></div>').join('')}catch(e){}}
async function getLearn(){try{const L=await (await fetch('/api/learn')).json();const row=(n,k,u)=>{const d=L[k]!=L.def[k];return '<div class=kv><span>'+n+'</span><b class="'+(d?'warn':'')+'">'+L[k]+u+'</b><small>start '+L.def[k]+u+'</small></div>'};
$('learn').innerHTML='<p>Learning is <b class="'+(L.on?'ok':'bad')+'">'+(L.on?'ON':'OFF')+'</b> · '+L.missions+' missions · '+L.obstacles+' obstacles · '+L.avoided+' avoided · '+L.hits+' hits · '+L.lessons+' lessons</p><div class=grid>'+row('Speed','speed',' m/s')+row('React at','obst',' mm')+row('Side gap','side',' mm')+row('Turn speed','turnv','')+'</div>'+
'<div class=con style="height:110px;margin-top:8px">'+(L.hist.length?L.hist.map(h=>'• '+h).join('\n'):'No lessons yet – run a mission.')+'</div>'}catch(e){}}
async function getPrev(){try{$('prev').textContent=await (await fetch('/api/prevlog')).text()||'(empty)'}catch(e){}}
async function scan(){$('ssids').innerHTML='<option>scanning…</option>';try{const j=await (await fetch('/api/wifi/scan')).json();
$('ssids').innerHTML='<option value="">-- choose --</option>'+j.sort((a,b)=>b.r-a.r).map(n=>'<option>'+n.s+'</option>').join('');$('ssids').onchange=()=>$('ss').value=$('ssids').value}catch(e){}}
async function addw(){const f=new URLSearchParams({s:$('ss').value,p:$('pw').value});const r=await fetch('/api/wifi/add',{method:'POST',body:f});alert(await r.text());$('pw').value='';nets()}
async function nets(){try{const j=await (await fetch('/api/wifi/list')).json();$('nets').innerHTML=j.length?j.map((s,i)=>'<div class=row><span>'+s+'</span><button style="flex:0 0 80px" onclick="del('+i+')">Delete</button></div>').join(''):'<small>none yet</small>'}catch(e){}}
async function del(i){await fetch('/api/wifi/del?i='+i);nets()}
let jt=null,jd='';function jog(d){fetch('/api/jog?d='+d).catch(()=>{})}
function jogStart(d,e){if(e)e.preventDefault();if(jt&&jd==d)return;jogStop(true);jd=d;jog(d);jt=setInterval(()=>jog(d),150)}
function jogStop(q){if(jt){clearInterval(jt);jt=null;jd='';if(!q)jog('s')}}
addEventListener('pointerup',()=>jogStop());addEventListener('pointercancel',()=>jogStop());addEventListener('blur',()=>jogStop());
const KEYS={ArrowUp:'f',ArrowDown:'b',ArrowLeft:'l',ArrowRight:'r'};
addEventListener('keydown',e=>{if(e.target.tagName=='INPUT')return;const d=KEYS[e.key];if(d){e.preventDefault();jogStart(d)}else if(e.key==' '){e.preventDefault();jogStop();cli('stop')}});
addEventListener('keyup',e=>{if(KEYS[e.key])jogStop()});
function every(f,ms){let busy=false;setInterval(async()=>{if(busy)return;busy=true;try{await f()}finally{busy=false}},ms)}
every(poll,400);every(getLog,1000);every(getMap,1000);every(getDiag,3000);every(getLearn,4000);getLearn();poll();getLog();getMap();getDiag();getPrev();nets();
</script></body></html>)HTML";
