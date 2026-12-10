// M04: TB6612FNG + 2x TT motor open-loop test (YD-ESP32-S3)
// Lift the robot so the wheels spin freely in the air before running!
//
// Pin map (also in docs/pinmap.md):
//   TB6612  PWMA=4  AIN1=5  AIN2=6   (Motor A = LEFT wheel)
//           PWMB=7  BIN1=15 BIN2=16  (Motor B = RIGHT wheel)
//           STBY=17
//   VCC <- ESP32 3V3,  VM <- motor supply (+), all GNDs common
#include <Arduino.h>

const int PWMA = 4, AIN1 = 5, AIN2 = 6;
const int PWMB = 7, BIN1 = 15, BIN2 = 16;
const int STBY = 17;

// Max PWM (0-255). 5 V supply: 200 is fine.
// On the 3S battery (11-12.6 V) this MUST be <= 115 (~45%) to protect the TT motors.
const int MAX_PWM = 200;

// speed: -255..255  (positive = forward)
void setMotor(int pwmPin, int in1, int in2, int speed) {
  speed = constrain(speed, -MAX_PWM, MAX_PWM);
  if (speed > 0)      { digitalWrite(in1, HIGH); digitalWrite(in2, LOW);  }
  else if (speed < 0) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  else                { digitalWrite(in1, LOW);  digitalWrite(in2, LOW);  }  // coast
  analogWrite(pwmPin, abs(speed));
}
void left(int s)  { setMotor(PWMA, AIN1, AIN2, s); }
void right(int s) { setMotor(PWMB, BIN1, BIN2, s); }
void stopAll()    { left(0); right(0); }

void step(const char *name, int l, int r, int ms) {
  Serial.printf("%-28s L=%4d  R=%4d\n", name, l, r);
  left(l); right(r);
  delay(ms);
  stopAll();
  delay(800);
}

void setup() {
  Serial.begin(115200);
  int outs[] = {PWMA, AIN1, AIN2, PWMB, BIN1, BIN2, STBY};
  for (int p : outs) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  delay(2000);
  Serial.println("\n===== M04 MOTOR TEST =====");
  Serial.println("Wheels must be lifted off the table!");
  digitalWrite(STBY, HIGH);   // enable driver
}

void loop() {
  step("1. LEFT forward",            150,    0, 2000);
  step("2. LEFT backward",          -150,    0, 2000);
  step("3. RIGHT forward",             0,  150, 2000);
  step("4. RIGHT backward",            0, -150, 2000);
  step("5. BOTH forward",            150,  150, 2000);
  step("6. BOTH backward",          -150, -150, 2000);
  step("7. Spin (L fwd, R back)",    150, -150, 2000);
  Serial.println("8. Speed ramp both forward 0 -> MAX");
  for (int s = 0; s <= MAX_PWM; s += 10) { left(s); right(s); delay(150); }
  stopAll();
  Serial.println("--- cycle done, repeating in 3 s ---\n");
  delay(3000);
}
