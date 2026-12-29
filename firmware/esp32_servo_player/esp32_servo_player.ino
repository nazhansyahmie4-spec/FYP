#include <Arduino.h>
// ESP32-S3 + PCA9685 serial servo player for Arm B data collection.
// Hardware settings copied from the Precision Servo Bench sketch, so angles
// mean exactly the same thing as when theta_on was found by eye.
// Library: "Adafruit PWM Servo Driver Library".
// Protocol (115200 baud, newline terminated). Reply "OK" when the move is done:
//   A,a1,a2,a3,ms   move servos 1,2,3 to the angles (deg) over ms
//   H,ms            move servos 1,2,3 to 0 deg over ms
//   M,p1,d1,p2,d2,p3,d3,ms   move the servos on PCA9685 plugs p1,p2,p3 (0-15, all different)
//                            to d1,d2,d3 (deg) over ms. Used by control_window.py.
// A and H always use plugs 1,2,3.
// Close the Arduino Serial Monitor while run_chunk.py is running.
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#define I2C_SDA 1
#define I2C_SCL 2
#define SERVOMIN 102   // ~500 us (0 deg)
#define SERVOMAX 512   // ~2500 us (180 deg)
#define SERVO_FREQ 50

const uint8_t CH[3] = {1, 2, 3};   // default plugs; any other is driven only when an M command names it
const float ANGLE_LIMIT = 135.0;   // safety clamp (deg)

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
float cur[16] = {0};               // last commanded angle of each plug
int lastSent[16];                  // -1 = not driven since boot

void writeServo(int ch, float deg) {
  int a = (int)round(constrain(deg, 0.0f, ANGLE_LIMIT));
  if (a == lastSent[ch]) return;
  lastSent[ch] = a;
  pwm.setPWM(ch, 0, map(a, 0, 180, SERVOMIN, SERVOMAX));
}

void moveTo(const uint8_t ch[3], const float tgt[3], long ms) {
  if (ms < 1) ms = 1;   // 0 would divide by zero, a negative time would never finish
  float start[3] = {cur[ch[0]], cur[ch[1]], cur[ch[2]]};
  unsigned long t0 = millis();
  while (true) {
    float f = (millis() - t0) / (float)ms;
    if (f > 1.0f) f = 1.0f;
    for (int i = 0; i < 3; i++) writeServo(ch[i], start[i] + (tgt[i] - start[i]) * f);
    if (f >= 1.0f) break;
    delay(10);
  }
  for (int i = 0; i < 3; i++) cur[ch[i]] = constrain(tgt[i], 0.0f, ANGLE_LIMIT);
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  Wire.beginTransmission(0x40);
  bool found = (Wire.endTransmission() == 0);
  Serial.println(found ? "PCA9685 found" : "PCA9685 NOT FOUND - check I2C wires (SDA 1, SCL 2) and its power");
  pwm.begin();
  pwm.setOscillatorFrequency(25000000);
  pwm.setPWMFreq(SERVO_FREQ);
  for (int i = 0; i < 16; i++) lastSent[i] = -1;
  for (int i = 0; i < 3; i++) writeServo(CH[i], 0);   // home = 0 deg
  Serial.println("READY");                          // boot check
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  float v[8];
  int n = 0;
  int p = line.indexOf(',');
  while (p >= 0 && n < 8) {
    int q = line.indexOf(',', p + 1);
    v[n++] = line.substring(p + 1, q < 0 ? line.length() : q).toFloat();
    p = q;
  }
  if (line[0] == 'A' && n == 4) {
    float t[3] = {v[0], v[1], v[2]};
    moveTo(CH, t, (long)v[3]);
    Serial.println("OK");
  } else if (line[0] == 'H' && n == 1) {
    float t[3] = {0, 0, 0};
    moveTo(CH, t, (long)v[0]);
    Serial.println("OK");
  } else if (line[0] == 'M' && n == 7) {
    uint8_t ch[3];
    float t[3];
    bool ok = true;
    for (int i = 0; i < 3; i++) {
      float p = v[2 * i];
      if (!(p >= 0 && p <= 15) || p != (int)p) { ok = false; break; }
      ch[i] = (uint8_t)p;
      t[i] = v[2 * i + 1];
    }
    if (ok) ok = ch[0] != ch[1] && ch[0] != ch[2] && ch[1] != ch[2];
    if (ok) moveTo(ch, t, (long)v[6]);
    Serial.println(ok ? "OK" : "ERR");
  } else {
    Serial.println("ERR");
  }
}
