#include <Arduino.h>
// ESP32-S3 + PCA9685 serial servo player for Arm B data collection.
// Hardware settings copied from the Precision Servo Bench sketch, so angles
// mean exactly the same thing as when theta_on was found by eye.
// Library: "Adafruit PWM Servo Driver Library".
// Protocol (115200 baud, newline terminated). Reply "OK" when the move is done:
//   A,a1,a2,a3,ms   move servos 1,2,3 to the angles (deg) over ms
//   H,ms            move servos 1,2,3 to 0 deg over ms
// Close the Arduino Serial Monitor while run_chunk.py is running.
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#define I2C_SDA 1
#define I2C_SCL 2
#define SERVOMIN 102   // ~500 us (0 deg)
#define SERVOMAX 512   // ~2500 us (180 deg)
#define SERVO_FREQ 50

const uint8_t CH[3] = {1, 2, 3};   // servo 0 is not used and is never driven
const float ANGLE_LIMIT = 135.0;   // safety clamp (deg)

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
float cur[3] = {0, 0, 0};
int lastSent[3] = {-1, -1, -1};

void writeServo(int i, float deg) {
  int a = (int)round(constrain(deg, 0.0f, ANGLE_LIMIT));
  if (a == lastSent[i]) return;
  lastSent[i] = a;
  pwm.setPWM(CH[i], 0, map(a, 0, 180, SERVOMIN, SERVOMAX));
}

void moveTo(const float tgt[3], long ms) {
  if (ms < 1) ms = 1;   // 0 would divide by zero, a negative time would never finish
  float start[3] = {cur[0], cur[1], cur[2]};
  unsigned long t0 = millis();
  while (true) {
    float f = (millis() - t0) / (float)ms;
    if (f > 1.0f) f = 1.0f;
    for (int i = 0; i < 3; i++) writeServo(i, start[i] + (tgt[i] - start[i]) * f);
    if (f >= 1.0f) break;
    delay(10);
  }
  for (int i = 0; i < 3; i++) cur[i] = constrain(tgt[i], 0.0f, ANGLE_LIMIT);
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
  for (int i = 0; i < 3; i++) writeServo(i, 0);   // home = 0 deg
  Serial.println("READY");                          // boot check
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  float v[5];
  int n = 0;
  int p = line.indexOf(',');
  while (p >= 0 && n < 5) {
    int q = line.indexOf(',', p + 1);
    v[n++] = line.substring(p + 1, q < 0 ? line.length() : q).toFloat();
    p = q;
  }
  if (line[0] == 'A' && n == 4) {
    float t[3] = {v[0], v[1], v[2]};
    moveTo(t, (long)v[3]);
    Serial.println("OK");
  } else if (line[0] == 'H' && n == 1) {
    float t[3] = {0, 0, 0};
    moveTo(t, (long)v[0]);
    Serial.println("OK");
  } else {
    Serial.println("ERR");
  }
}
