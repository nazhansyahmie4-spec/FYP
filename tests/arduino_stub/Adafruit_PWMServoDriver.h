#pragma once
#include "Arduino.h"
struct Adafruit_PWMServoDriver {
  FILE *f;
  Adafruit_PWMServoDriver(int) { f = fopen(getenv("PWM_LOG"), "w"); }
  void begin() {}
  void setOscillatorFrequency(long) {}
  void setPWMFreq(int) {}
  void setPWM(int ch, int, int off) { fprintf(f, "%d %d\n", ch, off); fflush(f); }
};
