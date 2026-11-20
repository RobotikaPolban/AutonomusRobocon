// Stub CytronMotorDriver.h HANYA untuk cek kompilasi di PC.
#pragma once
#include <Arduino.h>
enum MODE { PWM_DIR, PWM_PWM };
class CytronMD {
 public:
  CytronMD(MODE, uint8_t, uint8_t) {}
  void setSpeed(int) {}
};
