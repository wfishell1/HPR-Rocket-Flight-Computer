// Laptop stand-in for PWMServo: canard servos aren't simulated.
#pragma once
#include <Arduino.h>

class PWMServo {
 public:
  uint8_t attach(int) { return 1; }
  void write(int angle) { last = angle; }
  int read() { return last; }
  void detach() {}

 private:
  int last = 90;
};
