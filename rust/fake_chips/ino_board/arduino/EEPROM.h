// Laptop stand-in for the Teensy 4.1 EEPROM (4284 bytes, erased = 0xFF). Kept in memory for
// the run; the harness can dump it.
#pragma once
#include <Arduino.h>

class EEPROMClass {
 public:
  EEPROMClass() { std::fill(mem, mem + sizeof(mem), 0xFF); }
  uint8_t read(int a) const { return (a >= 0 && a < (int)sizeof(mem)) ? mem[a] : 0xFF; }
  void write(int a, uint8_t v) { if (a >= 0 && a < (int)sizeof(mem)) { mem[a] = v; writes++; } }
  void update(int a, uint8_t v) { if (read(a) != v) write(a, v); }
  uint16_t length() const { return sizeof(mem); }
  uint8_t mem[4284];
  unsigned long writes = 0;
};
inline EEPROMClass EEPROM;
