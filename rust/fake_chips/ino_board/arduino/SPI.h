// Laptop stand-in for the Teensy SPI library: transfer() clocks a byte to whichever fake
// chip has its chip-select pin low (fake_board.h).
#pragma once
#include <Arduino.h>

struct SPISettings {
  SPISettings() {}
  SPISettings(uint32_t, uint8_t, uint8_t) {}
};

class SPIClass {
 public:
  explicit SPIClass(uint8_t bus) : bus_(bus) {}
  void begin() {}
  void end() {}
  void beginTransaction(SPISettings) {}
  void endTransaction() {}
  uint8_t transfer(uint8_t b) { return bus_ == 0 ? fcb_spi_transfer(b) : 0; }

 private:
  uint8_t bus_;
};
inline SPIClass SPI(0), SPI1(1), SPI2(2);
