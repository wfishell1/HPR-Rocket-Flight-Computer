// Laptop stand-in for the Teensy Wire (I2C) library: every transaction goes to the fake
// chips on that bus (fake_board.h).
#pragma once
#include <Arduino.h>

// `while (Wire.available() < n) {}` never ends if the device didn't answer: nothing refills the
// buffer. After this many empty checks in a row the firmware is stuck for good, so report it.
inline void (*g_onHang)() = nullptr;
constexpr uint32_t HANG_POLLS = 1000000;

class TwoWire : public Stream {
 public:
  explicit TwoWire(uint8_t bus) : bus_(bus) {}
  void begin() {}
  void end() {}
  void setClock(uint32_t) {}
  void beginTransmission(uint8_t addr) { addr_ = addr; tx_.clear(); }
  size_t write(uint8_t b) override { tx_.push_back(b); return 1; }
  using Print::write;
  // 0 = success, 2 = NACK on address (Arduino convention); `stop` doesn't matter here
  uint8_t endTransmission(bool stop = true) {
    (void)stop;
    int r = fcb_i2c_write(bus_, addr_, tx_.data(), tx_.size());
    tx_.clear();
    return (uint8_t)r;
  }
  uint8_t requestFrom(uint8_t addr, uint8_t n, bool stop = true) {
    (void)stop;
    rx_.assign(n, 0);
    size_t got = fcb_i2c_read(bus_, addr, rx_.data(), n);
    rx_.resize(got);
    emptyPolls_ = 0;
    pos_ = 0;
    return (uint8_t)got;
  }
  uint8_t requestFrom(int addr, int n) { return requestFrom((uint8_t)addr, (uint8_t)n); }
  int available() override {
    int n = (int)(rx_.size() - pos_);
    emptyPolls_ = n > 0 ? 0 : emptyPolls_ + 1;
    if (emptyPolls_ >= HANG_POLLS && g_onHang) g_onHang();
    return n;
  }
  int read() override { return pos_ < rx_.size() ? rx_[pos_++] : -1; }

 private:
  uint8_t bus_, addr_ = 0;
  std::vector<uint8_t> tx_, rx_;
  size_t pos_ = 0;
  uint32_t emptyPolls_ = 0;
};
inline TwoWire Wire(0), Wire1(1), Wire2(2);
