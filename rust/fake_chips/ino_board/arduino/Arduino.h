// Laptop stand-in for the Arduino / Teensy 4.1 core, so the original firmware in Main Code/
// compiles and runs unchanged. Hardware calls go to the fake chips (fake_board.h); the clock
// is the simulation clock.
#pragma once

// standard headers first: the Arduino min/max macros below would break them
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <sstream>
#include <map>
#include <string>
#include <vector>

#include "fake_board.h"

typedef uint8_t byte;
typedef bool boolean;

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define INPUT_PULLDOWN 3
#define RISING 3
#define FALLING 2
#define CHANGE 4
#define MSBFIRST 1
#define LSBFIRST 0
#define SPI_MODE0 0
#define BIN 2
#define OCT 8
#define DEC 10
#define HEX 16
#define PI 3.1415926535897932384626433832795
#define DEG_TO_RAD 0.017453292519943295769236907684886
#define RAD_TO_DEG 57.295779513082320876798154814105
#define A0 14
#define A1 15
#define A2 16
#define A3 17
#define A4 18
#define A5 19

// Teensy 4.1 (wiring.h): typed min/max that accept mixed argument types
#define min(a, b) ({ __typeof__(a) _a = (a); __typeof__(b) _b = (b); (_a < _b) ? _a : _b; })
#define max(a, b) ({ __typeof__(a) _a = (a); __typeof__(b) _b = (b); (_a > _b) ? _a : _b; })
#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))
#define radians(deg) ((deg) * DEG_TO_RAD)
#define degrees(rad) ((rad) * RAD_TO_DEG)
#define sq(x) ((x) * (x))
#define lowByte(w) ((uint8_t)((w) & 0xff))
#define highByte(w) ((uint8_t)((w) >> 8))
#define bitRead(value, bit) (((value) >> (bit)) & 0x01)
#define bitSet(value, bit) ((value) |= (1UL << (bit)))
#define bitClear(value, bit) ((value) &= ~(1UL << (bit)))

// flash strings are plain strings here
class __FlashStringHelper;
#define F(s) (s)
#define PROGMEM
#define FLASHMEM
#define DMAMEM
#define FASTRUN

// ---- time ----
inline uint32_t micros() { return fcb_micros(); }
inline uint32_t millis() { return fcb_micros() / 1000; }
inline void delay(uint32_t ms) { fcb_advance_us(ms * 1000); }
inline void delayMicroseconds(uint32_t us) { fcb_advance_us(us); }
inline void yield() {}

// ---- GPIO ----
inline void pinMode(uint8_t, uint8_t) {}
inline void digitalWrite(uint8_t pin, uint8_t val) { fcb_digital_write(pin, val); }
inline void digitalWriteFast(uint8_t pin, uint8_t val) { fcb_digital_write(pin, val); }
inline uint8_t digitalRead(uint8_t pin) { return (uint8_t)fcb_digital_read(pin); }
inline uint8_t digitalReadFast(uint8_t pin) { return (uint8_t)fcb_digital_read(pin); }

// battery: 7.4 V through the 3.2:1 divider on a 12-bit, 3.3 V ADC
inline int analogRead(uint8_t) { return 2870; }
inline void analogReadResolution(unsigned) {}
inline void analogWrite(uint8_t, int) {}
inline void tone(uint8_t, unsigned, unsigned long = 0) {}
inline void noTone(uint8_t) {}

// ---- interrupts (serviced by the harness between loop passes) ----
namespace fake_isr {
struct Pin { uint8_t pin; void (*fn)(); int mode; bool last; };
inline std::vector<Pin> pins;
}
inline int digitalPinToInterrupt(uint8_t pin) { return pin; }
inline void attachInterrupt(int pin, void (*fn)(), int mode) { fake_isr::pins.push_back({(uint8_t)pin, fn, mode, false}); }
inline void detachInterrupt(int pin) {
  auto& v = fake_isr::pins;
  v.erase(std::remove_if(v.begin(), v.end(), [pin](const fake_isr::Pin& p) { return p.pin == pin; }), v.end());
}
inline void noInterrupts() {}
inline void interrupts() {}

class IntervalTimer {
 public:
  IntervalTimer() { all().push_back(this); }
  ~IntervalTimer() { auto& v = all(); v.erase(std::remove(v.begin(), v.end(), this), v.end()); }
  bool begin(void (*fn)(), double period_us) {
    fn_ = fn;
    period_ = (uint32_t)period_us;
    next_ = fcb_micros() + period_;
    running_ = period_ > 0;
    return true;
  }
  void end() { running_ = false; }
  void update(double period_us) { period_ = (uint32_t)period_us; }
  void priority(int) {}
  // the harness calls this between loop passes
  static void service(uint32_t now) {
    for (IntervalTimer* t : all()) {
      while (t->running_ && (int32_t)(now - t->next_) >= 0) {
        t->next_ += t->period_;
        t->fn_();
      }
    }
  }

 private:
  static std::vector<IntervalTimer*>& all() { static std::vector<IntervalTimer*> v; return v; }
  void (*fn_)() = nullptr;
  uint32_t period_ = 0, next_ = 0;
  bool running_ = false;
};

// ---- number formatting (Teensy core) ----
// (on Teensy long is 32 bits; here it's 64. Values the firmware prints fit in 32 bits.)
inline char* ultoa(unsigned long v, char* s, int base) {
  char buf[70];
  int i = 0;
  if (base < 2 || base > 36) base = 10;
  do { int d = v % base; buf[i++] = (char)(d < 10 ? '0' + d : 'a' + d - 10); v /= base; } while (v);
  for (int j = 0; j < i; j++) s[j] = buf[i - 1 - j];
  s[i] = 0;
  return s;
}
inline char* ltoa(long v, char* s, int base) {
  if (v < 0 && base == 10) { s[0] = '-'; ultoa((unsigned long)(-v), s + 1, base); return s; }
  return ultoa((unsigned long)v, s, base);
}
inline char* itoa(int v, char* s, int base) {
  if (v < 0 && base == 10) { s[0] = '-'; ultoa((unsigned long)(-(long)v), s + 1, base); return s; }
  return ultoa((unsigned long)(unsigned int)v, s, base);
}
inline char* utoa(unsigned v, char* s, int base) { return ultoa(v, s, base); }
inline char* dtostrf(float v, int width, unsigned prec, char* s) {
  sprintf(s, "%*.*f", width, (int)prec, (double)v);
  return s;
}

// ---- Print (Teensy core semantics) ----
class Print {
 public:
  virtual ~Print() {}
  virtual size_t write(uint8_t b) = 0;
  size_t write(const char* s) { return write((const uint8_t*)s, strlen(s)); }
  virtual size_t write(const uint8_t* buf, size_t n) { for (size_t i = 0; i < n; i++) write(buf[i]); return n; }
  virtual void flush() {}

  size_t print(const char* s) { return write(s); }
  size_t print(const std::string& s) { return write(s.c_str()); }
  size_t print(char c) { return write((uint8_t)c); }
  size_t print(unsigned char v, int base = DEC) { return printNum((unsigned long)v, base); }
  size_t print(int v, int base = DEC) { return printSigned(v, base); }
  size_t print(unsigned int v, int base = DEC) { return printNum(v, base); }
  size_t print(long v, int base = DEC) { return printSigned(v, base); }
  size_t print(unsigned long v, int base = DEC) { return printNum(v, base); }
  size_t print(long long v, int base = DEC) { return printSigned((long)v, base); }
  size_t print(unsigned long long v, int base = DEC) { return printNum((unsigned long)v, base); }
  size_t print(short v, int base = DEC) { return printSigned(v, base); }
  size_t print(unsigned short v, int base = DEC) { return printNum(v, base); }
  size_t print(double v, int digits = 2) { return printFloat(v, digits); }
  size_t print(float v, int digits = 2) { return printFloat(v, digits); }
  size_t print(bool v) { return printNum(v ? 1 : 0, DEC); }

  template <typename T> size_t println(T v) { size_t n = print(v); return n + println(); }
  template <typename T> size_t println(T v, int f) { size_t n = print(v, f); return n + println(); }
  size_t println() { return write((const uint8_t*)"\r\n", 2); }

 private:
  size_t printNum(unsigned long v, int base) { char b[70]; ultoa(v, b, base == 0 ? 10 : base); return write(b); }
  size_t printSigned(long v, int base) {
    if (base == DEC) { char b[70]; ltoa(v, b, 10); return write(b); }
    return printNum((unsigned long)(uint32_t)v, base);
  }
  size_t printFloat(double number, int digits) {
    std::string out;
    if (std::isnan(number)) return write("nan");
    if (std::isinf(number)) return write("inf");
    if (number > 4294967040.0 || number < -4294967040.0) return write("ovf");
    if (number < 0.0) { out += '-'; number = -number; }
    double rounding = 0.5;
    for (int i = 0; i < digits; ++i) rounding *= 0.1;
    number += rounding;
    unsigned long ip = (unsigned long)number;
    double rem = number - (double)ip;
    out += std::to_string(ip);
    if (digits > 0) {
      out += '.';
      while (digits-- > 0) { rem *= 10.0; int d = (int)rem; out += (char)('0' + d); rem -= d; }
    }
    return write(out.c_str());
  }
};

class Stream : public Print {
 public:
  virtual int available() = 0;
  virtual int read() = 0;
  virtual int peek() { return -1; }
};

// USB serial: output goes to the harness's serial log; nobody types into it
namespace fake_serial {
inline FILE* log = nullptr;
}
class usb_serial_class : public Stream {
 public:
  void begin(long) {}
  void end() {}
  size_t write(uint8_t b) override { if (fake_serial::log) fputc(b, fake_serial::log); return 1; }
  using Print::write;
  int available() override { return 0; }
  int read() override { return -1; }
  explicit operator bool() const { return true; }
};
inline usb_serial_class Serial;

// UART: Serial1 is wired to the fake GPS, the others to nothing
class HardwareSerial : public Stream {
 public:
  explicit HardwareSerial(int n) : n_(n) {}
  void begin(long) {}
  void end() {}
  size_t write(uint8_t b) override { if (n_ == 1) fcb_gps_write(b); return 1; }
  using Print::write;
  int available() override { return n_ == 1 ? fcb_gps_available() : 0; }
  int read() override { return n_ == 1 ? fcb_gps_read() : -1; }
  void flush() override {}
  void clear() {}

 private:
  int n_;
};
inline HardwareSerial Serial1(1), Serial2(2), Serial3(3), Serial4(4), Serial5(5), Serial6(6), Serial7(7), Serial8(8);
