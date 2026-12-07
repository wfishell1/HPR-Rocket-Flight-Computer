// In-memory stand-in for SdFat, so the real Main Code/SD.ino compiles and runs on a laptop.
// Files live in a std::map; FsFile mimics the Arduino Print methods SD.ino uses
// (println ends lines with "\r\n", print(uint8_t) prints a number, print(char) a character).
#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>

#define FILE_READ 0
#define FILE_WRITE 1
#define FIFO_SDIO 0
struct SdioConfig { SdioConfig(int) {} };

inline std::map<std::string, std::string> g_files;   // name -> contents

class FsFile {
 public:
  FsFile() = default;
  explicit FsFile(const std::string& name) : name_(name), open_(true) {}

  // --- Print ---
  void print(const char* s) { put(s); }
  void print(const std::string& s) { put(s); }
  void print(char c) { put(std::string(1, c)); }
  void print(unsigned char v) { put(std::to_string((unsigned)v)); }
  void print(int v) { put(std::to_string(v)); }
  void print(unsigned v) { put(std::to_string(v)); }
  void print(long v) { put(std::to_string(v)); }
  void print(unsigned long v) { put(std::to_string(v)); }
  void print(double v, int digits) { printFloat(v, digits); }
  template <typename T> void println(T v) { print(v); put("\r\n"); }
  void println() { put("\r\n"); }

  // --- raw I/O ---
  size_t write(const char* buf, size_t n) { put(std::string(buf, n)); return n; }
  int read() {
    const std::string& s = g_files[name_];
    if (pos_ >= s.size()) return -1;
    return (unsigned char)s[pos_++];
  }
  void flush() {}
  void close() { open_ = false; }
  explicit operator bool() const { return open_; }

 private:
  void put(const std::string& s) { if (open_) g_files[name_] += s; }
  // Teensy cores Print::printFloat
  void printFloat(double number, uint8_t digits) {
    if (std::isnan(number)) { put("nan"); return; }
    if (std::isinf(number)) { put("inf"); return; }
    if (number > 4294967040.0f || number < -4294967040.0f) { put("ovf"); return; }
    std::string out;
    if (number < 0.0) { out += '-'; number = -number; }
    double rounding = 0.5;
    for (uint8_t i = 0; i < digits; ++i) rounding *= 0.1;
    number += rounding;
    unsigned long int_part = (unsigned long)number;
    double remainder = number - (double)int_part;
    out += std::to_string(int_part);
    if (digits > 0) {
      out += '.';
      while (digits-- > 0) {
        remainder *= 10.0;
        uint8_t n = (uint8_t)remainder;
        out += (char)('0' + n);
        remainder -= n;
      }
    }
    put(out);
  }
  std::string name_;
  size_t pos_ = 0;
  bool open_ = false;
};

class SdFs {
 public:
  bool begin(SdioConfig) { return true; }
  bool exists(const char* name) { return g_files.count(name) > 0; }
  FsFile open(const char* name, int mode) {
    if (mode == FILE_WRITE) g_files[name];   // create if missing; writes append
    else if (!exists(name)) return FsFile();
    return FsFile(name);
  }
  bool remove(const char* name) { return g_files.erase(name) > 0; }
};
