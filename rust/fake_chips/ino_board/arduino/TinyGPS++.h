// Stand-in for the TinyGPS++ library (not in this repo): the part of its API the firmware
// uses, parsing $--GGA and $--RMC sentences with checksums. Like TinyGPS++, a value's
// isUpdated() flag is set when a sentence carrying it is committed and cleared when the
// value is read.
//
// NOTE: this is the one piece of the firmware's own dependencies that is a stand-in, not
// the original library code.
#pragma once
#include <Arduino.h>

class TinyGPSLocation {
 public:
  bool isValid() const { return valid_; }
  bool isUpdated() const { return updated_; }
  double lat() { updated_ = false; return lat_; }
  double lng() { updated_ = false; return lng_; }
  double lat_ = 0, lng_ = 0;
  bool valid_ = false, updated_ = false;
};

class TinyGPSAltitude {
 public:
  bool isValid() const { return valid_; }
  bool isUpdated() const { return updated_; }
  double meters() { updated_ = false; return m_; }
  double feet() { updated_ = false; return m_ * 3.28084; }
  double m_ = 0;
  bool valid_ = false, updated_ = false;
};

class TinyGPSInteger {
 public:
  bool isValid() const { return valid_; }
  bool isUpdated() const { return updated_; }
  uint32_t value() { updated_ = false; return v_; }
  uint32_t v_ = 0;
  bool valid_ = false, updated_ = false;
};

class TinyGPSDecimal {
 public:
  bool isValid() const { return valid_; }
  bool isUpdated() const { return updated_; }
  double hdop() { updated_ = false; return v_; }
  double v_ = 0;
  bool valid_ = false, updated_ = false;
};

class TinyGPSSpeed {
 public:
  bool isValid() const { return valid_; }
  bool isUpdated() const { return updated_; }
  double knots() { updated_ = false; return kn_; }
  double mps() { updated_ = false; return kn_ * 0.514444; }
  double mph() { updated_ = false; return kn_ * 1.15078; }
  double kmph() { updated_ = false; return kn_ * 1.852; }
  double kn_ = 0;
  bool valid_ = false, updated_ = false;
};

class TinyGPSCourse {
 public:
  bool isValid() const { return valid_; }
  bool isUpdated() const { return updated_; }
  double deg() { updated_ = false; return d_; }
  double d_ = 0;
  bool valid_ = false, updated_ = false;
};

class TinyGPSTime {
 public:
  bool isValid() const { return valid_; }
  bool isUpdated() const { return updated_; }
  uint8_t hour() { updated_ = false; return h_; }
  uint8_t minute() { updated_ = false; return m_; }
  uint8_t second() { updated_ = false; return s_; }
  uint8_t centisecond() { updated_ = false; return cs_; }
  uint8_t h_ = 0, m_ = 0, s_ = 0, cs_ = 0;
  bool valid_ = false, updated_ = false;
};

class TinyGPSDate {
 public:
  bool isValid() const { return valid_; }
  bool isUpdated() const { return updated_; }
  uint16_t year() { updated_ = false; return y_; }
  uint8_t month() { updated_ = false; return mo_; }
  uint8_t day() { updated_ = false; return d_; }
  uint16_t y_ = 2000;
  uint8_t mo_ = 0, d_ = 0;
  bool valid_ = false, updated_ = false;
};

class TinyGPSPlus {
 public:
  TinyGPSLocation location;
  TinyGPSAltitude altitude;
  TinyGPSInteger satellites;
  TinyGPSDecimal hdop;
  TinyGPSSpeed speed;
  TinyGPSCourse course;
  TinyGPSTime time;
  TinyGPSDate date;

  // feed one character; true when a valid sentence was just committed
  bool encode(char c) {
    if (c == '$') { line_.clear(); in_ = true; return false; }
    if (!in_) return false;
    if (c == '\r' || c == '\n') { in_ = false; return commit(); }
    if (line_.size() < 120) line_ += c; else in_ = false;
    return false;
  }

  uint32_t passedChecksum() const { return passed_; }
  uint32_t failedChecksum() const { return failed_; }
  uint32_t charsProcessed() const { return 0; }

 private:
  static double ddmm(const std::string& f, int deg_digits) {
    if (f.size() < (size_t)deg_digits) return 0;
    return atof(f.substr(0, deg_digits).c_str()) + atof(f.substr(deg_digits).c_str()) / 60.0;
  }

  void setTime(const std::string& t) {
    if (t.size() < 6) return;
    time.h_ = (uint8_t)atoi(t.substr(0, 2).c_str());
    time.m_ = (uint8_t)atoi(t.substr(2, 2).c_str());
    time.s_ = (uint8_t)atoi(t.substr(4, 2).c_str());
    time.cs_ = t.size() >= 9 ? (uint8_t)atoi(t.substr(7, 2).c_str()) : 0;
    time.valid_ = time.updated_ = true;
  }

  bool commit() {
    size_t star = line_.find('*');
    if (star == std::string::npos || star + 3 > line_.size()) { failed_++; return false; }
    uint8_t sum = 0;
    for (size_t i = 0; i < star; i++) sum ^= (uint8_t)line_[i];
    if (sum != (uint8_t)strtol(line_.substr(star + 1, 2).c_str(), nullptr, 16)) { failed_++; return false; }
    passed_++;
    std::vector<std::string> f;
    size_t start = 0;
    std::string body = line_.substr(0, star);
    while (true) {
      size_t comma = body.find(',', start);
      f.push_back(body.substr(start, comma == std::string::npos ? std::string::npos : comma - start));
      if (comma == std::string::npos) break;
      start = comma + 1;
    }
    if (f.empty() || f[0].size() < 5) return false;
    std::string tag = f[0].substr(2);
    if (tag == "GGA" && f.size() >= 10) {
      setTime(f[1]);
      bool fix = f[6] != "0" && !f[6].empty();
      satellites.v_ = (uint32_t)atoi(f[7].c_str());
      satellites.valid_ = satellites.updated_ = true;
      hdop.v_ = atof(f[8].c_str());
      hdop.valid_ = hdop.updated_ = true;
      if (fix) {
        location.lat_ = ddmm(f[2], 2) * (f[3] == "S" ? -1 : 1);
        location.lng_ = ddmm(f[4], 3) * (f[5] == "W" ? -1 : 1);
        location.valid_ = location.updated_ = true;
        altitude.m_ = atof(f[9].c_str());
        altitude.valid_ = altitude.updated_ = true;
      }
      return true;
    }
    if (tag == "RMC" && f.size() >= 10) {
      setTime(f[1]);
      if (f[2] == "A") {
        location.lat_ = ddmm(f[3], 2) * (f[4] == "S" ? -1 : 1);
        location.lng_ = ddmm(f[5], 3) * (f[6] == "W" ? -1 : 1);
        location.valid_ = location.updated_ = true;
        speed.kn_ = atof(f[7].c_str());
        speed.valid_ = speed.updated_ = true;
        course.d_ = atof(f[8].c_str());
        course.valid_ = course.updated_ = true;
      }
      if (f[9].size() == 6) {
        date.d_ = (uint8_t)atoi(f[9].substr(0, 2).c_str());
        date.mo_ = (uint8_t)atoi(f[9].substr(2, 2).c_str());
        date.y_ = (uint16_t)(2000 + atoi(f[9].substr(4, 2).c_str()));
        date.valid_ = date.updated_ = true;
      }
      return true;
    }
    return false;
  }

  std::string line_;
  bool in_ = false;
  uint32_t passed_ = 0, failed_ = 0;
};
