// Reference outputs for the Rust SD port (rust/flight/src/sd_log.rs, settings.rs).
//
// Compiles the real, unmodified Main Code/SD.ino against an in-memory SdFat stub
// (sd_stubs/SdFat.h), drives it with known inputs, and prints what it wrote.
// The Rust tests in rust/flight/tests/sd_vs_cpp.rs replay the same inputs and compare.
//
//   ./sd_oracle settings <Settings.txt>        settings struct after readFlightSettingsSD
//   ./sd_oracle floats                         writeFloatData / writeFloatData2 outputs
//   ./sd_oracle header                         createNextFileSD outputs
//   ./sd_oracle rows <trace.csv> <profile> <testMode> <every>   writeSDflightData rows
//   ./sd_oracle footer <Settings.txt>          writeSDfooterClose output
//   ./sd_oracle gpslog <nchars>                updateGPSlogSD + close output
//
// Floats are exchanged as their IEEE-754 bit patterns (hex) so both sides see identical values.
// Text outputs are escaped: \ -> \\, CR -> \r, LF -> \n.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

// ---------------------------------------------------------------- Arduino stubs
typedef uint8_t byte;
typedef bool boolean;
#define F(x) (x)
inline uint32_t micros() { return 0; }

struct EEPROMStub { void update(int, uint8_t) {} };
inline EEPROMStub EEPROM;
struct SerialStub {
  template <typename T> void print(T) {}
  template <typename T> void println(T) {}
  void println() {}
};
inline SerialStub Serial;

// GPS.speed.mph() / GPS.course.deg(): set per row by the oracle
inline double g_gpsMph = 0, g_gpsCourse = 0;
struct GPSSpeed { double mph() { return g_gpsMph; } };
struct GPSCourse { double deg() { return g_gpsCourse; } };
struct GPSStub { GPSSpeed speed; GPSCourse course; };
inline GPSStub GPS;

// AVR/Teensy non-standard conversions (base 10 is the only base SD.ino uses)
inline char* itoa(int v, char* s, int) { sprintf(s, "%d", v); return s; }
inline char* ltoa(long v, char* s, int) { sprintf(s, "%ld", v); return s; }
inline char* ultoa(unsigned long v, char* s, int) { sprintf(s, "%lu", v); return s; }
inline char* dtostrf(float v, int width, unsigned prec, char* s) {
  sprintf(s, "%*.*f", width, (int)prec, (double)v);
  return s;
}

// on Teensy, unsigned long and long are 32 bits; the laptop's are 64. SD.ino only stores
// values that fit, and prints through ultoa/ltoa, so the wider type doesn't change output.
#include "../../Main Code/declarations.h"

// globals defined in HPR_Rocket_Flight_PC_V4_7_2.ino that SD.ino reads
const float codeVersion = 4.72;   // :150
int cyclesBtwn = 0;               // :1038
uint32_t sampleTime = 0UL;        // :1039

// the Arduino build generates these prototypes for .ino files automatically
float parseNextVariable(bool flag);
void writeIntData(int dataValue);
void writeULongData(unsigned long dataValue);
void writeLongData(long dataValue);
void writeFloatData(float dataValue, uint8_t decimals);
void writeFloatData2(float dataValue, uint8_t decimals);
void writeBoolData(bool dataBool);
void updateStrPosn();

#define ARDUINO_TEENSY41
#include <SdFat.h>
#include "../../Main Code/SD.ino"

// ---------------------------------------------------------------- helpers
static uint32_t bits(float f) { uint32_t b; memcpy(&b, &f, 4); return b; }
static float fromBits(uint32_t b) { float f; memcpy(&f, &b, 4); return f; }
static std::string hex(float f) { char s[16]; sprintf(s, "%08x", bits(f)); return s; }

static std::string esc(const std::string& s) {
  std::string o;
  for (char c : s) {
    if (c == '\\') o += "\\\\";
    else if (c == '\r') o += "\\r";
    else if (c == '\n') o += "\\n";
    else o += c;
  }
  return o;
}

// deterministic xorshift so the golden files are reproducible
static uint64_t rng = 0x9E3779B97F4A7C15ULL;
static uint32_t rnd() { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return (uint32_t)(rng >> 16); }
static int rint(int lo, int hi) { return lo + (int)(rnd() % (uint32_t)(hi - lo + 1)); }
static float rflt(float lo, float hi) { return lo + (hi - lo) * (float)(rnd() % 1000000) / 1000000.0f; }
static bool rbool(int pctTrue) { return (int)(rnd() % 100) < pctTrue; }

static std::string slurp(const char* path) {
  std::ifstream f(path, std::ios::binary);
  if (!f) { fprintf(stderr, "cannot open %s\n", path); exit(1); }
  std::stringstream ss; ss << f.rdbuf(); return ss.str();
}

static void loadSettings(const char* path) {
  g_files.clear();
  unitConvert = 3.2808F;               // declarations.h:513 initial value
  g_files["Settings.txt"] = slurp(path);
  readFlightSettingsSD();
}

// ---------------------------------------------------------------- modes
static void modeSettings(const char* path) {
  loadSettings(path);
  printf("rocketName=%s\n", settings.rocketName);
  printf("fltProfile=%c\nunits=%c\nreportStyle=%c\n", settings.fltProfile, settings.units, settings.reportStyle);
  printf("unitConvert=%s\n", hex(unitConvert).c_str());
  printf("setupTime=%lu\n", settings.setupTime);
  printf("mainDeployAlt=%s\n", hex(settings.mainDeployAlt).c_str());
  printf("apogeeDelay=%lu\nrcdTime=%lu\n", settings.apogeeDelay, settings.rcdTime);
  printf("silentMode=%d\nmagSwitchEnable=%d\ninflightRecover=%d\nGPSlog=%d\n",
         settings.silentMode, settings.magSwitchEnable, settings.inflightRecover, settings.GPSlog);
  printf("fireTime=%lu\n", settings.fireTime);
  printf("pyro1Func=%c\npyro2Func=%c\npyro3Func=%c\npyro4Func=%c\n",
         settings.pyro1Func, settings.pyro2Func, settings.pyro3Func, settings.pyro4Func);
  printf("TXenable=%d\nTXpwr=%d\nTXfreq=%s\nFHSS=%d\n", settings.TXenable, settings.TXpwr,
         hex(settings.TXfreq).c_str(), settings.FHSS);
  printf("boosterSeparationDelay=%lu\nsustainerFireDelay=%lu\n", settings.boosterSeparationDelay,
         settings.sustainerFireDelay);
  printf("airStart1Event=%c\nairStart1Delay=%lu\nairStart2Event=%c\nairStart2Delay=%lu\n",
         settings.airStart1Event, settings.airStart1Delay, settings.airStart2Event, settings.airStart2Delay);
  printf("altThreshold=%d\nmaxAngle=%d\n", settings.altThreshold, settings.maxAngle);
  printf("stableRotn=%d\nstableVert=%d\nflyBack=%d\nserialDebug=%d\n", settings.stableRotn,
         settings.stableVert, settings.flyBack, settings.serialDebug);
}

static std::string fmtTrunc(float v, uint8_t d) {
  strPosn = 0; writeFloatData(v, d); return std::string(dataString, strPosn - 1);  // drop the comma
}
static std::string fmtRound(float v, uint8_t d) {
  strPosn = 0; writeFloatData2(v, d); return std::string(dataString, strPosn - 1);
}

static void modeFloats() {
  std::vector<float> vals = {0.0f, -0.0f, 0.5f, -0.5f, 0.05f, 0.005f, 1e-7f, 0.29f, 1.005f, 2.675f,
                             0.125f, 0.375f, 0.625f, 32767.99f, -32767.99f, 433.25f, 1013.25f,
                             40.123456f, -105.987654f, 9.80665f, 123.456789f, 99.995f, -0.001f,
                             1.0f, 10.0f, 100.0f, 1000.0f, 32767.0f};
  for (int i = 0; i < 3000; i++) {   // magnitudes 1e-6 .. 3e4, both signs
    float mag = powf(10.0f, rflt(-6.0f, 4.5f));
    vals.push_back(rbool(50) ? -mag : mag);
  }
  const uint8_t decs[] = {0, 1, 2, 3, 6};
  for (float v : vals)
    for (uint8_t d : decs) {
      bool ub = !std::isfinite(v) || fabsf(v) >= 32768.0f;   // (int16_t) cast is undefined there
      printf("%s\t%d\t%s\t%s\n", hex(v).c_str(), d, ub ? "UB" : fmtTrunc(v, d).c_str(), fmtRound(v, d).c_str());
    }
  // writeFloatData2 (dtostrf) is fine for large values and non-finite ones
  const float big[] = {32768.5f, 45000.25f, -98765.4f, 1234567.0f, NAN, INFINITY, -INFINITY};
  for (float v : big) for (uint8_t d : decs) printf("%s\t%d\tUB\t%s\n", hex(v).c_str(), d, fmtRound(v, d).c_str());
}

static void modeHeader() {
  struct Case { int existing; bool testMode; bool gpsLog; };
  const Case cases[] = {{0, false, false}, {0, true, true}, {1, false, true}, {9, false, false}, {12, true, true}, {98, false, true}};
  for (const Case& c : cases) {
    g_files.clear();
    for (int i = 1; i <= c.existing; i++) { char nm[20]; sprintf(nm, "FLIGHT%02d.txt", i); g_files[nm] = "old"; }
    settings.testMode = c.testMode; settings.GPSlog = c.gpsLog;
    createNextFileSD();
    // report every file that is new or changed
    printf("CASE\t%d\t%d\t%d\n", c.existing, c.testMode, c.gpsLog);
    for (auto& kv : g_files) if (kv.second != "old") printf("FILE\t%s\t%s\n", kv.first.c_str(), esc(kv.second).c_str());
  }
  settings.testMode = false; settings.GPSlog = false;
}

struct Col { std::map<std::string, int> idx; std::vector<std::string> f; float num(const char* k) { return std::stof(f[idx[k]]); } };

static void modeRows(const char* trace, char profile, bool testMode, int every) {
  settings.fltProfile = profile; settings.testMode = testMode;
  std::ifstream in(trace);
  std::string line; std::getline(in, line);
  Col c; { std::stringstream ss(line); std::string h; int i = 0; while (std::getline(ss, h, ',')) c.idx[h] = i++; }
  g_files.clear(); outputFile = SD.open("ROWS.txt", FILE_WRITE);

  int row = 0, extremes = 200;
  for (;;) {
    bool fromTrace = false;
    if (std::getline(in, line)) {
      if (row++ % every != 0) continue;
      c.f.clear(); std::stringstream ss(line); std::string v; while (std::getline(ss, v, ',')) c.f.push_back(v);
      fromTrace = true;
    } else if (extremes-- <= 0) break;

    auto pick = [&](const char* k, float lo, float hi) { return fromTrace ? c.num(k) : rflt(lo, hi); };
    fltTime.timeCurrent = fromTrace ? (unsigned long)(c.num("time_s") * 1e6) : (unsigned long)rnd();
    accel.x = rint(-32768, 32767); accel.y = rint(-32768, 32767); accel.z = fromTrace ? (int16_t)c.num("accel_z_counts") : rint(-32768, 32767);
    gyro.x = rint(-32768, 32767); gyro.y = rint(-32768, 32767); gyro.z = rint(-32768, 32767);
    highG.x = rint(-32768, 32767); highG.y = rint(-32768, 32767); highG.z = rint(-32768, 32767);
    cyclesBtwn = rint(0, 60); accel.newSamp = rbool(80); gyro.newSamp = rbool(80); highG.newSamp = rbool(50);
    sampleTime = rnd() % 6000; writeTime = rnd() % 30000;
    highGsmooth = rflt(-3000, 3000);
    rollZ = rint(-200000, 200000); yawY = rint(-1800, 1800); pitchX = rint(-1800, 1800); offVert = fromTrace ? (int)c.num("offVert") : rint(0, 1800);
    // trunc-formatted floats: realistic flight values, plus near-limit extremes (|v| < 32768)
    accelVel = pick("accelVel", -32767.99f, 32767.99f); accelAlt = pick("accelAlt", -32767.99f, 32767.99f);
    fusionVel = pick("fusionVel", -32767.99f, 32767.99f); fusionAlt = pick("fusionAlt", -32767.99f, 32767.99f);
    bool* ev[] = {&events.liftoff, &events.boosterBurnout, &events.boosterBurnoutCheck, &events.boosterSeparation,
                  &events.sustainerFireCheck, &events.sustainerFire, &events.sustainerIgnition, &events.sustainerBurnout,
                  &events.airStart1Check, &events.airStart1Fire, &events.airStart1Ignition, &events.airStart1Burnout,
                  &events.airStart2Check, &events.airStart2Fire, &events.airStart2Ignition, &events.airStart2Burnout,
                  &events.apogee, &events.apogeeFire, &events.mainDeploy, &events.touchdown, &events.timeOut};
    std::string evs; for (bool* e : ev) { *e = rbool(50); evs += *e ? '1' : '0'; }
    radio.event = fromTrace ? (uint8_t)c.num("radio_event") : rint(0, 32);
    pyroMap* py[] = {&pyro1, &pyro2, &pyro3, &pyro4};
    std::string cont, fire; for (pyroMap* p : py) { p->contStatus = rbool(70); p->fireStatus = rbool(20); cont += p->contStatus ? '1' : '0'; fire += p->fireStatus ? '1' : '0'; }
    pins.firePin = rint(0, 40);
    baro.newSamp = rbool(50); baro.Alt = pick("baro_Alt", -2000, 30000); baro.smoothAlt = baro.Alt + rflt(-5, 5);
    baro.Vel = pick("baro_Vel", -900, 900); baro.pressure = rflt(250, 1100);
    baro.newTemp = rbool(30); baro.temperature = rflt(-40, 60);
    writeVolt = rbool(10); voltage = rflt(3.0f, 9.0f);
    mag.newSamp = rbool(30); mag.x = rint(-32768, 32767); mag.y = rint(-32768, 32767); mag.z = rint(-32768, 32767);
    gnss.SDwrite = rbool(20); gnss.latitude = rflt(-90, 90); gnss.longitude = rflt(-180, 180);
    float mph = rflt(0, 2500), course = rflt(0, 359.99f); g_gpsMph = mph; g_gpsCourse = course;
    gnss.alt = rflt(-100, 40000); radio.satNum = rint(0, 30);
    SDradioTX = rbool(25); radio.packetnum = rint(0, 32767);

    // inputs, captured before writeSDflightData clears the new-sample flags
    std::ostringstream o;
    o << fltTime.timeCurrent << '\t' << accel.x << '\t' << accel.y << '\t' << accel.z << '\t' << gyro.x << '\t' << gyro.y << '\t' << gyro.z
      << '\t' << highG.x << '\t' << highG.y << '\t' << highG.z << '\t' << cyclesBtwn << '\t' << accel.newSamp << gyro.newSamp << highG.newSamp
      << '\t' << sampleTime << '\t' << writeTime << '\t' << hex(highGsmooth) << '\t' << rollZ << '\t' << yawY << '\t' << pitchX << '\t' << offVert
      << '\t' << hex(accelVel) << '\t' << hex(accelAlt) << '\t' << hex(fusionVel) << '\t' << hex(fusionAlt) << '\t' << evs << '\t' << (int)radio.event
      << '\t' << cont << '\t' << fire << '\t' << (int)pins.firePin
      << '\t' << baro.newSamp << '\t' << hex(baro.Alt) << '\t' << hex(baro.smoothAlt) << '\t' << hex(baro.Vel) << '\t' << hex(baro.pressure)
      << '\t' << baro.newTemp << '\t' << hex(baro.temperature) << '\t' << writeVolt << '\t' << hex(voltage)
      << '\t' << mag.newSamp << '\t' << mag.x << '\t' << mag.y << '\t' << mag.z
      << '\t' << gnss.SDwrite << '\t' << hex(gnss.latitude) << '\t' << hex(gnss.longitude) << '\t' << hex(mph) << '\t' << hex(gnss.alt)
      << '\t' << hex(course) << '\t' << (int)radio.satNum << '\t' << SDradioTX << '\t' << radio.packetnum;

    size_t before = g_files["ROWS.txt"].size();
    writeSDflightData();
    std::string out = g_files["ROWS.txt"].substr(before);
    if (out.size() < 2 || out.substr(out.size() - 2) != "\r\n") { fprintf(stderr, "row without CRLF\n"); exit(1); }
    printf("%s\t%s\n", o.str().c_str(), out.substr(0, out.size() - 2).c_str());
  }
}

static void modeFooter(const char* path) {
  loadSettings(path);
  strcpy(settings.callSign, "KD9XYZ"); strcpy(settings.HWid, "41A");
  outputFile = SD.open("FOOT.txt", FILE_WRITE); gpsFile = SD.open("GPS.txt", FILE_WRITE);
  for (int k = 0; k < 6; k++) {
    g_files["FOOT.txt"].clear();
    outputFile = SD.open("FOOT.txt", FILE_WRITE);
    baro.maxAlt = rflt(0, 9000); gnss.maxAlt = rflt(0, 9000); maxVelocity = rflt(0, 900); maxG = rflt(0, 400);
    baro.baseAlt = rflt(-50, 3000); fltTime.padTime = rnd() % 900000000; yawY0 = rflt(-10, 10); pitchX0 = rflt(-10, 10);
    accel.x0 = rint(-32768, 32767); accel.y0 = rint(-32768, 32767); accel.z0 = rint(-32768, 32767); highG.z0 = rint(-32768, 32767);
    mag.x0 = rint(-32768, 32767); mag.y0 = rint(-32768, 32767); mag.z0 = rint(-32768, 32767);
    gyro.biasX = rint(-500, 500); gyro.biasY = rint(-500, 500); gyro.biasZ = rint(-500, 500);
    accel.biasX = rint(-500, 500); accel.biasY = rint(-500, 500); accel.biasZ = rint(-500, 500);
    highG.biasX = rint(-500, 500); highG.biasY = rint(-500, 500); highG.biasZ = rint(-500, 500);
    mag.biasX = rint(-500, 500); mag.biasY = rint(-500, 500); mag.biasZ = rint(-500, 500);
    baro.pressOffset = rflt(-5, 5); baro.tempOffset = rflt(-5, 5); baro.seaLevelPressure = rflt(980, 1040);
    eventData* ed[] = {&gnss.liftoff, &gnss.touchdown};
    for (eventData* e : ed) {
      e->year = rint(20, 39); e->month = rint(1, 12); e->day = rint(1, 28);
      e->hour = rint(0, 23); e->minute = rint(0, 59); e->second = rint(0, 59);
      e->alt = rflt(0, 3000); e->latitude = rflt(-90, 90); e->longitude = rflt(-180, 180);
    }
    gnss.baseAlt = rflt(0, 3000);

    std::ostringstream o;
    o << hex(baro.maxAlt) << '\t' << hex(gnss.maxAlt) << '\t' << hex(maxVelocity) << '\t' << hex(maxG) << '\t' << hex(baro.baseAlt)
      << '\t' << fltTime.padTime << '\t' << hex(yawY0) << '\t' << hex(pitchX0)
      << '\t' << accel.x0 << '\t' << accel.y0 << '\t' << accel.z0 << '\t' << highG.z0 << '\t' << mag.x0 << '\t' << mag.y0 << '\t' << mag.z0
      << '\t' << gyro.biasX << '\t' << gyro.biasY << '\t' << gyro.biasZ << '\t' << accel.biasX << '\t' << accel.biasY << '\t' << accel.biasZ
      << '\t' << highG.biasX << '\t' << highG.biasY << '\t' << highG.biasZ << '\t' << mag.biasX << '\t' << mag.biasY << '\t' << mag.biasZ
      << '\t' << hex(baro.pressOffset) << '\t' << hex(baro.tempOffset) << '\t' << hex(baro.seaLevelPressure) << '\t' << hex(gnss.baseAlt);
    for (eventData* e : ed)
      o << '\t' << e->year << '\t' << (int)e->month << '\t' << (int)e->day << '\t' << (int)e->hour << '\t' << (int)e->minute
        << '\t' << (int)e->second << '\t' << hex(e->alt) << '\t' << hex(e->latitude) << '\t' << hex(e->longitude);
    writeSDfooterClose();
    printf("%s\t%s\n", o.str().c_str(), esc(g_files["FOOT.txt"]).c_str());
  }
}

static void modeGpsLog(int n) {
  g_files.clear();
  settings.GPSlog = true;
  outputFile = SD.open("FLIGHT01.txt", FILE_WRITE);
  gpsFile = SD.open("GPSlog01.nmea", FILE_WRITE);
  gpsFile.println("GPS Log");
  for (int i = 0; i < n; i++) updateGPSlogSD((char)('A' + i % 26));
  // close the way touchdown does (writeSDfooterClose ends with gpsFile.close())
  outputFile.close(); gpsFile.close();
  printf("%s\n", esc(g_files["GPSlog01.nmea"]).c_str());
}

int main(int argc, char** argv) {
  if (argc < 2) { fprintf(stderr, "usage: see header comment\n"); return 1; }
  std::string m = argv[1];
  if (m == "settings" && argc == 3) modeSettings(argv[2]);
  else if (m == "floats") modeFloats();
  else if (m == "header") modeHeader();
  else if (m == "rows" && argc == 6) modeRows(argv[2], argv[3][0], atoi(argv[4]) != 0, atoi(argv[5]));
  else if (m == "footer" && argc == 3) modeFooter(argv[2]);
  else if (m == "gpslog" && argc == 3) modeGpsLog(atoi(argv[2]));
  else { fprintf(stderr, "bad arguments\n"); return 1; }
  return 0;
}
