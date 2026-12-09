// Runs the ORIGINAL flight computer firmware (Main Code/*.ino, unchanged) on the fake chips.
//
//   ./ino_board <sensors.csv> [--profile S|2] [--out <prefix>] [--pad-hold <s>]
//               [--ematches <mask>] [--loop-us <us>]
//
// The sketch is compiled exactly as the Arduino IDE would (gen_sketch.py joins the .ino
// files and adds prototypes); the Arduino libraries are replaced by the stand-ins in
// arduino/, which talk to the Rust fake chips (rust/fake_chips/ffi). The SD card starts with
// Main Code/Settings.txt and EEPROMsettings.txt on it, like a card prepared for flight.
//
// Outputs (next to <prefix>):
//   <prefix>_events.csv   every radio event code the firmware raised, with flight time
//   <prefix>_radio.csv    every packet the fake radio transmitted
//   <prefix>_pyro.csv     every fire-pin edge on each e-match
//   <prefix>_gps.csv      GPS configuration messages acknowledged
//   <prefix>_serial.txt   everything the firmware printed on USB serial
//   <prefix>_sd_<file>    every file on the SD card afterwards (the flight log, ...)

#include "sketch.cpp"  // pulls in arduino/Arduino.h (with <fstream>, <sstream>) first

#include <csignal>
#include <execinfo.h>
#include <unistd.h>
#include <mach-o/dyld.h>

// If the firmware crashes, print where (function names) and exit right away.
static void onCrash(int sig) {
  void* frames[64];
  int n = backtrace(frames, 64);
  fprintf(stderr, "\n[harness] CRASH (signal %d). Call stack, innermost first:\n", sig);
  backtrace_symbols_fd(frames, n, 2);
  // for: atos -o ino_board -l <load> <address...>
  fprintf(stderr, "[harness] load address %p, frames:", (void*)_dyld_get_image_header(0));
  for (int i = 0; i < n; i++) fprintf(stderr, " %p", frames[i]);
  fprintf(stderr, "\n");
  _exit(128 + sig);
}

// The firmware is stuck in an endless loop (Wire.h): save what the board did and stop.
static std::string g_prefix;
static FILE* g_events = nullptr;
static void onHang() {
  fprintf(stderr, "[harness] HUNG waiting for I2C at flight time %.3f s\n", fcb_flight_time_s());
  if (g_events) fclose(g_events);
  fcb_write_results(g_prefix.c_str());
  _exit(3);
}

#ifndef MAIN_CODE_DIR
#error "build with -DMAIN_CODE_DIR=\"...\""
#endif

static std::string slurp(const std::string& path) {
  std::ifstream f(path, std::ios::binary);
  if (!f) { fprintf(stderr, "can't read %s\n", path.c_str()); exit(1); }
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

// replace the value of "key = value" in a settings file
static void setSetting(std::string& text, const std::string& key, const std::string& value) {
  size_t at = text.find("\n" + key + " = ");
  if (at == std::string::npos) { fprintf(stderr, "setting %s not found\n", key.c_str()); exit(1); }
  size_t start = at + 1 + key.size() + 3;
  size_t end = text.find_first_of("\r\n", start);
  text.replace(start, end - start, value);
}

int main(int argc, char** argv) {
  if (argc < 2) {
    fprintf(stderr, "usage: %s <sensors.csv> [--profile S|2] [--out prefix] [--pad-hold s] [--ematches mask] [--loop-us us]\n", argv[0]);
    return 1;
  }
  signal(SIGSEGV, onCrash);
  signal(SIGBUS, onCrash);
  signal(SIGABRT, onCrash);
  signal(SIGFPE, onCrash);
  std::string csv = argv[1], prefix, profile = "S";
  double pad_hold = 15.0;
  uint32_t loop_us = 200;
  int mask = -1;
  for (int i = 2; i + 1 < argc; i += 2) {
    std::string a = argv[i];
    if (a == "--profile") profile = argv[i + 1];
    else if (a == "--out") prefix = argv[i + 1];
    else if (a == "--pad-hold") pad_hold = atof(argv[i + 1]);
    else if (a == "--ematches") mask = (int)strtol(argv[i + 1], nullptr, 0);
    else if (a == "--loop-us") loop_us = (uint32_t)atoi(argv[i + 1]);
  }
  if (prefix.empty()) prefix = csv.substr(0, csv.rfind('.')) + "_ino";

  g_prefix = prefix;
  g_onHang = onHang;

  // the SD card, prepared for flight
  std::string settingsTxt = slurp(std::string(MAIN_CODE_DIR) + "/Settings.txt");
  if (profile == "2") {
    setSetting(settingsTxt, "flightProfile", "2");
    setSetting(settingsTxt, "pyro1function", "B");
    setSetting(settingsTxt, "pyro2function", "I");
    if (mask < 0) mask = 0xF;
  }
  if (mask < 0) mask = 0xC;  // single stage: e-matches on apogee (3) and main (4)
  g_files["Settings.txt"] = settingsTxt;
  g_files["EEPROMsettings.txt"] = slurp(std::string(MAIN_CODE_DIR) + "/EEPROMsettings.txt");

  fake_serial::log = fopen((prefix + "_serial.txt").c_str(), "w");
  if (fake_serial::log) setvbuf(fake_serial::log, nullptr, _IONBF, 0);  // keep output if we crash
  fprintf(stderr, "[harness] SD card prepared, loading flight\n");
  if (fcb_init(csv.c_str(), pad_hold, (uint32_t)mask, 0.0) != 0) { fprintf(stderr, "can't load %s\n", csv.c_str()); return 1; }

  // The board has been calibrated on the bench: accelCalibrate() (Calibration.ino) stores
  // which sensor axis points along each rocket axis, and its sign. Store what it would for
  // a board mounted upright (sensor axes = rocket axes, all +1). Biases are left erased, so
  // setup() uses zero bias (the fake sensors have none).
  const struct { int sign, ptr; } axes[] = {
      {eeprom.accelXsign, eeprom.accelXptr}, {eeprom.accelYsign, eeprom.accelYptr}, {eeprom.accelZsign, eeprom.accelZptr},
      {eeprom.gyroXsign, eeprom.gyroXptr},   {eeprom.gyroYsign, eeprom.gyroYptr},   {eeprom.gyroZsign, eeprom.gyroZptr},
      {eeprom.magXsign, eeprom.magXptr},     {eeprom.magYsign, eeprom.magYptr},     {eeprom.magZsign, eeprom.magZptr},
      {eeprom.highGxSign, eeprom.highGxPtr}, {eeprom.highGySign, eeprom.highGyPtr}, {eeprom.highGzSign, eeprom.highGzPtr}};
  for (int i = 0; i < 12; i++) {
    EEPROM.update(axes[i].sign, 1);
    EEPROM.update(axes[i].ptr, "XYZ"[i % 3]);
  }

  fprintf(stderr, "[harness] flight loaded, running setup()\n");
  setup();
  fprintf(stderr, "[harness] setup() returned\n");
  fcb_start_flight();
  fprintf(stderr, "setup() done; flight starts in %.1f s of pad time\n", pad_hold);

  FILE* ev = fopen((prefix + "_events.csv").c_str(), "w");
  g_events = ev;
  fprintf(ev, "flight_time_s,code\n");
  int lastEvent = -1;
  double endAt = 1e30;
  for (uint64_t pass = 0;; pass++) {
    loop();
    fcb_advance_us(loop_us);

    // interrupts: interval timers, then the radio's DIO0 (TX done) rising edge
    uint32_t now = fcb_micros();
    IntervalTimer::service(now);
    bool dio0 = fcb_radio_dio0() != 0;
    for (auto& p : fake_isr::pins) {
      if (p.pin == 28) {
        if (dio0 && !p.last && p.mode == RISING) p.fn();
        p.last = dio0;
      }
    }

    double t = fcb_flight_time_s();
    if (radio.event != lastEvent) {
      lastEvent = radio.event;
      fprintf(ev, "%.6f,%d\n", t, lastEvent);
    }
    if ((events.touchdown || events.timeOut) && endAt > 1e29) endAt = t + 2.0;
    if (t > endAt) break;
    if (fcb_flight_data_done() && t > 900.0) { fprintf(stderr, "no touchdown detected\n"); break; }
  }
  fclose(ev);
  if (fake_serial::log) fclose(fake_serial::log);

  for (auto& f : g_files) {
    std::ofstream out(prefix + "_sd_" + f.first, std::ios::binary);
    out << f.second;
  }
  fcb_write_results(prefix.c_str());
  fprintf(stderr, "touchdown=%d timeOut=%d, wrote %s_*\n", (int)events.touchdown, (int)events.timeOut, prefix.c_str());
  return 0;
}
