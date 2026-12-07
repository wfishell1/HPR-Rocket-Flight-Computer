// Reference output for rust/flight/src/telemetry.rs: runs the real Main Code/Telemetry.ino
// through preflight -> inflight -> postflight with and without FHSS, and prints one line per
// build:  kind \t inputs \t what went to the radio (H<chan> set frequency, P<hex> send, S = sync packet follows)
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
typedef uint8_t byte;
typedef bool boolean;
#define F(x) (x)
#define lowByte(w) ((uint8_t)((w) & 0xff))
#define highByte(w) ((uint8_t)((w) >> 8))
inline uint32_t micros() { return 0; }
struct SerialStub { template <typename T> void print(T) {} template <typename T> void print(T, int) {} template <typename T> void println(T) {} template <typename T> void println(T, int) {} void println() {} };
inline void noInterrupts() {}
inline void interrupts() {}
inline SerialStub Serial;
inline double g_lat, g_lon;
struct Loc { double lat() { return g_lat; } double lng() { return g_lon; } };
struct GPSStub { Loc location; };
inline GPSStub GPS;
#include "../../Main Code/declarations.h"

static std::string out;   // what the radio was asked to do during one build
static const float* g_freqs = nullptr;
bool stubSetFreq(float f) { for (int i = 0; i < 130; i++) if (g_freqs[i] == f) { out += " H" + std::to_string(i); return true; } out += " H?"; return true; }
bool stubSend(uint8_t* d, uint8_t len) {
  out += " P";
  for (int i = 0; i < len; i++) { char h[3]; sprintf(h, "%02x", d[i]); out += h; }
  return true;
}
void hopTXfreq(); void syncPkt();
#include "../../Main Code/Telemetry.ino"

static uint64_t rng = 0x2545F4914F6CDD1DULL;
static uint32_t rnd() { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return (uint32_t)(rng >> 16); }
static float rf(float lo, float hi) { return lo + (hi - lo) * (float)(rnd() % 100000) / 100000.0f; }
static uint32_t bits(float f) { uint32_t b; memcpy(&b, &f, 4); return b; }

int main() {
  g_freqs = freqList915; setRadioFreq = stubSetFreq; radioSendPkt = stubSend;
  strcpy(settings.callSign, "KD9XYZ");
  strcpy(settings.rocketName, "Mach Shock");
  for (int fhss = 0; fhss <= 1; fhss++) {
    settings.FHSS = fhss; settings.TXfreq = fhss ? 915.1f : 433.25f;
    FHSS.hopNow = true; FHSS.nextHop = 1; FHSS.currentChnl = 0; FHSS.nextChnl = 0; FHSS.gndPktNum = 0;
    radio.packetnum = 0; sampNum = 0;
    beginTelemetry();
    printf("BEGIN\t%d\t%08x\n", fhss, bits(settings.TXfreq));
    for (int step = 0; step < 10 + 4 * 40 + 8; step++) {
      events.preLiftoff = step < 10; events.inFlight = step >= 10 && step < 170; events.postFlight = step >= 170;
      char kind = events.preLiftoff ? 'P' : events.inFlight ? 'I' : 'L';
      float vel = rf(-900, 900), alt = rf(-100, 30000), acc = rf(-900, 900), base = rf(-50, 3000), gpsAlt = rf(-100, 30000);
      float maxAlt = rf(0, 30000), maxVel = rf(0, 900), maxG = rf(0, 3000), maxGps = rf(0, 30000);
      float lat = rf(-90, 90), lon = rf(-180, 180);
      int roll = (int)(rnd() % 60000) - 30000, off = rnd() % 1800;
      uint8_t ev = rnd() % 33, fix = rnd() % 4, contCode = rnd() % 5, sats = rnd() % 30;
      // the conversions done in the main .ino (lines in the Rust module docs)
      radio.event = ev; gnss.fix = fix; cont.reportCode = contCode; radio.satNum = sats;
      radio.vel = (int16_t)vel; radio.alt = (int16_t)alt; radio.baseAlt = (int16_t)base; radio.GPSalt = (int16_t)gpsAlt;
      rollZ = roll; offVert = off; accelNow = acc;
      radio.maxAlt = (int16_t)maxAlt; radio.maxVel = (int16_t)maxVel; radio.maxG = (int16_t)((maxG / 0.980665)); radio.maxGPSalt = (int16_t)maxGps;
      g_lat = lat; g_lon = lon;
      out.clear();
      buildTelmetryPkt();
      if (sendPkt) sendTelemetryPkt();
      if (syncFreq) { out += " S"; syncPkt(); }
      printf("%c\t%d\t%d\t%d\t%d\t%08x\t%08x\t%08x\t%08x\t%08x\t%d\t%d\t%08x\t%08x\t%08x\t%08x\t%08x\t%08x\t%d\t%s\n",
             kind, ev, fix, contCode, sats, bits(vel), bits(alt), bits(acc), bits(base), bits(gpsAlt), roll, off,
             bits(maxAlt), bits(maxVel), bits(maxG), bits(maxGps), bits(lat), bits(lon), radio.packetnum, out.c_str());
    }
  }
}
