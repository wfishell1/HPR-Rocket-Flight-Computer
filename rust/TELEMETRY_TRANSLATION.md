# Telemetry.ino → `telemetry.rs`

Source: `Main Code/Telemetry.ino` (396 lines) · Depends on: radio driver (`drivers/src/sx127x.rs`, Matt) · Rust target: `rust/flight/src/telemetry.rs`
Related: `TRIG_ROTATION_SD_TELEMETRY_PLAN.md` §4.3, `ROTATION_TRANSLATION.md`

---

## 1. Summary

`Telemetry.ino` builds the radio packets the ground station receives and decides when to send them. There are three data packets, one per flight phase:
- **Preflight**: status on the pad
- **Inflight**: 4 samples of velocity, altitude, roll, tilt and acceleration
- **Postflight**: max values and the landing position

There is also a small **sync** packet for frequency hopping.

On the 915 MHz band the code can **hop frequency (FHSS)**: it walks a fixed 2000-entry channel list. Sync packets on a "hailing" channel tell the ground station where in that list it is.

The file only **builds** packets. The radio driver (`SX127X_Driver.ino` / `RFDx_Driver.ino`) sends them, and the main loop decides when to build them, using hardware timer interrupts.

None of this is flight-critical: no pyro or event decision reads anything here. But the receiver on the ground decodes these exact bytes, so the **byte layout must not change**.

For the Rust port, everything here is worth translating: the 3 data packets, sync, FHSS and the timing. Leave out the Serial debug prints.

---

## 2. Background you need to read the code

### Packet header
Every packet starts with the 6-byte ham **callsign** (`dataPacket[0..6]`), written once in `beginTelemetry`. The callsign comes from **EEPROM** (`EEPROMsettings.txt` → `parseEEPROMsettingsSD`), not from `Settings.txt`.

### Units on the wire (all little-endian, mostly `int16`)
| Field | Unit | Source (main `.ino`) |
|---|---|---|
| `event` | `RadioEvent` code (u8) | `Event_Logic.ino` (`radio.event = ...`) |
| `alt`, `vel` | **m**, **m/s** (int16) | before apogee: `fusionAlt/Vel` (`:1183`, `:1194`); after: `baro.smoothAlt/Vel` (`:1727`) |
| `roll` | whole degrees (int16) | `rollZ` |
| `offVert` | tenths of a degree (int16) | `offVert` |
| `accel` | `accelNow × 33.414` = g × 32768/100 (int16) | `accelNow` (m/s²) |
| `maxAlt`, `maxVel`, `maxGPSalt` | m, m/s (int16) | set at touchdown (`:1284-1287`) |
| `maxG` | **tenths of a g** (`maxG / 0.980665`) | `:1286` |
| `baseAlt`, `GPSalt` | m (int16) | `:1680`, `:1448` |
| lat / lon | `float` degrees (4 bytes) | `GPS.location.lat()/lng()` |
| `cont.reportCode` | 0 = OK, 1–4 = pyro channel with no continuity | `:1558-1561` |

### When packets are built (main `.ino`)
- A hardware timer sets `buildPkt` every `pktInterval`. The interval changes by phase:

  | Phase | Interval | Set at |
  |---|---|---|
  | Pad | 1 s | setup `:1032`, false-liftoff reset `Event_Logic.ino:52` |
  | Flight | 200 ms / 4 = **50 ms per sample** | liftoff, `:1118` |
  | Landed | 10 s | touchdown `:1260`, timeout `Event_Logic.ino:20` |

- Main loop `:1297-1312`:
  - if `buildPkt`, build
  - if `sendPkt` and the radio isn't busy (`!TX`), send
  - if `syncFreq` and the radio isn't busy, send a sync packet

### FHSS strategy (header comment `:23-48`)
- **Channels:** 130 channels from 902.3 to 927.9 MHz, 0.2 MHz apart (`freqList915`). `hopSequence[2000]` is a fixed pseudo-random order of channel numbers, the same on the ground station.
- **Hail channel:** the channel closest to `settings.TXfreq`. It's never used for data, only for sync packets.
- **Preflight:** hop on every packet; send a sync after every 4th packet.
- **Inflight:** hop every 3 packets (600 ms); send a sync every 12 packets (2.4 s).
- **Postflight:** hop and send a sync on every packet (every 10 s).
- **Ground station:** after a sync, it knows the next position in `hopSequence` and follows along.

---

## 3. Section by section

### 3.1 `beginTelemetry()` (lines 165-175)

**Purpose:** one-time setup.

**Steps:**
1. If FHSS is on: `hailChnl = (uint8_t)(5 · (TXfreq − 902.3))`, then snap `settings.TXfreq` to that channel's exact frequency. ⚠ No range check (Issue T3).
2. Copy the 6-byte callsign into `dataPacket[0..6]`.

**Called from:** setup `:397`.

### 3.2 `buildTelmetryPkt()` (lines 177-326)

**Purpose:** fill `dataPacket` for the current phase and set `sendPkt` and `pktSize`. It picks the packet type with the `events.preLiftoff / inFlight / postFlight` flags.

#### Preflight, 42 bytes (`:180-213`)
- Hops first, if FHSS is on.
- Layout:

  | Bytes | Field |
  |---|---|
  | 6 | event |
  | 7 | GPS fix |
  | 8 | continuity report code |
  | 9-28 | rocket name (20 bytes) |
  | 29-30 | baseAlt |
  | 31-32 | GPSalt |
  | 33-36 | lat (f32) |
  | 37-40 | lon (f32) |
  | 41 | satellite count |

- FHSS: `gndPktNum++`; every 4th packet sets `syncFreq`.

#### Inflight, 62 bytes (`:216-289`)
Built **one sample at a time**: every 50 ms, `sampNum++` and sample *n* is written at `6 + 11·(n−1)`.

1. **Missed-sample check** (`:224-228`): more than 100 ms since the last sample → `Serial.println("Sample Missed")`.
2. **Hop** (`:235`): on the 4th sample, if `FHSS.hopNow`.
3. **Sample layout** (11 bytes):

   | Offset | Field |
   |---|---|
   | +0 | event |
   | +1-2 | vel |
   | +3-4 | alt |
   | +5-6 | roll (`radio.roll = rollZ`, ⚠ T1) |
   | +7-8 | offVert |
   | +9-10 | accel (`(int16_t)(accelNow·33.414)`, ⚠ T1) |

4. **After the 4th sample** (`:259-288`):
   - `sampNum = 0` and `packetnum++`.
   - `[50-51]` packetnum, `[52-53]` GPSalt, `[54-57]` lat, `[58-61]` lon.
   - Sets `sendPkt` with `pktSize = 62`.
   - FHSS: every 3rd packet sets `hopNow`; every 12th sets `syncFreq`.

#### Postflight, 26 bytes (`:291-322`)
- Hops first, if FHSS is on.
- Layout:

  | Bytes | Field |
  |---|---|
  | 6 | event |
  | 7-8 | maxAlt |
  | 9-10 | maxVel |
  | 11-12 | maxG |
  | 13-14 | maxGPSalt |
  | 15 | fix |
  | 16-17 | GPSalt |
  | 18-21 | lat |
  | 22-25 | lon |

- FHSS: a sync after every packet.

Finally, `buildPkt = false` (`:326`) ⚠ T6.

### 3.3 `sendTelemetryPkt()` (lines 328-342)

**Purpose:** hand `dataPacket[0..pktSize]` to the driver.

**Steps:**
1. `TX = radioSendPkt(...)`. `TX` stays true while the radio transmits; the radio interrupt clears it.
2. After liftoff, a successful send sets `SDradioTX`, so the SD log records the packet number.
3. Clears `sendPkt`. In test mode, prints timing.

### 3.4 `hopTXfreq()` (lines 344-370)

**Purpose:** move to the next channel.

**Steps:**
1. `setRadioFreq(freqList915[nextChnl])`; `currentChnl = nextChnl`.
2. `nextHop++`, wrapping at 2000.
3. If `hopSequence[nextHop]` is the hail channel, skip it, **once** ⚠ T4.
4. `nextChnl = hopSequence[nextHop]`; clear `hopNow`.

### 3.5 `syncPkt()` (lines 372-396)

**Purpose:** tell the ground station where the hop sequence is.

**Steps:**
1. Tune to the hail channel.
2. Write `[6] = 255` (marks a sync packet), `[7] = currentChnl`, `[8-9] = nextHop`, writing **into the same `dataPacket`** ⚠ T7.
3. Send 10 bytes. It **doesn't set `TX`** ⚠ T7.
4. Clear `syncFreq` and `syncFlag`.

**Called from:** main `:1312`. After landing, a separate `syncTimer` drives it (`:1257`, `:1306-1309`).

---

## 4. Issues in the current C++

**P0** wrong packet or lost link in flight · **P1** wrong but rarely hit · **P2** robustness / precision · **P3** cleanup.

| # | Pri | Where | Issue | Rust fix |
|---|---|---|---|---|
| T1 | P1 | `:246`, `:254`, main `:1183/1194/1284-1287` | **Silent `int16` wrap.** `rollZ` wraps after ~91 turns. `accelNow·33.41` wraps above ~98 g (a hard motor kick or an impact). Altitude wraps above 32,767 m. A wrapped value shows on the ground station as a **sign flip**, not "big". | Clamp to the `i16` range before casting (`saturate_i16`) |
| T2 | P1 | main `:1727` | `radio.vel = baro.Vel` is an implicit float→int16 conversion. `baro.Vel` can be NaN or inf (the time difference can be 0), and converting those is undefined. | `saturate_i16` maps NaN to 0 and ±inf to the limits |
| T3 | P1 | `:169` | `hailChnl = (uint8_t)(5·(TXfreq − 902.3))` has **no range check**. With FHSS on and a 433 MHz `TXfreq` (the default `Settings.txt` value), the negative float → `uint8` cast is undefined, and `freqList915[...]` reads out of bounds. It also truncates, so float noise can pick the channel below. | `round()`, and return `Err` if outside 0..130. Only allow FHSS for 902–928 MHz |
| T4 | P2 | `:362-364` | The hail channel is skipped only once. Two hail entries in a row in `hopSequence` would put data on the hail channel. | `while` loop, plus a unit test over all 2000 entries |
| T5 | P2 | `:224-228` | "Sample Missed" only goes to Serial, so nobody sees it in flight. | Count it and log the count to SD |
| T6 | P2 | `:326`, main `:1297-1301` | `buildPkt` is read with interrupts off, but cleared at the end of the build with them **on**. A timer tick in between is lost, so a sample is skipped. | No interrupt flag at all: `tick(now_us)` works out whether a build is due from the time |
| T7 | P2 | `:384-392` | The sync packet reuses `dataPacket` and doesn't set `TX`. If a sync is sent after the next inflight sample is built, it overwrites bytes 6-9 of that sample, and the next send can start while the sync is still going out. | A separate 10-byte buffer for sync. Only send when the driver's `is_done()` is true |
| T8 | P2 | `:235`, `:349`, `:377` | Hops while the radio may still be transmitting. Matt's driver returns `Busy` for that; the C++ ignores it. | Hop only when `is_done()`; handle `Busy` |
| T9 | P3 | `:216-289` | If the phase changes mid-packet (liftoff → landed with `sampNum` at 1-3), the partial inflight packet is dropped and `sampNum` isn't reset. | Reset the sample count on phase change |
| T10 | P3 | `:1-14`, various | Global state: `dataPacket`, `sendPkt`, `pktSize`, `syncFreq`, `TX`, `FHSS`, `radio`. | All owned by `Telemetry` |
| T11 | P3 | — | lat/lon sent as `f32` (~1 m resolution). | **Keep**: wire format. Note for the GNSS port |

---

## 5. Rust translation plan

### What to translate
| C++ | Rust | Status |
|---|---|---|
| `radio` struct (`declarations.h:470-488`) | `RadioState` | Translate now |
| `beginTelemetry` | `Telemetry::new(&Settings, callsign) -> Result<Self, TelemetryError>` | Translate now (T3) |
| `buildTelmetryPkt` | `build_preflight`, `push_inflight_sample`, `build_postflight` | Translate now (T1, T9) |
| `hopTXfreq`, `syncPkt`, `FHSS` | `Fhss` + `build_sync` | Translate now (T4, T7) |
| `hopSequence`, `freqList915` | `const HOP_SEQUENCE: [u8; 2000]`, `const FREQ_915_HZ: [u32; 130]` | Copy as-is (Hz, to match `set_frequency`) |
| timers + `buildPkt` / `syncFlag` / `TX` | `Telemetry::tick(now_us, ...)` | Translate now (T6, T8) |
| Serial debug | none | Leave out |
| `SX127X_Driver.ino` | `drivers::sx127x::Sx127xDriver` | **Done by Matt** (`7153ec2`, not merged yet) |
| `RFDx_Driver.ino` | none | Nobody has started it |

### Shape (same pattern as `event_logic.rs`: a struct owns the state, typed input and output, no globals)
```rust
pub struct TelemetryInput<'a> {          // filled by main.rs each loop
    pub event: RadioEvent,
    pub alt_m: f32, pub vel_mps: f32,     // fusion before apogee, baro after
    pub roll_deg: i64, pub off_vert: i64, // from rotations.rs
    pub accel_mps2: f32,                  // AccelerationState::accel_now (Sukrit)
    pub gnss: &'a GnssFix,                // fix, lat, lon, alt_m, sats
    pub cont_code: u8,
}

pub struct GnssFix { pub fix: u8, pub lat: f32, pub lon: f32, pub alt_m: f32, pub sats: u8 }

pub trait Radio {                         // Sx127xDriver implements this; tests use a mock
    type Error;
    fn send(&mut self, data: &[u8]) -> Result<(), Self::Error>;
    fn is_done(&mut self) -> Result<bool, Self::Error>;
    fn set_frequency(&mut self, hz: u32) -> Result<(), Self::Error>;
}

pub struct Telemetry {
    header: [u8; 6],                      // callsign
    pkt: [u8; 62], sync: [u8; 10],        // separate buffers (T7)
    samples: u8, packet_num: i16, next_due_us: u32,
    fhss: Option<Fhss>,                   // None when FHSS is off
    max: PostflightMax,                   // latched at touchdown
}

impl Telemetry {
    /// Builds and sends when due. Returns true if a packet went out (sets SDradioTX for the log).
    pub fn tick<R: Radio>(&mut self, now_us: u32, phase: Phase,
                          inp: &TelemetryInput, radio: &mut R) -> Result<bool, R::Error>;
}

fn saturate_i16(v: f32) -> i16;           // NaN → 0, clamp to the i16 range (T1, T2)
```
- **Packet type from `Phase`:**
  - `Pad` → preflight
  - any flight phase → inflight
  - `Landed | TimedOut` → postflight
- **Interval:** comes from the phase (1 s / 50 ms / 10 s), so there's no timer to reprogram.

### What it needs from elsewhere
| Need | From |
|---|---|
| `Sx127xDriver` (`send`, `is_done`, `set_frequency` in Hz, `set_power`) | Matt, `origin/matthew/drivers` (merge first) |
| `tx_enable`, `tx_pwr`, `tx_freq`, `fhss`, `rocket_name` | Add to `Settings` (parsed from `Settings.txt`, see `SD_TRANSLATION.md`) |
| callsign (6 bytes) | EEPROM settings. Pass to `new()` until device management is ported (Sukrit) |
| `RadioEvent`, `Phase` | `event_logic.rs` (done) |
| `roll`, `off_vert` | `rotations.rs` (done) |
| `alt`, `vel`, `max_alt`, `max_vel` | `baro_samp.rs` (not in `lib.rs` yet; the max fields are private) + fusion. Agree with Sukrit (his comment at `baro_samp.rs:112` hands this to telemetry) |
| `accel_now`, `max_g` | Sukrit's `acceleration.rs` |
| GNSS fix | No GNSS module yet. Use `GnssFix` as a placeholder |
| Continuity report code | Not ported. Pass `0` for now |
| Polling pattern (`is_due`, `advance_schedule`) | Sukrit's `main.rs`. `tick` should fit that loop |

### Tests
1. **Golden bytes:** build each packet type from fixed inputs and compare against hand-written expected bytes: offsets, little-endian order, lengths 42/62/26/10.
2. **Saturation:** roll = 40,000°, accel = 150 g, alt = 40,000 m, NaN velocity → `i16::MAX`, `i16::MAX`, `i16::MAX`, 0. No sign flips.
3. **FHSS:**
   - hops every 3 inflight packets and sends a sync every 12; preflight sends a sync every 4 packets; postflight does both every packet
   - no data packet ever uses the hail channel (walk all 2000 entries)
   - `nextHop` wraps at 2000
   - a 433 MHz `tx_freq` with FHSS on → `Err`
4. **Timing with a mock radio:**
   - feed `now_us` in 1 ms steps through Pad → flight → Landed and check the packet times
   - a busy radio (`is_done() == false`) delays the send without dropping or corrupting the packet
5. **Harness parity:** extend the C++ harness to dump every built packet as hex (`*_cpp_packets.csv`), then compare Rust byte for byte on the OpenRocket CSVs. Allow T1 differences only where the C++ wraps.
