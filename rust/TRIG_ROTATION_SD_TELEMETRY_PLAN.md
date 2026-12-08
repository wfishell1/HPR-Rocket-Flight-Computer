# Speed_Trig / Rotation / SD / Telemetry: Rust Port Plan

Owner: Will · Written 2026-11-14 · Sources: `Main Code/{Speed_Trig,Rotation,SD,Telemetry}.ino`

**Goal:** translate these four files *and fix what's wrong with them*, following the same flow as the event-logic port.

---

## 1. Has anyone already done this?

**No.** I grepped every branch (`origin/SukritM_working_branch`, `origin/matthew/drivers`, `origin/V4_7_0`, `HEAD`) for trig, quaternion, rotation, offVert, SD, SdFat, telemetry, radio, SX127x and RFD code. Nothing turned up for any of the four files.

Some nearby work does touch my areas:

| Who | Commit | What | Overlap with my work |
|---|---|---|---|
| Sukrit | `43b6efd` | `orient.rs`: bias correction and axis remap of a `Raw3` sample | **Feeds Rotation.** It produces the oriented gyro counts I integrate. It does not do any rotation itself. |
| Sukrit | `9e7a38a` | `main.rs` polling loop, `acceleration.rs` (accelVel/accelAlt), `flight_clock.rs` (dt, flight time) | `flight_clock.advance()` gives the `dt` I need for gyro integration. No rotation call exists in `main.rs` yet. |
| Sukrit | `9e7a38a` | `SensorInputs` (already has `rotn_ok`, `fusion_vel`, `baro_alt`) | `rotn_ok` should come from my Rotation code. Today it is only read in from the CSV. |
| Sukrit | `8ce7f9b`, `8ff98e3` | `baro_samp.rs`. Comment at line ~112 says the radio struct update "maybe … the telemetry part can handle this" | **Telemetry owns the radio struct.** I need to agree with Sukrit on who writes `radio.alt` / `radio.vel`. |
| Matt | `46901ba` → `bc498e9` | `drivers/`: bus, register, lsm6dsox, ms5611, h3lis331dl, lis3mdl, pyro | No SD or radio (SX127x/RFD) driver exists yet. LIS3MDL is the magnetometer that `magRotn()` would use. |
| Will | (mine) | `event_logic.rs` already uses `RadioEvent` (repr u8, codes 0–32) and `rotn_ok` | Telemetry and SD use `RadioEvent as u8` directly, so nothing new is needed there. |

### Merge state to resolve first
- **Layout split.** My branch uses `rust/flight/` + `rust/drivers/` (a workspace). Sukrit's branch still uses `rust/src/` (crate `hpr_rust`), and his `main.rs` doesn't compile. Matt's `ms5611`, `h3lis331dl`, `lis3mdl`, `pyro` and `register.rs` are **not merged into my branch** (my last merge `d600aec` predates them).
- **Action:** merge `origin/matthew/drivers` now. Ask Sukrit to rebase onto the `flight/` layout before I add modules, or my new files will conflict with his `lib.rs`.

---

## 2. The flow our Rust translations follow

These rules come from `event_logic.rs`, `settings.rs`, `baro_samp.rs`, Matt's `drivers/`, and the PR #1 review. My four modules follow them too.

| # | Rule | Where we already do it | What it means for my files |
|---|---|---|---|
| F1 | **A struct owns the state** that C++ kept in `static` locals or globals | `Flight`, `BaroSamp`, `FlightClock`, `AccelerationState` | `QuatRotation`, `Dcm2dRotation`, `Telemetry`/`Fhss`, `SdLog` |
| F2 | **Enums and types replace char codes and flag soups**, so a bug can't compile (the airstart `postFlightCode`/`radio.event` swap) | `Phase`, `FlightProfile`, `PyroRole`, `RadioEvent #[repr(u8)]` | `Units`, `PacketKind`, a `Tenths(i32)` angle newtype, `Option<…>` for "no new sample" |
| F3 | **Inputs come in as a struct, actions go out as a struct.** Nothing reads or writes globals | `SensorInputs` in, `TickOutput { event, sync_sd, reset, pyros }` out | `RotationInput` → `RotationOutput`; `LogRow` → bytes; `RadioState` → packet bytes |
| F4 | **Settings are one typed struct** with `Default` + builders, parsed once | `Settings::default()`, `with_test_mode()` | Add rotation, TX and SD fields; `Settings::parse()` replaces `readFlightSettingsSD` |
| F5 | **Pure `no_std` logic in `flight/`, hardware behind traits in `drivers/`** | `DeviceBus`, `RegisterController` | `Radio` trait (send/set_freq), `LogSink` trait (write/flush); no allocation |
| F6 | **Test against the real C++.** The harness runs the unmodified `.ino` on OpenRocket CSVs → `*_cpp_trace.csv` → a Rust replay asserts row by row | `event_logic::tests::replay` | Extend the harness to emit rotation, packet and log-row output |
| F7 | **A behavior change needs proof.** Match the C++, or show a sim proving the change is intended (PR #1 item 1). Rank changes P0–P3 | `PR1_REVIEW.md` | Every fix below lists its priority and how it's proven |
| F8 | **Track the work with a checkbox TODO tied to C++ line numbers** | `EVENT_LOGIC_TODO.md` | Section 6 below |

### How fixes and the replay test live together (F6 + F7)
Fixing bugs breaks a strict row-by-row match. The replay handles each kind of fix like this:
1. **The fix can't affect the traced path** (e.g. `speedArcCos`, which only `magRotn` uses): the replay stays exact, and unit tests prove the fix.
2. **The fix changes the traced path**: add a `--fixed` switch to `harness.cpp` that applies the same fix to the C++ (via `#ifdef`). The replay asserts exact parity against the **fixed** trace, and a separate test reports where original and fixed diverge, as evidence for the PR.
3. **The fix is only a precision change** (≤ 1 tenth of a degree): the replay asserts within a tolerance and states it in the test.

---

## 3. Where the new code goes

```
rust/flight/src/
  speed_trig.rs     ← Speed_Trig.ino   (pure, no_std)
  rotation.rs       ← Rotation.ino     (QuatRotation, Dcm2dRotation, RotationGuard, mag + GPS helpers)
  telemetry.rs      ← Telemetry.ino    (RadioState, packet builders, Fhss; I/O via `Radio` trait)
  sd_log.rs         ← SD.ino           (Settings::parse, LogRow formatting, footer; I/O via `LogSink` trait)
```
Order: **speed_trig → rotation → telemetry → sd_log.** Each step depends on the one before. SD needs a storage driver that nobody has started.

---

## 4. File by file: translation + improvements

Priority key (same as `PR1_REVIEW.md`): **P0** changes in-flight behavior · **P1** blocks build/tests · **P2** hardware readiness / log fidelity · **P3** cleanup or group question.

### 4.1 `Speed_Trig.ino` → `speed_trig.rs`

**Translate:** the three `[f32; 901]` tables (copy the literals with a script) and `tan_t/sin_t/cos_t(Tenths) -> f32`, `atan_t/asin_t/acos_t(f32) -> Tenths`, `atan2_t(y, x) -> Tenths`, `sin_small/cos_small(rad)` (fallback via `libm`).

| Pri | Problem in the C++ | Rust fix | Proof |
|---|---|---|---|
| P3 | `speedArcCos` (`:504`) reuses the arcsin search on the **decreasing** `Cos` table, so results are inverted. The special cases are swapped (`acos(0)=0`, `acos(1)=900`), and negative inputs return negative angles (acos is 0–180°) | `acos_t(x) = 900 - asin_t(x)`. This holds for all x in [-1, 1] and gives 0–1800 | Unit test against `libm::acosf`. Only `magRotn` calls it, so the replay is unaffected (case 1) |
| P3 | `speedTan` (`:393`) indexes out of bounds for \|x\| > 1800 (a panic in Rust). It also drops the sign: tan(−x) and tan(91°–179°) come out positive | Wrap mod 1800, fold, then apply the correct sign | Unit test. Every caller squares the result, so the replay is unaffected (case 1) |
| P3 | `speedArcSin/ArcCos` only reject inputs > 1 in `testMode`. In flight, float noise (1.0000001) runs the search on garbage | Clamp to [-1, 1] | Unit test |
| P3 | `testMode` `Serial.println` inside math functions | Remove it. Math stays pure (F5) | n/a |
| P3 (optional, group) | The binary searches **truncate** (bias up to −0.1°) | Round to the nearest tenth | Tolerance replay (case 3). Only worth doing together with 4.2 #1 |

### 4.2 `Rotation.ino` → `rotation.rs`

**Translate (F1/F3):**
```rust
pub struct RotationInput  { dx: i64, dy: i64, dz: i64, gyro_gain: f64, apogee: bool } // Σ gyro×dt, from orient.rs + flight_clock.rs
pub struct RotationOutput { pitch_x: Tenths, yaw_y: Tenths, roll_z_deg: i32, off_vert: Tenths, rotn_ok: bool, fault: bool }
QuatRotation::new(pitch0, yaw0)  // replaces the seeding call at main .ino:938
QuatRotation::update(&mut self, &RotationInput, &Settings) -> RotationOutput   // f64 like Teensy 4
Dcm2dRotation::update(...)       // owns cos_z/sin_z (C++ globals)
RotationGuard                    // single rotn_ok / fault logic shared by both
```
Then `main.rs` sets `inputs.rotn_ok = out.rotn_ok`, so event logic stops reading it from the CSV. Add to `Settings`: `max_angle: Tenths`, `stable_rotn`, `stable_vert`, `fly_back`.

| Pri | Problem in the C++ | Rust fix | Proof |
|---|---|---|---|
| **P0** | **Off-vertical is underestimated.** `offVert = atan(√(tan²yaw + tan²pitch))` (`:116-120`, same at `:166-171`) is only right for small angles. The exact angle is `acos(R33) = acos(cos pitch · cos yaw)`. At pitch = yaw = 35° the C++ reports **44.7°**, but the truth is **47.9°**, so the 45° lockout **doesn't trip** and the max-angle check fires late | Quat: `off_vert = acos_t(R33)` with `R33 = a²−b²−c²+d²`. DCM: `acos_t(cos_t(pitch)·cos_t(yaw))` | Unit test with known pitch/yaw pairs. Harness `--fixed` replay (case 2), plus a test listing where original and fixed differ. On near-vertical sims they should match. **Needs group sign-off** (it changes staging inhibit) |
| **P0** | The two methods use **different `rotnOK` semantics.** Quat recomputes every cycle (it can go true again under 45°). DCM only ever clears it (`:175-177`), so once false it stays false. DCM also stops checking after apogee unless `testMode` | One `RotationGuard`: latch `fault` at 450; `rotn_ok = !fault && off_vert < max_angle`; same rule for both methods. Keep the "only before apogee" gate for both, or neither (group call) | Unit tests on the guard. Replay: the harness already uses quat semantics (`harness.cpp:385`) |
| P2 | `roll_z` unwrap (`:111-113`) assumes < 180° of roll between 100 Hz updates. Above ~18 rev/s it miscounts | Keep it, but `debug_assert!` and document the limit (or run the unwrap every loop) | Unit test at high spin rate |
| P2 | `dx,dy,dz` are `long` (i32): Σ(counts × dt µs) can overflow between 100 Hz updates at high gain | Use `i64` | Unit test at max rate × 10 ms |
| P3 | `magRotn` (`:536`): loop bound `< 3600` should be `< -3600`. It also uses the broken `speedArcCos`, so roll is **unsigned** (no direction) and divides by zero on a zero vector | `roll = atan2_t(cross, dot)` (signed), guard against zero length | Unit test. Not in the flight path. Needs Matt's `lis3mdl` |
| P3 | `calcGPSdist` (`:520`) | Translate as-is (pure) | Unit test |
| — | `setCanards`, `setRTB` (experimental servo PID) | **Defer.** Needs a servo driver | — |

### 4.3 `Telemetry.ino` → `telemetry.rs`

**Translate (F1/F3/F5):** `RadioState` (the `radio` struct; I own it, baro/main loop write `alt`/`vel` into it, to be agreed with Sukrit). Also `Telemetry::new(&Settings)` (= `beginTelemetry`), and `build(&mut self, phase: Phase, &RadioState, &Gnss) -> Option<&[u8]>`. Packet type comes from `event_logic::Phase` instead of `events.preLiftoff/inFlight/postFlight` (F2). `Fhss` holds the hop and sync state. I/O goes through `trait Radio { send, set_freq }`.

**Wire format must not change** (the ground station decodes it). All values little-endian:
- **Preflight 42 B:** [6] event, [7] fix, [8] cont code, [9..29] rocketName, [29..31] baseAlt, [31..33] GPSalt, [33..37] lat f32, [37..41] lon f32, [41] sats
- **Inflight 62 B:** 4 × 11 B at `6+11·(n−1)`: event, vel, alt, roll, offVert, accel (`accelNow·33.414`). Then [50..52] pktnum, [52..54] GPSalt, [54..62] lat/lon
- **Postflight 26 B:** event, maxAlt, maxVel, maxG, maxGPSalt, fix, GPSalt, lat, lon
- **Sync 10 B:** [6]=255, [7] curChnl, [8..10] nextHop. Cadence: preflight every 4th packet; inflight hop every 3, sync every 12; postflight hop + sync every packet

| Pri | Problem in the C++ | Rust fix | Proof |
|---|---|---|---|
| P2 | Silent narrowing casts to i16: `radio.roll = rollZ` (wraps after ~91 revolutions), `accelNow·33.41` (wraps above ~100 g), `(int16_t)fusionAlt` | Saturate (`clamp` then `as i16`) so the ground station sees a max value, not a sign flip | Golden-byte tests at the limits |
| P2 | Builders write one shared global `dataPacket` and flags (`sendPkt`, `buildPkt`, `syncFreq`) that other files read | Builders return the slice. FHSS flags live in `Fhss` and come back as an action (F3) | Unit tests on the hop/sync counters |
| P3 | The "Sample Missed" check prints to Serial | Return a `missed_sample` counter that SD logs | — |
| P3 | `hopTXfreq` skips the hail channel only once (two hail entries in a row would break it) | `while` loop + a unit test over the whole `hopSequence` | Unit test |

Proof overall: golden-byte tests for every packet type. Ideally a test that decodes them with the `Ground Station/` RX parser logic.

### 4.4 `SD.ino` → `sd_log.rs`

**Translate (F3/F4/F5):** `Settings::parse(&[u8]) -> Result<Settings, ParseError>`. Also `format_row(buf, &LogRow) -> usize`, where `LogRow` has `Option<Baro>`, `Option<Mag>`, `Option<Gps>`, `Option<u16>` packet number, etc. (`None` → empty CSV field, which replaces the `newSamp` flags), plus `format_header(&Settings)` and `format_footer(...)`. Storage goes through `trait LogSink { write, flush }`. The SD driver itself (Teensy 4.1 SDIO vs SPI/`embedded-sdmmc`) is a group decision (`RUST_REWRITE_GUIDE.md` risk #1).

| Pri | Problem in the C++ | Rust fix | Proof |
|---|---|---|---|
| **P1** | `parseNextVariable` (`:669`) loops `while (c != '=')` with **no EOF check**. A missing or truncated `Settings.txt` **hangs the board on the pad** | Return `Err(ParseError::MissingKey(..))`; the caller beeps an error code | Unit test with a truncated file |
| **P1** | Parsing **depends on line order**: delete one line and every later setting silently shifts (the file even warns "do not change the order") | Parse **by key** (`mainDeployAlt = 700`). The file already has keys, so old files still work. Reject unknown or duplicate keys, apply defaults for missing optional ones | Test: parse the real `Main Code/Settings.txt` → same values as the C++. A shuffled copy gives the same result |
| P2 | `writeFloatData` (`:634`) casts the integer part to `int16_t`. Values ≥ 32768 (fusionAlt in **feet** on a high flight, pressure in Pa) are logged wrong | Format the integer part as i32/i64 | Byte-diff vs harness `--fixed` (case 2), plus a test at 40000.5 |
| P2 | `writeFloatData` ends with `','` in one branch and `cs` in the other, and truncates instead of rounding | One separator constant. Keep truncation (matches existing logs) | Byte-diff test |
| P2 | Lat/lon logged as `f32` with 6 decimals: an f32 can't hold that (~0.4 m steps at 40°) | Keep the GNSS fix as `i32` 1e-7° (u-blox native) or `f64`, and log exact digits. The telemetry packet stays f32 (wire format) | Unit test |
| P2 | `createNextFileSD/reOpenSD`: `itoa` into a fixed buffer breaks after **FLIGHT99** (3 digits overwrite `.`) | `next_file_name(n)` writes `FLIGHT{n:02}.txt`, then `{n:03}`. Return an error at a hard cap | Unit test for n = 9, 10, 99, 100 |
| P3 | Row shape depends on `testMode` and the flight profile, built inline | `format_header` and `format_row` take the same `LogLayout` derived from `Settings`, so header and rows can't disagree | Test: header column count == row column count for each profile |
| P3 | `renameFileSD` is a dead stub; `parseEEPROMsettingsSD` writes EEPROM | Leave rename out. Defer EEPROM (depends on Sukrit's device_mgmt) | — |
| P3 | `updateGPSlogSD`: 1 KB NMEA buffer | Translate as-is behind `LogSink` | — |

---

## 5. Harness changes needed (F6)

- [ ] `#include "Speed_Trig.ino"` and `"Rotation.ino"` in `harness.cpp` (stub `Servo`/`canard*`). Feed `gyro_*_dps` from the sensor CSV; trace `pitchX,yawY,rollZ,offVert,rotnOK` from the **real** quaternion instead of the OpenRocket `off_vert_deg` (`harness.cpp:383`).
- [ ] Add a `--fixed` flag: `#ifdef HARNESS_FIXED` versions of the off-vertical formula, `RotationGuard`, and `writeFloatData`.
- [ ] Stub `SD.ino` file writes onto a memory buffer and dump `*_cpp_sdlog.csv` for byte-diff tests.
- [ ] Dump built packets (hex) to `*_cpp_packets.csv` for the telemetry golden tests.
- [ ] Regenerate fixtures at `--baro-hz 100` (PR #1 item 6) and commit them.

## 6. My checklist (F8)

1. [ ] Merge `origin/matthew/drivers`. Coordinate the `src/` → `flight/` layout with Sukrit.
2. [ ] `speed_trig.rs`: tables + functions with the 4.1 fixes + unit tests vs `libm`.
3. [ ] `Settings`: add `max_angle`, `stable_rotn`, `stable_vert`, `fly_back`, TX fields, units, rocket name, callsign.
4. [ ] Harness: real rotation + `--fixed` flag (section 5).
5. [ ] `rotation.rs`: `QuatRotation`, `Dcm2dRotation`, `RotationGuard`, exact off-vertical, `i64` accumulators. Replay vs the fixed trace + divergence report.
6. [ ] Hook up in `main.rs`: accumulate dx/dy/dz from `orient` × dt, update at 100 Hz, write `inputs.rotn_ok`.
7. [ ] `telemetry.rs`: `RadioState`, 4 packet builders, `Fhss`, `Radio` trait, saturating casts. Golden-byte tests.
8. [ ] Agree with Sukrit on who writes `radio.alt/vel`.
9. [ ] `sd_log.rs`: key-based `Settings::parse` with errors, `LogRow` formatting, fixed `writeFloatData`, file naming past 99. Byte-diff tests.
10. [ ] Group decisions: **P0 off-vertical fix + unified rotnOK** (sign-off needed), SD driver strategy, who ports `SX127X_Driver`/`RFDx_Driver`.
