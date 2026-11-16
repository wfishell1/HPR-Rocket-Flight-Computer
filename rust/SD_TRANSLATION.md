# SD.ino → `sd_log.rs`

Source: `Main Code/SD.ino` (696 lines) · Depends on: an SD/storage driver (nobody has started one) · Rust target: `rust/flight/src/sd_log.rs`
Related: `TRIG_ROTATION_SD_TELEMETRY_PLAN.md` §4.4, `TELEMETRY_TRANSLATION.md`

---

## 1. Summary

`SD.ino` does two unrelated jobs:

1. **Reads configuration at boot**:
   - `Settings.txt` → the `settings` struct (`readFlightSettingsSD`)
   - optionally `EEPROMsettings.txt` → EEPROM (`parseEEPROMsettingsSD`): hardware IDs, pins, orientation, callsign
2. **Logs the flight**:
   - opens the next `FLIGHTnn.txt` and writes a CSV header
   - writes one CSV row every loop that has a new sample (`writeSDflightData`)
   - flushes at a few key events
   - at landing, writes a footer with max values, calibration, GPS launch/landing and the settings, then closes the file

   It can also save the raw GPS NMEA text to `GPSlognn.nmea`.

The rest of the file is small helpers that turn numbers into text in one shared 1024-byte `dataString` buffer (`writeIntData`, `writeFloatData`, ...).

**Settings parsing is flight-critical:** every threshold the event logic uses comes from it, and a bad file can hang the board on the pad (Issue S1). **Logging is not flight-critical**, but it's the only record of the flight.

For the Rust port, translate:
- settings parsing (by key)
- row, header and footer formatting
- file naming
- the GPS log buffer

Defer the EEPROM file (it depends on device management) and the storage driver itself.

---

## 2. Background you need to read the code

### `Settings.txt` format
```
Rocket Name = Mach Shock
flightProfile = S
mainDeployAlt = 700
...
```
`parseNextVariable` skips to the next `=`, throws away **one** character (the space), and reads to the end of the line. The key text on the left is **ignored**: values are matched to settings by **order only** (the file says "do not change the order").

### Conversions done while parsing (`readFlightSettingsSD`, `:279-324`)
| Key in `Settings.txt` | C++ field | Conversion | Existing Rust field |
|---|---|---|---|
| `Rocket Name` | `rocketName[20]` | copied as text, ⚠ no length check (S3) | — |
| `flightProfile` | `fltProfile` | char `S/2/A/B` | `flight_profile` |
| `units` | `units` | `M` → `unitConvert = 1.0`, else 3.2808 (feet) | — |
| `reportStyle` | `reportStyle` | char `P/M` | — |
| `startupTime` | `setupTime` | s → **ms** | — |
| `mainDeployAlt` | `mainDeployAlt` | ÷ `unitConvert` → m | `main_deploy_alt_m` |
| `apogeeDelay` | `apogeeDelay` | s → µs | `apogee_delay_us` |
| `maxRecordTime` | `rcdTime` | s → µs | `rcd_time_us` |
| `silentTestMode` | `silentMode` | bool | — |
| `magSwitchEnable` | `magSwitchEnable` | bool | — |
| `inflightRecovery` | `inflightRecover` | byte | — |
| `GPSlogFile` | `GPSlog` | bool | — |
| `pyroFiringTime` | `fireTime` | s → µs | `fire_time_us` |
| `pyro4function` … `pyro1function` | `pyroNFunc` | char (**pyro 4 first**) | `pyro_roles` |
| `TXenable`, `TXpwr`, `TXfreq`, `FHSS` | same | bool, byte (dBm), float (MHz), bool | — (telemetry) |
| `boosterSeparationDelay` | same | s → µs | inside `FlightProfile::TwoStage` |
| `sustainerIgnitionDelay` | `sustainerFireDelay` | s → µs | inside `FlightProfile::TwoStage` |
| `1stAirstartEvent`, `1stAirStartDelayTime` | `airStart1Event/Delay` | char, s → µs | `AirstartConfig` |
| `2ndAirStartEvent`, `2ndAirStartDelayTime` | `airStart2Event/Delay` | char, s → µs | `AirstartConfig` |
| `altitudeThreshold` | `altThreshold` | ÷ `unitConvert` → m (int) | `threshold_alt_m`? (check) |
| `maxAngleOffVertical` | `maxAngle` | degrees × 10 → **tenths** | `max_angle_tenths` |
| `stableRotn`, `stableVert`, `FlyBack` | same | bool | — (deferred features, still parse) |
| `serialDebug` | `serialDebug` | byte | — |

### Data row (`writeSDflightData`, `:326-460`)
- One CSV line per loop that has **anything** new (main `.ino:1237-1238`).
- Columns without a new sample are left **empty**: `,,`. The `newSamp` flags decide this, and the writer clears them.
- The header is written once in `createNextFileSD` (`:233-235`).

| Columns | Content | Always? |
|---|---|---|
| `timeStamp` | µs since power-on | yes |
| `accelX..Z`, `gyroX..Z`, `highGx..z` | raw counts | yes |
| `cyclesBtwn, writeFlags, sampleTime, writeTime` | loop count, 9 `0/1` flags in one field, timings | **test mode only** |
| `smoothHighGz` | int16 | yes |
| `rollZ, yawY, pitchX, offVert` | degrees, tenths, tenths, tenths | yes |
| `intVel, intAlt, fusionVel, fusionAlt` | m/s, m (2 decimals) | yes |
| `fltEvents` | a string of `0/1`. The **length depends on the flight profile**: 8 base, + 5 for `2`, + 8 for `A` | yes |
| `radioCode` | `RadioEvent` code | yes |
| `pyroCont`, `pyroFire` | `C` + 4 flags, `F` + 4 flags | yes |
| `pyroPin` | pin currently firing | yes |
| `baroAlt, altMoveAvg, baroVel, baroPress` | m, m, m/s, hPa | new baro sample only |
| `baroTemp` | °C | new temperature only |
| `battVolt` | V | when read |
| `magX..Z` | counts | new mag sample only |
| `gnssLat, gnssLon, gnssSpeed, gnssAlt, gnssAngle, gnssSatellites` | deg (6 dp), deg, **mph**, m, deg, count | new GPS fix only |
| `radioPacketNum` | packet number | when a packet was just sent (`SDradioTX`) |

### When the file is flushed
Data reaches the card only in 512-byte blocks, and the file size on the card isn't updated until a flush. The flushes are:
- false liftoff (`Event_Logic.ino:62`)
- 3 s after the apogee charge (`:284`)
- 3 s after main deploy (`:310`)
- touchdown or timeout: `writeSDfooterClose` closes the file, which flushes it (main `:1243`)

In Rust, `TickOutput.sync_sd` already carries the event-logic part of this.

### Number formatting
- `writeIntData`, `writeLongData`, `writeULongData`: `itoa` and similar, then `,`.
- `writeFloatData(v, d)` (`:634`): a hand-written fixed-point formatter: sign, `(int16_t)` integer part, `.`, the fraction **truncated** to `d` digits with leading zeros, `,`. ⚠ S4.
- `writeFloatData2` (`:630`): `dtostrf`. Correct, but slower.
- `writeBoolData`: `'1'` or `'0'` with **no comma**. Several flags are concatenated into one field, and the caller adds the comma.

---

## 3. Section by section

### 3.1 `beginSD()` / `restartSD()` (lines 57-94)
**Purpose:** start the card.
- **Teensy 3.5/3.6/4.1:** SdFat over the built-in SDIO port.
- **Older boards:** SPI with a chip-select pin.

`beginSD` only **prints** a failure (S10). `restartSD` is used by in-flight recovery (`Infilght_Recover.ino:125`).

### 3.2 `parseEEPROMsettingsSD()` (lines 96-218). Hardware configuration, defer
**Purpose:** if `EEPROMsettings.txt` exists:
1. Copy into EEPROM: sensor IDs, bus types and numbers, axis orientation for each sensor, every pin, servo pins, the **callsign** and the hardware version.
2. Set `magCalibrateMode`.
3. Delete the file.

It uses the same order-based parsing as `Settings.txt`. This belongs with device management (Sukrit), not logging.

### 3.3 `createNextFileSD()` (lines 220-258)
**Purpose:** pick the first unused `FLIGHTnn.txt` and open it.
1. Writes the header row. Test mode adds 4 columns.
2. If `GPSlog` is on, rewrites the name in place to `GPSlognn.nmea` and opens that too.

⚠ The name is built with `itoa` into fixed positions, which breaks after 99 (S5).

**Called from:** setup `:748`.

### 3.4 `reOpenSD()` (lines 260-273)
**Purpose:** after a reboot in flight, find the **last** existing `FLIGHTnn.txt` and open it again (SdFat `FILE_WRITE` appends).
- Uses a **global** `fileName`, a different variable from the local one in `createNextFileSD`.
- ⚠ Doesn't reopen the GPS file (S8).
- ⚠ Opens `FLIGHT00.txt` if no file exists (S9).

### 3.5 `syncSD()` (lines 275-277)
Flushes the data file and the GPS file.

### 3.6 `readFlightSettingsSD()` (lines 279-324)
See the table in §2. 33 values, in a fixed order. ⚠ S1, S2, S3.

**Called from:** setup `:351`.

### 3.7 `writeSDflightData()` (lines 326-460)
See the table in §2. Builds the whole row in `dataString`, then calls one `outputFile.write`. In test mode it also times the write (`maxWriteTime`, `writeThreshCount`).

### 3.8 `writeSDfooterClose()` (lines 462-584)
**Purpose:** at touchdown or timeout, write 4 header + data pairs, then close the files. Each pair is a header line followed by a data line.
1. **Max values and calibration:**
   - max baro altitude, max GPS altitude, max speed (all × `unitConvert`, so feet unless metric)
   - max g, base altitude, pad time, starting angles
   - starting accel, high-g and mag readings
   - all sensor biases, baro offsets
2. **Launch:** GPS date, UTC time, altitude, lat/lon.
3. **Landing:** the same fields. ⚠ It prints the **liftoff** date (S6).
4. **Settings:** name, callsign, HW id, code version, profile, units, pyro functions, delays, TX settings, sea-level pressure, plus the 2-stage or airstart extras. ⚠ The header is missing a comma before the extras (S7).

### 3.9 `renameFileSD()` (lines 586-610). Dead stub
Builds `20YYMMDDmm RocketName.csv` in `dataString`, but the `rename` call is commented out. It's still called at touchdown (main `:1247`) and does nothing.

### 3.10 Number helpers (lines 612-667)
See "Number formatting" above.

### 3.11 `parseNextVariable(flag)` (lines 669-685)
1. Read characters until `=` ⚠ **no end-of-file check** (S1).
2. Skip one character.
3. Copy up to the end of the line into `dataString`.
4. If `flag`, return `atof(dataString)`; otherwise the caller reads `dataString`.

### 3.12 `updateGPSlogSD(c)` (lines 687-696)
Called for every NMEA character from the GPS (main `:1433`). Collects characters in a 1 KB buffer and writes it out when full. ⚠ The last partial buffer is never written (S8).

---

## 4. Issues in the current C++

**P0** can break a flight · **P1** wrong output or a crash, rarely hit · **P2** data quality / robustness · **P3** cleanup.

### Settings parsing (flight-critical)

| # | Pri | Where | Issue | Rust fix |
|---|---|---|---|---|
| S1 | **P0** | `:675` | `while (c != '=')` has **no end-of-file check**. A missing, truncated or corrupt `Settings.txt` makes `read()` return −1 forever, so the **board hangs on the pad** with no beeps. | Return `Err(ParseError::MissingKey(..))`; the caller beeps an error code |
| S2 | **P1** | `:285-321` | **Order-based parsing.** Delete or add one line and every later value silently shifts into the wrong setting: for example a `TXpwr` value ends up in `TXfreq`, or an altitude in `maxAngle`. | Parse **by key**, using the exact names in `Settings.txt`, so old files still work. Reject unknown or duplicate keys, and require every key the flight logic needs |
| S3 | **P1** | `:287-288` | The rocket name is copied into the 20-byte `rocketName` with **no length check**. A name of 20+ characters overwrites the settings fields stored after it. | Fixed `[u8; 20]`; return `Err` for a longer name |
| S4 | P2 | `:676` | Skips exactly one character after `=`. `key=value` (no space) loses the first character of the value; `key =  value` keeps a leading space. | Trim whitespace |
| S5 | P2 | `:317` | `maxAngle = (int)parse * 10`: a fraction is truncated **before** the ×10, so `20.5` gives 200. | Parse as `f32`, then `round(v × 10)` |
| S6 | P2 | `declarations.h:268` | If settings never load, `maxAngle` defaults to 45, which means 4.5° in tenths (`ROTATION_TRANSLATION.md` R5). | `Settings::default()` uses 450 |

### Logging

| # | Pri | Where | Issue | Rust fix |
|---|---|---|---|---|
| L1 | P1 | flush points | No flush between liftoff and apogee + 3 s. A power loss or brown-out during boost (when it's most likely) can leave the file **without the boost data**, because the card's file size is stale. | Flush on `sync_sd` **and** every ~1 s in flight. Measure the latency (test mode already records `writeTime`) |
| L2 | P2 | `:634-658` | `writeFloatData` casts the integer part to **`int16_t`**: anything ≥ 32,768 is wrong (fusion altitude above 32 km; footer values). It truncates instead of rounding, and NaN/inf produce garbage. | Format with `i64` and round. Write `nan`/`inf` as empty fields |
| L3 | P2 | `:228-230` | File naming: `itoa` into fixed positions breaks at **FLIGHT100**, because the 3rd digit is overwritten by `.`. The same applies to the GPS file. | `next_file_name(n)` → `FLIGHT{n:02}.txt`, then `{n:03}`, with a hard cap that returns `Err` |
| L4 | P2 | `:436-437` | lat/lon logged from `float` with 6 decimals, but a `float` only holds ~7 digits: ~1 m steps at 40°, and the last digits are noise. | Store the fix as `i32` 1e-7° (the u-blox native format) or `f64`; log real digits |
| L5 | P2 | `:521` | The landing line prints the **liftoff** date (wrong after midnight UTC). | Use the touchdown date |
| L6 | P2 | `:687-696`, `:583` | The GPS NMEA buffer isn't written before `gpsFile.close()`, so the **last ≤1 KB of GPS data is lost**. `reOpenSD` doesn't reopen the GPS file, so after a reboot GPS logging writes to a closed file. | Flush the buffer on close; reopen both files on recovery |
| L7 | P2 | `:261-273` | `reOpenSD` opens `FLIGHT00.txt` if no flight file exists, and changes a global name that later calls rely on. | `last_file_name() -> Option<..>`; no global state |
| L8 | P2 | `:57-75` | A card failure is only printed. The flight goes ahead with **no logging and no warning** on the pad (`SD.ino` itself sets no status). | `SdLog::begin() -> Result`; the caller beeps or reports it |
| L9 | P3 | `:534-537` | Footer header: `"...seaLevelPressure"` is immediately followed by `"ignitionDelay, ..."` with no comma, so the two column names merge. | Header and row come from one list |
| L10 | P3 | `:234`, `:342`, `:376-390` | The column set depends on test mode and the profile, and the header and row are written by **separate code**, so they can drift apart. | `LogLayout::from(&Settings)` drives both header and row |
| L11 | P3 | `:438` | `gnssSpeed` is always mph, while the rest of the row is metric. | Log m/s (note it in the header) or keep mph and label it |
| L12 | P3 | `:586-610` | `renameFileSD` is a dead stub. | Leave out |
| L13 | P3 | `:326-460` | No bounds check on the 1024-byte `dataString` (a row is ~400 characters today). | Writing into a fixed buffer returns `Err` instead of overflowing |

---

## 5. Rust translation plan

### What to translate
| C++ | Rust | Status |
|---|---|---|
| `readFlightSettingsSD` + `parseNextVariable` | `Settings::parse(&str) -> Result<Settings, ParseError>` (in `settings.rs`) | **Translate first** (S1-S6) |
| `createNextFileSD` / `reOpenSD` naming | `next_file_name(n)`, `last_file_name(..)` | Translate now (L3, L7) |
| header in `createNextFileSD` | `LogLayout::header(&mut impl Write)` | Translate now (L10) |
| `writeSDflightData` | `LogRow` + `LogLayout::row(&LogRow, &mut buf)` | Translate now (L2, L4, L13) |
| `writeSDfooterClose` | `Footer` + `write_footer(..)` | Translate now (L5, L9) |
| `writeIntData` … `writeFloatData` | `core::fmt::Write` + one `write_fixed(v, decimals)` | Replace (L2) |
| `updateGPSlogSD` | `GpsLog` (1 KB buffer, flushed on close) | Translate now (L6) |
| `syncSD` + flush points | `SdLog::sync()`, driven by `TickOutput.sync_sd` + a 1 s timer | Translate now (L1) |
| `beginSD` / `restartSD` | `trait LogSink` + driver | **Blocked**: needs a storage driver (Teensy SDIO vs SPI/`embedded-sdmmc`, group decision) |
| `parseEEPROMsettingsSD` | `HardwareConfig::parse(..)` | **Defer** to device management (Sukrit) |
| `renameFileSD` | none | Leave out (L12) |

### Shape (same pattern as `event_logic.rs`: a struct owns the state, typed input and output, no globals)
```rust
// settings.rs
pub enum ParseError { MissingKey(&'static str), UnknownKey, DuplicateKey(&'static str),
                      BadValue(&'static str), NameTooLong }
impl Settings {
    pub fn parse(text: &str) -> Result<Settings, ParseError>;   // by key (S1, S2)
}

// sd_log.rs
pub struct LogRow {                        // one loop's data; None = empty CSV field
    pub time_us: u32,
    pub accel: [i16; 3], pub gyro: [i16; 3], pub high_g: [i16; 3],
    pub rotation: RotationOutput, pub fusion: (f32, f32), pub integ: (f32, f32),
    pub events: EventFlags, pub radio_event: u8,
    pub pyro_cont: [bool; N], pub pyro_fire: [bool; N], pub fire_pin: u8,
    pub baro: Option<BaroRow>, pub temp_c: Option<f32>, pub batt_v: Option<f32>,
    pub mag: Option<[i16; 3]>, pub gnss: Option<GnssRow>, pub packet_num: Option<i16>,
    pub debug: Option<DebugCols>,          // test mode only
}

pub struct LogLayout { test_mode: bool, profile: FlightProfile }   // from &Settings (L10)
impl LogLayout {
    pub fn header(&self, w: &mut impl core::fmt::Write) -> core::fmt::Result;
    pub fn row(&self, r: &LogRow, w: &mut impl core::fmt::Write) -> core::fmt::Result;
}

pub trait LogSink {                        // real impl = SD driver; tests use Vec<u8>
    type Error;
    fn write(&mut self, bytes: &[u8]) -> Result<(), Self::Error>;
    fn flush(&mut self) -> Result<(), Self::Error>;
}

pub fn next_file_name(n: u16) -> Result<heapless::String<16>, NameError>;   // L3
fn write_fixed(w: &mut impl core::fmt::Write, v: f32, decimals: u8) -> core::fmt::Result; // L2
```
- **No more `newSamp` flags:** each sensor's `Option` is `Some` only on the loop that produced a sample. The caller builds the `LogRow`, so the logger never clears anyone's flags.
- **Row buffer:** a fixed 1024-byte buffer (`heapless::String` or a small `Write` wrapper), so formatting can't allocate or overflow.

### What it needs from elsewhere
| Need | From |
|---|---|
| ~20 new `Settings` fields: name, units, report style, setup time, silent mode, mag switch, inflight recover, GPS log, TX ×4, stable ×2, fly-back, serial debug | Add to `settings.rs` (also needed by `telemetry.rs`) |
| Storage driver (`LogSink` impl) | **Nobody yet**: group decision (`RUST_REWRITE_GUIDE.md` risk #1) |
| Raw sensor counts, biases, starting readings | Matt's drivers + Sukrit's `orient.rs` / calibration |
| baro alt/vel/pressure/temp, max values | `baro_samp.rs` (Sukrit; register in `lib.rs`) |
| rotation values | `rotations.rs` (done) |
| event flags, `RadioEvent`, `sync_sd` | `event_logic.rs` (done; may need an `EventFlags` view for the `0/1` string) |
| packet sent this loop | `Telemetry::tick` return value (`TELEMETRY_TRANSLATION.md`) |
| GNSS fix + NMEA characters | No GNSS module yet |
| callsign, HW id (footer) | EEPROM / device management (Sukrit) |

### Tests
1. **Settings parsing:**
   - parse the real `Main Code/Settings.txt` → same values as the C++ (compare with a harness dump)
   - a **shuffled** copy → same result
   - a truncated file → `Err(MissingKey)`, not a hang
   - a 25-character name → `Err(NameTooLong)`
   - `key=value` and extra spaces → parsed
   - `maxAngleOffVertical = 20.5` → 205
2. **Formatting:**
   - `write_fixed`: 0.05, −0.5, 40000.5, 1e-7, NaN
   - lat 40.123456 round trip
   - header column count == row column count for profiles `S`, `2`, `A`, `B`, each with and without test mode
3. **File naming:** n = 1, 9, 10, 99, 100, and the cap; GPS file name matches.
4. **GPS log:** 2.5 KB of characters → 2 full writes, plus the rest on close.
5. **Byte diff with the harness:**
   - extend the C++ harness to also call `writeSDflightData` and save the rows
   - run the OpenRocket CSVs through both and diff
   - expect differences only where L2/L4/L11 are fixed (use a `--fixed` C++ build for exact matches)
