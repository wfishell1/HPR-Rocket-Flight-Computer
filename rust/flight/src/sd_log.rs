//! Flight logging to the SD card: port of `Main Code/SD.ino`.
//!
//! Output is byte-for-byte what SD.ino writes (checked against the compiled C++ in
//! `tests/sd_vs_cpp.rs`), except for these fixes from `rust/SD_TRANSLATION.md`:
//!
//! | #   | C++ (SD.ino)                                                    | here |
//! |-----|-----------------------------------------------------------------|------|
//! | L2  | `writeFloatData` casts to `int16_t`: wrong for \|v\| >= 32768; NaN/inf are garbage | full integer part; `nan`/`inf` like `dtostrf` |
//! | L3  | file names break after FLIGHT99 (`itoa` into fixed positions)   | FLIGHT100..FLIGHT999, then `Err` |
//! | L5  | the landing line prints the **liftoff** date (:521)             | touchdown date |
//! | L6  | the GPS buffer is never written on close; one character is dropped per 1 KB (:687-696); `reOpenSD` doesn't reopen the GPS file | every character written; GPS file reopened |
//! | L7  | `reOpenSD` opens FLIGHT00.txt when no file exists               | `Err(NoPreviousFile)` |
//! | L9  | footer header: no comma between `seaLevelPressure` and the 2-stage/airstart names (:534-536) | comma added |
//! | --  | footer airstart data: no comma after each airstart event letter (:566-568) | comma added |
//! | L13 | no bounds check on the 1024-byte `dataString`                   | `Err(LineTooLong)` |
//!
//! Kept as in the C++ on purpose (changing them changes every log file):
//! `writeFloatData` truncates rather than rounds, `gnssSpeed` is mph, lat/lon come from `f32`.
//!
//! Not ported: `parseEEPROMsettingsSD` (hardware config, belongs with device management),
//! `beginSD`/`restartSD` (hardware backend, see `drivers::sd`), `renameFileSD` (dead stub).
//!
//! The C++ `newSamp` flags become `Option`s: a sensor's columns are written when its
//! field is `Some`. The caller builds one `LogRow` per loop, so nothing here clears
//! anyone else's flags.

use core::fmt::{self, Write};

use drivers::sd::{SdError, Storage, StorageFile};

use crate::settings::{ParseError, ProfileCode, SettingsFile, Units};

// ---------------------------------------------------------------------------
// Fixed-size line buffer (replaces the global `char dataString[1024]`)
// ---------------------------------------------------------------------------

/// Text buffer that fails instead of overflowing.
pub struct LineBuf<const CAP: usize> {
    buf: [u8; CAP],
    len: usize,
}

impl<const CAP: usize> LineBuf<CAP> {
    pub const fn new() -> Self {
        Self { buf: [0; CAP], len: 0 }
    }
    pub fn as_bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }
    pub fn as_str(&self) -> &str {
        core::str::from_utf8(self.as_bytes()).unwrap_or("")
    }
    pub fn clear(&mut self) {
        self.len = 0;
    }
}

impl<const CAP: usize> Default for LineBuf<CAP> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const CAP: usize> Write for LineBuf<CAP> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let b = s.as_bytes();
        if self.len + b.len() > CAP {
            return Err(fmt::Error);
        }
        self.buf[self.len..self.len + b.len()].copy_from_slice(b);
        self.len += b.len();
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Number formatting (SD.ino :612-667)
// ---------------------------------------------------------------------------

const POW10: [f32; 10] = [1.0, 10.0, 100.0, 1e3, 1e4, 1e5, 1e6, 1e7, 1e8, 1e9];
/// `const float mlnth = 0.000001` (declarations.h:587)
const MLNTH: f32 = 0.000001;

fn non_finite(w: &mut impl Write, v: f32) -> fmt::Result {
    // what dtostrf prints
    w.write_str(if v.is_nan() { "nan" } else if v > 0.0 { "inf" } else { "-inf" })
}

/// `writeFloatData(v, decimals)` without the trailing comma: the fraction is
/// truncated (not rounded) to `decimals` digits, computed in `f32` exactly like the C++.
/// Fixed: the integer part is no longer cast to `int16_t` (L2).
pub fn fmt_trunc(w: &mut impl Write, v: f32, decimals: u8) -> fmt::Result {
    if !v.is_finite() {
        return non_finite(w, v);
    }
    if v < 0.0 {
        w.write_char('-')?;
    }
    let v = libm::fabsf(v);
    let int_part = libm::truncf(v);
    write!(w, "{:.0}.", int_part)?;
    let partial = v - int_part;
    let frac = (partial * POW10[decimals as usize]) as i32;
    if frac == 0 {
        return w.write_char('0');
    }
    // while(fracInt < powf(10, decimals)) after decimals-- : pad with leading zeros
    let mut d = decimals as i32 - 1;
    while d >= 0 && (frac as f32) < POW10[d as usize] {
        w.write_char('0')?;
        d -= 1;
    }
    write!(w, "{}", frac)
}

/// `writeFloatData2(v, decimals)` = `dtostrf(v, 2, decimals)` without the comma: rounded.
pub fn fmt_round(w: &mut impl Write, v: f32, decimals: u8) -> fmt::Result {
    if !v.is_finite() {
        return non_finite(w, v);
    }
    write!(w, "{:>2.*}", decimals as usize, v)
}

/// Arduino `Print::print(double, digits)` (used for `codeVersion` in the footer).
pub fn fmt_arduino_float(w: &mut impl Write, number: f64, digits: u8) -> fmt::Result {
    if number.is_nan() {
        return w.write_str("nan");
    }
    if number.is_infinite() {
        return w.write_str("inf");
    }
    if !(-4294967040.0..=4294967040.0).contains(&number) {
        return w.write_str("ovf");
    }
    let mut number = number;
    if number < 0.0 {
        w.write_char('-')?;
        number = -number;
    }
    let mut rounding = 0.5;
    for _ in 0..digits {
        rounding *= 0.1;
    }
    number += rounding;
    let int_part = number as u32;
    let mut remainder = number - int_part as f64;
    write!(w, "{}", int_part)?;
    if digits > 0 {
        w.write_char('.')?;
        for _ in 0..digits {
            remainder *= 10.0;
            let n = remainder as u8;
            w.write_char((b'0' + n) as char)?;
            remainder -= n as f64;
        }
    }
    Ok(())
}

fn trunc_field(w: &mut impl Write, v: f32, decimals: u8) -> fmt::Result {
    fmt_trunc(w, v, decimals)?;
    w.write_char(',')
}

fn round_field(w: &mut impl Write, v: f32, decimals: u8) -> fmt::Result {
    fmt_round(w, v, decimals)?;
    w.write_char(',')
}

fn int_field(w: &mut impl Write, v: impl fmt::Display) -> fmt::Result {
    write!(w, "{},", v)
}

fn bits(w: &mut impl Write, flags: &[bool]) -> fmt::Result {
    for &f in flags {
        w.write_char(if f { '1' } else { '0' })?;
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// Data rows (createNextFileSD header :233-235, writeSDflightData :326-460)
// ---------------------------------------------------------------------------

/// Which columns a log file has. Header and rows both come from this, so they can't
/// drift apart (L10).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LogLayout {
    pub test_mode: bool,
    pub profile: ProfileCode,
}

/// Bench-test-mode columns (`cyclesBtwn, writeFlags, sampleTime, writeTime`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DebugCols {
    pub cycles_btwn: i32,
    pub new_accel: bool,
    pub new_gyro: bool,
    pub new_high_g: bool,
    pub sample_time_us: u32,
    /// time the previous SD write took
    pub write_time_us: u32,
}

/// The C++ `events.*` flags, in the order `fltEvents` writes them.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct EventFlags {
    pub liftoff: bool,
    pub booster_burnout: bool,
    pub booster_burnout_check: bool,
    // profile '2' only
    pub booster_separation: bool,
    pub sustainer_fire_check: bool,
    pub sustainer_fire: bool,
    pub sustainer_ignition: bool,
    pub sustainer_burnout: bool,
    // profile 'A' only
    pub airstart1_check: bool,
    pub airstart1_fire: bool,
    pub airstart1_ignition: bool,
    pub airstart1_burnout: bool,
    pub airstart2_check: bool,
    pub airstart2_fire: bool,
    pub airstart2_ignition: bool,
    pub airstart2_burnout: bool,
    pub apogee: bool,
    pub apogee_fire: bool,
    pub main_deploy: bool,
    pub touchdown: bool,
    pub timeout: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct BaroRow {
    pub alt_m: f32,
    pub smooth_alt_m: f32,
    pub vel_mps: f32,
    pub pressure_hpa: f32,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct GnssRow {
    pub lat_deg: f32,
    pub lon_deg: f32,
    pub speed_mph: f32,
    pub alt_m: f32,
    pub course_deg: f32,
    pub satellites: u8,
}

/// One loop's worth of data. `None` = no new sample this loop = empty CSV fields.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct LogRow {
    pub time_us: u32,
    pub accel: [i16; 3],
    pub gyro: [i16; 3],
    pub high_g: [i16; 3],
    /// written only in test mode (zeros if `None`)
    pub debug: Option<DebugCols>,
    pub high_g_smooth: f32,
    /// whole degrees, unwrapped
    pub roll_z: i32,
    /// tenths of a degree
    pub yaw_y: i32,
    pub pitch_x: i32,
    pub off_vert: i32,
    pub accel_vel: f32,
    pub accel_alt: f32,
    pub fusion_vel: f32,
    pub fusion_alt: f32,
    pub events: EventFlags,
    pub radio_event: u8,
    /// pyro1..pyro4
    pub pyro_cont: [bool; 4],
    pub pyro_fire: [bool; 4],
    pub fire_pin: u8,
    pub baro: Option<BaroRow>,
    pub temp_c: Option<f32>,
    pub batt_v: Option<f32>,
    pub mag: Option<[i16; 3]>,
    pub gnss: Option<GnssRow>,
    /// radio packet number, on the loop a packet was sent
    pub packet_num: Option<i16>,
}

impl LogLayout {
    pub fn new(test_mode: bool, profile: ProfileCode) -> Self {
        Self { test_mode, profile }
    }

    /// Column names, ending in "\r\n".
    pub fn header(&self, w: &mut impl Write) -> fmt::Result {
        w.write_str("timeStamp,accelX,accelY,accelZ,gyroX,gyroY,gyroZ,highGx,highGy,highGz,")?;
        if self.test_mode {
            w.write_str("cyclesBtwn,writeFlags,sampleTime,writeTime,")?;
        }
        w.write_str("smoothHighGz,rollZ,yawY,pitchX,offVert,intVel,intAlt,fusionVel,fusionAlt,fltEvents,radioCode,pyroCont,pyroFire,pyroPin,baroAlt,altMoveAvg,baroVel,baroPress,baroTemp,battVolt,magX,magY,magZ,gnssLat,gnssLon,gnssSpeed,gnssAlt,gnssAngle,gnssSatellites,radioPacketNum\r\n")
    }

    /// One data line, ending in "\r\n".
    pub fn row(&self, r: &LogRow, w: &mut impl Write) -> fmt::Result {
        int_field(w, r.time_us)?;
        for v in r.accel.iter().chain(&r.gyro).chain(&r.high_g) {
            int_field(w, v)?;
        }
        if self.test_mode {
            let d = r.debug.unwrap_or_default();
            int_field(w, d.cycles_btwn)?;
            bits(w, &[
                d.new_accel, d.new_gyro, d.new_high_g,
                r.mag.is_some(), r.baro.is_some(), r.temp_c.is_some(),
                r.packet_num.is_some(), r.gnss.is_some(), r.batt_v.is_some(),
            ])?;
            w.write_char(',')?;
            int_field(w, d.sample_time_us)?;
            int_field(w, d.write_time_us)?;
        }
        int_field(w, r.high_g_smooth as i16)?;
        int_field(w, r.roll_z)?;
        int_field(w, r.yaw_y)?;
        int_field(w, r.pitch_x)?;
        int_field(w, r.off_vert)?;
        trunc_field(w, r.accel_vel, 2)?;
        trunc_field(w, r.accel_alt, 2)?;
        trunc_field(w, r.fusion_vel, 2)?;
        trunc_field(w, r.fusion_alt, 2)?;

        let e = &r.events;
        bits(w, &[e.liftoff, e.booster_burnout, e.booster_burnout_check])?;
        match self.profile {
            ProfileCode::TwoStage => bits(w, &[
                e.booster_separation, e.sustainer_fire_check, e.sustainer_fire,
                e.sustainer_ignition, e.sustainer_burnout,
            ])?,
            ProfileCode::AirStart => bits(w, &[
                e.airstart1_check, e.airstart1_fire, e.airstart1_ignition, e.airstart1_burnout,
                e.airstart2_check, e.airstart2_fire, e.airstart2_ignition, e.airstart2_burnout,
            ])?,
            ProfileCode::Single | ProfileCode::Booster => {}
        }
        bits(w, &[e.apogee, e.apogee_fire, e.main_deploy, e.touchdown, e.timeout])?;
        w.write_char(',')?;
        int_field(w, r.radio_event)?;
        w.write_char('C')?;
        bits(w, &r.pyro_cont)?;
        w.write_str(",F")?;
        bits(w, &r.pyro_fire)?;
        w.write_char(',')?;
        int_field(w, r.fire_pin)?;

        match r.baro {
            Some(b) => {
                round_field(w, b.alt_m, 2)?;
                round_field(w, b.smooth_alt_m, 2)?;
                trunc_field(w, b.vel_mps, 2)?;
                trunc_field(w, b.pressure_hpa, 2)?;
            }
            None => w.write_str(",,,,")?,
        }
        match r.temp_c {
            Some(t) => trunc_field(w, t, 2)?,
            None => w.write_char(',')?,
        }
        match r.batt_v {
            Some(v) => trunc_field(w, v, 2)?,
            None => w.write_char(',')?,
        }
        match r.mag {
            Some(m) => {
                for v in m {
                    int_field(w, v)?;
                }
            }
            None => w.write_str(",,,")?,
        }
        match r.gnss {
            Some(g) => {
                trunc_field(w, g.lat_deg, 6)?;
                trunc_field(w, g.lon_deg, 6)?;
                trunc_field(w, g.speed_mph, 2)?;
                round_field(w, g.alt_m, 2)?;
                trunc_field(w, g.course_deg, 2)?;
                int_field(w, g.satellites)?;
            }
            None => w.write_str(",,,,,,")?,
        }
        match r.packet_num {
            Some(p) => int_field(w, p)?,
            None => w.write_char(',')?,
        }
        w.write_str("\r\n")
    }
}

// ---------------------------------------------------------------------------
// File names (createNextFileSD :220-231, reOpenSD :260-273)
// ---------------------------------------------------------------------------

/// Highest file number. FAT long names make 3 digits fine; the C++ stopped working at 100 (L3).
pub const MAX_FILE_NUMBER: u16 = 999;

/// FLIGHT01.txt ... FLIGHT99.txt, FLIGHT100.txt ... FLIGHT999.txt
pub fn flight_file_name(n: u16) -> LineBuf<16> {
    let mut s = LineBuf::new();
    let _ = write!(s, "FLIGHT{:02}.txt", n);
    s
}

/// GPSlog01.nmea ... (same number as the flight file)
pub fn gps_file_name(n: u16) -> LineBuf<16> {
    let mut s = LineBuf::new();
    let _ = write!(s, "GPSlog{:02}.nmea", n);
    s
}

/// First unused flight file number, starting at 1 (createNextFileSD).
pub fn next_file_number<S: Storage>(storage: &mut S) -> Result<u16, LogError> {
    for n in 1..=MAX_FILE_NUMBER {
        if !storage.exists(flight_file_name(n).as_str())? {
            return Ok(n);
        }
    }
    Err(LogError::NoFileNumberLeft)
}

/// Last existing flight file number, or `None` if there are none (reOpenSD, fixed L7).
pub fn last_file_number<S: Storage>(storage: &mut S) -> Result<Option<u16>, LogError> {
    let mut last = None;
    for n in 1..=MAX_FILE_NUMBER {
        if !storage.exists(flight_file_name(n).as_str())? {
            break;
        }
        last = Some(n);
    }
    Ok(last)
}

// ---------------------------------------------------------------------------
// GPS NMEA log (updateGPSlogSD :687-696)
// ---------------------------------------------------------------------------

/// Collects NMEA characters and writes them in 1 KB blocks.
/// Fixed (L6): no character is dropped when the buffer fills, and `finish` writes the rest.
pub struct GpsLog {
    buf: [u8; 1024],
    len: usize,
}

impl GpsLog {
    pub const fn new() -> Self {
        Self { buf: [0; 1024], len: 0 }
    }

    pub fn push<F: StorageFile>(&mut self, c: u8, file: &mut F) -> Result<(), SdError> {
        if self.len == self.buf.len() {
            file.write(&self.buf)?;
            self.len = 0;
        }
        self.buf[self.len] = c;
        self.len += 1;
        Ok(())
    }

    /// Write whatever is buffered.
    pub fn finish<F: StorageFile>(&mut self, file: &mut F) -> Result<(), SdError> {
        if self.len > 0 {
            file.write(&self.buf[..self.len])?;
            self.len = 0;
        }
        Ok(())
    }
}

impl Default for GpsLog {
    fn default() -> Self {
        Self::new()
    }
}

// ---------------------------------------------------------------------------
// Footer (writeSDfooterClose :462-584)
// ---------------------------------------------------------------------------

/// A GPS time and position (C++ `eventData`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct GnssStamp {
    /// two digits, as the GPS reports it
    pub year: i32,
    pub month: u8,
    pub day: u8,
    pub hour: u8,
    pub minute: u8,
    pub second: u8,
    pub alt_m: f32,
    pub lat_deg: f32,
    pub lon_deg: f32,
}

/// Values written after landing. Settings come from the `SettingsFile`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Footer<'a> {
    pub max_baro_alt_m: f32,
    pub max_gps_alt_m: f32,
    pub max_velocity_mps: f32,
    /// m/s² (written in g)
    pub max_accel_mps2: f32,
    pub baro_base_alt_m: f32,
    pub pad_time_us: u32,
    pub yaw_y0_deg: f32,
    pub pitch_x0_deg: f32,
    pub accel0: [i16; 3],
    pub high_g_z0: i16,
    pub mag0: [i16; 3],
    pub gyro_bias: [i16; 3],
    pub accel_bias: [i16; 3],
    pub high_g_bias: [i16; 3],
    pub mag_bias: [i16; 3],
    pub baro_press_offset: f32,
    pub baro_temp_offset: f32,
    pub sea_level_pressure_hpa: f32,
    /// GPS altitude at the pad (the "launch altitude" column)
    pub gnss_base_alt_m: f32,
    pub launch: GnssStamp,
    pub landing: GnssStamp,
    pub callsign: &'a str,
    pub hw_id: &'a str,
    pub code_version: f32,
}

fn date_time(w: &mut impl Write, date: &GnssStamp, time: &GnssStamp) -> fmt::Result {
    write!(w, "{}/{}/{},{}:{}:{},", date.day, date.month, date.year, time.hour, time.minute, time.second)
}

/// The footer text: 4 header + data line pairs.
pub fn write_footer(w: &mut impl Write, f: &Footer, s: &SettingsFile) -> fmt::Result {
    let uc = s.unit_convert;
    w.write_str("Max Baro Alt,Max GPS Alt,Max Speed,Max Gs,baseAlt,padTime,initial Y ang,initial X ang,accelX0,accelY0,accelZ0,highGz0,magX0,magY0,magZ0,gyroBiasX,gyroBiasY,gyroBiasZ,accelBiasX,accelBiasY,accelBiasZ,highGbiasX,highGbiasY,highGbiasZ,magBiasX,magBiasY,magBiasZ,baroPressureOffset,baroTempOffset\r\n")?;
    int_field(w, (f.max_baro_alt_m * uc) as u32)?;
    int_field(w, (f.max_gps_alt_m * uc) as u32)?;
    int_field(w, (f.max_velocity_mps * uc) as u32)?;
    trunc_field(w, (f.max_accel_mps2 as f64 / 9.80665) as f32, 2)?;
    trunc_field(w, f.baro_base_alt_m, 2)?;
    trunc_field(w, f.pad_time_us as f32 / 1_000_000.0, 2)?;
    trunc_field(w, f.yaw_y0_deg, 2)?;
    trunc_field(w, f.pitch_x0_deg, 2)?;
    for v in f.accel0.iter().chain(core::iter::once(&f.high_g_z0)).chain(&f.mag0).chain(&f.gyro_bias)
        .chain(&f.accel_bias).chain(&f.high_g_bias).chain(&f.mag_bias)
    {
        int_field(w, v)?;
    }
    trunc_field(w, f.baro_press_offset, 2)?;
    trunc_field(w, f.baro_temp_offset, 1)?;
    w.write_str("\r\n")?;

    w.write_str("launch date, UTC time, launch altitude, launch latitude, launch longitude\r\n")?;
    date_time(w, &f.launch, &f.launch)?;
    trunc_field(w, f.gnss_base_alt_m, 2)?;
    round_field(w, f.launch.lat_deg, 6)?;
    round_field(w, f.launch.lon_deg, 6)?;
    w.write_str("\r\n")?;

    w.write_str("landing date, UTC time, landing altitude, landing latitude, landing longitude\r\n")?;
    date_time(w, &f.landing, &f.landing)?; // fixed L5: the C++ prints the liftoff date here
    trunc_field(w, f.landing.alt_m, 2)?;
    round_field(w, f.landing.lat_deg, 6)?;
    round_field(w, f.landing.lon_deg, 6)?;
    w.write_str("\r\n")?;

    w.write_str("Rocket Name, callsign, HWid, codeVersion, flightProfile, units, inflightRecover, pyro4func, pyro3func, pyro2func, pyro1func, apogeeDelay, mainDeployAlt, setupTime, rcdTime, fireTime, TXenable, TXpwr, TXfreq, FHSS, seaLevelPressure")?;
    match s.profile {
        // fixed L9: leading ", " (the C++ runs the names together)
        ProfileCode::TwoStage => w.write_str(", ignitionDelay, sepDelay, altThreshold, maxAng\r\n")?,
        ProfileCode::AirStart => w.write_str(", aistart1event, airstart1delay, airstart2event, airstart2delay, altThreshold, maxAng\r\n")?,
        ProfileCode::Single | ProfileCode::Booster => w.write_str(" \r\n")?,
    }
    write!(w, "{},{},{},", s.rocket_name.as_str(), f.callsign, f.hw_id)?;
    fmt_arduino_float(w, f.code_version as f64, 2)?;
    write!(w, ",{},{},{},", s.profile.as_char(), match s.units { Units::Metric => 'M', Units::Standard => 'S' }, s.inflight_recover)?;
    for p in s.pyro_func.iter().rev() {
        write!(w, "{},", p.as_char())?;
    }
    trunc_field(w, s.apogee_delay_us as f32 * MLNTH, 1)?;
    trunc_field(w, s.main_deploy_alt_m * uc, 0)?;
    trunc_field(w, s.setup_time_ms as f32 / 1000.0, 0)?;
    trunc_field(w, s.rcd_time_us as f32 * MLNTH, 0)?;
    trunc_field(w, s.fire_time_us as f32 * MLNTH, 1)?;
    bits(w, &[s.tx_enable])?;
    w.write_char(',')?;
    int_field(w, s.tx_pwr)?;
    trunc_field(w, s.tx_freq_mhz, 3)?;
    bits(w, &[s.fhss])?;
    w.write_char(',')?;
    trunc_field(w, f.sea_level_pressure_hpa, 2)?;
    // (int)(10*int(settings.altThreshold*(unitConvert/10)))
    let alt_report = ((s.alt_threshold_m as f32 * (uc / 10.0)) as i32) * 10;
    match s.profile {
        ProfileCode::TwoStage => {
            trunc_field(w, s.sustainer_fire_delay_us as f32 * MLNTH, 1)?;
            trunc_field(w, s.booster_separation_delay_us as f32 * MLNTH, 1)?;
            int_field(w, alt_report)?;
            int_field(w, s.max_angle_tenths / 10)?;
        }
        ProfileCode::AirStart => {
            // fixed: comma after each event letter (the C++ writes "I0.5," as one field)
            write!(w, "{},", s.airstart1_event.as_char())?;
            trunc_field(w, s.airstart1_delay_us as f32 * MLNTH, 1)?;
            write!(w, "{},", s.airstart2_event.as_char())?;
            trunc_field(w, s.airstart2_delay_us as f32 * MLNTH, 1)?;
            int_field(w, alt_report)?;
            int_field(w, s.max_angle_tenths / 10)?;
        }
        ProfileCode::Single | ProfileCode::Booster => {}
    }
    w.write_str("\r\n")
}

// ---------------------------------------------------------------------------
// The log file itself
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LogError {
    Storage(SdError),
    /// a line didn't fit its buffer (C++: overruns dataString, L13)
    LineTooLong,
    /// FLIGHT999.txt already exists
    NoFileNumberLeft,
    /// `reopen` found no FLIGHTnn.txt (C++: opens FLIGHT00.txt, L7)
    NoPreviousFile,
}

impl From<SdError> for LogError {
    fn from(e: SdError) -> Self {
        LogError::Storage(e)
    }
}

/// `fmt::Write` straight into a file, keeping the storage error if one happens.
struct FileWriter<'a, F: StorageFile> {
    file: &'a mut F,
    err: Option<SdError>,
}

impl<F: StorageFile> Write for FileWriter<'_, F> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        self.file.write(s.as_bytes()).map_err(|e| {
            self.err = Some(e);
            fmt::Error
        })
    }
}

fn write_to<F: StorageFile>(file: &mut F, f: impl FnOnce(&mut FileWriter<F>) -> fmt::Result) -> Result<(), LogError> {
    let mut w = FileWriter { file, err: None };
    f(&mut w).map_err(|_| w.err.map(LogError::Storage).unwrap_or(LogError::LineTooLong))
}

/// An open flight log (and GPS log, if enabled).
pub struct SdLog<S: Storage> {
    storage: S,
    data: S::File,
    gps: Option<S::File>,
    gps_buf: GpsLog,
    layout: LogLayout,
    file_number: u16,
    line: LineBuf<1024>,
}

impl<S: Storage> SdLog<S> {
    /// Open the next FLIGHTnn.txt, write the header and flush it, and open
    /// GPSlognn.nmea if `gps_log` (createNextFileSD).
    pub fn create(mut storage: S, layout: LogLayout, gps_log: bool) -> Result<Self, LogError> {
        let n = next_file_number(&mut storage)?;
        let mut data = storage.open_append(flight_file_name(n).as_str())?;
        write_to(&mut data, |w| layout.header(w))?;
        data.flush()?;
        let gps = if gps_log {
            let mut g = storage.open_append(gps_file_name(n).as_str())?;
            g.write(b"GPS Log\r\n")?;
            Some(g)
        } else {
            None
        };
        Ok(Self { storage, data, gps, gps_buf: GpsLog::new(), layout, file_number: n, line: LineBuf::new() })
    }

    /// After a reboot in flight: append to the last FLIGHTnn.txt, and its GPS log
    /// if `gps_log` (reOpenSD, fixed L6/L7).
    pub fn reopen(mut storage: S, layout: LogLayout, gps_log: bool) -> Result<Self, LogError> {
        let n = last_file_number(&mut storage)?.ok_or(LogError::NoPreviousFile)?;
        let data = storage.open_append(flight_file_name(n).as_str())?;
        let gps = if gps_log { Some(storage.open_append(gps_file_name(n).as_str())?) } else { None };
        Ok(Self { storage, data, gps, gps_buf: GpsLog::new(), layout, file_number: n, line: LineBuf::new() })
    }

    pub fn file_number(&self) -> u16 {
        self.file_number
    }

    pub fn layout(&self) -> LogLayout {
        self.layout
    }

    /// Format one row and write it in a single call (writeSDflightData).
    pub fn write_row(&mut self, row: &LogRow) -> Result<(), LogError> {
        self.line.clear();
        self.layout.row(row, &mut self.line).map_err(|_| LogError::LineTooLong)?;
        self.data.write(self.line.as_bytes())?;
        Ok(())
    }

    /// One NMEA character from the GPS (updateGPSlogSD). Ignored if GPS logging is off.
    pub fn gps_char(&mut self, c: u8) -> Result<(), LogError> {
        if let Some(g) = self.gps.as_mut() {
            self.gps_buf.push(c, g)?;
        }
        Ok(())
    }

    /// Make the data durable (syncSD). Call on `TickOutput::sync_sd`.
    pub fn sync(&mut self) -> Result<(), LogError> {
        self.data.flush()?;
        if let Some(g) = self.gps.as_mut() {
            g.flush()?;
        }
        Ok(())
    }

    /// Write the footer and close both files (writeSDfooterClose). Returns the storage.
    pub fn close(mut self, footer: &Footer, settings: &SettingsFile) -> Result<S, LogError> {
        write_to(&mut self.data, |w| write_footer(w, footer, settings))?;
        self.data.close()?;
        if let Some(mut g) = self.gps.take() {
            self.gps_buf.finish(&mut g)?;
            g.close()?;
        }
        Ok(self.storage)
    }
}

// ---------------------------------------------------------------------------
// Reading Settings.txt from the card (readFlightSettingsSD)
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingsLoadError {
    Storage(SdError),
    /// the file is bigger than the buffer
    TooLarge,
    NotUtf8,
    Parse(ParseError),
}

/// Read and parse Settings.txt, using `buf` for the file text.
pub fn load_settings<S: Storage>(storage: &mut S, buf: &mut [u8]) -> Result<SettingsFile, SettingsLoadError> {
    let mut f = storage.open_read("Settings.txt").map_err(SettingsLoadError::Storage)?;
    let mut len = 0;
    loop {
        if len == buf.len() {
            let mut probe = [0u8; 1];
            if f.read(&mut probe).map_err(SettingsLoadError::Storage)? != 0 {
                return Err(SettingsLoadError::TooLarge);
            }
            break;
        }
        let n = f.read(&mut buf[len..]).map_err(SettingsLoadError::Storage)?;
        if n == 0 {
            break;
        }
        len += n;
    }
    let text = core::str::from_utf8(&buf[..len]).map_err(|_| SettingsLoadError::NotUtf8)?;
    SettingsFile::parse(text).map_err(SettingsLoadError::Parse)
}
