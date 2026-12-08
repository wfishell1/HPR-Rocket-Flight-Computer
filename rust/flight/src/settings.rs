// Flight settings, fixed for the whole flight.
// This is set in the setting.txt file in main code originally
//setting it as a struct to avoid on the fly parsing at runtime
//number of pyros in the rocket
use drivers::lsm6dsox::ACCEL_SCALE;

pub const N: usize = 4;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AirstartTrigger { 
    Ignition, 
    Burnout, 
}
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AirstartConfig {
    pub trigger: AirstartTrigger,
    pub delay_us: u32,
}
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FlightProfile{
    Single,
    TwoStage  { booster_separation_delay_us: u32, sustainer_fire_delay_us: u32 },
    AirStart { booster_separation_delay_us: u32,
               airstart1: AirstartConfig,
               airstart2: AirstartConfig },
    Booster,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PyroRole{
    Apogee,
    Main,
    BoosterSeparation,
    SustainerIgnition,
    Airstart1,
    Airstart2,
    None,
}
impl TryFrom<char> for PyroRole {
    type Error = char;
    fn try_from(c: char) -> Result<Self, Self::Error> {
        match c {
            'A' => Ok(PyroRole::Apogee),
            'M' => Ok(PyroRole::Main),
            'B' => Ok(PyroRole::BoosterSeparation),
            'I' => Ok(PyroRole::SustainerIgnition),
            '1' => Ok(PyroRole::Airstart1),
            '2' => Ok(PyroRole::Airstart2),
            'N' => Ok(PyroRole::None),
            other => Err(other),
        }
    }
}
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Settings {
    pub rcd_time_us: u32,
    pub max_angle_tenths: i64,
    pub main_deploy_alt_m: f32,
    pub apogee_delay_us: u32,
    pub fire_time_us: u32,
    pub counts_per_g: i16,
    pub g_trigger_counts: i16,
    pub detect_liftoff_time_us: u32,
    pub threshold_vel_mps: f32,
    pub threshold_alt_m: f32,
    pub clear_rail_time_us: u32,
    pub touchdown_trigger: u8,
    pub flight_profile: FlightProfile,
    pub pyro_roles: [PyroRole; N],
    // NEW (missing logic 4): settings.testMode, was hardcoded in Flight::new
    pub test_mode: bool,
    /// minimum fusion altitude (whole meters) before in-flight ignition is allowed (`settings.altThreshold`,
    /// sets `altOK`). Default 400 ft, the harness default.
    pub alt_threshold_m: i32,
}

impl Default for Settings {
    fn default() -> Self {
        // C++: g = (int16_t)(1.0 / accel.gainX); gTrigger = 2.5 * g
        let counts_per_g = (1.0 / ACCEL_SCALE) as i16;
        Settings {
            rcd_time_us: 900_000_000,
            max_angle_tenths: 200,
            main_deploy_alt_m: 200.0,      
            // harness --main-ft 656.16, for simujlation tranlsation we use ft
            //however the computer uses meters THIS NEEDS TO BE UPDATED
            apogee_delay_us: 0,
            fire_time_us: 500_000, 
            counts_per_g,
            g_trigger_counts: (2.5 * counts_per_g as f32) as i16,
            detect_liftoff_time_us: 500_000,
            threshold_vel_mps: 35.0,
            threshold_alt_m: 61.0,
            clear_rail_time_us: 250_000,
            touchdown_trigger: 5,
            flight_profile: FlightProfile::Single,
            pyro_roles: [PyroRole::None, PyroRole::None, PyroRole::Apogee, PyroRole::Main],
            test_mode: false, // NEW (missing logic 4): harness.cpp:243 runs with testMode = false
            alt_threshold_m: (400.0f64 / 3.2808) as i32,
        }
    }
}
impl Settings {
    // NEW (missing logic 1): replaces the booster_burp_time_us field
    // boosterBurpTime in the .ino: 100 ms default, for 2-stage min(1 s, separation delay - 10 ms)
    // TODO: AirStart also uses boosterSeparationDelay once that variant has its fields
    pub fn booster_burp_time_us(&self) -> u32 {
        match self.flight_profile {
            FlightProfile::TwoStage { booster_separation_delay_us, .. } => {
                1_000_000.min(booster_separation_delay_us.saturating_sub(10_000))
            }
            _ => 100_000,
        }
    }
}
impl Settings {
    // NEW (missing logic 4): bench test mode overrides, HPR_Rocket_Flight_PC_V4_7_2.ino:728-745
    // use as Settings::default().with_test_mode()
    pub fn with_test_mode(mut self) -> Self {
        self.test_mode = true;
        self.detect_liftoff_time_us = 10_000;
        self.apogee_delay_us = 1_000_000;
        self.rcd_time_us = 15_000_000;
        self.g_trigger_counts = self.counts_per_g * 3 / 2; // 1.5 G
        self.threshold_vel_mps = 15.5;
        self.clear_rail_time_us = 20_000;
        self
    }
}
//sensor inputs which will be read from csv on tests and 
//from sensors on run
#[derive(Clone, Copy, Default)]
pub struct SensorInputs{
    pub flight_time_us: u32,
    pub accel_z: i16,
    pub accel_now: f32,
    pub accel_vel: f32,
    pub fusion_vel: f32,
    pub baro_alt: f32,
    pub baro_vel: f32,
    pub baro_touchdown: u8,
    pub alt_ok: bool,
    pub rotn_ok: bool,
    pub accel_alt: f32,
    pub baro_base_alt: f32,
}
//radio event and values so when ground station sees and is saved to the EEPRIOM 
//numbers must match the enum flight codes in declartion.h. check that this translation is 
//done correctly
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum RadioEvent {
    Preflight = 0,
    Liftoff = 1,
    BoosterBurnout = 2,
    Apogee = 3,
    FireApogee = 4,
    Separation = 5,
    FireMains = 6,
    UnderChute = 7,
    EjectBooster = 8,
    FireSustainer = 9,
    SustainerIgnition = 10,
    SustainerBurnout = 11,
    FireAirstart1 = 12,
    Airstart1Ignition = 13,
    Airstart1Burnout = 14,
    FireAirstart2 = 15,
    Airstart2Ignition = 16,
    Airstart2Burnout = 17,
    NoFireRotnLimit = 18,
    NoFireAltLimit = 19,
    NoFireRotnAltLimit = 20,
    BoosterApogee = 21,
    FireBoosterApogee = 22,
    BoosterSeparation = 23,
    FireBoosterMains = 24,
    BoosterUnderChute = 25,
    TimeLimit = 26,
    Touchdown = 27,
    PowerLossRestart = 28,
    BoosterTouchdown = 29,
    BoosterPreflight = 30,
    BoosterTimeLimit = 31,
    BoosterPowerLoss = 32,
}
// ---------------------------------------------------------------------------
// Settings.txt parsing (SD.ino readFlightSettingsSD :279-324, parseNextVariable :669-685)
// ---------------------------------------------------------------------------
//
// Same conversions as the C++ (including its f32 truncation), with these fixes
// (rust/SD_TRANSLATION.md):
//   S1  a missing key is Err(MissingKey); the C++ loops forever looking for '='
//   S2  values are matched by key name, not by line order; unknown and duplicate keys are errors
//   S3  a rocket name longer than 20 characters is Err(NameTooLong); the C++ overflows rocketName[20]
//   S4  whitespace around the value is trimmed; the C++ drops exactly one character after '='
//   S5  maxAngleOffVertical keeps its fraction: round(v * 10); the C++ truncates before the * 10
//   --  a value that isn't a number (or is out of range for its type) is Err(BadValue);
//       the C++ atof() silently turns it into 0

impl PyroRole {
    /// Settings.txt / footer character for this role.
    pub fn as_char(self) -> char {
        match self {
            PyroRole::Apogee => 'A',
            PyroRole::Main => 'M',
            PyroRole::BoosterSeparation => 'B',
            PyroRole::SustainerIgnition => 'I',
            PyroRole::Airstart1 => '1',
            PyroRole::Airstart2 => '2',
            PyroRole::None => 'N',
        }
    }
}

impl AirstartTrigger {
    pub fn as_char(self) -> char {
        match self {
            AirstartTrigger::Ignition => 'I',
            AirstartTrigger::Burnout => 'B',
        }
    }
}

/// `flightProfile` in Settings.txt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProfileCode {
    Single,
    TwoStage,
    AirStart,
    Booster,
}

impl ProfileCode {
    pub fn as_char(self) -> char {
        match self {
            ProfileCode::Single => 'S',
            ProfileCode::TwoStage => '2',
            ProfileCode::AirStart => 'A',
            ProfileCode::Booster => 'B',
        }
    }
}

/// `units` in Settings.txt. Values are stored in meters either way;
/// `unit_convert` turns meters into the report unit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Units {
    Standard,
    Metric,
}

/// Up to 20 bytes of text, like `char rocketName[20]` but without the overflow.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Name20 {
    bytes: [u8; 20],
    len: u8,
}

impl Name20 {
    pub fn as_str(&self) -> &str {
        // only ever built from a &str, so this is valid UTF-8
        core::str::from_utf8(&self.bytes[..self.len as usize]).unwrap_or("")
    }
}

impl core::fmt::Debug for Name20 {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{:?}", self.as_str())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParseError {
    /// a required key isn't in the file (C++: hangs on the pad, S1)
    MissingKey(&'static str),
    /// `key = value` with a key this parser doesn't know, given as the 1-based line number
    UnknownKey(usize),
    /// the same key appears twice
    DuplicateKey(&'static str),
    /// the value isn't valid for this key
    BadValue(&'static str),
    /// rocket name longer than 20 bytes (C++: overwrites memory, S3)
    NameTooLong,
}

/// Everything in Settings.txt, converted the way readFlightSettingsSD converts it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SettingsFile {
    pub rocket_name: Name20,
    pub profile: ProfileCode,
    pub units: Units,
    /// 1.0 for metric, 3.2808 for standard (declarations.h:513)
    pub unit_convert: f32,
    /// 'P' or 'M'
    pub report_style: char,
    pub setup_time_ms: u32,
    pub main_deploy_alt_m: f32,
    pub apogee_delay_us: u32,
    pub rcd_time_us: u32,
    pub silent_mode: bool,
    pub mag_switch_enable: bool,
    pub inflight_recover: u8,
    pub gps_log: bool,
    pub fire_time_us: u32,
    /// index 0 = pyro1 ... index 3 = pyro4 (same order as `Settings::pyro_roles`)
    pub pyro_func: [PyroRole; N],
    pub tx_enable: bool,
    pub tx_pwr: u8,
    pub tx_freq_mhz: f32,
    pub fhss: bool,
    pub booster_separation_delay_us: u32,
    pub sustainer_fire_delay_us: u32,
    pub airstart1_event: AirstartTrigger,
    pub airstart1_delay_us: u32,
    pub airstart2_event: AirstartTrigger,
    pub airstart2_delay_us: u32,
    /// minimum altitude for in-flight ignition, whole meters (settings.altThreshold)
    pub alt_threshold_m: i32,
    /// tenths of a degree
    pub max_angle_tenths: i32,
    pub stable_rotn: bool,
    pub stable_vert: bool,
    pub fly_back: bool,
    pub serial_debug: u8,
}

/// Keys exactly as written in Main Code/Settings.txt, in file order.
pub const SETTINGS_KEYS: [&str; 33] = [
    "Rocket Name", "flightProfile", "units", "reportStyle", "startupTime", "mainDeployAlt",
    "apogeeDelay", "maxRecordTime", "silentTestMode", "magSwitchEnable", "inflightRecovery",
    "GPSlogFile", "pyroFiringTime", "pyro4function", "pyro3function", "pyro2function",
    "pyro1function", "TXenable", "TXpwr", "TXfreq", "FHSS", "boosterSeparationDelay",
    "sustainerIgnitionDelay", "1stAirstartEvent", "1stAirStartDelayTime", "2ndAirStartEvent",
    "2ndAirStartDelayTime", "altitudeThreshold", "maxAngleOffVertical", "stableRotn",
    "stableVert", "FlyBack", "serialDebug",
];

// parseNextVariable returns `float dataValue = atof(...)`: decimal -> double -> float
fn num(key: &'static str, v: &str) -> Result<f32, ParseError> {
    let d: f64 = v.parse().map_err(|_| ParseError::BadValue(key))?;
    let f = d as f32;
    if f.is_finite() { Ok(f) } else { Err(ParseError::BadValue(key)) }
}

// (unsigned long)(value * scaleUL): the multiply happens in f32, then truncates
fn scaled_u32(key: &'static str, v: &str, scale: f32) -> Result<u32, ParseError> {
    let x = num(key, v)? * scale;
    if !(0.0..4_294_967_296.0).contains(&x) {
        return Err(ParseError::BadValue(key));
    }
    Ok(x as u32)
}

// (boolean)value: any nonzero number is true
fn flag(key: &'static str, v: &str) -> Result<bool, ParseError> {
    Ok(num(key, v)? != 0.0)
}

// (byte)value
fn byte(key: &'static str, v: &str) -> Result<u8, ParseError> {
    let x = num(key, v)?;
    if !(0.0..256.0).contains(&x) {
        return Err(ParseError::BadValue(key));
    }
    Ok(x as u8)
}

fn one_char(key: &'static str, v: &str) -> Result<char, ParseError> {
    let mut it = v.chars();
    match (it.next(), it.next()) {
        (Some(c), None) => Ok(c),
        _ => Err(ParseError::BadValue(key)),
    }
}

fn trigger(key: &'static str, v: &str) -> Result<AirstartTrigger, ParseError> {
    match one_char(key, v)? {
        'I' => Ok(AirstartTrigger::Ignition),
        'B' => Ok(AirstartTrigger::Burnout),
        _ => Err(ParseError::BadValue(key)),
    }
}

fn pyro(key: &'static str, v: &str) -> Result<PyroRole, ParseError> {
    PyroRole::try_from(one_char(key, v)?).map_err(|_| ParseError::BadValue(key))
}

impl SettingsFile {
    /// Parse the text of Settings.txt.
    pub fn parse(text: &str) -> Result<SettingsFile, ParseError> {
        let mut vals: [Option<&str>; 33] = [None; 33];
        for (lineno, line) in text.lines().enumerate() {
            let Some((k, v)) = line.split_once('=') else { continue };
            let k = k.trim();
            // free text like the help section's "TXpwr: ...; 13=20mW" isn't a setting
            if k.is_empty() || !k.chars().all(|c| c.is_ascii_alphanumeric() || c == ' ' || c == '_') {
                continue;
            }
            let i = SETTINGS_KEYS.iter().position(|&key| key == k).ok_or(ParseError::UnknownKey(lineno + 1))?;
            if vals[i].is_some() {
                return Err(ParseError::DuplicateKey(SETTINGS_KEYS[i]));
            }
            vals[i] = Some(v.trim());
        }
        // report the first missing key in file order
        if let Some(i) = vals.iter().position(|v| v.is_none()) {
            return Err(ParseError::MissingKey(SETTINGS_KEYS[i]));
        }
        let get = |key: &'static str| -> Result<&str, ParseError> {
            let i = SETTINGS_KEYS.iter().position(|&k| k == key).unwrap();
            vals[i].ok_or(ParseError::MissingKey(key))
        };

        let name = get("Rocket Name")?;
        if name.len() > 20 {
            return Err(ParseError::NameTooLong);
        }
        let mut rocket_name = Name20 { bytes: [0; 20], len: name.len() as u8 };
        rocket_name.bytes[..name.len()].copy_from_slice(name.as_bytes());

        let profile = match one_char("flightProfile", get("flightProfile")?)? {
            'S' => ProfileCode::Single,
            '2' => ProfileCode::TwoStage,
            'A' => ProfileCode::AirStart,
            'B' => ProfileCode::Booster,
            _ => return Err(ParseError::BadValue("flightProfile")),
        };
        // C++: anything but 'M' means standard units
        let (units, unit_convert) = match one_char("units", get("units")?)? {
            'M' => (Units::Metric, 1.0f32),
            'S' => (Units::Standard, 3.2808f32),
            _ => return Err(ParseError::BadValue("units")),
        };
        let report_style = match one_char("reportStyle", get("reportStyle")?)? {
            c @ ('P' | 'M') => c,
            _ => return Err(ParseError::BadValue("reportStyle")),
        };

        let alt_threshold = num("altitudeThreshold", get("altitudeThreshold")?)? / unit_convert;
        let max_angle = num("maxAngleOffVertical", get("maxAngleOffVertical")?)?;
        if !(0.0..=180.0).contains(&max_angle) {
            return Err(ParseError::BadValue("maxAngleOffVertical"));
        }
        if !(-1e8..1e8).contains(&alt_threshold) {
            return Err(ParseError::BadValue("altitudeThreshold"));
        }

        Ok(SettingsFile {
            rocket_name,
            profile,
            units,
            unit_convert,
            report_style,
            setup_time_ms: scaled_u32("startupTime", get("startupTime")?, 1000.0)?,
            main_deploy_alt_m: num("mainDeployAlt", get("mainDeployAlt")?)? / unit_convert,
            apogee_delay_us: scaled_u32("apogeeDelay", get("apogeeDelay")?, 1_000_000.0)?,
            rcd_time_us: scaled_u32("maxRecordTime", get("maxRecordTime")?, 1_000_000.0)?,
            silent_mode: flag("silentTestMode", get("silentTestMode")?)?,
            mag_switch_enable: flag("magSwitchEnable", get("magSwitchEnable")?)?,
            inflight_recover: byte("inflightRecovery", get("inflightRecovery")?)?,
            gps_log: flag("GPSlogFile", get("GPSlogFile")?)?,
            fire_time_us: scaled_u32("pyroFiringTime", get("pyroFiringTime")?, 1_000_000.0)?,
            pyro_func: [
                pyro("pyro1function", get("pyro1function")?)?,
                pyro("pyro2function", get("pyro2function")?)?,
                pyro("pyro3function", get("pyro3function")?)?,
                pyro("pyro4function", get("pyro4function")?)?,
            ],
            tx_enable: flag("TXenable", get("TXenable")?)?,
            tx_pwr: byte("TXpwr", get("TXpwr")?)?,
            tx_freq_mhz: num("TXfreq", get("TXfreq")?)?,
            fhss: flag("FHSS", get("FHSS")?)?,
            booster_separation_delay_us: scaled_u32("boosterSeparationDelay", get("boosterSeparationDelay")?, 1_000_000.0)?,
            sustainer_fire_delay_us: scaled_u32("sustainerIgnitionDelay", get("sustainerIgnitionDelay")?, 1_000_000.0)?,
            airstart1_event: trigger("1stAirstartEvent", get("1stAirstartEvent")?)?,
            airstart1_delay_us: scaled_u32("1stAirStartDelayTime", get("1stAirStartDelayTime")?, 1_000_000.0)?,
            airstart2_event: trigger("2ndAirStartEvent", get("2ndAirStartEvent")?)?,
            airstart2_delay_us: scaled_u32("2ndAirStartDelayTime", get("2ndAirStartDelayTime")?, 1_000_000.0)?,
            alt_threshold_m: alt_threshold as i32,
            max_angle_tenths: libm::roundf(max_angle * 10.0) as i32,
            stable_rotn: flag("stableRotn", get("stableRotn")?)?,
            stable_vert: flag("stableVert", get("stableVert")?)?,
            fly_back: flag("FlyBack", get("FlyBack")?)?,
            serial_debug: byte("serialDebug", get("serialDebug")?)?,
        })
    }

    /// The flight settings the event logic uses, with everything not in
    /// Settings.txt left at `Settings::default()`.
    pub fn flight_settings(&self) -> Settings {
        let flight_profile = match self.profile {
            ProfileCode::Single => FlightProfile::Single,
            ProfileCode::Booster => FlightProfile::Booster,
            ProfileCode::TwoStage => FlightProfile::TwoStage {
                booster_separation_delay_us: self.booster_separation_delay_us,
                sustainer_fire_delay_us: self.sustainer_fire_delay_us,
            },
            ProfileCode::AirStart => FlightProfile::AirStart {
                booster_separation_delay_us: self.booster_separation_delay_us,
                airstart1: AirstartConfig { trigger: self.airstart1_event, delay_us: self.airstart1_delay_us },
                airstart2: AirstartConfig { trigger: self.airstart2_event, delay_us: self.airstart2_delay_us },
            },
        };
        Settings {
            rcd_time_us: self.rcd_time_us,
            max_angle_tenths: self.max_angle_tenths as i64,
            main_deploy_alt_m: self.main_deploy_alt_m,
            apogee_delay_us: self.apogee_delay_us,
            fire_time_us: self.fire_time_us,
            alt_threshold_m: self.alt_threshold_m,
            flight_profile,
            pyro_roles: self.pyro_func,
            ..Settings::default()
        }
    }
}
