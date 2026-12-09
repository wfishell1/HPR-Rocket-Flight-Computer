//! Host simulator: replays a sensors CSV from `Parser/openrocket_to_test.py` through the full
//! flight-computer loop ([`flight::flight_loop::FlightComputer`]) the same way the C++
//! harness (`OpenRocket/harness/harness.cpp`) replays it through the original code.
//!
//! The output is a per-sample trace with the same columns as `*_cpp_trace.csv`, and the
//! list of radio events, so the two can be compared directly.

use fake_chips::{Faults, Lis3mdl, Lsm6dsox, Ms5611, Silent};
use flight::acceleration::{AccelConfig, AccelScale};
use flight::flight_loop::{BaroReading, FlightComputer, LoopConfig, SensorFrame, TickReport};
use flight::settings::{FlightProfile, PyroRole, Settings};
use std::fmt::Write as _;
use std::path::Path;

pub mod driver_replay;

/// One row of the sensors CSV (only the columns the replay uses).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sample {
    pub time_us: u32,
    pub accel_mps2: f64,
    pub gyro_dps: [f64; 3],
    pub pressure_mbar: f64,
    /// air temperature at the barometer (deg C); 15 if the CSV has no `baro_temp_c` column
    pub temp_c: f64,
    pub off_vert_deg: f64,
    /// GPS position from the converter (m from the pad, m above sea level); 0 if absent
    pub gps_east_m: f64,
    pub gps_north_m: f64,
    pub gps_alt_asl_m: f64,
    /// from the optional `fault` column (OpenRocket/tools/inject_faults.py)
    pub faults: Faults,
}

/// Same options as the C++ harness command line.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Options {
    /// 'S' single stage or '2' two stage
    pub profile: char,
    pub baro_hz: f64,
    pub main_deploy_ft: f64,
    pub apogee_delay_s: f64,
    pub alt_threshold_ft: f64,
    pub max_angle_deg: i64,
    pub counts_per_g: i32,
    /// integrate the gyro columns instead of using OpenRocket's tilt (the C++ harness
    /// always uses the tilt)
    pub use_gyro: bool,
    /// added to OpenRocket's tilt (degrees): fly the same trajectory "leaning over" to
    /// exercise the rotation lockout
    pub extra_tilt_deg: f64,
}

impl Default for Options {
    fn default() -> Self {
        Options {
            profile: 'S',
            baro_hz: 25.0,
            main_deploy_ft: 700.0,
            apogee_delay_s: 0.0,
            alt_threshold_ft: 400.0,
            max_angle_deg: 20,
            counts_per_g: 2048,
            use_gyro: false,
            extra_tilt_deg: 0.0,
        }
    }
}

/// One output row, same columns as the C++ trace.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct TraceRow {
    pub time_s: f64,
    pub flight_time_s: f64,
    pub accel_z_counts: i16,
    pub accel_now: f32,
    pub accel_vel: f32,
    pub accel_alt: f32,
    pub fusion_vel: f32,
    pub fusion_alt: f32,
    pub baro_alt: f32,
    pub baro_vel: f32,
    pub baro_base_alt: f32,
    pub baro_touchdown: u8,
    pub off_vert: i64,
    pub alt_ok: bool,
    pub rotn_ok: bool,
    pub radio_event: u8,
}

pub const TRACE_HEADER: &str = "time_s,flight_time_s,accel_z_counts,accelNow,accelVel,accelAlt,fusionVel,fusionAlt,\
baro_Alt,baro_Vel,baro_baseAlt,baroTouchdown,offVert,altOK,rotnOK,radio_event";

/// Radio event raised during the replay: (file time in s, flight time in s, code).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EventRecord {
    pub time_s: f64,
    pub flight_time_s: f64,
    pub code: u8,
}

#[derive(Debug, Clone, Default)]
pub struct Replay {
    pub trace: Vec<TraceRow>,
    pub events: Vec<EventRecord>,
    /// (time_s, pyro index 0..3, on)
    pub pyro_edges: Vec<(f64, usize, bool)>,
    pub max_baro_alt_m: f32,
    pub max_velocity_mps: f32,
    /// `postFlightCode`: 1 fired / single stage OK, 2 altitude lockout, 3 rotation, 4 both
    pub post_flight_code: u8,
    /// `rotationFault` at the end (tilt ever passed 45°)
    pub rotation_fault: bool,
}

pub fn read_sensors(path: &Path) -> Result<Vec<Sample>, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {}", path.display(), e))?;
    parse_sensors(&text)
}

pub fn parse_sensors(text: &str) -> Result<Vec<Sample>, String> {
    let mut lines = text.lines();
    let header: Vec<&str> = lines.next().ok_or("empty file")?.split(',').collect();
    let col = |name: &str| header.iter().position(|h| *h == name).ok_or(format!("missing column {}", name));
    let (t, a, p, o) = (col("time_us")?, col("accel_z_mps2")?, col("baro_pressure_mbar")?, col("off_vert_deg")?);
    let (gr, gp, gy) = (col("gyro_roll_dps")?, col("gyro_pitch_dps")?, col("gyro_yaw_dps")?);
    let temp = col("baro_temp_c").ok();
    let (ge, gn, ga) = (col("gps_east_m").ok(), col("gps_north_m").ok(), col("gps_alt_asl_m").ok());
    let fault = col("fault").ok();
    let mut imu_resets = 0;
    let mut out = Vec::new();
    for line in lines {
        let f: Vec<&str> = line.split(',').collect();
        let silent = match fault.map_or("", |i| f[i]) {
            "" => Silent::None,
            "i2c_silent" => Silent::WholeBus,
            "imu_silent" => Silent::Device(Lsm6dsox::ADDR),
            "baro_silent" => Silent::Device(Ms5611::ADDR),
            "mag_silent" => Silent::Device(Lis3mdl::ADDR),
            "imu_reset" => {
                imu_resets += 1;
                Silent::None
            }
            other => return Err(format!("unknown fault {}", other)),
        };
        let num = |i: usize| f[i].parse::<f64>().map_err(|e| format!("{}: {}", line, e));
        out.push(Sample {
            time_us: f[t].parse().map_err(|e| format!("{}: {}", line, e))?,
            accel_mps2: num(a)?,
            // rotation axes: x = pitch, y = yaw, z = roll (Rotation.ino)
            gyro_dps: [num(gp)?, num(gy)?, num(gr)?],
            pressure_mbar: num(p)?,
            temp_c: match temp {
                Some(i) => num(i)?,
                None => 15.0,
            },
            off_vert_deg: num(o)?,
            gps_east_m: ge.map(num).transpose()?.unwrap_or(0.0),
            gps_north_m: gn.map(num).transpose()?.unwrap_or(0.0),
            gps_alt_asl_m: ga.map(num).transpose()?.unwrap_or(0.0),
            faults: Faults { silent, imu_resets },
        });
    }
    Ok(out)
}

/// The harness `configure()`: Settings.txt values for the replay.
pub fn settings_for(o: &Options) -> Settings {
    let (flight_profile, pyro_roles) = match o.profile {
        '2' => (
            FlightProfile::TwoStage { booster_separation_delay_us: 500_000, sustainer_fire_delay_us: 500_000 },
            [PyroRole::BoosterSeparation, PyroRole::SustainerIgnition, PyroRole::Apogee, PyroRole::Main],
        ),
        _ => (FlightProfile::Single, [PyroRole::None, PyroRole::None, PyroRole::Apogee, PyroRole::Main]),
    };
    Settings {
        main_deploy_alt_m: (o.main_deploy_ft / 3.2808) as f32,
        apogee_delay_us: (o.apogee_delay_s * 1_000_000.0) as u32,
        rcd_time_us: 900_000_000,
        fire_time_us: 500_000,
        alt_threshold_m: (o.alt_threshold_ft / 3.2808) as i32,
        max_angle_tenths: o.max_angle_deg * 10,
        flight_profile,
        pyro_roles,
        test_mode: false,
        ..Settings::default()
    }
}

/// LSM6DSOX gyro scale, deg/s per count.
pub const GYRO_GAIN: f64 = 0.07;

pub fn loop_config_for(o: &Options) -> LoopConfig {
    LoopConfig {
        accel: AccelConfig {
            imu: AccelScale::from_g_per_count(1.0 / o.counts_per_g as f32),
            adc_max: (0.98f64 * 32768.0) as i16,
            high_g: None, // harness: sensors.highG = 0
        },
        gyro_gain: GYRO_GAIN,
        sea_level_hpa: 1013.25,
        ..LoopConfig::default()
    }
}

/// Replay `samples` through the flight computer, like `harness.cpp main()`.
pub fn replay(samples: &[Sample], o: &Options) -> Replay {
    let settings = settings_for(o);
    let config = loop_config_for(o);
    let baro_interval = (1e6 / o.baro_hz) as u32;
    let mut next_baro = 0u32;
    // every pyro with a job is wired, so the profile isn't downgraded
    let continuity = settings.pyro_roles.map(|r| r != PyroRole::None);

    let mut fc = FlightComputer::new(settings, config, None, BOOT_US);
    fc.preflight_check(continuity);
    let g = fc.settings.counts_per_g as f64;

    let mut rec = Recorder::new();
    for s in samples {
        let now = s.time_us.wrapping_add(BOOT_US);
        let counts = (s.accel_mps2 / 9.80665 * g).round().clamp(-32768.0, 32767.0) as i16;
        let baro = if now >= next_baro {
            next_baro = now + baro_interval;
            Some(BaroReading { pressure_hpa: s.pressure_mbar as f32, temp_c: None })
        } else {
            None
        };
        let gyro = s.gyro_dps.map(|d| (d / GYRO_GAIN).round().clamp(-32768.0, 32767.0) as i16);
        let frame = SensorFrame {
            now_us: now,
            accel: Some([0, 0, counts]),
            gyro: Some(gyro),
            baro,
            continuity,
            off_vert_override: off_vert_override(s, o),
            ..Default::default()
        };
        let report: TickReport = fc.tick(&frame);
        if rec.record(&fc, &report, s, counts, report.pyros) {
            break;
        }
    }
    rec.finish(&fc)
}

/// micros() has been counting through setup() (startupTime = 10 s)
pub const BOOT_US: u32 = 10_000_000;

/// OpenRocket's tilt (plus any extra lean), unless the gyro integration is being tested.
pub fn off_vert_override(s: &Sample, o: &Options) -> Option<i64> {
    if o.use_gyro {
        None
    } else {
        Some(((s.off_vert_deg + o.extra_tilt_deg) * 10.0).round() as i64)
    }
}

/// Collects the trace, radio events and pyro pin edges of a replay.
pub struct Recorder {
    out: Replay,
    pins: [bool; 4],
    current_event: u8,
}

impl Default for Recorder {
    fn default() -> Self {
        Self::new()
    }
}

impl Recorder {
    pub fn new() -> Self {
        Recorder { out: Replay::default(), pins: [false; 4], current_event: flight::settings::RadioEvent::Preflight as u8 }
    }

    /// Record one loop pass. `pins` is the pyro pin state after the pass. Returns true once
    /// the flight has ended.
    pub fn record(&mut self, fc: &FlightComputer, report: &TickReport, s: &Sample, accel_z_counts: i16, pins: [bool; 4]) -> bool {
        let time_s = s.time_us as f64 * 1e-6;
        let flight_time_s = if fc.clock.liftoff_us.is_some() || report.flight_end.is_some() {
            fc.clock.flight_time_us as f64 * 1e-6
        } else {
            0.0
        };
        // like the harness: log whenever radio.event changes
        if report.radio_event != self.current_event {
            self.current_event = report.radio_event;
            self.out.events.push(EventRecord { time_s, flight_time_s, code: self.current_event });
        }
        for i in 0..4 {
            if pins[i] != self.pins[i] {
                self.pins[i] = pins[i];
                self.out.pyro_edges.push((time_s, i, pins[i]));
            }
        }
        self.out.trace.push(TraceRow {
            time_s,
            flight_time_s,
            accel_z_counts,
            accel_now: fc.accel.accel_now,
            accel_vel: fc.accel.accel_vel,
            accel_alt: fc.accel.accel_alt,
            fusion_vel: fc.accel.fusion_vel,
            fusion_alt: fc.accel.fusion_alt,
            baro_alt: fc.baro.alt,
            baro_vel: fc.baro.vel,
            baro_base_alt: fc.baro.base_alt,
            baro_touchdown: fc.baro.touchdown_count,
            off_vert: fc.rotation.orientation.off_vert,
            alt_ok: fc.accel.alt_ok,
            rotn_ok: fc.rotation.rotn_ok,
            radio_event: report.radio_event,
        });
        report.flight_end.is_some()
    }

    pub fn finish(mut self, fc: &FlightComputer) -> Replay {
        self.out.max_baro_alt_m = fc.baro.max_alt;
        self.out.max_velocity_mps = fc.accel.max_velocity;
        self.out.post_flight_code = fc.post_flight_code;
        self.out.rotation_fault = fc.rotation.rotation_fault;
        self.out
    }
}

pub fn trace_csv(rows: &[TraceRow]) -> String {
    let mut s = String::from(TRACE_HEADER);
    s.push('\n');
    for r in rows {
        let _ = writeln!(
            s,
            "{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
            r.time_s, r.flight_time_s, r.accel_z_counts, r.accel_now, r.accel_vel, r.accel_alt, r.fusion_vel,
            r.fusion_alt, r.baro_alt, r.baro_vel, r.baro_base_alt, r.baro_touchdown, r.off_vert, r.alt_ok as u8,
            r.rotn_ok as u8, r.radio_event
        );
    }
    s
}

pub fn events_csv(events: &[EventRecord]) -> String {
    let mut s = String::from("time_s,flight_time_s,kind,name,detail\n");
    for e in events {
        let _ = writeln!(s, "{},{},RADIO_EVENT,{},{}", e.time_s, e.flight_time_s, radio_event_name(e.code), e.code);
    }
    s
}

/// Same names as the harness (`radioEventName`).
pub fn radio_event_name(code: u8) -> &'static str {
    const NAMES: [&str; 33] = [
        "Preflight", "Liftoff", "Booster_Burnout", "Apogee", "Fire_Apogee", "Separation", "Fire_Mains",
        "Under_Chute", "Eject_Booster", "Fire_Sustainer", "Sustainer_Ignition", "Sustainer_Burnout",
        "Fire_Airstart1", "Airstart1_Ignition", "Airstart1_Burnout", "Fire_Airstart2", "Airstart2_Ignition",
        "Airstart2_Burnout", "NoFire_Rotn_Limit", "NoFire_Alt_Limit", "NoFire_RotnAlt_Limit", "Booster_Apogee",
        "Fire_Booster_Apogee", "Booster_Separation", "Fire_Booster_Mains", "Booster_Under_Chute", "Time_Limit",
        "Touchdown", "Power_Loss_Restart", "Booster_Touchdown", "Booster_Preflight", "Booster_Time_Limit",
        "Booster_Power_Loss",
    ];
    NAMES.get(code as usize).copied().unwrap_or("unknown")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_the_sensor_columns() {
        let csv = "time_us,time_s,accel_z_mps2,gyro_roll_dps,gyro_pitch_dps,gyro_yaw_dps,baro_alt_m,baro_pressure_mbar,\
baro_temp_c,gps_east_m,gps_north_m,gps_alt_asl_m,off_vert_deg,true_alt_m,true_vert_vel_mps,true_vert_accel_mps2,mach,openrocket_event\n\
1000,0.001,9.8,1.0,2.0,3.0,0.1,1013.3,15,0,0,0,0.5,0,0,0,0.006,\n";
        let s = parse_sensors(csv).unwrap();
        assert_eq!(s.len(), 1);
        assert_eq!(s[0].time_us, 1000);
        assert_eq!(s[0].gyro_dps, [2.0, 3.0, 1.0]);
        assert_eq!(s[0].off_vert_deg, 0.5);
    }

    #[test]
    fn harness_settings() {
        let s = settings_for(&Options { profile: '2', ..Default::default() });
        assert_eq!(s.alt_threshold_m, 121);
        assert_eq!(s.max_angle_tenths, 200);
        assert!(matches!(s.flight_profile, FlightProfile::TwoStage { .. }));
        let c = loop_config_for(&Options::default());
        assert_eq!(c.accel.imu.counts_per_g, 2048);
    }
}
