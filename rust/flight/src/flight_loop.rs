//! The flight computer's main loop, `loop()` in HPR_Rocket_Flight_PC_V4_7_2.ino (:1044-1495),
//! without the hardware.
//!
//! Each call to [`FlightComputer::tick`] is one pass of `loop()`: it takes the sensor samples
//! that arrived this pass ([`SensorFrame`]) and returns what the hardware layer must do
//! ([`TickReport`]): pyro pins, beeper pin, a radio packet to send, an SD row to write,
//! EEPROM writes and GPS commands. Nothing here touches a bus or a pin, so the same code runs
//! on the Teensy and in the host simulator.
//!
//! Order inside one tick follows the C++:
//! samples → continuity → barometer → magnetic shutdown → liftoff → flight clock →
//! high-G filter → accelNow → integration → rotation → checkEvents → battery → SD row →
//! end-of-flight → telemetry → beeper → GPS
//!
//! Not ported: canards / return-to-base, bench-test serial output, the GPS NMEA echo.

use crate::acceleration::{AccelConfig, AccelerationState};
use crate::baro_samp::{pressure_to_altitude, BaroFlags, BarometerState};
use crate::beeper::Beeper;
use crate::continuity::Continuity;
use crate::event_logic::{post_flight_code, Flight, Phase, TickOutput};
use crate::flight_clock::FlightClock;
use crate::rotations::RotationState;
use crate::sd_log::{BaroRow, GnssRow, LogRow};
use crate::settings::{RadioEvent, SensorInputs, Settings, N};
use crate::telemetry::{GpsData, Telemetry, TelemetryInput};

/// Radio build intervals (`pktInterval`, declarations.h:465-468).
pub const PKT_INTERVAL_PRE_LIFTOFF_US: u32 = 1_000_000;
pub const PKT_INTERVAL_INFLIGHT_SAMPLE_US: u32 = 200_000 / 4;
pub const PKT_INTERVAL_POST_FLIGHT_US: u32 = 10_000_000;
/// Battery read period in flight time (`voltRate`).
pub const VOLT_RATE_US: u32 = 33_333;
/// GPS is put in power-save this long after touchdown.
pub const GPS_POWER_SAVE_DELAY_US: u32 = 5_000_000;
/// No GPS fix for this long clears `gnss.fix` (before post-flight).
pub const GPS_FIX_TIMEOUT_US: u32 = 2_000_000;

/// Fixed hardware and user settings the loop needs beyond [`Settings`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LoopConfig {
    pub accel: AccelConfig,
    /// degrees per second per gyro count (`gyro.gainZ`)
    pub gyro_gain: f64,
    /// hPa, until the GPS corrects it
    pub sea_level_hpa: f32,
    /// 'P' (default) or 'M' (Marsa) continuity beeps
    pub report_style: char,
    pub mag_switch_enable: bool,
    /// magnetometer counts that trigger a shutdown (`magTrigger`)
    pub mag_trigger: i32,
    /// `settings.inflightRecover`: 0 off, else save base altitude / last event to EEPROM
    pub inflight_recover: u8,
    /// 1.0 metric, 3.2808 imperial: units for the post-flight beeps
    pub unit_convert: f32,
    /// volts per ADC count before the 3.3 x 3.2 divider (`adcConvert`)
    pub adc_convert: f32,
}

impl Default for LoopConfig {
    fn default() -> Self {
        LoopConfig {
            accel: AccelConfig::teensy_default(),
            gyro_gain: drivers::lsm6dsox::GYRO_SCALE as f64,
            sea_level_hpa: 1013.25,
            report_style: 'P',
            mag_switch_enable: false,
            mag_trigger: 3000,
            inflight_recover: 0,
            unit_convert: 3.2808,
            adc_convert: 1.0 / 4096.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct BaroReading {
    pub pressure_hpa: f32,
    pub temp_c: Option<f32>,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct GpsFix {
    pub lat: f32,
    pub lon: f32,
    /// above sea level
    pub alt_m: f32,
    pub sats: u8,
}

/// Samples that arrived during this pass. `None` = no new sample (the last value is kept).
/// Vectors are oriented raw counts.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SensorFrame {
    /// loop clock (`micros()`)
    pub now_us: u32,
    pub accel: Option<[i16; 3]>,
    pub gyro: Option<[i16; 3]>,
    pub high_g: Option<[i16; 3]>,
    pub mag: Option<[i16; 3]>,
    pub baro: Option<BaroReading>,
    /// continuity pin readings, pyro1..pyro4
    pub continuity: [bool; N],
    /// current battery ADC reading (sampled by the loop when due)
    pub battery_adc: u16,
    pub gps: Option<GpsFix>,
    /// Simulation only: use this off-vertical angle (tenths of a degree) instead of
    /// integrating the gyro, like the C++ harness does with OpenRocket's tilt.
    pub off_vert_override: Option<i64>,
}

/// A built radio packet (largest is the 62-byte in-flight packet).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Packet {
    pub bytes: [u8; 64],
    pub len: usize,
}

impl Packet {
    fn from(slice: &[u8]) -> Self {
        let mut bytes = [0; 64];
        bytes[..slice.len()].copy_from_slice(slice);
        Packet { bytes, len: slice.len() }
    }
    pub fn as_slice(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
}

/// EEPROM writes requested this pass (the storage layer does the writing).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct EepromWrites {
    /// for in-flight recovery: pad altitude and last radio event, at liftoff
    pub base_alt_m: Option<f32>,
    pub last_event: Option<u8>,
    /// max altitude digits (`maxAltDigits`), after the flight
    pub max_alt_digits: Option<[u8; 6]>,
    pub increment_flight_count: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GpsCommand {
    /// stable fix: send the flight configuration (`GNSSconfig`)
    ConfigureFlight,
    /// 5 s after touchdown (`GNSSpowerSave`)
    PowerSave,
}

/// Values captured when the flight ends (SD footer, final telemetry).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct FlightSummary {
    pub max_baro_alt_m: f32,
    pub max_velocity_mps: f32,
    pub max_accel_mps2: f32,
    pub max_gps_alt_m: f32,
    pub baro_base_alt_m: f32,
    pub flight_time_us: u32,
    pub post_flight_code: u8,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct TickReport {
    /// fire pin state, pyro1..pyro4
    pub pyros: [bool; N],
    pub beep: bool,
    /// event raised this pass, if any
    pub event: Option<RadioEvent>,
    /// current `radio.event` code
    pub radio_event: u8,
    pub telemetry: Option<Packet>,
    /// retune the radio before sending (FHSS)
    pub hop_channel: Option<u8>,
    /// FHSS sync packet to send on the hail channel
    pub sync_packet: Option<[u8; 10]>,
    pub log_row: Option<LogRow>,
    /// flush the SD card (false-liftoff reset, 3 s after apogee / main)
    pub sd_sync: bool,
    pub eeprom: EepromWrites,
    pub gps_command: Option<GpsCommand>,
    /// set on the pass the flight ends: close the SD file with these values
    pub flight_end: Option<FlightSummary>,
    /// liftoff was detected this pass
    pub liftoff: bool,
    /// a false liftoff was detected and everything reset to the pad
    pub reset: bool,
    /// magnetic-switch shutdown: hold the beeper on and stop
    pub shutdown: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct GnssState {
    pub fix: bool,
    pub fix_count: u16,
    pub time_last_fix_us: u32,
    /// altitude above the pad
    pub alt_m: f32,
    pub max_alt_m: f32,
    pub lat: f32,
    pub lon: f32,
    pub sats: u8,
    pub vel_mps: f32,
    /// pad GPS altitude (5-sample average)
    pub base_alt_m: f32,
    pub liftoff_lat: f32,
    pub liftoff_lon: f32,
    pub touchdown_lat: f32,
    pub touchdown_lon: f32,
    pub touchdown_alt_m: f32,
    config_flight: bool,
    config_power_save: bool,
    alt_buff: [f32; 5],
    time_buff: [u32; 5],
    alt_posn: usize,
    avg_alt: [f32; 5],
    alt_sum: f32,
    buffer_posn: usize,
    buffer_full: bool,
    pressure_avg5: [f32; 5],
    pressure_sum: f32,
    pressure_posn: usize,
}

/// Everything `loop()` keeps between passes.
pub struct FlightComputer {
    pub settings: Settings,
    pub config: LoopConfig,
    pub flight: Flight,
    pub clock: FlightClock,
    pub baro: BarometerState,
    pub accel: AccelerationState,
    pub rotation: RotationState,
    pub continuity: Continuity,
    pub beeper: Beeper,
    pub telemetry: Option<Telemetry>,
    pub gnss: GnssState,
    pub sea_level_hpa: f32,
    /// last samples (C++ keeps `accel.z` etc. between reads)
    pub accel_raw: [i16; 3],
    pub gyro_raw: [i16; 3],
    pub high_g_raw: [i16; 3],
    pub mag_raw: [i16; 3],
    pub pressure_hpa: f32,
    pub temp_c: f32,
    pub voltage: f32,
    /// current `radio.event`
    pub radio_event: u8,
    pub post_flight_code: u8,
    /// `pyroFire`: set at the first firing, never cleared (forces a battery read every pass)
    pub pyro_fired: bool,
    last_volt_us: u32,
    next_build_us: u32,
    build_interval_us: u32,
    flight_end_us: Option<u32>,
    shutdown: bool,
    finished: bool,
}

impl FlightComputer {
    /// After `setup()`: `settings` from Settings.txt, `continuity` from the first check.
    /// `telemetry` is `None` when the radio is off (`TXenable`).
    pub fn new(settings: Settings, config: LoopConfig, telemetry: Option<Telemetry>, now_us: u32) -> Self {
        let mut s = settings;
        // `g` and `gTrigger` come from the accelerometer scale (main .ino:377-383)
        s.counts_per_g = config.accel.imu.counts_per_g;
        s.g_trigger_counts = (2.5 * s.counts_per_g as f32) as i16;
        FlightComputer {
            settings: s,
            config,
            flight: Flight::new(s),
            clock: FlightClock::new(),
            baro: BarometerState::new(),
            accel: AccelerationState::new(&config.accel),
            rotation: RotationState::new(&s),
            continuity: Continuity::default(),
            beeper: Beeper::new(1),
            telemetry,
            gnss: GnssState::default(),
            sea_level_hpa: config.sea_level_hpa,
            accel_raw: [0; 3],
            gyro_raw: [0; 3],
            high_g_raw: [0; 3],
            mag_raw: [0; 3],
            pressure_hpa: 0.0,
            temp_c: 0.0,
            voltage: 0.0,
            radio_event: RadioEvent::Preflight as u8,
            post_flight_code: 0,
            pyro_fired: false,
            last_volt_us: 0,
            next_build_us: now_us,
            build_interval_us: PKT_INTERVAL_PRE_LIFTOFF_US,
            flight_end_us: None,
            shutdown: false,
            finished: false,
        }
    }

    /// Run the pre-flight continuity check once and start the beeper on its code
    /// (end of `setup()`).
    pub fn preflight_check(&mut self, continuity: [bool; N]) {
        self.check_continuity(continuity);
        self.beeper = Beeper::new(self.continuity.beep_code);
    }

    pub fn phase(&self) -> Phase {
        self.flight.flight_phase
    }

    fn check_continuity(&mut self, status: [bool; N]) {
        let liftoff = self.clock.running();
        let fx = self.continuity.check(status, &mut self.settings, self.config.report_style, liftoff);
        if fx.downgraded_to_single && self.flight.flight_phase == Phase::Pad {
            self.flight = Flight::new(self.settings);
        }
        if fx.post_flight_code_1 {
            self.post_flight_code = 1;
        }
    }

    /// One pass of `loop()`.
    pub fn tick(&mut self, frame: &SensorFrame) -> TickReport {
        let now = frame.now_us;
        let mut report = TickReport { radio_event: self.radio_event, ..Default::default() };
        if self.shutdown {
            report.shutdown = true;
            report.beep = true;
            return report;
        }

        // ---- samples ----
        if let Some(a) = frame.accel {
            self.accel_raw = a;
        }
        if let Some(g) = frame.gyro {
            self.gyro_raw = g;
        }
        if let Some(h) = frame.high_g {
            self.high_g_raw = h;
        }
        if let Some(m) = frame.mag {
            self.mag_raw = m;
        }

        // ---- continuity ----
        self.check_continuity(frame.continuity);

        // ---- barometer ----
        let new_baro = frame.baro.is_some();
        if let Some(b) = frame.baro {
            self.pressure_hpa = b.pressure_hpa;
            if let Some(t) = b.temp_c {
                self.temp_c = t;
            }
            let raw_alt = pressure_to_altitude(b.pressure_hpa, self.sea_level_hpa);
            let flags = BaroFlags {
                on_ground: self.flight.on_ground(),
                apogee: self.flight.apogee(),
                main_deployed: self.flight.main_deployed(),
            };
            self.baro.process_sample(raw_alt, now, flags);
            if self.flight.apogee_fired() || self.settings.test_mode {
                self.accel.snap_to_baro(&self.baro);
            }
        }

        // ---- magnetic-switch shutdown ----
        if self.flight.flight_phase == Phase::Pad && self.config.mag_switch_enable {
            let t = self.config.mag_trigger;
            if self.mag_raw.iter().any(|m| (*m as i32).abs() > t) {
                self.shutdown = true;
                report.shutdown = true;
                report.beep = true;
                return report;
            }
        }

        // ---- liftoff ----
        if self.flight.flight_phase == Phase::Pad && self.accel_raw[2] > self.settings.g_trigger_counts {
            self.on_liftoff(now, &mut report);
        }

        if self.clock.running() {
            self.flight_tick(frame, new_baro, &mut report);
        }

        // ---- telemetry ----
        if self.telemetry.is_some() && now.wrapping_sub(self.next_build_us) as i32 >= 0 {
            self.next_build_us = now.wrapping_add(self.build_interval_us);
            self.build_packet(&mut report);
        }

        // ---- beeper ----
        let pre_liftoff = self.flight.flight_phase == Phase::Pad;
        report.beep = self.beeper.tick(now, pre_liftoff, self.config.report_style, &self.continuity);

        // ---- GPS ----
        self.gps_tick(frame, &mut report);

        report.pyros = self.pyro_pins();
        report.radio_event = self.radio_event;
        report
    }

    fn pyro_pins(&self) -> [bool; N] {
        if self.finished {
            return [false; N];
        }
        let mut pins = [false; N];
        for (pin, (on, _)) in pins.iter_mut().zip(self.flight.pyro_n) {
            *pin = on;
        }
        pins
    }

    fn on_liftoff(&mut self, now: u32, report: &mut TickReport) {
        self.clock.start(now);
        report.liftoff = true;
        // radio: restart the build timer at the in-flight rate and build right away
        self.build_interval_us = PKT_INTERVAL_INFLIGHT_SAMPLE_US;
        self.next_build_us = now;
        self.gnss.max_alt_m = 0.0;
        if self.continuity.any_connected() || self.settings.test_mode {
            self.beeper.live_pyro_alarm = true;
        }
        if self.config.inflight_recover != 0 {
            report.eeprom.base_alt_m = Some(self.baro.base_alt);
            report.eeprom.last_event = Some(RadioEvent::Liftoff as u8);
        }
    }

    fn flight_tick(&mut self, frame: &SensorFrame, new_baro: bool, report: &mut TickReport) {
        let dt = self.clock.advance(frame.now_us).unwrap_or(0);
        let ft = self.clock.flight_time_us;

        if frame.high_g.is_some() {
            self.accel.high_g.push(self.high_g_raw[2]);
        }
        let accel_now = AccelerationState::compute_accel_now(&self.config.accel, self.accel_raw[2], self.high_g_raw[2]);
        self.accel.accel_now = accel_now;
        if !self.flight.apogee_fired() {
            self.accel.integrate(accel_now, dt, &self.baro, new_baro, self.settings.alt_threshold_m, self.settings.test_mode);
        }

        // rotation
        match frame.off_vert_override {
            Some(off_vert) => self.rotation.apply_off_vert(off_vert),
            None => {
                let g = self.gyro_raw;
                self.rotation.accumulate([g[0] as i32, g[1] as i32, g[2] as i32], dt);
                self.rotation.update(ft, self.config.gyro_gain);
            }
        }

        let inputs = SensorInputs {
            flight_time_us: ft,
            accel_z: self.accel_raw[2],
            accel_now: self.accel.accel_now,
            accel_vel: self.accel.accel_vel,
            accel_alt: self.accel.accel_alt,
            fusion_vel: self.accel.fusion_vel,
            baro_alt: self.baro.alt,
            baro_vel: self.baro.vel,
            baro_base_alt: self.baro.base_alt,
            baro_touchdown: self.baro.touchdown_count,
            alt_ok: self.accel.alt_ok,
            rotn_ok: self.rotation.rotn_ok,
        };
        let out: TickOutput = self.flight.check_events(&inputs);
        if let Some(event) = out.event {
            self.radio_event = event as u8;
            report.event = Some(event);
            if let Some(code) = post_flight_code(event) {
                self.post_flight_code = code;
            }
        }
        report.sd_sync |= out.sync_sd;
        if out.pyros.iter().any(|p| *p) {
            self.pyro_fired = true;
        }

        if out.reset {
            // false liftoff: back to the pad (Event_Logic.ino:43-62)
            self.clock.reset();
            self.accel.reset_false_liftoff();
            self.rotation.clear_accumulator();
            self.beeper.live_pyro_alarm = false;
            self.build_interval_us = PKT_INTERVAL_PRE_LIFTOFF_US;
            self.next_build_us = frame.now_us.wrapping_add(PKT_INTERVAL_PRE_LIFTOFF_US);
            report.reset = true;
            report.sd_sync = true;
            return;
        }

        // battery
        let mut wrote_volt = false;
        if ft.wrapping_sub(self.last_volt_us) > VOLT_RATE_US || self.pyro_fired {
            self.voltage = frame.battery_adc as f32 * 3.3 * 3.2 * self.config.adc_convert;
            self.last_volt_us = ft;
            wrote_volt = true;
        }

        // SD row when anything new arrived
        let any_new = frame.accel.is_some() || frame.gyro.is_some() || frame.high_g.is_some()
            || frame.mag.is_some() || new_baro || frame.gps.is_some() || wrote_volt;
        if any_new {
            report.log_row = Some(self.log_row(frame, new_baro, wrote_volt));
        }

        // end of flight
        if matches!(self.flight.flight_phase, Phase::Landed | Phase::TimedOut) {
            self.end_flight(frame.now_us, report);
        }
    }

    fn end_flight(&mut self, now: u32, report: &mut TickReport) {
        self.clock.stop();
        self.finished = true;
        self.flight_end_us = Some(now);
        // radioTimer.begin(postFlight): the first post-flight packet is one interval later
        self.build_interval_us = PKT_INTERVAL_POST_FLIGHT_US;
        self.next_build_us = now.wrapping_add(PKT_INTERVAL_POST_FLIGHT_US);
        let uc = self.config.unit_convert;
        self.beeper.start_post_flight((self.baro.max_alt * uc) as u32, (self.accel.max_velocity * uc) as u32);
        if !self.settings.test_mode {
            report.eeprom.max_alt_digits = Some(self.beeper.max_alt_digits);
            report.eeprom.increment_flight_count = true;
        }
        report.flight_end = Some(self.summary());
    }

    pub fn summary(&self) -> FlightSummary {
        FlightSummary {
            max_baro_alt_m: self.baro.max_alt,
            max_velocity_mps: self.accel.max_velocity,
            max_accel_mps2: self.accel.max_accel,
            max_gps_alt_m: self.gnss.max_alt_m,
            baro_base_alt_m: self.baro.base_alt,
            flight_time_us: self.clock.flight_time_us,
            post_flight_code: self.post_flight_code,
        }
    }

    fn log_row(&self, frame: &SensorFrame, new_baro: bool, wrote_volt: bool) -> LogRow {
        let o = self.rotation.orientation;
        let pins = self.pyro_pins();
        LogRow {
            time_us: self.clock.flight_time_us,
            accel: self.accel_raw,
            gyro: self.gyro_raw,
            high_g: self.high_g_raw,
            debug: None,
            high_g_smooth: self.accel.high_g.smooth,
            roll_z: o.roll_z_deg as i32,
            yaw_y: o.yaw_y as i32,
            pitch_x: o.pitch_x as i32,
            off_vert: o.off_vert as i32,
            accel_vel: self.accel.accel_vel,
            accel_alt: self.accel.accel_alt,
            fusion_vel: self.accel.fusion_vel,
            fusion_alt: self.accel.fusion_alt,
            events: self.flight.event_flags(),
            radio_event: self.radio_event,
            pyro_cont: self.continuity.status,
            pyro_fire: pins,
            fire_pin: pins.iter().position(|p| *p).map_or(0, |i| i as u8 + 1),
            baro: new_baro.then_some(BaroRow {
                alt_m: self.baro.alt,
                smooth_alt_m: self.baro.smooth_alt,
                vel_mps: self.baro.vel,
                pressure_hpa: self.pressure_hpa,
            }),
            temp_c: frame.baro.and_then(|b| b.temp_c),
            batt_v: wrote_volt.then_some(self.voltage),
            mag: frame.mag,
            gnss: frame.gps.map(|g| GnssRow {
                lat_deg: g.lat,
                lon_deg: g.lon,
                speed_mph: 0.0,
                alt_m: g.alt_m,
                course_deg: 0.0,
                satellites: g.sats,
            }),
            packet_num: None,
        }
    }

    /// `radio.vel` / `radio.alt`: fusion values until apogee fires, barometric after.
    fn radio_vel_alt(&self) -> (f32, f32) {
        if self.clock.running() && !self.flight.apogee_fired() {
            (self.accel.fusion_vel, self.accel.fusion_alt)
        } else {
            (self.baro.vel, self.baro.smooth_alt)
        }
    }

    fn build_packet(&mut self, report: &mut TickReport) {
        let (vel, alt) = self.radio_vel_alt();
        let o = self.rotation.orientation;
        let input = TelemetryInput {
            event: self.radio_event,
            cont_code: self.continuity.report_code,
            base_alt_m: self.baro.base_alt,
            vel_mps: vel,
            alt_m: alt,
            roll_deg: o.roll_z_deg as i32,
            off_vert_tenths: o.off_vert as i32,
            accel_mps2: self.accel.accel_now,
            max_alt_m: self.baro.max_alt,
            max_vel_mps: self.accel.max_velocity,
            max_accel_mps2: self.accel.max_accel,
            max_gps_alt_m: self.gnss.max_alt_m,
            gps: GpsData {
                fix: self.gnss.fix as u8,
                lat: self.gnss.lat,
                lon: self.gnss.lon,
                alt_m: self.gnss.alt_m,
                sats: self.gnss.sats,
            },
        };
        let phase = self.flight.flight_phase;
        let Some(tel) = self.telemetry.as_mut() else { return };
        let step = tel.build(phase, &input);
        report.hop_channel = step.hop_channel;
        report.telemetry = step.packet.map(Packet::from);
        let sync_due = step.sync_due;
        if sync_due {
            report.sync_packet = tel.sync_packet();
        }
        if report.telemetry.is_some() {
            if let Some(row) = report.log_row.as_mut() {
                row.packet_num = Some(tel.packet_num());
            }
        }
    }

    fn gps_tick(&mut self, frame: &SensorFrame, report: &mut TickReport) {
        let now = frame.now_us;
        let landed = matches!(self.flight.flight_phase, Phase::Landed | Phase::TimedOut);
        if !self.gnss.config_power_save && landed {
            if let Some(end) = self.flight_end_us {
                if now.wrapping_sub(end) > GPS_POWER_SAVE_DELAY_US {
                    self.gnss.config_power_save = true;
                    report.gps_command = Some(GpsCommand::PowerSave);
                }
            }
        }
        if now.wrapping_sub(self.gnss.time_last_fix_us) > GPS_FIX_TIMEOUT_US && !landed {
            self.gnss.fix = false;
        }
        let Some(fix) = frame.gps else { return };
        let g = &mut self.gnss;
        g.time_last_fix_us = now;
        g.fix_count = g.fix_count.saturating_add(1);
        g.fix = true;
        g.sats = fix.sats;
        g.alt_m = fix.alt_m - self.baro.base_alt;
        let radio_gps_alt = g.alt_m as i16 as f32;
        if radio_gps_alt > g.max_alt_m {
            g.max_alt_m = radio_gps_alt;
        }
        g.lat = fix.lat;
        g.lon = fix.lon;
        if !g.config_flight && g.fix_count > 40 {
            report.gps_command.get_or_insert(GpsCommand::ConfigureFlight);
            g.fix = false;
            g.config_flight = true;
        }
        // descent velocity over the last 5 fixes
        g.alt_posn = (g.alt_posn + 1) % g.alt_buff.len();
        let dt_s = now.wrapping_sub(g.time_buff[g.alt_posn]) as f32 * 0.000001;
        g.vel_mps = (fix.alt_m - g.alt_buff[g.alt_posn]) / dt_s;
        g.alt_buff[g.alt_posn] = fix.alt_m;
        g.time_buff[g.alt_posn] = now;
        if self.flight.apogee_fired() {
            self.accel.fusion_vel = (0.9 * g.vel_mps as f64 + 0.1 * self.baro.vel as f64) as f32;
        }
        if self.flight.flight_phase == Phase::Pad {
            if fix.alt_m != 0.0 {
                // pad GPS altitude and pressure, 5-sample averages, then correct sea-level pressure
                g.buffer_posn += 1;
                if g.buffer_posn >= g.avg_alt.len() {
                    g.buffer_posn = 0;
                    g.buffer_full = true;
                }
                g.alt_sum = g.alt_sum + fix.alt_m - g.avg_alt[g.buffer_posn];
                g.avg_alt[g.buffer_posn] = fix.alt_m;
                g.base_alt_m = g.alt_sum / g.avg_alt.len() as f32;
                g.pressure_posn = (g.pressure_posn + 1) % g.pressure_avg5.len();
                g.pressure_sum = g.pressure_sum + self.pressure_hpa - g.pressure_avg5[g.pressure_posn];
                g.pressure_avg5[g.pressure_posn] = self.pressure_hpa;
                let pressure_avg = g.pressure_sum / g.pressure_avg5.len() as f32;
                if g.buffer_full {
                    self.sea_level_hpa = pressure_avg / libm::powf((44330.0 - g.base_alt_m) / 44330.0, 5.254861);
                }
            }
            g.liftoff_lat = fix.lat;
            g.liftoff_lon = fix.lon;
        }
        // last known position. The C++ condition (`mainDeploy || !touchdown || !timeOut`) is always
        // true, so this always updates; kept that way.
        g.touchdown_lat = fix.lat;
        g.touchdown_lon = fix.lon;
        g.touchdown_alt_m = fix.alt_m;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::acceleration::{AccelConfig, AccelScale};
    use crate::settings::{FlightProfile, PyroRole};

    const G: i16 = 2048;
    const CONT: [bool; 4] = [false, false, true, true];

    fn config() -> LoopConfig {
        LoopConfig {
            accel: AccelConfig { imu: AccelScale::from_g_per_count(1.0 / 2048.0), adc_max: 32112, high_g: None },
            ..LoopConfig::default()
        }
    }

    fn computer(settings: Settings, config: LoopConfig) -> FlightComputer {
        let tel = Telemetry::new(*b"KK4ABC", "Test", false, 433.0).unwrap();
        let mut fc = FlightComputer::new(settings, config, Some(tel), 0);
        fc.preflight_check(CONT);
        fc
    }

    fn frame(now_us: u32, accel_z: i16) -> SensorFrame {
        SensorFrame {
            now_us,
            accel: Some([0, 0, accel_z]),
            gyro: Some([0; 3]),
            baro: Some(BaroReading { pressure_hpa: 1013.25, temp_c: Some(20.0) }),
            continuity: CONT,
            battery_adc: 1000,
            off_vert_override: Some(0),
            ..Default::default()
        }
    }

    /// Tick every 1 ms from `from` for `ms` with a fixed accelerometer reading.
    fn run(fc: &mut FlightComputer, from: u32, ms: u32, accel_z: i16) -> Vec<TickReport> {
        (0..ms).map(|i| fc.tick(&frame(from + i * 1000, accel_z))).collect()
    }

    fn packets(reports: &[TickReport]) -> Vec<usize> {
        reports.iter().filter_map(|r| r.telemetry.map(|p| p.len)).collect()
    }

    #[test]
    fn preflight_packet_every_second() {
        let mut fc = computer(Settings::default(), config());
        let r = run(&mut fc, 0, 3_500, G);
        assert_eq!(packets(&r), vec![42, 42, 42, 42]); // t = 0, 1, 2, 3 s
        assert_eq!(fc.phase(), Phase::Pad);
        assert!(r.iter().all(|r| r.log_row.is_none()), "no SD rows on the pad");
    }

    #[test]
    fn liftoff_switches_to_inflight_packets_and_arms_alarm() {
        let mut fc = computer(Settings::default(), LoopConfig { inflight_recover: 1, ..config() });
        run(&mut fc, 0, 100, G);
        let r = run(&mut fc, 100_000, 1_000, 3 * G);
        assert!(r[0].liftoff);
        assert_eq!(r[0].event, Some(RadioEvent::Liftoff));
        assert_eq!(r[0].eeprom.last_event, Some(RadioEvent::Liftoff as u8));
        assert!(r[0].eeprom.base_alt_m.is_some());
        assert!(fc.beeper.live_pyro_alarm, "live pyros at liftoff");
        // 4 samples 50 ms apart per 62-byte packet: first at 150 ms, then every 200 ms
        assert_eq!(packets(&r), vec![62; 5]);
        assert!(r.iter().all(|r| r.log_row.is_some()), "an SD row every pass in flight");
        assert!((fc.accel.accel_vel - 2.0 * 9.80665 * 0.999).abs() < 0.05, "{}", fc.accel.accel_vel);
    }

    #[test]
    fn false_liftoff_resets_to_pad() {
        let mut fc = computer(Settings::default(), config());
        run(&mut fc, 0, 100, G);
        run(&mut fc, 100_000, 100, 3 * G); // 0.1 s of "thrust" (a bump)
        let r = run(&mut fc, 200_000, 400, G); // back to 1 g, past the 0.25 s rail time
        let reset = r.iter().position(|r| r.reset).expect("reset");
        assert_eq!(r[reset].event, Some(RadioEvent::Preflight));
        assert!(r[reset].sd_sync);
        assert_eq!(fc.phase(), Phase::Pad);
        assert!(!fc.clock.running());
        assert_eq!(fc.accel.accel_vel, 0.0);
        assert!(!fc.beeper.live_pyro_alarm);
        // telemetry back to the 1 s pre-flight rate
        let r = run(&mut fc, 600_000, 2_100, G);
        assert_eq!(packets(&r), vec![42, 42]);
    }

    #[test]
    fn timeout_ends_flight() {
        let settings = Settings { rcd_time_us: 2_000_000, ..Settings::default() };
        let mut fc = computer(settings, config());
        run(&mut fc, 0, 100, G);
        let r = run(&mut fc, 100_000, 2_100, 3 * G); // boosts "forever" until the recovery timer
        let end = r.iter().position(|r| r.flight_end.is_some()).expect("flight end");
        assert_eq!(r[end].event, Some(RadioEvent::TimeLimit));
        assert_eq!(r[end].eeprom.max_alt_digits, Some(fc.beeper.max_alt_digits));
        assert!(r[end].eeprom.increment_flight_count);
        let s = r[end].flight_end.unwrap();
        assert!(s.max_velocity_mps > 30.0);
        assert!(fc.beeper.post_flight);
        assert!(!fc.beeper.live_pyro_alarm);
        assert!(!fc.clock.running());
        // post-flight: 26-byte packet every 10 s starting 10 s after landing, pyros off
        let r = run(&mut fc, 2_200_000, 21_000, G);
        assert_eq!(packets(&r), vec![26, 26]);
        assert!(r.iter().all(|r| r.pyros == [false; 4]));
        assert!(r.iter().any(|r| r.beep), "post-flight beeps");
    }

    #[test]
    fn test_mode_skips_eeprom_at_flight_end() {
        let settings = Settings { rcd_time_us: 2_000_000, ..Settings::default() }.with_test_mode();
        let mut fc = computer(settings, config());
        run(&mut fc, 0, 100, G);
        let r = run(&mut fc, 100_000, 16_000, 3 * G);
        let end = r.iter().find(|r| r.flight_end.is_some()).expect("flight end");
        assert_eq!(end.eeprom.max_alt_digits, None);
        assert!(!end.eeprom.increment_flight_count);
    }

    #[test]
    fn battery_read_every_33ms_in_flight() {
        let mut fc = computer(Settings::default(), config());
        run(&mut fc, 0, 10, G);
        let r = run(&mut fc, 10_000, 200, 3 * G);
        let reads = r.iter().filter(|r| r.log_row.map_or(false, |l| l.batt_v.is_some())).count();
        assert_eq!(reads, 5, "every > 33.3 ms over 200 ms");
        let expected = 1000.0 * 3.3 * 3.2 / 4096.0;
        assert!((fc.voltage - expected).abs() < 1e-4);
    }

    #[test]
    fn magnetic_switch_shutdown_on_pad() {
        let mut fc = computer(Settings::default(), LoopConfig { mag_switch_enable: true, ..config() });
        let mut f = frame(0, G);
        f.mag = Some([0, 0, 4000]);
        let r = fc.tick(&f);
        assert!(r.shutdown && r.beep);
        // stays shut down, ignores liftoff
        let r = fc.tick(&frame(1000, 3 * G));
        assert!(r.shutdown && !r.liftoff);
        assert_eq!(fc.phase(), Phase::Pad);
    }

    #[test]
    fn two_stage_without_upper_charges_flies_single() {
        let settings = Settings {
            flight_profile: FlightProfile::TwoStage { booster_separation_delay_us: 500_000, sustainer_fire_delay_us: 500_000 },
            pyro_roles: [PyroRole::BoosterSeparation, PyroRole::SustainerIgnition, PyroRole::Apogee, PyroRole::Main],
            ..Settings::default()
        };
        let fc = computer(settings, config()); // continuity only on pyro3/pyro4
        assert_eq!(fc.settings.flight_profile, FlightProfile::Single);
        assert_eq!(fc.flight.settings.flight_profile, FlightProfile::Single);
        assert_eq!(fc.settings.pyro_roles[0], PyroRole::None);
        assert_eq!(fc.post_flight_code, 1);
    }

    #[test]
    fn gps_fixes_update_altitude_and_configure_after_40() {
        let mut fc = computer(Settings::default(), config());
        let mut cmds = Vec::new();
        for i in 0..45u32 {
            let mut f = frame(i * 100_000, G);
            f.gps = Some(GpsFix { lat: 37.0, lon: -80.0, alt_m: 600.0, sats: 9 });
            if let Some(c) = fc.tick(&f).gps_command {
                cmds.push((i, c));
            }
        }
        assert_eq!(cmds, vec![(40, GpsCommand::ConfigureFlight)]);
        assert_eq!(fc.gnss.sats, 9);
        assert!((fc.gnss.alt_m - (600.0 - fc.baro.base_alt)).abs() < 1e-3);
        assert!((fc.gnss.base_alt_m - 600.0).abs() < 1e-3);
        // pad pressure 1013.25 at a GPS altitude of 600 m: sea-level pressure corrected upward
        assert!(fc.sea_level_hpa > 1080.0, "{}", fc.sea_level_hpa);
        assert_eq!(fc.gnss.liftoff_lat, 37.0);
    }

    #[test]
    fn gps_power_save_5s_after_landing() {
        let settings = Settings { rcd_time_us: 1_000_000, ..Settings::default() };
        let mut fc = computer(settings, config());
        run(&mut fc, 0, 10, G);
        let r = run(&mut fc, 10_000, 1_100, 3 * G);
        assert!(r.iter().any(|r| r.flight_end.is_some()));
        let r = run(&mut fc, 1_110_000, 6_000, G);
        let saves: Vec<_> = r.iter().filter(|r| r.gps_command == Some(GpsCommand::PowerSave)).collect();
        assert_eq!(saves.len(), 1);
    }
}
