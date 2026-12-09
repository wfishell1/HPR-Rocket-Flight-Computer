//! Replay through the real drivers on a board made of fake chips (`fake_chips` crate).
//!
//! [`crate::replay`] hands the flight computer finished sensor values. This replay instead
//! puts each OpenRocket sample into the [`Physics`] the fake chips see, and runs the real
//! stack on top:
//!
//! ```text
//! sample -> Physics -> fake LSM6DSOX / MS5611 / LIS3MDL  (I2C), H3LIS331DL (SPI)
//!                      fake u-blox GPS                                 (UART)
//!        -> drivers -> flight::sensors -> hardware_loop::poll_frame -> FlightComputer::tick
//!        -> drivers::pyro::PyroChannel -> fake fire pins / e-matches  (GPIO)
//!        -> drivers::sx127x            -> fake LoRa radio             (SPI)
//!        -> flight::sd_log::SdLog      -> fake SD card                (Storage)
//! ```
//!
//! Each sensor is read at its driver's own rate (IMU 1660 Hz, MS5611 every 9.09 ms with a
//! temperature conversion every eleventh, high-G 1 kHz, magnetometer 40 Hz, GPS 1 Hz until
//! the loop sends the flight configuration, then 10 Hz), limited by the CSV sample rate.
//! Continuity comes from the pyro driver each pass; pyro events come from the fire pins.

use crate::{loop_config_for, off_vert_override, settings_for, Options, Recorder, Replay, Sample, BOOT_US};
use core::cell::RefCell;
use drivers::bus::{I2cBus, SpiBus, SpiMasks};
use drivers::h3lis331dl::H3lis331dlDriver;
use drivers::lis3mdl::Lis3mdlDriver;
use drivers::lsm6dsox::Lsm6dsoxDriver;
use drivers::ms5611::Ms5611Driver;
use drivers::pyro::PyroChannel;
use drivers::sx127x::{self, Sx127xDriver};
use drivers::types::Raw3;
use drivers::ublox::UbloxDriver;
use fake_chips::pins::{igniter, ContinuityPin, FakeOutputPin, FirePin, Igniter, IgniterState, EMATCH_BURN_US};
use fake_chips::sd::FakeSdCard;
use fake_chips::sx127x::{RadioLogHandle, TxPacket};
use fake_chips::ublox::GpsLogHandle;
use fake_chips::{FakeGps, FakeI2c, FakeSpi, H3lis331dl, Lis3mdl, Lsm6dsox, Ms5611, Physics, SimDelay, Sx127x, World};
use flight::acceleration::AccelConfig;
use flight::flight_loop::{FlightComputer, GpsCommand, GpsFix, LoopConfig};
use flight::hardware_loop::{drive_pins, poll_frame};
use flight::sd_log::{flight_file_name, Footer, LogLayout, SdLog};
use flight::sensors::setup_sensors;
use flight::settings::{ProfileCode, PyroRole, SettingsFile};
use flight::telemetry::{channel_hz, Telemetry};

/// OpenRocket's default launch site.
pub const LAUNCH_LAT_DEG: f64 = 28.61;
pub const LAUNCH_LON_DEG: f64 = -80.6;
/// Earth's field at the pad (gauss), x north, y west, z up.
pub const EARTH_FIELD_GAUSS: [f64; 3] = [0.2, 0.0, -0.45];
/// From `Main Code/Settings.txt`.
pub const TX_FREQ_HZ: u32 = 433_250_000;
pub const TX_POWER_DBM: i8 = 13;
pub const ROCKET_NAME: &str = "Mach Shock";
pub const CALLSIGN: [u8; 6] = *b"NOCALL";

/// Rocket attitude for the magnetometer: tilt from vertical and roll angle (degrees).
#[derive(Debug, Clone, Copy, Default)]
pub struct Attitude {
    pub off_vert_deg: f64,
    pub roll_deg: f64,
}

/// Earth's field seen in the body frame: tilt about x, then roll about z.
pub fn body_field(att: Attitude) -> [f64; 3] {
    let (st, ct) = att.off_vert_deg.to_radians().sin_cos();
    let (sr, cr) = att.roll_deg.to_radians().sin_cos();
    let [x, y, z] = EARTH_FIELD_GAUSS;
    let (y1, z1) = (ct * y + st * z, -st * y + ct * z);
    [cr * x + sr * y1, -sr * x + cr * y1, z1]
}

/// The sensors a sample exposes the board to. Body axes as in [`crate::replay`]: z along the
/// rocket (accelerometer reads +1 g on the pad), gyro x = pitch, y = yaw, z = roll.
pub fn physics_for(s: &Sample, now_us: u32, att: Attitude) -> Physics {
    let lat = LAUNCH_LAT_DEG + s.gps_north_m / 111_320.0;
    let lon = LAUNCH_LON_DEG + s.gps_east_m / (111_320.0 * LAUNCH_LAT_DEG.to_radians().cos());
    Physics {
        now_us,
        accel_mps2: [0.0, 0.0, s.accel_mps2],
        gyro_dps: s.gyro_dps,
        pressure_mbar: s.pressure_mbar,
        temp_c: s.temp_c,
        mag_gauss: body_field(att),
        lat_deg: lat,
        lon_deg: lon,
        alt_asl_m: s.gps_alt_asl_m,
        gps_sats: 9,
        faults: s.faults,
    }
}

/// Loop config for the real board: the IMU and high-G scales come from the drivers (the
/// C++ harness replay instead uses 2048 counts/g and no high-G sensor).
pub fn board_loop_config(o: &Options) -> LoopConfig {
    LoopConfig { accel: AccelConfig::teensy_default(), ..loop_config_for(o) }
}

/// How the board is wired for a run.
#[derive(Debug, Clone, Copy)]
pub struct BoardOptions {
    /// e-match connected on each pyro channel; `None` = on every channel the profile uses
    pub ematch_connected: Option<[bool; 4]>,
    /// how long an e-match carries current before burning open; `None` = never
    pub ematch_burn_us: Option<u32>,
}

impl Default for BoardOptions {
    fn default() -> Self {
        BoardOptions { ematch_connected: None, ematch_burn_us: Some(EMATCH_BURN_US) }
    }
}

/// Everything the board did during a run.
pub struct DriverRun {
    pub replay: Replay,
    /// packets the radio transmitted
    pub radio: Vec<TxPacket>,
    /// telemetry packets the loop produced while the radio was still sending the last one
    pub radio_busy_skips: u32,
    /// GPS fixes the driver decoded
    pub gps_fixes: u32,
    /// GPS measurement period at the end (us): 100 ms flight config, 10 s power save
    pub gps_period_us: u32,
    /// UBX configuration messages acknowledged / rejected
    pub gps_acks: u32,
    pub gps_naks: u32,
    /// the SD card after the flight
    pub sd: FakeSdCard,
    /// name of the flight log on the card
    pub flight_file: String,
    /// each e-match at the end
    pub ematches: [IgniterState; 4],
}

impl DriverRun {
    /// The flight log as a card reader would see it.
    pub fn flight_log(&self) -> String {
        String::from_utf8_lossy(&self.sd.contents(&self.flight_file).unwrap_or_default()).into_owned()
    }
}

/// The flight computer's own settings file (for the SD footer).
pub fn settings_file() -> Result<SettingsFile, String> {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../Main Code/Settings.txt");
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {}", path, e))?;
    SettingsFile::parse(&text).map_err(|e| format!("Settings.txt: {:?}", e))
}

type Imu = Lsm6dsoxDriver<I2cBus<FakeI2c<Lsm6dsox>>>;
type Baro = Ms5611Driver<I2cBus<FakeI2c<Ms5611>>>;
type HighG = H3lis331dlDriver<SpiBus<FakeSpi<H3lis331dl>>>;

/// H3LIS331DL SPI address byte: bit 7 read, bit 6 auto-increment.
pub const HIGH_G_SPI_MASKS: SpiMasks = SpiMasks { read: 0x80, write: 0x00, inc: 0x40 };
type Mag = Lis3mdlDriver<I2cBus<FakeI2c<Lis3mdl>>>;
type Radio = Sx127xDriver<SpiBus<FakeSpi<Sx127x>>>;
type Gps = UbloxDriver<FakeGps>;
type Pyro = PyroChannel<ContinuityPin, FirePin>;

/// Bring up the four sensor drivers on fake chips sharing `world`.
pub fn bring_up_sensors(world: &World) -> Result<(Imu, Baro, HighG, Mag), String> {
    let imu = Lsm6dsoxDriver::new(I2cBus::new(FakeI2c::new(Lsm6dsox::ADDR, Lsm6dsox::new(), world.clone()), Lsm6dsox::ADDR))
        .map_err(|e| format!("LSM6DSOX init: {:?}", e))?;
    let baro = Ms5611Driver::new(
        I2cBus::new(FakeI2c::new(Ms5611::ADDR, Ms5611::default(), world.clone()), Ms5611::ADDR),
        &mut SimDelay(world.clone()),
    )
    .map_err(|e| format!("MS5611 init: {:?}", e))?;
    // SPI, as on the flight board (EEPROMsettings.txt: highG = S0)
    let high_g = H3lis331dlDriver::new(SpiBus::new(FakeSpi::new(H3lis331dl::new(), world.clone()), HIGH_G_SPI_MASKS))
    .map_err(|e| format!("H3LIS331DL init: {:?}", e))?;
    let mag = Lis3mdlDriver::new(
        I2cBus::new(FakeI2c::new(Lis3mdl::ADDR, Lis3mdl::new(), world.clone()), Lis3mdl::ADDR).with_inc(0x80),
    )
    .map_err(|e| format!("LIS3MDL init: {:?}", e))?;
    Ok((imu, baro, high_g, mag))
}

/// Radio on the fake SX127x, tuned and powered like Settings.txt.
pub fn bring_up_radio(world: &World) -> Result<(Radio, RadioLogHandle), String> {
    let chip = Sx127x::new();
    let log = chip.log();
    let mut reset = FakeOutputPin::new(world.clone());
    let mut radio = Sx127xDriver::new(SpiBus::new(FakeSpi::new(chip, world.clone()), sx127x::MASKS), &mut reset, &mut SimDelay(world.clone()))
        .map_err(|e| format!("SX127x init: {:?}", e))?;
    radio.set_frequency(TX_FREQ_HZ).map_err(|e| format!("SX127x frequency: {:?}", e))?;
    radio.set_power(TX_POWER_DBM).map_err(|e| format!("SX127x power: {:?}", e))?;
    Ok((radio, log))
}

/// Send a packet if the radio is free; false if it was still busy with the last one.
fn try_send(radio: &mut Radio, bytes: &[u8]) -> bool {
    match radio.is_done() {
        Ok(true) => radio.send(bytes).is_ok(),
        _ => false,
    }
}

/// Replay `samples` on the fake board with default wiring.
pub fn replay_through_drivers(samples: &[Sample], o: &Options) -> Result<Replay, String> {
    run_board(samples, o, &BoardOptions::default()).map(|r| r.replay)
}

/// Replay `samples` on the fake board.
pub fn run_board(samples: &[Sample], o: &Options, b: &BoardOptions) -> Result<DriverRun, String> {
    let first = samples.first().ok_or("no samples")?;
    let settings = settings_for(o);

    // drivers start up during setup(), before the loop clock reaches BOOT_US
    let world = fake_chips::world(physics_for(first, BOOT_US - 500_000, Attitude::default()));
    let (imu, baro, high_g, mag) = bring_up_sensors(&world)?;
    let imu = RefCell::new(imu);
    let (mut radio, radio_log) = bring_up_radio(&world)?;
    let receiver = FakeGps::new(world.clone());
    let gps_log: GpsLogHandle = receiver.log();
    let mut gps: Gps = UbloxDriver::new(receiver);

    let wired = b.ematch_connected.unwrap_or(settings.pyro_roles.map(|r| r != PyroRole::None));
    let mut ematches: Vec<Igniter> = Vec::new();
    let mut pyros: Vec<Pyro> = Vec::new();
    for connected in wired {
        let (cont, fire, handle) = igniter(world.clone(), connected, b.ematch_burn_us);
        pyros.push(PyroChannel::new(cont, fire).map_err(|_| "pyro init")?);
        ematches.push(handle);
    }
    let mut beeper = FakeOutputPin::new(world.clone());

    let card = FakeSdCard::new();
    let profile = if o.profile == '2' { ProfileCode::TwoStage } else { ProfileCode::Single };
    let mut log = Some(SdLog::create(card.clone(), LogLayout::new(false, profile), false).map_err(|e| format!("SD: {:?}", e))?);
    let flight_file = flight_file_name(log.as_ref().map_or(1, |l| l.file_number())).as_str().to_string();
    let settings_txt = settings_file()?;

    let identity = (Raw3::new(0, 0, 0), [0, 1, 2], [1, 1, 1]);
    let mut sensors = setup_sensors(&imu, baro, high_g, mag, identity, identity, identity, identity, BOOT_US);

    let telemetry = Telemetry::new(CALLSIGN, ROCKET_NAME, false, TX_FREQ_HZ as f32 / 1e6).map_err(|e| format!("telemetry: {:?}", e))?;
    let mut fc = FlightComputer::new(settings, board_loop_config(o), Some(telemetry), BOOT_US);
    let read_continuity = |pyros: &mut Vec<Pyro>| -> [bool; 4] {
        let mut c = [false; 4];
        for (i, p) in pyros.iter_mut().enumerate() {
            c[i] = p.has_continuity().unwrap_or(false);
        }
        c
    };
    {
        world.borrow_mut().now_us = BOOT_US;
        let c = read_continuity(&mut pyros);
        fc.preflight_check(c);
    }

    let mut rec = Recorder::new();
    let mut att = Attitude::default();
    let mut last_us = first.time_us;
    let mut busy = 0;
    let mut gps_fixes = 0;
    for s in samples {
        let now = s.time_us.wrapping_add(BOOT_US);
        att.off_vert_deg = s.off_vert_deg + o.extra_tilt_deg;
        att.roll_deg += s.gyro_dps[2] * s.time_us.wrapping_sub(last_us) as f64 * 1e-6;
        last_us = s.time_us;
        *world.borrow_mut() = physics_for(s, now, att);

        // read the board: continuity through the pyro driver, sensors through hardware_loop
        let continuity = read_continuity(&mut pyros);
        let mut frame = poll_frame(&mut sensors, now, continuity, 0);
        frame.off_vert_override = off_vert_override(s, o);
        if let Ok(Some(fix)) = gps.poll() {
            gps_fixes += 1;
            frame.gps = Some(GpsFix { lat: fix.lat(), lon: fix.lon(), alt_m: fix.alt_m(), sats: fix.sats() });
        }
        let accel_z = frame.accel.map_or(0, |a| a[2]);

        let report = fc.tick(&frame);

        // act on it
        for (p, &on) in pyros.iter_mut().zip(&report.pyros) {
            let _ = p.set_firing(on);
        }
        let _ = drive_pins(core::slice::from_mut(&mut beeper), &[report.beep]);
        if let Some(ch) = report.hop_channel {
            let _ = radio.set_frequency(channel_hz(ch));
        }
        if let Some(pkt) = &report.telemetry {
            if !try_send(&mut radio, &pkt.bytes[..pkt.len]) {
                busy += 1;
            }
        }
        if let Some(sync) = &report.sync_packet {
            if !try_send(&mut radio, sync) {
                busy += 1;
            }
        }
        match report.gps_command {
            Some(GpsCommand::ConfigureFlight) => {
                let _ = gps.configure(&mut SimDelay(world.clone()));
            }
            Some(GpsCommand::PowerSave) => {
                let _ = gps.power_save(&mut SimDelay(world.clone()));
            }
            None => {}
        }
        if let Some(l) = log.as_mut() {
            if let Some(row) = &report.log_row {
                l.write_row(row).map_err(|e| format!("SD write: {:?}", e))?;
            }
            if report.sd_sync {
                l.sync().map_err(|e| format!("SD sync: {:?}", e))?;
            }
        }
        if let Some(sum) = report.flight_end {
            if let Some(l) = log.take() {
                let footer = Footer {
                    max_baro_alt_m: sum.max_baro_alt_m,
                    max_gps_alt_m: sum.max_gps_alt_m,
                    max_velocity_mps: sum.max_velocity_mps,
                    max_accel_mps2: sum.max_accel_mps2,
                    baro_base_alt_m: sum.baro_base_alt_m,
                    sea_level_pressure_hpa: 1013.25,
                    callsign: "NOCALL",
                    hw_id: "SIM",
                    code_version: 4.7,
                    ..Footer::default()
                };
                l.close(&footer, &settings_txt).map_err(|e| format!("SD close: {:?}", e))?;
            }
        }

        let pins = core::array::from_fn(|i| ematches[i].borrow().fire_edges.last().is_some_and(|e| e.1));
        if rec.record(&fc, &report, s, accel_z, pins) {
            break;
        }
    }

    let radio_log = radio_log.borrow();
    let gps_log = gps_log.borrow();
    Ok(DriverRun {
        replay: rec.finish(&fc),
        radio: radio_log.sent.clone(),
        radio_busy_skips: busy,
        gps_fixes,
        gps_period_us: gps_log.meas_period_us,
        gps_acks: gps_log.acks,
        gps_naks: gps_log.naks,
        sd: card,
        flight_file,
        ematches: core::array::from_fn(|i| ematches[i].borrow().clone()),
    })
}
