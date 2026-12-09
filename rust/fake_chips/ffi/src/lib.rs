//! C interface to the fake chips, so the original Arduino firmware (`Main Code/*.ino`) can
//! run on them. The C++ side (`fake_chips/ino_board/`) implements the Arduino libraries
//! (`Wire`, `SPI`, `Serial1`, `digitalWrite`, `micros`, ...) by calling these functions.
//!
//! One board per process, built by [`fcb_init`]. The wiring matches
//! `Main Code/EEPROMsettings.txt`:
//!
//! | Part        | Bus          | Address / pin            |
//! |-------------|--------------|--------------------------|
//! | LSM6DSOX    | I2C bus 0    | 0x6A                     |
//! | LIS3MDL     | I2C bus 0    | 0x1C                     |
//! | MS5611      | I2C bus 0    | 0x77                     |
//! | H3LIS331DL  | SPI bus 0    | CS pin 10                |
//! | SX127x      | SPI bus 0    | CS pin 9, DIO0 pin 28    |
//! | u-blox GPS  | Serial1      |                          |
//! | pyro 1..4   | GPIO         | continuity 14/16/20/22, fire 39/15/17/21 |
//!
//! Time: the board keeps the simulated `micros()` clock. It only moves when the firmware
//! waits (`delay`), when the harness says a loop pass took time ([`fcb_advance_us`]), and by
//! 1 us per `micros()` read, so busy-wait loops always end. The OpenRocket flight starts
//! `pad_hold_s` after [`fcb_start_flight`]; until then the sensors see the first sample (the
//! rocket on the pad).

use embedded_hal::digital::{InputPin, OutputPin};
use embedded_io::{Read, ReadReady, Write};
use fake_chips::pins::{igniter, ContinuityPin, FirePin, Igniter, EMATCH_BURN_US};
use fake_chips::sx127x::RadioLogHandle;
use fake_chips::ublox::GpsLogHandle;
use fake_chips::{FakeGps, H3lis331dl, I2cChip, Lis3mdl, Lsm6dsox, Ms5611, Physics, SpiFrame, SpiRegChip, Sx127x, World};
use sim::driver_replay::{physics_for, Attitude};
use sim::Sample;
use std::cell::RefCell;
use std::ffi::{c_char, CStr};
use std::fmt::Write as _;

pub const PIN_RADIO_CS: u8 = 9;
pub const PIN_HIGH_G_CS: u8 = 10;
pub const PYRO_CONT_PINS: [u8; 4] = [14, 16, 20, 22];
pub const PYRO_FIRE_PINS: [u8; 4] = [39, 15, 17, 21];

struct Board {
    world: World,
    samples: Vec<Sample>,
    clock_us: u32,
    pad_hold_us: u32,
    /// clock time of OpenRocket t = 0
    flight_start_us: Option<u32>,
    next: usize,
    att: Attitude,
    last_sample_us: u32,
    extra_tilt_deg: f64,

    imu: Lsm6dsox,
    baro: Ms5611,
    mag: Lis3mdl,
    high_g: H3lis331dl,
    radio: Sx127x,
    radio_log: RadioLogHandle,
    gps: FakeGps,
    gps_log: GpsLogHandle,
    cont: Vec<ContinuityPin>,
    fire: Vec<FirePin>,
    ematches: Vec<Igniter>,

    /// SPI device currently selected (CS pin) and its frame
    spi: Option<(u8, SpiFrame)>,
}

thread_local! {
    static BOARD: RefCell<Option<Board>> = const { RefCell::new(None) };
}

fn with<R>(f: impl FnOnce(&mut Board) -> R) -> R {
    BOARD.with(|b| f(b.borrow_mut().as_mut().expect("fcb_init not called")))
}

impl Board {
    /// Move the clock and bring the physics up to date.
    fn set_clock(&mut self, us: u32) {
        self.clock_us = us;
        let mut idx = self.next.saturating_sub(1);
        if let Some(start) = self.flight_start_us {
            let t = us.wrapping_sub(start);
            if (t as i32) >= 0 {
                while self.next < self.samples.len() && self.samples[self.next].time_us <= t {
                    let s = &self.samples[self.next];
                    let dt = s.time_us.wrapping_sub(self.last_sample_us) as f64 * 1e-6;
                    self.att.roll_deg += s.gyro_dps[2] * dt;
                    self.att.off_vert_deg = s.off_vert_deg + self.extra_tilt_deg;
                    self.last_sample_us = s.time_us;
                    self.next += 1;
                }
                idx = self.next.saturating_sub(1);
            }
        }
        let s = self.samples[idx.min(self.samples.len() - 1)];
        *self.world.borrow_mut() = physics_for(&s, us, self.att);
    }

    fn p(&self) -> Physics {
        *self.world.borrow()
    }
}

unsafe fn slice<'a>(ptr: *const u8, len: usize) -> &'a [u8] {
    if ptr.is_null() || len == 0 {
        &[]
    } else {
        std::slice::from_raw_parts(ptr, len)
    }
}

unsafe fn slice_mut<'a>(ptr: *mut u8, len: usize) -> &'a mut [u8] {
    if ptr.is_null() || len == 0 {
        &mut []
    } else {
        std::slice::from_raw_parts_mut(ptr, len)
    }
}

/// Build the board from an OpenRocket sensors CSV (`Parser/openrocket_to_test.py` output).
/// `connected_mask` bit i = e-match on pyro i+1. Returns 0 on success.
///
/// # Safety
/// `csv_path` must be a valid NUL-terminated string.
#[no_mangle]
pub unsafe extern "C" fn fcb_init(csv_path: *const c_char, pad_hold_s: f64, connected_mask: u32, extra_tilt_deg: f64) -> i32 {
    let path = match CStr::from_ptr(csv_path).to_str() {
        Ok(p) => p,
        Err(_) => return -1,
    };
    let samples = match sim::read_sensors(std::path::Path::new(path)) {
        Ok(s) if !s.is_empty() => s,
        Ok(_) => return -2,
        Err(e) => {
            eprintln!("{}", e);
            return -3;
        }
    };
    let world = fake_chips::world(Physics::default());
    let radio = Sx127x::new();
    let radio_log = radio.log();
    let gps = FakeGps::new(world.clone());
    let gps_log = gps.log();
    let (mut cont, mut fire, mut ematches) = (Vec::new(), Vec::new(), Vec::new());
    for i in 0..4 {
        let (c, f, h) = igniter(world.clone(), connected_mask & (1 << i) != 0, Some(EMATCH_BURN_US));
        cont.push(c);
        fire.push(f);
        ematches.push(h);
    }
    let first_t = samples[0].time_us;
    let mut b = Board {
        world,
        samples,
        clock_us: 0,
        pad_hold_us: (pad_hold_s * 1e6) as u32,
        flight_start_us: None,
        next: 0,
        att: Attitude::default(),
        last_sample_us: first_t,
        extra_tilt_deg,
        imu: Lsm6dsox::new(),
        baro: Ms5611::default(),
        mag: Lis3mdl::new(),
        high_g: H3lis331dl::new(),
        radio,
        radio_log,
        gps,
        gps_log,
        cont,
        fire,
        ematches,
        spi: None,
    };
    b.set_clock(0);
    BOARD.with(|cell| *cell.borrow_mut() = Some(b));
    0
}

// ---- time ----

/// `micros()`: the clock, which advances 1 us per read.
#[no_mangle]
pub extern "C" fn fcb_micros() -> u32 {
    with(|b| {
        let t = b.clock_us.wrapping_add(1);
        b.set_clock(t);
        t
    })
}

/// `delay` / `delayMicroseconds`, and the time a loop pass takes.
#[no_mangle]
pub extern "C" fn fcb_advance_us(us: u32) {
    with(|b| {
        let t = b.clock_us.wrapping_add(us);
        b.set_clock(t);
    })
}

/// Start the OpenRocket flight `pad_hold_s` from now (call after `setup()`).
#[no_mangle]
pub extern "C" fn fcb_start_flight() {
    with(|b| b.flight_start_us = Some(b.clock_us.wrapping_add(b.pad_hold_us)))
}

/// Seconds since OpenRocket t = 0 (negative on the pad, NaN before `fcb_start_flight`).
#[no_mangle]
pub extern "C" fn fcb_flight_time_s() -> f64 {
    with(|b| match b.flight_start_us {
        Some(s) => b.clock_us.wrapping_sub(s) as i32 as f64 * 1e-6,
        None => f64::NAN,
    })
}

/// 1 once every sample of the flight has been played.
#[no_mangle]
pub extern "C" fn fcb_flight_data_done() -> i32 {
    with(|b| (b.next >= b.samples.len()) as i32)
}

// ---- I2C bus 0 ----

fn i2c_chip(b: &mut Board, addr: u8) -> Option<&mut dyn I2cChip> {
    match addr {
        Lsm6dsox::ADDR => Some(&mut b.imu),
        Ms5611::ADDR => Some(&mut b.baro),
        Lis3mdl::ADDR => Some(&mut b.mag),
        _ => None,
    }
}

/// A write transaction (`beginTransmission` ... `endTransmission`). Returns 0 if the
/// device acknowledged, 2 (Arduino "NACK on address") if nobody is there.
///
/// # Safety
/// `data` must point to `len` readable bytes (or be null with `len` 0).
#[no_mangle]
pub unsafe extern "C" fn fcb_i2c_write(bus: u8, addr: u8, data: *const u8, len: usize) -> i32 {
    let data = slice(data, len);
    with(|b| {
        let p = b.p();
        match (bus, i2c_chip(b, addr)) {
            _ if p.faults.silences(addr) => 2,
            (0, Some(chip)) => {
                chip.write(data, &p);
                0
            }
            _ => 2,
        }
    })
}

/// A read transaction (`requestFrom`). Returns the number of bytes read (0 = NACK).
///
/// # Safety
/// `buf` must point to `len` writable bytes.
#[no_mangle]
pub unsafe extern "C" fn fcb_i2c_read(bus: u8, addr: u8, buf: *mut u8, len: usize) -> usize {
    let buf = slice_mut(buf, len);
    with(|b| {
        let p = b.p();
        match (bus, i2c_chip(b, addr)) {
            _ if p.faults.silences(addr) => 0,
            (0, Some(chip)) => {
                chip.read(buf, &p);
                buf.len()
            }
            _ => 0,
        }
    })
}

// ---- SPI bus 0 (chip select by pin) ----

/// A chip-select pin changed. Low starts a frame on that device, high ends it.
#[no_mangle]
pub extern "C" fn fcb_spi_cs(pin: u8, level: i32) {
    with(|b| {
        if level == 0 {
            if pin == PIN_RADIO_CS || pin == PIN_HIGH_G_CS {
                b.spi = Some((pin, SpiFrame::new()));
            }
        } else if b.spi.is_some_and(|(p, _)| p == pin) {
            b.spi = None;
        }
    })
}

/// `SPI.transfer(byte)` to whichever device is selected; 0 if none.
#[no_mangle]
pub extern "C" fn fcb_spi_transfer(mosi: u8) -> u8 {
    with(|b| {
        let p = b.p();
        let Some((pin, mut frame)) = b.spi else { return 0 };
        let chip: &mut dyn SpiRegChip = if pin == PIN_RADIO_CS { &mut b.radio } else { &mut b.high_g };
        let miso = frame.transfer(chip, mosi, &p);
        b.spi = Some((pin, frame));
        miso
    })
}

/// Radio DIO0 pin level (TxDone interrupt).
#[no_mangle]
pub extern "C" fn fcb_radio_dio0() -> i32 {
    with(|b| {
        let p = b.p();
        b.radio.dio0(&p) as i32
    })
}

// ---- GPS on Serial1 ----

#[no_mangle]
pub extern "C" fn fcb_gps_available() -> i32 {
    with(|b| b.gps.read_ready().unwrap_or(false) as i32)
}

/// Next byte from the GPS, or -1.
#[no_mangle]
pub extern "C" fn fcb_gps_read() -> i32 {
    with(|b| {
        let mut c = [0u8; 1];
        match b.gps.read(&mut c) {
            Ok(1) => c[0] as i32,
            _ => -1,
        }
    })
}

#[no_mangle]
pub extern "C" fn fcb_gps_write(byte: u8) {
    with(|b| {
        let _ = b.gps.write(&[byte]);
    })
}

// ---- GPIO ----

fn pyro_index(pins: &[u8; 4], pin: u8) -> Option<usize> {
    pins.iter().position(|&p| p == pin)
}

/// `digitalRead`: continuity pins read the e-match; everything else reads high (inputs
/// with pull-ups, e.g. the test-mode button not pressed).
#[no_mangle]
pub extern "C" fn fcb_digital_read(pin: u8) -> i32 {
    with(|b| match pyro_index(&PYRO_CONT_PINS, pin) {
        Some(i) => b.cont[i].is_high().unwrap_or(false) as i32,
        None => 1,
    })
}

/// `digitalWrite`: pyro fire pins drive the e-matches, chip selects frame SPI.
#[no_mangle]
pub extern "C" fn fcb_digital_write(pin: u8, level: i32) {
    if pin == PIN_RADIO_CS || pin == PIN_HIGH_G_CS {
        fcb_spi_cs(pin, level);
        return;
    }
    with(|b| {
        if let Some(i) = pyro_index(&PYRO_FIRE_PINS, pin) {
            let _ = if level != 0 { b.fire[i].set_high() } else { b.fire[i].set_low() };
        }
    })
}

// ---- results ----

/// Write what the board saw to `<prefix>_radio.csv` and `<prefix>_pyro.csv`. Returns 0 on
/// success.
///
/// # Safety
/// `prefix` must be a valid NUL-terminated string.
#[no_mangle]
pub unsafe extern "C" fn fcb_write_results(prefix: *const c_char) -> i32 {
    let Ok(prefix) = CStr::from_ptr(prefix).to_str() else { return -1 };
    with(|b| {
        let start = b.flight_start_us.unwrap_or(0);
        let secs = |us: u32| us.wrapping_sub(start) as i32 as f64 * 1e-6;
        let mut radio = String::from("start_s,airtime_ms,freq_hz,power_dbm,sf,bw_hz,implicit,len,hex\n");
        for p in &b.radio_log.borrow().sent {
            let hex: String = p.bytes.iter().map(|x| format!("{:02X}", x)).collect();
            let _ = writeln!(
                radio,
                "{:.6},{:.1},{},{},{},{},{},{},{}",
                secs(p.start_us),
                p.airtime_us as f64 / 1000.0,
                p.freq_hz,
                p.power_dbm,
                p.spreading_factor,
                p.bandwidth_hz,
                p.implicit_header as u8,
                p.bytes.len(),
                hex
            );
        }
        let mut pyro = String::from("time_s,channel,level,connected,burned\n");
        for (i, e) in b.ematches.iter().enumerate() {
            let e = e.borrow();
            for &(t, level) in &e.fire_edges {
                let _ = writeln!(pyro, "{:.6},{},{},{},{}", secs(t), i + 1, level as u8, e.connected as u8, e.burned as u8);
            }
        }
        let g = b.gps_log.borrow();
        let gps = format!("acks,naks,sentences,meas_period_us\n{},{},{},{}\n", g.acks, g.naks, g.sentences, g.meas_period_us);
        let ok = std::fs::write(format!("{}_radio.csv", prefix), radio).is_ok()
            && std::fs::write(format!("{}_pyro.csv", prefix), pyro).is_ok()
            && std::fs::write(format!("{}_gps.csv", prefix), gps).is_ok();
        if ok {
            0
        } else {
            -2
        }
    })
}
