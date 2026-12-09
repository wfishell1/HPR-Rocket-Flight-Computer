//! Fake chips: software stand-ins for every part the flight computer's drivers talk to, so
//! the real drivers can be tested with no hardware. See `README.md`.
//!
//! Each fake answers the same bus conversation as the real part, encoding the current
//! [`Physics`] the way the silicon would. The simulation updates [`Physics`] each step (from
//! an OpenRocket flight); every chip shares it through a [`World`] handle.
//!
//! | Real part  | Fake                       | Bus                 | Driver                  |
//! |------------|----------------------------|---------------------|-------------------------|
//! | LSM6DSOX   | [`lsm6dsox::Lsm6dsox`]     | I2C ([`FakeI2c`])   | `drivers::lsm6dsox`     |
//! | MS5611     | [`ms5611::Ms5611`]         | I2C                 | `drivers::ms5611`       |
//! | H3LIS331DL | [`h3lis331dl::H3lis331dl`] | I2C                 | `drivers::h3lis331dl`   |
//! | LIS3MDL    | [`lis3mdl::Lis3mdl`]       | I2C                 | `drivers::lis3mdl`      |
//! | SX127x     | [`sx127x::Sx127x`]         | SPI ([`FakeSpi`])   | `drivers::sx127x`       |
//! | u-blox M8Q | [`ublox::FakeGps`]         | UART (embedded-io)  | `drivers::ublox`        |
//! | pyro/e-match | [`pins::igniter`]        | GPIO                | `drivers::pyro`         |
//! | SD card    | [`sd::FakeSdCard`]         | `Storage` trait     | `flight::sd_log`        |

use embedded_hal::i2c::{self, ErrorKind, I2c, NoAcknowledgeSource, Operation};
use embedded_hal::spi;
use std::cell::RefCell;
use std::rc::Rc;

pub mod h3lis331dl;
pub mod lis3mdl;
pub mod lsm6dsox;
pub mod ms5611;
pub mod pins;
mod registers;
pub mod sd;
pub mod sx127x;
pub mod ublox;

pub use h3lis331dl::H3lis331dl;
pub use lis3mdl::Lis3mdl;
pub use lsm6dsox::Lsm6dsox;
pub use ms5611::Ms5611;
pub use sx127x::Sx127x;
pub use ublox::FakeGps;

pub const STANDARD_G: f64 = 9.80665;

/// What the sensors are exposed to at this instant, in the rocket's body frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Physics {
    /// simulation clock (the loop's `micros()`)
    pub now_us: u32,
    /// specific force along x, y, z (m/s^2): what an accelerometer reads, +9.8 on z at rest
    pub accel_mps2: [f64; 3],
    /// rotation rate about x, y, z (deg/s)
    pub gyro_dps: [f64; 3],
    /// static pressure at the barometer (mbar)
    pub pressure_mbar: f64,
    /// temperature at the barometer (deg C)
    pub temp_c: f64,
    /// magnetic field along x, y, z (gauss)
    pub mag_gauss: [f64; 3],
    /// GNSS position
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_asl_m: f64,
    /// satellites in view; 0 = no fix
    pub gps_sats: u8,
    /// what is broken on the board
    pub faults: Faults,
}

/// Hardware faults in force at this instant (the flight CSV's `fault` column).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Faults {
    pub silent: Silent,
    /// times the IMU has lost its settings so far; it forgets them each time this changes
    pub imu_resets: u32,
}

/// Which I2C devices don't answer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Silent {
    #[default]
    None,
    Device(u8),
    WholeBus,
}

impl Faults {
    pub fn silences(&self, addr: u8) -> bool {
        match self.silent {
            Silent::None => false,
            Silent::Device(a) => a == addr,
            Silent::WholeBus => true,
        }
    }
}

impl Default for Physics {
    fn default() -> Self {
        Physics {
            now_us: 0,
            accel_mps2: [0.0, 0.0, STANDARD_G],
            gyro_dps: [0.0; 3],
            pressure_mbar: 1013.25,
            temp_c: 15.0,
            mag_gauss: [0.2, 0.0, -0.45],
            // OpenRocket's default launch site
            lat_deg: 28.61,
            lon_deg: -80.6,
            alt_asl_m: 0.0,
            gps_sats: 9,
            faults: Faults::default(),
        }
    }
}

/// Shared between the simulation (which updates it each step) and every fake chip.
pub type World = Rc<RefCell<Physics>>;

pub fn world(p: Physics) -> World {
    Rc::new(RefCell::new(p))
}

/// `DelayNs` that advances the simulation clock, so a driver that waits for a conversion
/// (MS5611 startup, radio reset, GPS acknowledgements) sees the chip finish it.
pub struct SimDelay(pub World);

impl embedded_hal::delay::DelayNs for SimDelay {
    fn delay_ns(&mut self, ns: u32) {
        let mut p = self.0.borrow_mut();
        p.now_us = p.now_us.wrapping_add(ns.div_ceil(1000));
    }
}

// ---------------------------------------------------------------------------------------------
// I2C
// ---------------------------------------------------------------------------------------------

/// A device on an I2C bus: receives the bytes of a write, fills the buffer of a read.
pub trait I2cChip {
    fn write(&mut self, data: &[u8], p: &Physics);
    fn read(&mut self, buf: &mut [u8], p: &Physics);
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BusError {
    /// nobody answered at that address
    Nack,
}

impl i2c::Error for BusError {
    fn kind(&self) -> ErrorKind {
        match self {
            BusError::Nack => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address),
        }
    }
}

impl spi::Error for BusError {
    fn kind(&self) -> spi::ErrorKind {
        spi::ErrorKind::Other
    }
}

/// One chip on its own I2C bus at `addr`.
pub struct FakeI2c<C> {
    addr: u8,
    pub chip: C,
    world: World,
    /// transactions answered (handy for checking polling rates)
    pub transactions: u64,
}

impl<C: I2cChip> FakeI2c<C> {
    pub fn new(addr: u8, chip: C, world: World) -> Self {
        FakeI2c { addr, chip, world, transactions: 0 }
    }
}

impl<C> i2c::ErrorType for FakeI2c<C> {
    type Error = BusError;
}

impl<C: I2cChip> I2c for FakeI2c<C> {
    fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), BusError> {
        let p = *self.world.borrow();
        if address != self.addr || p.faults.silences(address) {
            return Err(BusError::Nack);
        }
        self.transactions += 1;
        for op in operations {
            match op {
                Operation::Write(data) => self.chip.write(data, &p),
                Operation::Read(buf) => self.chip.read(buf, &p),
            }
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------------------------
// SPI
// ---------------------------------------------------------------------------------------------

/// How a chip reads the first (address) byte of an SPI transaction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SpiAddress {
    pub reg: u8,
    pub write: bool,
    /// multi-byte access walks through consecutive registers
    pub increment: bool,
}

/// A register-based SPI device. The first byte of a transaction is the address
/// ([`SpiRegChip::decode`]); following bytes go to / come from that register and, when the
/// address says so, the ones after it.
pub trait SpiRegChip {
    fn write_reg(&mut self, reg: u8, val: u8, p: &Physics);
    fn read_reg(&mut self, reg: u8, p: &Physics) -> u8;
    /// Decode the address byte. Default: SX127x style, bit 7 = write, always increments.
    fn decode(&self, byte: u8) -> SpiAddress {
        SpiAddress { reg: byte & 0x7F, write: byte & 0x80 != 0, increment: true }
    }
    /// Registers where the address stays put during a burst (a FIFO).
    fn holds_address(&self, _reg: u8) -> bool {
        false
    }
}

/// One SPI transaction in progress, fed a byte at a time (what `SPI.transfer()` does with
/// chip select held low).
#[derive(Debug, Default, Clone, Copy)]
pub struct SpiFrame {
    at: Option<SpiAddress>,
}

impl SpiFrame {
    /// Chip select went low: the next byte is an address.
    pub fn new() -> Self {
        SpiFrame { at: None }
    }

    /// Clock one byte out (MOSI) and return the byte clocked in (MISO).
    pub fn transfer<C: SpiRegChip + ?Sized>(&mut self, chip: &mut C, mosi: u8, p: &Physics) -> u8 {
        match self.at {
            None => {
                self.at = Some(chip.decode(mosi));
                0
            }
            Some(a) => {
                let miso = if a.write {
                    chip.write_reg(a.reg, mosi, p);
                    0
                } else {
                    chip.read_reg(a.reg, p)
                };
                if a.increment && !chip.holds_address(a.reg) {
                    self.at = Some(SpiAddress { reg: (a.reg + 1) & 0x7F, ..a });
                }
                miso
            }
        }
    }
}

/// One chip on its own SPI bus (chip select handled by the transaction).
pub struct FakeSpi<C> {
    pub chip: C,
    world: World,
    pub transactions: u64,
}

impl<C: SpiRegChip> FakeSpi<C> {
    pub fn new(chip: C, world: World) -> Self {
        FakeSpi { chip, world, transactions: 0 }
    }
}

impl<C> spi::ErrorType for FakeSpi<C> {
    type Error = BusError;
}

impl<C: SpiRegChip> spi::SpiDevice<u8> for FakeSpi<C> {
    fn transaction(&mut self, operations: &mut [spi::Operation<'_, u8>]) -> Result<(), BusError> {
        self.transactions += 1;
        let p = *self.world.borrow();
        let mut frame = SpiFrame::new();
        for op in operations {
            match op {
                spi::Operation::Write(data) => {
                    for &b in data.iter() {
                        frame.transfer(&mut self.chip, b, &p);
                    }
                }
                spi::Operation::Read(buf) => {
                    for b in buf.iter_mut() {
                        *b = frame.transfer(&mut self.chip, 0, &p);
                    }
                }
                spi::Operation::Transfer(read, write) => {
                    for (i, r) in read.iter_mut().enumerate() {
                        *r = frame.transfer(&mut self.chip, write.get(i).copied().unwrap_or(0), &p);
                    }
                }
                spi::Operation::TransferInPlace(buf) => {
                    for b in buf.iter_mut() {
                        *b = frame.transfer(&mut self.chip, *b, &p);
                    }
                }
                spi::Operation::DelayNs(_) => {}
            }
        }
        Ok(())
    }
}
