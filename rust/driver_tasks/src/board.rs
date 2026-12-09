//! The simulated board: fake chips wired like the flight board (EEPROMsettings.txt).
//!
//! Tasks open their own bus from here, so a restarted task can open it again and finds the same
//! chips. Porting to real hardware means replacing this file.

use embedded_hal::delay::DelayNs;
use embedded_hal::{i2c, spi};
use embassy_time::{Duration, MockDriver};
use fake_chips::pins::{ContinuityPin, EMATCH_BURN_US, FakeOutputPin, FirePin, Igniter, igniter};
use fake_chips::sx127x::RadioLogHandle;
use fake_chips::ublox::{GpsLogHandle, SerialError};
use fake_chips::{BusError, FakeGps, FakeI2c, FakeSpi, H3lis331dl, Lis3mdl, Lsm6dsox, Ms5611, Physics, Sx127x, World};
use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;

pub struct Board {
    pub world: World,
    pub radio_log: RadioLogHandle,
    pub gps_log: GpsLogHandle,
    pub ematches: [Igniter; 4],
    i2c0: I2c0,
    high_g: SpiDev<H3lis331dl>,
    radio: SpiDev<Sx127x>,
    gps: Uart1,
    pyros: Rc<RefCell<Vec<(ContinuityPin, FirePin)>>>,
}

thread_local! {
    static BOARD: Board = Board::new();
}

impl Board {
    fn new() -> Self {
        let world = fake_chips::world(Physics::default());
        let chip = Sx127x::new();
        let radio_log = chip.log();
        let gps = FakeGps::new(world.clone());
        let gps_log = gps.log();
        let mut pyros = Vec::new();
        let ematches = core::array::from_fn(|_| {
            let (cont, fire, handle) = igniter(world.clone(), true, Some(EMATCH_BURN_US));
            pyros.push((cont, fire));
            handle
        });
        Board {
            i2c0: I2c0(Rc::new(RefCell::new(Bus0 {
                imu: FakeI2c::new(Lsm6dsox::ADDR, Lsm6dsox::new(), world.clone()),
                baro: FakeI2c::new(Ms5611::ADDR, Ms5611::default(), world.clone()),
                mag: FakeI2c::new(Lis3mdl::ADDR, Lis3mdl::new(), world.clone()),
                silent: HashMap::new(),
            }))),
            high_g: SpiDev(Rc::new(RefCell::new(FakeSpi::new(H3lis331dl::new(), world.clone())))),
            radio: SpiDev(Rc::new(RefCell::new(FakeSpi::new(chip, world.clone())))),
            gps: Uart1(Rc::new(RefCell::new(gps))),
            pyros: Rc::new(RefCell::new(pyros)),
            radio_log,
            gps_log,
            ematches,
            world,
        }
    }
}

// ---- what the tasks open ----

pub fn i2c0() -> I2c0 { BOARD.with(|b| b.i2c0.clone()) }
pub fn high_g() -> SpiDev<H3lis331dl> { BOARD.with(|b| b.high_g.clone()) }
pub fn radio() -> SpiDev<Sx127x> { BOARD.with(|b| b.radio.clone()) }
pub fn radio_reset() -> FakeOutputPin { BOARD.with(|b| FakeOutputPin::new(b.world.clone())) }
pub fn gps() -> Uart1 { BOARD.with(|b| b.gps.clone()) }
pub fn pyro(channel: usize) -> (PyroContinuity, PyroFire) {
    BOARD.with(|b| (PyroContinuity(b.pyros.clone(), channel), PyroFire(b.pyros.clone(), channel)))
}

// ---- what the simulation drives ----

/// Look at or change the board from a test or the simulation.
pub fn with<R>(f: impl FnOnce(&Board) -> R) -> R { BOARD.with(f) }

/// Move simulated time: the chips' clock and the tasks' timers together.
pub fn advance(us: u32) {
    BOARD.with(|b| {
        let mut p = b.world.borrow_mut();
        p.now_us = p.now_us.wrapping_add(us);
    });
    MockDriver::get().advance(Duration::from_micros(us as u64));
}

/// Make an I2C device stop answering once it has answered `after` more transactions.
pub fn silence_i2c(addr: u8, after: u32) {
    BOARD.with(|b| b.i2c0.0.borrow_mut().silent.insert(addr, after));
}

/// Make it answer again.
pub fn restore_i2c(addr: u8) {
    BOARD.with(|b| b.i2c0.0.borrow_mut().silent.remove(&addr));
}

/// A driver's blocking delay.
pub struct Delay;

impl DelayNs for Delay {
    fn delay_ns(&mut self, ns: u32) { advance(ns.div_ceil(1000)) }
}

// ---- buses ----

struct Bus0 {
    imu: FakeI2c<Lsm6dsox>,
    baro: FakeI2c<Ms5611>,
    mag: FakeI2c<Lis3mdl>,
    /// transactions left before each failing device goes silent
    silent: HashMap<u8, u32>,
}

#[derive(Clone)]
pub struct I2c0(Rc<RefCell<Bus0>>);

impl i2c::ErrorType for I2c0 { type Error = BusError; }

impl i2c::I2c for I2c0 {
    fn transaction(&mut self, addr: u8, ops: &mut [i2c::Operation<'_>]) -> Result<(), BusError> {
        let mut bus = self.0.borrow_mut();
        match bus.silent.get_mut(&addr) {
            Some(0) => return Err(BusError::Nack),
            Some(left) => *left -= 1,
            None => {}
        }
        match addr {
            Lsm6dsox::ADDR => bus.imu.transaction(addr, ops),
            Ms5611::ADDR => bus.baro.transaction(addr, ops),
            Lis3mdl::ADDR => bus.mag.transaction(addr, ops),
            _ => Err(BusError::Nack),
        }
    }
}

pub struct SpiDev<C>(Rc<RefCell<FakeSpi<C>>>);

impl<C> Clone for SpiDev<C> {
    fn clone(&self) -> Self { SpiDev(self.0.clone()) }
}

impl<C> spi::ErrorType for SpiDev<C> { type Error = BusError; }

impl<C: fake_chips::SpiRegChip> spi::SpiDevice for SpiDev<C> {
    fn transaction(&mut self, ops: &mut [spi::Operation<'_, u8>]) -> Result<(), BusError> {
        self.0.borrow_mut().transaction(ops)
    }
}

#[derive(Clone)]
pub struct Uart1(Rc<RefCell<FakeGps>>);

impl embedded_io::ErrorType for Uart1 { type Error = SerialError; }
impl embedded_io::Read for Uart1 {
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, SerialError> { self.0.borrow_mut().read(buf) }
}
impl embedded_io::ReadReady for Uart1 {
    fn read_ready(&mut self) -> Result<bool, SerialError> { self.0.borrow_mut().read_ready() }
}
impl embedded_io::Write for Uart1 {
    fn write(&mut self, buf: &[u8]) -> Result<usize, SerialError> { self.0.borrow_mut().write(buf) }
    fn flush(&mut self) -> Result<(), SerialError> { self.0.borrow_mut().flush() }
}

type Pyros = Rc<RefCell<Vec<(ContinuityPin, FirePin)>>>;
pub struct PyroContinuity(Pyros, usize);
pub struct PyroFire(Pyros, usize);

impl embedded_hal::digital::ErrorType for PyroContinuity { type Error = core::convert::Infallible; }
impl embedded_hal::digital::InputPin for PyroContinuity {
    fn is_high(&mut self) -> Result<bool, Self::Error> { self.0.borrow_mut()[self.1].0.is_high() }
    fn is_low(&mut self) -> Result<bool, Self::Error> { self.0.borrow_mut()[self.1].0.is_low() }
}
impl embedded_hal::digital::ErrorType for PyroFire { type Error = core::convert::Infallible; }
impl embedded_hal::digital::OutputPin for PyroFire {
    fn set_high(&mut self) -> Result<(), Self::Error> { self.0.borrow_mut()[self.1].1.set_high() }
    fn set_low(&mut self) -> Result<(), Self::Error> { self.0.borrow_mut()[self.1].1.set_low() }
}
