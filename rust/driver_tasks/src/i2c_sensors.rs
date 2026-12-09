//! I2C bus 0: IMU, barometer and magnetometer. One task, because a task owns its whole bus.

use crate::board;
use crate::messages::{Part, SensorData, SensorEvent, now_us, send_or_drop};
use crate::sensor::{Reading, Schedule, read_or_reopen};
use drivers::bus::{DeviceBus, I2cBus};
use drivers::lis3mdl::{self, Lis3mdlDriver};
use drivers::lsm6dsox::{self, Lsm6dsoxDriver, Sample};
use drivers::register;
use drivers::ms5611::{self, Ms5611Driver};
use strangelove::mailbox::Sender;
use strangelove::static_task;
use strangelove::time::Timer;

const IMU_ADDR: u8 = 0x6A;
const MAG_ADDR: u8 = 0x1C;
const BARO_ADDR: u8 = 0x77;
const MULTI_BYTE: u8 = 0x80; // LIS3MDL address bit for multi-byte reads

/// Whether the barometer's numbers can be used. After a bus error the conversion in progress may
/// be lost, and the chip then reads 0. That would give a wrong pressure, or a wrong temperature
/// that spoils the next ten pressures, so wait for a fresh temperature.
#[derive(Clone, Copy, PartialEq)]
enum BaroTrust { Good, SkipNext, AwaitTemperature }

#[static_task(fault_policy = Restart, stack_size = 4096)]
#[sends(crate::I2C_EVENTS)]
pub async fn i2c_sensors(tx: Sender<SensorEvent>) {
    let mut imu = None;
    let mut mag = None;
    let mut baro = None;
    let mut trust = BaroTrust::Good;

    let mut imu_due = Schedule::every_us(lsm6dsox::SAMPLE_PERIOD_US);
    let mut mag_due = Schedule::every_us(lis3mdl::SAMPLE_PERIOD_US);
    let mut baro_due = Schedule::every_us(ms5611::SAMPLE_PERIOD_US);

    loop {
        if imu_due.due() {
            let reading = read_or_reopen(
                &mut imu,
                || Ok(Lsm6dsoxDriver::new(I2cBus::new(board::i2c0(), IMU_ADDR))?),
                read_imu,
            );
            report(&tx, reading, SensorData::Imu, Part::Imu).await;
        }

        if mag_due.due() {
            let reading = read_or_reopen(
                &mut mag,
                || Lis3mdlDriver::new(I2cBus::new(board::i2c0(), MAG_ADDR).with_inc(MULTI_BYTE)),
                |d| d.read(),
            );
            report(&tx, reading, SensorData::Mag, Part::Mag).await;
        }

        // Unlike the others, an open barometer is kept through errors: setting it up again
        // blocks the bus for over 100 ms, and its calibration doesn't change.
        if baro_due.due() {
            let reading = match &mut baro {
                None => match Ms5611Driver::new(I2cBus::new(board::i2c0(), BARO_ADDR), &mut board::Delay) {
                    Ok(d) => {
                        baro = Some(d);
                        Reading::Opened
                    }
                    Err(_) => Reading::Fault,
                },
                Some(d) => match (d.poll(), trust) {
                    (Err(_), _) => {
                        trust = BaroTrust::SkipNext;
                        Reading::Fault
                    }
                    (Ok(Some(p)), BaroTrust::Good) => Reading::Sample(p),
                    (Ok(_), BaroTrust::SkipNext) => {
                        trust = BaroTrust::AwaitTemperature;
                        Reading::Opened
                    }
                    (Ok(None), _) => {
                        trust = BaroTrust::Good;
                        Reading::Opened
                    }
                    (Ok(Some(_)), BaroTrust::AwaitTemperature) => Reading::Opened,
                },
            };
            // Each read starts the next conversion, which takes all but 50 us of the period.
            // Counting from the schedule instead would read too early after any late read.
            baro_due.restart();
            report(&tx, reading, SensorData::Pressure, Part::Baro).await;
        }

        Timer::at(imu_due.next.min(mag_due.next).min(baro_due.next)).await;
    }
}

/// A reset IMU still answers, but reads exactly zero on all six axes. That hardly ever happens in
/// flight, so check its settings when it does; an error makes the task set it up again.
fn read_imu<B: DeviceBus>(imu: &mut Lsm6dsoxDriver<B>) -> Result<Sample, ImuError<B::Error>> {
    let sample = imu.read()?;
    if sample == Sample::default() && !imu.is_configured()? {
        return Err(ImuError::LostSettings);
    }
    Ok(sample)
}

#[allow(dead_code)] // only told apart when debugging
enum ImuError<E> { Driver(register::Error<E>), LostSettings }

impl<E> From<register::Error<E>> for ImuError<E> {
    fn from(e: register::Error<E>) -> Self { ImuError::Driver(e) }
}

async fn report<T>(tx: &Sender<'_, SensorEvent>, r: Reading<T>, wrap: fn(T) -> SensorData, part: Part) {
    let data = match r {
        Reading::Sample(v) => wrap(v),
        Reading::Opened => return,
        Reading::Fault => SensorData::Fault(part),
    };
    send_or_drop(tx, SensorEvent { t_us: now_us(), data }).await;
}
