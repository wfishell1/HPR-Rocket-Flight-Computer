//! Placeholder for the flight task (Will). It owns the other end of every driver channel; for
//! now it only empties them.

use crate::messages::*;
use strangelove::mailbox::{Receiver, Sender};
use strangelove::static_task;
use strangelove::time::{Duration, Timer};

#[static_task(fault_policy = PanicKernel, stack_size = 8192)]
#[receives(crate::I2C_EVENTS)]
#[receives(crate::SPI_EVENTS)]
#[receives(crate::GPS_EVENTS)]
#[receives(crate::PYRO_STATUS)]
#[sends(crate::RADIO_COMMANDS)]
#[sends(crate::GPS_COMMANDS)]
#[sends(crate::FIRE_COMMANDS)]
pub async fn flight(
    i2c: Receiver<SensorEvent>,
    spi: Receiver<SensorEvent>,
    gps: Receiver<GpsEvent>,
    pyro: Receiver<PyroStatus>,
    _radio: Sender<RadioCommand>,
    _gps_commands: Sender<GpsCommand>,
    _fire: Sender<Fire>,
) {
    loop {
        let _ = i2c.try_recv_without_waiting();
        let _ = spi.try_recv_without_waiting();
        let _ = gps.try_recv_without_waiting();
        let _ = pyro.try_recv_without_waiting();
        Timer::after(Duration::from_micros(200)).await;
    }
}
