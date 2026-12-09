//! The drivers as strangelove tasks, running on the fake chips on a laptop. See README.md.
//!
//! `cargo run --release -- <flight.csv> <pyro_out.csv>` flies an OpenRocket flight.

mod board;
mod demo_flight;
mod flight;
mod gps;
mod i2c_sensors;
mod messages;
mod pyro;
mod sensor;
mod spi_devices;
#[cfg(test)]
mod tests;

use messages::*;
use strangelove::mailbox::MailboxChannel;
use strangelove::{Spawner, TaskPriority, mailbox_channel, main};

mailbox_channel!(pub(crate) I2C_EVENTS: MailboxChannel<SensorEvent, 16>, sender = i2c_sensors::i2c_sensors, receiver = flight::flight);
mailbox_channel!(pub(crate) SPI_EVENTS: MailboxChannel<SensorEvent, 8>, sender = spi_devices::spi_devices, receiver = flight::flight);
mailbox_channel!(pub(crate) GPS_EVENTS: MailboxChannel<GpsEvent, 2>, sender = gps::gps, receiver = flight::flight);
mailbox_channel!(pub(crate) PYRO_STATUS: MailboxChannel<PyroStatus, 2>, sender = pyro::pyro, receiver = flight::flight);
mailbox_channel!(pub(crate) RADIO_COMMANDS: MailboxChannel<RadioCommand, 4>, sender = flight::flight, receiver = spi_devices::spi_devices);
mailbox_channel!(pub(crate) GPS_COMMANDS: MailboxChannel<GpsCommand, 2>, sender = flight::flight, receiver = gps::gps);
mailbox_channel!(pub(crate) FIRE_COMMANDS: MailboxChannel<Fire, 4>, sender = flight::flight, receiver = pyro::pyro);

pub fn spawn_drivers(spawner: &Spawner) {
    spawner.spawn(pyro::pyro(), TaskPriority::Normal).unwrap();
    spawner.spawn(i2c_sensors::i2c_sensors(), TaskPriority::Normal).unwrap();
    spawner.spawn(spi_devices::spi_devices(), TaskPriority::Normal).unwrap();
    spawner.spawn(gps::gps(), TaskPriority::Normal).unwrap();
}

/// Let every other ready task run once.
pub async fn yield_now() {
    let mut yielded = false;
    core::future::poll_fn(|cx| {
        if core::mem::replace(&mut yielded, true) {
            return core::task::Poll::Ready(());
        }
        cx.waker().wake_by_ref();
        core::task::Poll::Pending
    })
    .await
}

/// Run simulated time forward in 50 us steps.
pub async fn run_for_ms(ms: u32) {
    for _ in 0..ms * 20 {
        board::advance(50);
        yield_now().await;
    }
}

#[main(fault_policy = PanicKernel)]
async fn main(spawner: Spawner) {
    spawn_drivers(&spawner);
    let args: Vec<String> = std::env::args().skip(1).collect();
    if let [flight_csv, pyro_csv] = &args[..] {
        demo_flight::fly(&spawner, flight_csv, pyro_csv).await;
        strangelove::test::pass();
    }
    spawner.spawn(flight::flight(), TaskPriority::Normal).unwrap();
    run_for_ms(5_000).await;
    board::with(|b| println!("5 s simulated; GPS sent {} sentences", b.gps_log.borrow().sentences));
    strangelove::test::pass();
}
