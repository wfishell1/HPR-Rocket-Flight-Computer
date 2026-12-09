//! GPS on UART 1.

use crate::board;
use crate::messages::{GpsCommand, GpsEvent, now_us, send_or_drop};
use drivers::ublox::UbloxDriver;
use strangelove::mailbox::{Receiver, Sender};
use strangelove::static_task;
use strangelove::time::{Duration, Timer};

const POLL: Duration = Duration::from_millis(10);

#[static_task(fault_policy = Restart, stack_size = 4096)]
#[sends(crate::GPS_EVENTS)]
#[receives(crate::GPS_COMMANDS)]
pub async fn gps(tx: Sender<GpsEvent>, commands: Receiver<GpsCommand>) {
    let mut driver = UbloxDriver::new(board::gps());
    loop {
        // these wait for the GPS to answer each message, up to 4.5 s if it never does
        let done = match commands.try_recv_without_waiting() {
            Ok(GpsCommand::ConfigureFlight) => Some(driver.configure(&mut board::Delay).map(|_| GpsEvent::Configured)),
            Ok(GpsCommand::PowerSave) => Some(driver.power_save(&mut board::Delay).map(|_| GpsEvent::PowerSaving)),
            Err(_) => None,
        };
        if let Some(result) = done {
            send_or_drop(&tx, result.unwrap_or(GpsEvent::Fault { t_us: now_us() })).await;
        }

        match driver.poll() {
            Ok(Some(fix)) => send_or_drop(&tx, GpsEvent::fix(&fix)).await,
            Ok(None) => {}
            Err(_) => send_or_drop(&tx, GpsEvent::Fault { t_us: now_us() }).await,
        }
        Timer::after(POLL).await;
    }
}
