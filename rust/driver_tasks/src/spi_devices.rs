//! SPI bus 0: high-G accelerometer and radio. One task, because a task owns its whole bus.

use crate::board;
use crate::messages::{Part, RadioCommand, SensorData, SensorEvent, now_us, send_or_drop};
use crate::sensor::{Reading, Schedule, read_or_reopen};
use drivers::bus::{SpiBus, SpiMasks};
use drivers::h3lis331dl::{self, H3lis331dlDriver};
use drivers::sx127x::{self, Sx127xDriver};
use fake_chips::Sx127x;
use strangelove::mailbox::{Receiver, Sender};
use strangelove::static_task;
use strangelove::time::{Duration, Instant, Timer};

const HIGH_G_MASKS: SpiMasks = SpiMasks { read: 0x80, write: 0x00, inc: 0x40 };
/// Longer than any packet takes; past this the radio is stuck.
const TX_TIMEOUT: Duration = Duration::from_millis(1000);
const RADIO_RETRY: Duration = Duration::from_millis(1000);

type RadioDriver = Sx127xDriver<SpiBus<board::SpiDev<Sx127x>>>;

#[static_task(fault_policy = Restart, stack_size = 4096)]
#[sends(crate::SPI_EVENTS)]
#[receives(crate::RADIO_COMMANDS)]
pub async fn spi_devices(tx: Sender<SensorEvent>, commands: Receiver<RadioCommand>) {
    let mut high_g = None;
    let mut high_g_due = Schedule::every_us(h3lis331dl::SAMPLE_PERIOD_US);
    let mut radio = Radio::new();

    loop {
        if high_g_due.due() {
            let reading = read_or_reopen(
                &mut high_g,
                || H3lis331dlDriver::new(SpiBus::new(board::high_g(), HIGH_G_MASKS)),
                |d| d.read(),
            );
            let data = match reading {
                Reading::Sample(v) => Some(SensorData::HighG(v)),
                Reading::Opened => None,
                Reading::Fault => Some(SensorData::Fault(Part::HighG)),
            };
            if let Some(data) = data {
                send_or_drop(&tx, SensorEvent { t_us: now_us(), data }).await;
            }
        }

        // leave the next command in the mailbox until this one is dealt with
        if radio.pending.is_none() {
            radio.pending = commands.try_recv_without_waiting().ok();
        }
        if radio.service().is_err() {
            send_or_drop(&tx, SensorEvent { t_us: now_us(), data: SensorData::Fault(Part::Radio) }).await;
        }

        Timer::at(high_g_due.next).await;
    }
}

struct Radio {
    driver: Option<RadioDriver>,
    pending: Option<RadioCommand>,
    frequency: Option<u32>,
    power: Option<i8>,
    sending_since: Option<Instant>,
    retry_at: Instant,
}

impl Radio {
    fn new() -> Self {
        Radio { driver: None, pending: None, frequency: None, power: None, sending_since: None, retry_at: Instant::now() }
    }

    /// Finish the current packet, then start the next command. On any error, or a packet that
    /// never finishes, the radio is reset and set up again.
    fn service(&mut self) -> Result<(), ()> {
        let result = self.step();
        if result.is_err() {
            self.driver = None;
            self.sending_since = None;
            self.retry_at = Instant::now() + RADIO_RETRY;
            // a packet that failed is out of date by the time the radio is back
            if matches!(self.pending, Some(RadioCommand::Send { .. })) {
                self.pending = None;
            }
        }
        result
    }

    fn step(&mut self) -> Result<(), ()> {
        if self.driver.is_none() {
            if Instant::now() < self.retry_at {
                return Ok(());
            }
            self.driver = Some(open_radio(self.frequency, self.power)?);
        }
        let Some(driver) = &mut self.driver else { return Ok(()) };

        if !driver.is_done().map_err(drop)? {
            return match self.sending_since {
                Some(t) if t.elapsed() > TX_TIMEOUT => Err(()),
                _ => Ok(()),
            };
        }
        self.sending_since = None;

        match self.pending {
            Some(RadioCommand::Send { len, bytes }) => {
                driver.send(&bytes[..len as usize]).map_err(drop)?;
                self.sending_since = Some(Instant::now());
            }
            Some(RadioCommand::SetFrequency(hz)) => {
                self.frequency = Some(hz);
                driver.set_frequency(hz).map_err(drop)?;
            }
            Some(RadioCommand::SetPower(dbm)) => {
                self.power = Some(dbm);
                driver.set_power(dbm).map_err(drop)?;
            }
            None => {}
        }
        self.pending = None;
        Ok(())
    }
}

fn open_radio(frequency: Option<u32>, power: Option<i8>) -> Result<RadioDriver, ()> {
    let bus = SpiBus::new(board::radio(), sx127x::MASKS);
    let mut driver = Sx127xDriver::new(bus, &mut board::radio_reset(), &mut board::Delay).map_err(drop)?;
    if let Some(hz) = frequency {
        driver.set_frequency(hz).map_err(drop)?;
    }
    if let Some(dbm) = power {
        driver.set_power(dbm).map_err(drop)?;
    }
    Ok(driver)
}
