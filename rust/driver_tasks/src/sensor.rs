//! Helpers shared by the sensor tasks.

use strangelove::time::{Duration, Instant};

pub enum Reading<T> {
    Sample(T),
    /// just (re)configured, first sample next time
    Opened,
    Fault,
}

/// Read a sensor. After any error the driver is thrown away and set up from scratch on the next
/// call, so a sensor that lost power comes back configured.
pub fn read_or_reopen<D, T, E>(
    slot: &mut Option<D>,
    open: impl FnOnce() -> Result<D, E>,
    read: impl FnOnce(&mut D) -> Result<T, E>,
) -> Reading<T> {
    match slot {
        Some(driver) => match read(driver) {
            Ok(v) => Reading::Sample(v),
            Err(_) => {
                *slot = None;
                Reading::Fault
            }
        },
        None => match open() {
            Ok(driver) => {
                *slot = Some(driver);
                Reading::Opened
            }
            Err(_) => Reading::Fault,
        },
    }
}

/// When a sensor is next due.
pub struct Schedule {
    pub next: Instant,
    period: Duration,
}

impl Schedule {
    pub fn every_us(us: u32) -> Self {
        Schedule { next: Instant::now(), period: Duration::from_micros(us as u64) }
    }

    /// True once per period. Running late skips samples instead of bunching them up.
    pub fn due(&mut self) -> bool {
        let now = Instant::now();
        if now < self.next {
            return false;
        }
        self.next += self.period;
        if self.next <= now {
            self.next = now + self.period;
        }
        true
    }

    /// Wait a full period from now, for a sensor that needs that long after each read.
    pub fn restart(&mut self) {
        self.next = Instant::now() + self.period;
    }
}
