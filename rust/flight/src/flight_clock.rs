//! Flight timer: `fltTime` in the C++ (main .ino:1110, 1144-1146).
//! Microsecond clock arithmetic wraps like `micros()` does (every ~71.6 minutes).

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct FlightClock {
    /// loop clock at liftoff (`fltTime.liftoff` / `padTime`)
    pub liftoff_us: Option<u32>,
    previous_us: u32,
    /// microseconds since liftoff (`fltTime.timeCurrent`)
    pub flight_time_us: u32,
    /// last tick's step (`fltTime.dt`)
    pub dt_us: u32,
}

impl FlightClock {
    pub fn new() -> Self {
        Self::default()
    }

    /// Liftoff detected at loop time `now_us`. The first `advance` in the same loop gives dt = 0.
    pub fn start(&mut self, now_us: u32) {
        self.liftoff_us = Some(now_us);
        self.previous_us = now_us;
    }

    pub fn running(&self) -> bool {
        self.liftoff_us.is_some()
    }

    /// Advance to `now_us`. Returns dt, or `None` before liftoff.
    pub fn advance(&mut self, now_us: u32) -> Option<u32> {
        self.liftoff_us?;
        self.dt_us = now_us.wrapping_sub(self.previous_us);
        self.flight_time_us = self.flight_time_us.wrapping_add(self.dt_us);
        self.previous_us = now_us;
        Some(self.dt_us)
    }

    /// False-liftoff reset (`fltTime.timeCurrent = 0`, `events.liftoff = false`).
    pub fn reset(&mut self) {
        *self = FlightClock::new();
    }

    /// Stop at touchdown/timeout (`events.liftoff = false`); flight time is kept.
    pub fn stop(&mut self) {
        self.liftoff_us = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn not_running_before_liftoff() {
        let mut c = FlightClock::new();
        assert_eq!(c.advance(1000), None);
        assert_eq!(c.flight_time_us, 0);
    }

    #[test]
    fn counts_from_liftoff() {
        let mut c = FlightClock::new();
        c.start(5_000);
        assert_eq!(c.advance(5_000), Some(0));
        assert_eq!(c.advance(6_000), Some(1_000));
        assert_eq!(c.advance(8_500), Some(2_500));
        assert_eq!(c.flight_time_us, 3_500);
    }

    #[test]
    fn survives_micros_wraparound() {
        let mut c = FlightClock::new();
        c.start(u32::MAX - 499);
        assert_eq!(c.advance(500), Some(1_000));
        assert_eq!(c.flight_time_us, 1_000);
    }

    #[test]
    fn reset_and_stop() {
        let mut c = FlightClock::new();
        c.start(0);
        c.advance(10_000);
        c.stop();
        assert!(!c.running());
        assert_eq!(c.flight_time_us, 10_000);
        c.reset();
        assert_eq!(c.flight_time_us, 0);
    }
}
