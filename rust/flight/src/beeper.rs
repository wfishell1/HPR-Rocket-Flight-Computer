//! Beeper: the beep-code state machine at the end of `loop()` (main .ino:1320-1376) and
//! `parseBeep()` (:1498-1504).
//!
//! Modes, in priority order each loop:
//! 1. pre-flight continuity-error alarm (50 fast beeps), alternating with
//! 2. pre-flight continuity report (`beep_code` medium beeps, long pause)
//! 3. in-flight live-pyro warning (50 fast beeps, 3 s pause)
//! 4. post-flight max velocity / max altitude digits (a 0 digit is 10 beeps)
//!
//! Change from the C++: the beep counter is reset when post-flight reporting starts.
//! The original carries over the live-pyro alarm's count, so the first digit can run to
//! ~250 beeps before the uint8_t counter wraps back to the digit.

use crate::continuity::Continuity;

pub const SHORT_BEEP_DELAY_US: u32 = 100_000;
pub const LONG_BEEP_DELAY_US: u32 = 800_000;
pub const ALARM_BEEP_DELAY_US: u32 = 10_000;
pub const ALARM_BEEP_LEN_US: u32 = 10_000;
pub const MED_BEEP_LEN_US: u32 = 100_000;
pub const DIGIT_SET_PAUSE_US: u32 = 3_000_000;
const ALARM_COUNT: u8 = 50;

/// Split a number into digits, least significant first; zeros after the leading digit
/// become 10 so they can be beeped (`parseBeep`).
pub fn parse_beep<const L: usize>(mut value: u32) -> [u8; L] {
    let mut out = [0u8; L];
    let mut seen = false;
    for i in (0..L).rev() {
        let p = 10u32.pow(i as u32);
        out[i] = (value / p) as u8;
        value -= out[i] as u32 * p;
        if !seen && out[i] > 0 {
            seen = true;
        }
        if seen && out[i] == 0 {
            out[i] = 10;
        }
    }
    out
}

/// Number of digits once leading zeros are dropped (at least 1).
fn significant<const L: usize>(digits: &[u8; L]) -> usize {
    let mut n = L;
    while n > 1 && digits[n - 1] == 0 {
        n -= 1;
    }
    n
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Beeper {
    /// pin state (`beep`)
    pub on: bool,
    beep_len: u32,
    beep_delay: u32,
    time_beep_start: u32,
    time_last_beep_end: u32,
    counter: u8,
    code: u8,
    posn: usize,
    cont_mode: bool,
    alarm_mode: bool,
    /// in-flight warning: live pyros at liftoff (`livePyroAlarm`)
    pub live_pyro_alarm: bool,
    alt_mode: bool,
    vel_mode: bool,
    /// post-flight reporting has started (`fileClose`)
    pub post_flight: bool,
    pub max_alt_digits: [u8; 6],
    pub max_vel_digits: [u8; 4],
    alt_digits: usize,
    vel_digits: usize,
}

impl Beeper {
    /// After setup: report `cont_beep_code` (`beepCode = cont.beepCode`, long delay first).
    pub fn new(cont_beep_code: u8) -> Self {
        Beeper {
            on: false,
            beep_len: 0,
            beep_delay: LONG_BEEP_DELAY_US,
            time_beep_start: 0,
            time_last_beep_end: 0,
            counter: 0,
            code: cont_beep_code,
            posn: 0,
            cont_mode: true,
            alarm_mode: false,
            live_pyro_alarm: false,
            alt_mode: false,
            vel_mode: false,
            post_flight: false,
            max_alt_digits: [0; 6],
            max_vel_digits: [0; 4],
            alt_digits: 6,
            vel_digits: 4,
        }
    }

    /// Start reporting max altitude then max velocity, in display units (ft or m).
    pub fn start_post_flight(&mut self, max_alt: u32, max_vel: u32) {
        self.max_alt_digits = parse_beep(max_alt);
        self.max_vel_digits = parse_beep(max_vel);
        // a value of 0 would leave a 0-beep digit that never ends; beep it as 10 like other zeros
        if max_alt == 0 {
            self.max_alt_digits[0] = 10;
        }
        if max_vel == 0 {
            self.max_vel_digits[0] = 10;
        }
        self.on = false;
        self.alt_digits = significant(&self.max_alt_digits);
        self.vel_digits = significant(&self.max_vel_digits);
        self.posn = self.alt_digits;
        self.code = self.max_alt_digits[self.posn - 1];
        self.counter = 0;
        self.alt_mode = true;
        self.vel_mode = false;
        self.cont_mode = false;
        self.alarm_mode = false;
        self.live_pyro_alarm = false;
        self.beep_delay = LONG_BEEP_DELAY_US;
        self.post_flight = true;
    }

    fn start_beep(&mut self, now: u32, len: u32, delay: u32) {
        self.on = true;
        self.beep_len = len;
        self.beep_delay = delay;
        self.time_beep_start = now;
        self.counter = self.counter.wrapping_add(1);
    }

    fn ready(&self, now: u32) -> bool {
        !self.on && now.wrapping_sub(self.time_last_beep_end) > self.beep_delay
    }

    /// One loop. `pre_liftoff` = `events.preLiftoff`. Returns the pin state.
    pub fn tick(&mut self, now: u32, pre_liftoff: bool, report_style: char, cont: &Continuity) -> bool {
        // pre-flight continuity-error alarm
        if pre_liftoff && report_style != 'M' && self.alarm_mode && self.ready(now) {
            self.start_beep(now, ALARM_BEEP_LEN_US, ALARM_BEEP_DELAY_US);
            if self.counter == self.code {
                self.counter = 0;
                self.cont_mode = true;
                self.alarm_mode = false;
                self.code = cont.beep_code;
                self.beep_delay = LONG_BEEP_DELAY_US;
            }
        }

        // pre-flight continuity report
        if pre_liftoff && self.cont_mode && self.ready(now) {
            self.start_beep(now, MED_BEEP_LEN_US, SHORT_BEEP_DELAY_US);
            if self.counter == self.code {
                self.counter = 0;
                self.beep_delay = LONG_BEEP_DELAY_US;
                if cont.error && report_style != 'M' {
                    self.alarm_mode = true;
                    self.cont_mode = false;
                    self.code = ALARM_COUNT;
                }
            }
        }

        // in-flight live-pyro warning
        if self.live_pyro_alarm && self.ready(now) {
            self.code = ALARM_COUNT;
            self.start_beep(now, ALARM_BEEP_LEN_US, ALARM_BEEP_DELAY_US);
            if self.counter == self.code {
                self.counter = 0;
                self.beep_delay = DIGIT_SET_PAUSE_US;
            }
        }

        // post-flight max velocity
        if self.post_flight && self.vel_mode && self.ready(now) {
            self.code = self.max_vel_digits[self.posn - 1];
            self.start_beep(now, MED_BEEP_LEN_US, SHORT_BEEP_DELAY_US);
            if self.counter == self.code {
                self.counter = 0;
                self.beep_delay = LONG_BEEP_DELAY_US;
                self.posn -= 1;
                if self.posn == 0 {
                    self.vel_mode = false;
                    self.alt_mode = true;
                    self.posn = self.alt_digits;
                    self.beep_delay = DIGIT_SET_PAUSE_US;
                }
            }
        }

        // post-flight max altitude
        if self.post_flight && self.alt_mode && self.ready(now) {
            self.code = self.max_alt_digits[self.posn - 1];
            self.start_beep(now, MED_BEEP_LEN_US, SHORT_BEEP_DELAY_US);
            if self.counter == self.code {
                self.counter = 0;
                self.beep_delay = LONG_BEEP_DELAY_US;
                self.posn -= 1;
                if self.posn == 0 {
                    self.alt_mode = false;
                    self.vel_mode = true;
                    self.posn = self.vel_digits;
                    self.beep_delay = DIGIT_SET_PAUSE_US;
                }
            }
        }

        // stop the beep
        if self.on && now.wrapping_sub(self.time_beep_start) > self.beep_len {
            self.on = false;
            self.time_beep_start = 0;
            self.time_last_beep_end = now;
        }
        self.on
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Run for `secs` in 1 ms steps; return the lengths (in loops) of each beep and gap.
    fn run(b: &mut Beeper, start: u32, secs: u32, pre_liftoff: bool, cont: &Continuity) -> (u32, Vec<u32>) {
        let mut beeps = 0;
        let mut gaps = Vec::new();
        let mut was_on = false;
        let mut off_since = start;
        let mut t = start;
        for _ in 0..secs * 1000 {
            let on = b.tick(t, pre_liftoff, 'P', cont);
            if on && !was_on {
                beeps += 1;
                gaps.push((t - off_since) / 1000);
            }
            if !on && was_on {
                off_since = t;
            }
            was_on = on;
            t += 1000;
        }
        (beeps, gaps)
    }

    #[test]
    fn parse_beep_digits() {
        assert_eq!(parse_beep::<6>(4503), [3, 10, 5, 4, 0, 0]);
        assert_eq!(parse_beep::<4>(612), [2, 1, 6, 0]);
        assert_eq!(parse_beep::<6>(100), [10, 10, 1, 0, 0, 0]);
        assert_eq!(parse_beep::<4>(0), [0, 0, 0, 0]);
        assert_eq!(parse_beep::<6>(999_999), [9; 6]);
    }

    #[test]
    fn preflight_reports_continuity_code_in_groups() {
        let cont = Continuity { beep_code: 3, ..Default::default() };
        let mut b = Beeper::new(3);
        // a group is 3 x (100 ms on + 100 ms off) then an 800 ms pause: 1.4 s per group
        let (beeps, gaps) = run(&mut b, 1_000_000, 4, true, &cont);
        assert!(beeps >= 6 && beeps <= 12, "beeps {}", beeps);
        assert!(gaps.iter().skip(1).any(|g| *g >= 800), "long pause between groups: {:?}", gaps);
    }

    #[test]
    fn continuity_error_alternates_with_alarm() {
        let cont = Continuity { beep_code: 2, error: true, ..Default::default() };
        let mut b = Beeper::new(2);
        let (beeps, _) = run(&mut b, 1_000_000, 4, true, &cont);
        // 2 report beeps + 50 alarm beeps per cycle
        assert!(beeps > 50, "beeps {}", beeps);
    }

    #[test]
    fn silent_in_flight_without_live_pyros() {
        let cont = Continuity::default();
        let mut b = Beeper::new(3);
        let (beeps, _) = run(&mut b, 1_000_000, 3, false, &cont);
        assert_eq!(beeps, 0);
    }

    #[test]
    fn live_pyro_alarm_in_flight() {
        let cont = Continuity::default();
        let mut b = Beeper::new(3);
        b.live_pyro_alarm = true;
        let (beeps, _) = run(&mut b, 1_000_000, 3, false, &cont);
        assert!(beeps >= 50);
    }

    #[test]
    fn post_flight_beeps_altitude_then_velocity() {
        let cont = Continuity::default();
        let mut b = Beeper::new(3);
        b.live_pyro_alarm = true;
        run(&mut b, 0, 1, false, &cont); // leaves the beep counter part-way through the alarm
        b.start_post_flight(21, 3); // altitude "2","1" then velocity "3"
        assert!(!b.live_pyro_alarm);
        let (beeps, gaps) = run(&mut b, 2_000_000, 12, false, &cont);
        // first cycle: 2 + 1 altitude beeps, 3 s pause, 3 velocity beeps, 3 s pause, ...
        let first_cycle: u32 = 2 + 1 + 3;
        assert!(beeps >= first_cycle, "beeps {}", beeps);
        assert!(gaps.iter().filter(|g| **g >= 3000).count() >= 1, "{:?}", gaps);
        // counter reset fix: the first altitude digit is 2 beeps, not ~250
        assert!(beeps < 30, "beeps {}", beeps);
    }

    #[test]
    fn zero_altitude_does_not_underflow() {
        let mut b = Beeper::new(1);
        b.start_post_flight(0, 0);
        let cont = Continuity::default();
        run(&mut b, 0, 2, false, &cont);
    }
}
