//! Pyro continuity check: `checkPyroContinuity()` (main .ino:1506-1585).
//!
//! Before liftoff, each loop reads the four continuity pins and works out the pre-flight
//! report: which charges are connected, whether one with a job is missing (error), and the
//! beep / report codes. A two-stage or airstart profile with none of its extra charges
//! connected falls back to single stage.

use crate::settings::{FlightProfile, PyroRole, Settings, N};

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Continuity {
    /// latest pin readings, pyro1..pyro4 (`pyroN.contStatus`)
    pub status: [bool; N],
    // which jobs have had continuity at some point on the pad (latched, like the C++)
    pub apogee: bool,
    pub main: bool,
    pub booster_sep: bool,
    pub upper_stage: bool,
    pub airstart1: bool,
    pub airstart2: bool,
    pub no_func: bool,
    /// a pyro with a job has no continuity (latched)
    pub error: bool,
    /// sent in the pre-flight telemetry packet
    pub report_code: u8,
    /// number of beeps in the pre-flight continuity report
    pub beep_code: u8,
}

/// What `checkPyroContinuity` changed outside the continuity struct.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ContinuityEffects {
    /// the profile fell back to single stage; `settings` was updated
    pub downgraded_to_single: bool,
    /// `postFlightCode = 1` (single-stage report, no error)
    pub post_flight_code_1: bool,
}

impl Continuity {
    /// One loop's check. `liftoff` = `events.liftoff`; after liftoff only `status` updates.
    /// May rewrite `settings.flight_profile` and `settings.pyro_roles` (fallback to single stage).
    pub fn check(
        &mut self,
        status: [bool; N],
        settings: &mut Settings,
        report_style: char,
        liftoff: bool,
    ) -> ContinuityEffects {
        self.status = status;
        let mut fx = ContinuityEffects::default();
        if liftoff {
            return fx;
        }

        for (i, &connected) in status.iter().enumerate() {
            if !connected {
                continue;
            }
            match settings.pyro_roles[i] {
                PyroRole::Main => self.main = true,
                PyroRole::Apogee => self.apogee = true,
                PyroRole::SustainerIgnition => self.upper_stage = true,
                PyroRole::BoosterSeparation => self.booster_sep = true,
                PyroRole::Airstart1 => self.airstart1 = true,
                PyroRole::Airstart2 => self.airstart2 = true,
                PyroRole::None => self.no_func = true,
            }
        }

        let complex = matches!(settings.flight_profile, FlightProfile::TwoStage { .. } | FlightProfile::AirStart { .. });
        if complex && !self.upper_stage && !self.booster_sep && !self.airstart1 && !self.airstart2 {
            settings.flight_profile = FlightProfile::Single;
            for role in settings.pyro_roles.iter_mut() {
                if matches!(role, PyroRole::SustainerIgnition | PyroRole::BoosterSeparation | PyroRole::Airstart1 | PyroRole::Airstart2) {
                    *role = PyroRole::None;
                }
            }
            fx.downgraded_to_single = true;
        }

        for (i, &connected) in status.iter().enumerate() {
            if !connected && settings.pyro_roles[i] != PyroRole::None {
                self.error = true;
                self.report_code = i as u8 + 1;
                self.beep_code = i as u8 + 1;
            }
        }
        if status.iter().all(|c| !c) {
            self.report_code = 0;
            self.beep_code = 1;
        }

        let single = matches!(settings.flight_profile, FlightProfile::Single | FlightProfile::Booster);
        if !self.error && single {
            if self.main && self.apogee {
                (self.beep_code, self.report_code) = (3, 9);
            } else if self.main {
                (self.beep_code, self.report_code) = (2, 8);
            } else if self.apogee {
                (self.beep_code, self.report_code) = (1, 7);
            }
            fx.post_flight_code_1 = true;
        }
        if !self.error && matches!(settings.flight_profile, FlightProfile::TwoStage { .. }) {
            if self.booster_sep && self.upper_stage && self.apogee && self.main {
                (self.beep_code, self.report_code) = (4, 6);
            } else if self.upper_stage && self.apogee && self.main {
                (self.beep_code, self.report_code) = (3, 5);
            }
        }
        if !self.error && matches!(settings.flight_profile, FlightProfile::AirStart { .. }) {
            if self.airstart1 && self.airstart2 && self.apogee && self.main {
                (self.beep_code, self.report_code) = (4, 6);
            } else if self.airstart1 && self.apogee && self.main {
                (self.beep_code, self.report_code) = (3, 5);
            }
        }

        // Marsa-style report: 2 beeps good, 1 beep error
        if report_style == 'M' {
            self.beep_code = if self.error { 1 } else { 2 };
        }
        fx
    }

    pub fn any_connected(&self) -> bool {
        self.status.iter().any(|c| *c)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn single() -> Settings {
        Settings::default() // pyro3 apogee, pyro4 main
    }

    fn two_stage() -> Settings {
        Settings {
            flight_profile: FlightProfile::TwoStage { booster_separation_delay_us: 500_000, sustainer_fire_delay_us: 500_000 },
            pyro_roles: [PyroRole::BoosterSeparation, PyroRole::SustainerIgnition, PyroRole::Apogee, PyroRole::Main],
            ..Settings::default()
        }
    }

    #[test]
    fn single_stage_both_charges() {
        let mut c = Continuity::default();
        let mut s = single();
        let fx = c.check([false, false, true, true], &mut s, 'P', false);
        assert!(!c.error);
        assert_eq!((c.beep_code, c.report_code), (3, 9));
        assert!(fx.post_flight_code_1);
    }

    #[test]
    fn single_stage_main_only_is_an_error() {
        // apogee (pyro3) has a job but no continuity
        let mut c = Continuity::default();
        let mut s = single();
        c.check([false, false, false, true], &mut s, 'P', false);
        assert!(c.error);
        assert_eq!((c.beep_code, c.report_code), (3, 3));
    }

    #[test]
    fn nothing_connected() {
        let mut c = Continuity::default();
        let mut s = single();
        c.check([false; 4], &mut s, 'P', false);
        assert!(c.error);
        assert_eq!((c.beep_code, c.report_code), (1, 0));
    }

    #[test]
    fn two_stage_all_connected() {
        let mut c = Continuity::default();
        let mut s = two_stage();
        let fx = c.check([true; 4], &mut s, 'P', false);
        assert!(!fx.downgraded_to_single);
        assert!(!c.error);
        assert_eq!((c.beep_code, c.report_code), (4, 6));
    }

    #[test]
    fn two_stage_without_extra_charges_falls_back_to_single() {
        let mut c = Continuity::default();
        let mut s = two_stage();
        let fx = c.check([false, false, true, true], &mut s, 'P', false);
        assert!(fx.downgraded_to_single);
        assert_eq!(s.flight_profile, FlightProfile::Single);
        assert_eq!(s.pyro_roles, [PyroRole::None, PyroRole::None, PyroRole::Apogee, PyroRole::Main]);
        assert!(!c.error);
        assert_eq!((c.beep_code, c.report_code), (3, 9));
    }

    #[test]
    fn marsa_style() {
        let mut c = Continuity::default();
        let mut s = single();
        c.check([false, false, true, true], &mut s, 'M', false);
        assert_eq!(c.beep_code, 2);
        let mut c = Continuity::default();
        c.check([false; 4], &mut s, 'M', false);
        assert_eq!(c.beep_code, 1);
    }

    #[test]
    fn after_liftoff_only_status_updates() {
        let mut c = Continuity::default();
        let mut s = single();
        c.check([false, false, true, true], &mut s, 'P', false);
        let before = c;
        c.check([false; 4], &mut s, 'P', true);
        assert_eq!(c.status, [false; 4]);
        assert_eq!(c.beep_code, before.beep_code);
        assert!(!c.error);
    }

    #[test]
    fn flags_latch_once_seen() {
        let mut c = Continuity::default();
        let mut s = single();
        c.check([false, false, true, true], &mut s, 'P', false);
        c.check([false, false, true, false], &mut s, 'P', false);
        assert!(c.main); // latched
        assert!(c.error); // but main's pin is now open
    }
}
