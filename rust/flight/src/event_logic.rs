use crate::settings::{AirstartTrigger, FlightProfile, PyroRole, Settings, N, SensorInputs,RadioEvent};
use log::{debug};
//states the flight can be in. 
//traking stateful approach
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub enum Phase{
    #[default]
    Pad,
    Boost,
    BurnoutCheck,
    Coast,
    Apogee,
    Drogue,
    Main,
    Landed,
    TimedOut,
}

//Motor Stage 
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MotorStage {
    fire_check_time: Option<u32>,
    fire_time: Option<u32>,
    ignition_time: Option<u32>,
    burnout_check_time: Option<u32>,
    burnout_time: Option<u32>,
}

//Stage rockets
//FUTURE SHOULD ASSERT EQUIVLANCY BETWEN THE STAGESTAGE AND THE SETTINGS FLIGHT PROFILE
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum StageState {
    Single,                                                                  // nothing
    TwoStage { booster_separation_time: Option<u32>, sustainer: MotorStage },
    AirStart { airstart1: MotorStage, airstart2: MotorStage },
    Booster,
}
//for comparing and extracting ouptut for validating equivlance
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TickOutput{
    pub event: Option<RadioEvent>,
    pub sync_sd: bool,
    pub reset: bool,
    pub pyros: [bool; N],
}

#[derive(Clone, Copy)]
pub struct Flight{
    pub flight_phase: Phase,
    pub false_liftoff_check: bool,
    stages: StageState,
    pub pyro_n: [(bool, u32); N],
    pub sync_apogee: bool,
    pub sync_mains: bool,
    pub settings: Settings,
    pub flight_end_time_us: Option<u32>,
    sensor_history:  [SensorInputs;2],
    inflight_recovery: u32,
    burnout_time: u32,
    apogee_time: Option<u32>,
    apogee_fire_time: Option<u32>,
    main_deploy_time: Option<u32>,
}
impl Flight{
    /// A new flight sitting on the pad with every pyro off.
    pub fn new(settings: Settings) -> Self {
        Flight {
            flight_phase: Phase::Pad,
            false_liftoff_check: false,
            stages: match settings.flight_profile{
                FlightProfile::Single => StageState::Single,
                FlightProfile::Booster => StageState::Booster,
                FlightProfile::TwoStage{ .. } => StageState::TwoStage{
                    booster_separation_time: None,
                    sustainer: MotorStage::default()
                },
                FlightProfile::AirStart{ .. } => StageState::AirStart{
                    airstart1: MotorStage::default(),
                    airstart2: MotorStage::default(),
                },

            },
            pyro_n: [(false, 0); N],
            sync_apogee: false,
            sync_mains: false,
            settings,
            flight_end_time_us: None,
            sensor_history: [SensorInputs::default(); 2],
            inflight_recovery: 0,
            burnout_time: 0,
            apogee_time: None,
            apogee_fire_time: None,
            main_deploy_time: None,
        }
    }
    //global pyro check
    fn pyro_global(&self)-> bool{
        for pyro in self.pyro_n{
            if pyro.0{
                return true;
            }
        }
        false
    }
    //check the timeout logic for flying
    //need to add the GPS logic which will be added in another struct
    //need adequate testing here
    pub fn timeout_check(&mut self) -> Option<RadioEvent>{
        let pyro: bool = self.pyro_global();
        if pyro==false && !matches!(self.flight_phase, Phase::Pad | Phase::Landed | Phase::TimedOut) 
        && self.sensor_history[0].flight_time_us > self.settings.rcd_time_us{
            self.flight_phase=Phase::TimedOut;
            self.flight_end_time_us = Some(self.sensor_history[0].flight_time_us);
            //booster profile sends its own event
            if self.settings.flight_profile == FlightProfile::Booster{
                return Some(RadioEvent::BoosterTimeLimit);
            }
            return Some(RadioEvent::TimeLimit);
        }
        None
    }
    //liftoff detection
    //flight_time_us is expected to count from this liftoff (fltTime.liftoff), the caller zeroes it
    pub fn liftoff_check(&mut self) -> Option<RadioEvent>{
        if self.flight_phase==Phase::Pad && self.sensor_history[0].accel_z > self.settings.g_trigger_counts{
            self.flight_phase=Phase::Boost;
            self.false_liftoff_check=true;
            return Some(RadioEvent::Liftoff);
        }
        None
    }
    pub fn update_current_info(&mut self, current_input: &SensorInputs){
        self.sensor_history[1]=self.sensor_history[0];
        self.sensor_history[0]=*current_input;
    }
    pub fn false_trigger(&mut self) -> Option<RadioEvent>{
        if self.false_liftoff_check{
            if self.sensor_history[0].flight_time_us > self.settings.detect_liftoff_time_us
            || self.sensor_history[0].accel_vel> self.settings.threshold_vel_mps
            || self.sensor_history[0].accel_alt > self.settings.threshold_alt_m {
                self.false_liftoff_check=false;
            }
            if self.sensor_history[0].accel_z < self.settings.g_trigger_counts
            && self.sensor_history[0].accel_vel < self.settings.threshold_vel_mps
            && self.sensor_history[0].flight_time_us > self.settings.clear_rail_time_us {
                if self.settings.test_mode{
                    debug!("False Trigger Reset");
                }
                *self = Flight::new(self.settings);
                //booster profile sends its own event
                if self.settings.flight_profile == FlightProfile::Booster{
                    return Some(RadioEvent::BoosterPreflight);
                }
                return Some(RadioEvent::Preflight);
            }
        }
        None
    }
    pub fn booster_burnout(&mut self) -> Option<RadioEvent>{
        if self.flight_phase==Phase::Boost && self.sensor_history[0].accel_z<=0{
            self.flight_phase=Phase::BurnoutCheck;
            self.burnout_time=self.sensor_history[0].flight_time_us;
            return Some(RadioEvent::BoosterBurnout);
        }
        None
    }
    pub fn booster_motor_burp(&mut self) -> Option<RadioEvent>{
        if self.flight_phase==Phase::BurnoutCheck{
            if self.sensor_history[0].flight_time_us - self.burnout_time>self.settings.booster_burp_time_us(){
                self.flight_phase=Phase::Coast;
            }
            else if !self.settings.test_mode && self.sensor_history[0].accel_z>0{
                self.flight_phase=Phase::Boost;
                return Some(RadioEvent::Liftoff);
            }
        }
        None
        }
    fn fire_pyros(&mut self, role: PyroRole) {
        let now = self.sensor_history[0].flight_time_us;
        for i in 0..N {
            if self.settings.pyro_roles[i] == role {
                self.pyro_n[i] = (true, now);
            }
        }
    }
    pub fn two_stage_flight_check_fire_seperation_charge(&mut self) -> Option<RadioEvent>{
        if let (FlightProfile::TwoStage{booster_separation_delay_us, ..}, StageState::TwoStage{booster_separation_time, ..}) = (self.settings.flight_profile, &mut self.stages){
            if booster_separation_time.is_none() && self.flight_phase==Phase::Coast && !self.false_liftoff_check
            && self.sensor_history[0].flight_time_us - self.burnout_time > booster_separation_delay_us{
                *booster_separation_time=Some(self.sensor_history[0].flight_time_us);
            }
            else{
                return None;
            }
        }
        else{
            return None;
        }
        self.fire_pyros(PyroRole::BoosterSeparation); // firePyros('B')
        Some(RadioEvent::EjectBooster)
    }
    pub fn trigger(&mut self) -> Option<PyroRole>{
        //Single has no upper motor thus no trigger same for booster
        let now = self.sensor_history[0].flight_time_us;
        if let (FlightProfile::TwoStage{sustainer_fire_delay_us, ..},
            StageState::TwoStage{booster_separation_time, sustainer}) = (self.settings.flight_profile, &self.stages){
                if sustainer.fire_check_time.is_none() && (self.flight_phase < Phase::Apogee || self.settings.test_mode)
                && !self.pyro_global() && booster_separation_time.is_some()
                && now - booster_separation_time.unwrap() > sustainer_fire_delay_us{
                    return Some(PyroRole::SustainerIgnition);
                }
        }
        else if let (FlightProfile::AirStart{airstart1: as1_cfg, airstart2: as2_cfg, ..},
        StageState::AirStart{airstart1, airstart2}) = (self.settings.flight_profile, &self.stages){
            if airstart1.fire_check_time.is_none()
            && ((as1_cfg.trigger == AirstartTrigger::Ignition
                && !self.false_liftoff_check
                && now > as1_cfg.delay_us)
            || (as1_cfg.trigger == AirstartTrigger::Burnout
                && self.flight_phase >= Phase::BurnoutCheck
                && now - self.burnout_time > as1_cfg.delay_us)){
                return Some(PyroRole::Airstart1);
            }
            if airstart2.fire_check_time.is_none() && self.flight_phase < Phase::Apogee
            && ((as2_cfg.trigger == AirstartTrigger::Ignition
                && airstart1.ignition_time.is_some()
                && now - airstart1.ignition_time.unwrap() > as2_cfg.delay_us)
            || (as2_cfg.trigger == AirstartTrigger::Burnout
                && airstart1.burnout_time.is_some()
                && now - airstart1.burnout_time.unwrap() > as2_cfg.delay_us)){
                return Some(PyroRole::Airstart2);
            }
        }
        None

    }

    pub fn fire_decision(&mut self) -> Option<RadioEvent>{
        //which motor is ready, None means not time yet (or Single/Booster)
        let role = match self.trigger(){
            Some(role) => role,
            None => return None,
        };
        let now = self.sensor_history[0].flight_time_us;
        let alt_ok = self.sensor_history[0].alt_ok;
        let rotn_ok = self.sensor_history[0].rotn_ok;
        //grab the motor that triggered and its fire event
        let (motor, fire_event) = match (role, &mut self.stages){
            (PyroRole::SustainerIgnition, StageState::TwoStage{sustainer, ..}) => (sustainer, RadioEvent::FireSustainer),
            (PyroRole::Airstart1, StageState::AirStart{airstart1, ..}) => (airstart1, RadioEvent::FireAirstart1),
            (PyroRole::Airstart2, StageState::AirStart{airstart2, ..}) => (airstart2, RadioEvent::FireAirstart2),
            _ => return None,
        };
        motor.fire_check_time = Some(now);
        if alt_ok && rotn_ok{
            motor.fire_time = Some(now);
            self.fire_pyros(role); 
            return Some(fire_event);
        }
        else if !rotn_ok && !alt_ok{
            return Some(RadioEvent::NoFireRotnAltLimit);
        }
        else if !rotn_ok{
            return Some(RadioEvent::NoFireRotnLimit);
        }
        else{
            return Some(RadioEvent::NoFireAltLimit);
        }
    }
    pub fn ignition_check(&mut self) -> Option<RadioEvent>{
        let now = self.sensor_history[0].flight_time_us;
        let accel_now = self.sensor_history[0].accel_now;
        //motors this profile has and their ignition event, Single/Booster have none
        let motors: [Option<(&mut MotorStage, RadioEvent)>; 2] = match &mut self.stages{
            StageState::TwoStage{sustainer, ..} => [Some((sustainer, RadioEvent::SustainerIgnition)), None],
            StageState::AirStart{airstart1, airstart2} => [Some((airstart1, RadioEvent::Airstart1Ignition)), Some((airstart2, RadioEvent::Airstart2Ignition))],
            _ => [None, None],
        };
        for (motor, ignition_event) in motors.into_iter().flatten(){
            if self.flight_phase < Phase::Apogee && motor.fire_time.is_some() && motor.ignition_time.is_none() && accel_now > 10.0{
                motor.ignition_time = Some(now);
                return Some(ignition_event);
            }
        }
        None
    }
    pub fn burnout_check(&mut self) -> Option<RadioEvent>{
        let now = self.sensor_history[0].flight_time_us;
        let accel_now = self.sensor_history[0].accel_now;
        let accel_z = self.sensor_history[0].accel_z;
        let burp_time = self.settings.booster_burp_time_us();
        //motors this profile has, their burnout event, and the burp window (None = sustainer rule)
        let motors: [Option<(&mut MotorStage, RadioEvent, Option<u32>)>; 2] = match &mut self.stages{
            StageState::TwoStage{sustainer, ..} => [Some((sustainer, RadioEvent::SustainerBurnout, None)), None],
            StageState::AirStart{airstart1, airstart2} => [Some((airstart1, RadioEvent::Airstart1Burnout, Some(burp_time))), Some((airstart2, RadioEvent::Airstart2Burnout, Some(burp_time)))],
            _ => [None, None],
        };
        for (motor, burnout_event, burp_window) in motors.into_iter().flatten(){
            if motor.burnout_time.is_some() || motor.ignition_time.is_none(){
                continue;
            }
            match burp_window{
                None => {
                    if self.flight_phase < Phase::Apogee && accel_now < 0.0
                    && now - motor.ignition_time.unwrap() > 100_000{
                        motor.burnout_time = Some(now);
                        return Some(burnout_event);
                    }
                }
                //thrust inside the window cancels it, surviving the window is burnout
                Some(burp) => {
                    if motor.burnout_check_time.is_none() && self.flight_phase < Phase::Apogee && accel_now < 0.0{
                        motor.burnout_check_time = Some(now);
                    }
                    if let Some(t) = motor.burnout_check_time{
                        if now < t + burp && accel_z > 0{
                            motor.burnout_check_time = None;
                        }
                        else if now > t + burp{
                            motor.burnout_check_time = None;
                            motor.burnout_time = Some(t);
                            return Some(burnout_event);
                        }
                    }
                }
            }
        }
        None
    }
    pub fn apogee_functions(&self) -> [bool; 3]{
        let accel_apogee = self.sensor_history[0].accel_vel < -10.0;
        let baro_apogee = self.sensor_history[0].baro_vel < -10.0 && self.sensor_history[0].accel_vel<70.0 && (self.sensor_history[0].baro_alt+self.sensor_history[0].baro_base_alt) <9000.0;
        let fusion_apogee = self.sensor_history[0].fusion_vel<0.0;
        [accel_apogee, baro_apogee,fusion_apogee]
    }
    pub fn check_apogee_event(&mut self) -> Option<RadioEvent>{
        if self.flight_phase == Phase::Coast && !self.pyro_global() && self.apogee_functions().contains(&true) && !self.false_liftoff_check{
            self.flight_phase = Phase::Apogee;
            self.apogee_time = Some(self.sensor_history[0].flight_time_us);
            if self.settings.flight_profile == FlightProfile::Booster{
                return Some(RadioEvent::BoosterApogee);
            }
            else{
                return Some(RadioEvent::Apogee);
            }
        }
        None
    }
    pub fn fire_apogee_charge(&mut self) -> Option<RadioEvent>{
        let now = self.sensor_history[0].flight_time_us;
        if self.flight_phase == Phase::Apogee && self.apogee_time.is_some()
        && now - self.apogee_time.unwrap() >= self.settings.apogee_delay_us{
            self.flight_phase = Phase::Drogue;
            self.apogee_fire_time = Some(now);
            self.fire_pyros(PyroRole::Apogee); // firePyros('A')
            if self.settings.flight_profile == FlightProfile::Booster{
                return Some(RadioEvent::FireBoosterApogee);
            }
            else{
                return Some(RadioEvent::FireApogee);
            }
        }
        None
    }
    pub fn sd_sync_check(&mut self) -> bool{
        let now = self.sensor_history[0].flight_time_us;
        let mut sync = false;
        if !self.settings.test_mode{
            if !self.sync_apogee && self.apogee_fire_time.is_some() && now - self.apogee_fire_time.unwrap() >= 3_000_000{
                self.sync_apogee = true;
                sync = true;
            }
            if !self.sync_mains && self.main_deploy_time.is_some() && now - self.main_deploy_time.unwrap() >= 3_000_000{
                self.sync_mains = true;
                sync = true;
            }
        }
        sync
    }
    pub fn apogee_separation_check(&self) -> Option<RadioEvent>{
        let now = self.sensor_history[0].flight_time_us;
        if self.flight_phase == Phase::Drogue && self.apogee_fire_time.is_some()
        && self.sensor_history[0].accel_z as i32 > 4 * self.settings.counts_per_g as i32
        && now - self.apogee_fire_time.unwrap() <= 2_000_000{
            if self.settings.flight_profile == FlightProfile::Booster{
                return Some(RadioEvent::BoosterSeparation);
            }
            else{
                return Some(RadioEvent::Separation);
            }
        }
        None
    }
    pub fn fire_main_charge(&mut self) -> Option<RadioEvent>{
        let now = self.sensor_history[0].flight_time_us;
        if self.flight_phase == Phase::Drogue && self.apogee_fire_time.is_some()
        && self.sensor_history[0].baro_alt < self.settings.main_deploy_alt_m
        && now - self.apogee_fire_time.unwrap() >= 1_000_000{
            self.flight_phase = Phase::Main;
            self.main_deploy_time = Some(now);
            self.fire_pyros(PyroRole::Main); // firePyros('M')
            if self.settings.flight_profile == FlightProfile::Booster{
                return Some(RadioEvent::FireBoosterMains);
            }
            else{
                return Some(RadioEvent::FireMains);
            }
        }
        None
    }
    pub fn under_chute_check(&self) -> Option<RadioEvent>{
        let now = self.sensor_history[0].flight_time_us;
        if self.main_deploy_time.is_some()
        && now - self.main_deploy_time.unwrap() > 50_000
        && now - self.main_deploy_time.unwrap() < 3_000_000
        && self.sensor_history[0].accel_now > 50.0{
            if self.settings.flight_profile == FlightProfile::Booster{
                return Some(RadioEvent::BoosterUnderChute);
            }
            else{
                return Some(RadioEvent::UnderChute);
            }
        }
        None
    }
    pub fn pyro_turn_off(&mut self){
        let now = self.sensor_history[0].flight_time_us;
        for pyro in self.pyro_n.iter_mut(){
            if pyro.0 && now - pyro.1 > self.settings.fire_time_us{
                pyro.0 = false;
            }
        }
    }
    pub fn touchdown_check(&mut self) -> Option<RadioEvent>{
        let now = self.sensor_history[0].flight_time_us;
        if self.flight_phase == Phase::Main && !self.pyro_global() && !self.settings.test_mode
        && self.sensor_history[0].baro_touchdown > self.settings.touchdown_trigger
        && self.sensor_history[0].baro_alt < 46.0{
            self.flight_phase = Phase::Landed;
            self.flight_end_time_us = Some(now);
            if self.settings.flight_profile == FlightProfile::Booster{
                return Some(RadioEvent::BoosterTouchdown);
            }
            else{
                return Some(RadioEvent::Touchdown);
            }
        }
        None
    }
    //single tick of check efvents
    pub fn check_events(&mut self, input: &SensorInputs) -> TickOutput{
        self.update_current_info(input);
        let mut out = TickOutput{event: None, sync_sd: false, reset: false, pyros: [false; N]};

        //liftoff detection runs before checkEvents() in the main loop (harness.cpp:343)
        if self.flight_phase == Phase::Pad{
            out.event = self.liftoff_check().or(out.event);
            if self.flight_phase == Phase::Pad{
                return out;
            }
        }
        if matches!(self.flight_phase, Phase::Landed | Phase::TimedOut){
            return out;
        }
        out.event = self.timeout_check().or(out.event);
        if let Some(event) = self.false_trigger(){
            out.event = Some(event);
            out.reset = true;
            return out;
        }
        out.event = self.booster_burnout().or(out.event);
        out.event = self.booster_motor_burp().or(out.event);
        out.event = self.two_stage_flight_check_fire_seperation_charge().or(out.event);
        out.event = self.fire_decision().or(out.event);
        out.event = self.ignition_check().or(out.event);
        out.event = self.burnout_check().or(out.event);
        out.event = self.check_apogee_event().or(out.event);
        out.event = self.fire_apogee_charge().or(out.event);
        out.sync_sd = self.sd_sync_check();
        out.event = self.apogee_separation_check().or(out.event);
        out.event = self.fire_main_charge().or(out.event);
        out.event = self.under_chute_check().or(out.event);
        self.pyro_turn_off();
        out.event = self.touchdown_check().or(out.event);

        for i in 0..N{
            out.pyros[i] = self.pyro_n[i].0;
        }
        out
    }
}

/// Read-only views of the flight state for the rest of the loop (barometer, fusion,
/// SD log), matching the C++ `events.*` flags they stand in for.
impl Flight{
    /// `events.apogee`
    pub fn apogee(&self) -> bool{ self.apogee_time.is_some() }
    /// `events.apogeeFire`
    pub fn apogee_fired(&self) -> bool{ self.apogee_fire_time.is_some() }
    /// `events.mainDeploy`
    pub fn main_deployed(&self) -> bool{ self.main_deploy_time.is_some() }
    /// on the pad, or the flight is over (`preLiftoff || touchdown || timeOut`)
    pub fn on_ground(&self) -> bool{
        matches!(self.flight_phase, Phase::Pad | Phase::Landed | Phase::TimedOut)
    }
    /// `events.*` for the SD log row
    pub fn event_flags(&self) -> crate::sd_log::EventFlags{
        let phase = self.flight_phase;
        let in_flight = !self.on_ground();
        let mut f = crate::sd_log::EventFlags{
            liftoff: in_flight,
            booster_burnout: self.burnout_time != 0 && phase != Phase::Pad,
            booster_burnout_check: phase == Phase::BurnoutCheck,
            apogee: self.apogee(),
            apogee_fire: self.apogee_fired(),
            main_deploy: self.main_deployed(),
            touchdown: phase == Phase::Landed,
            timeout: phase == Phase::TimedOut,
            ..Default::default()
        };
        match self.stages{
            StageState::TwoStage{booster_separation_time, sustainer} => {
                f.booster_separation = booster_separation_time.is_some();
                f.sustainer_fire_check = sustainer.fire_check_time.is_some();
                f.sustainer_fire = sustainer.fire_time.is_some();
                f.sustainer_ignition = sustainer.ignition_time.is_some();
                f.sustainer_burnout = sustainer.burnout_time.is_some();
            }
            StageState::AirStart{airstart1, airstart2} => {
                f.airstart1_check = airstart1.fire_check_time.is_some();
                f.airstart1_fire = airstart1.fire_time.is_some();
                f.airstart1_ignition = airstart1.ignition_time.is_some();
                f.airstart1_burnout = airstart1.burnout_time.is_some();
                f.airstart2_check = airstart2.fire_check_time.is_some();
                f.airstart2_fire = airstart2.fire_time.is_some();
                f.airstart2_ignition = airstart2.ignition_time.is_some();
                f.airstart2_burnout = airstart2.burnout_time.is_some();
            }
            _ => {}
        }
        f
    }
}

/// `postFlightCode` for a radio event, as Event_Logic.ino sets it next to each in-flight
/// ignition decision: 1 fired, 2 altitude lockout, 3 rotation lockout, 4 both.
/// (The C++ airstart-1 rotation branch stores the radio code 18 by mistake; this returns 3.)
pub fn post_flight_code(event: RadioEvent) -> Option<u8>{
    match event{
        RadioEvent::FireSustainer | RadioEvent::FireAirstart1 | RadioEvent::FireAirstart2 => Some(1),
        RadioEvent::NoFireAltLimit => Some(2),
        RadioEvent::NoFireRotnLimit => Some(3),
        RadioEvent::NoFireRotnAltLimit => Some(4),
        _ => None,
    }
}

#[cfg(test)]
mod tests{
    use super::*;
    use std::collections::HashMap;
    use std::fs;

    fn openrocket_file(name: &str) -> String{
        format!("{}/../../OpenRocket/{}", env!("CARGO_MANIFEST_DIR"), name)
    }

    fn replay(trace_csv: &str, events_csv: &str, settings: Settings){
        let trace = fs::read_to_string(openrocket_file(trace_csv)).expect("missing trace csv");
        let mut lines = trace.lines();
        let header: Vec<&str> = lines.next().unwrap().split(',').collect();
        let col: HashMap<&str, usize> = header.iter().enumerate().map(|(i, h)| (*h, i)).collect();

        let mut flight = Flight::new(settings);
        let mut current: u8 = RadioEvent::Preflight as u8; //radio.event keeps its value until overwritten
        let mut rust_events: Vec<(String, u8)> = Vec::new();

        for (row, line) in lines.enumerate(){
            let f: Vec<&str> = line.split(',').collect();
            let num = |name: &str| -> f32 { f[col[name]].parse().unwrap() };
            let input = SensorInputs{
                flight_time_us: (f[col["flight_time_s"]].parse::<f64>().unwrap() * 1e6).round() as u32,
                accel_z: num("accel_z_counts") as i16,
                accel_now: num("accelNow"),
                accel_vel: num("accelVel"),
                accel_alt: num("accelAlt"),
                fusion_vel: num("fusionVel"),
                baro_alt: num("baro_Alt"),
                baro_vel: num("baro_Vel"),
                baro_base_alt: num("baro_baseAlt"),
                baro_touchdown: num("baroTouchdown") as u8,
                alt_ok: f[col["altOK"]] == "1",
                rotn_ok: f[col["rotnOK"]] == "1",
            };
            let out = flight.check_events(&input);
            if let Some(event) = out.event{
                if event as u8 != current{
                    current = event as u8;
                    rust_events.push((f[col["time_s"]].to_string(), current));
                }
            }
            let expected: u8 = f[col["radio_event"]].parse().unwrap();
            assert_eq!(current, expected,
                "radio_event mismatch at trace row {} (time_s {}, phase {:?}): rust {} cpp {}",
                row + 2, f[col["time_s"]], flight.flight_phase, current, expected);
        }

        let events = fs::read_to_string(openrocket_file(events_csv)).expect("missing events csv");
        let cpp_events: Vec<(String, u8)> = events.lines()
            .map(|l| l.split(',').collect::<Vec<&str>>())
            .filter(|f| f.len() >= 5 && f[2] == "RADIO_EVENT")
            .map(|f| (f[0].to_string(), f[4].parse().unwrap()))
            .collect();
        println!("rust events: {:?}", rust_events);
        assert_eq!(rust_events, cpp_events);
    }

    //running single stage and dual stage records with different barometer frequencies
    //to test how well the rocket does with the different baro-hz (real MS5611 is ~100 Hz)
    //traces are named <record>_baro<hz>hz_cpp_{trace,events}.csv

    //harness run: --profile S --main-ft 656.16 --baro-hz <hz>
    fn replay_single_stage(baro_hz: u32){
        let settings = Settings{
            main_deploy_alt_m: 656.16 / 3.2808,
            ..Settings::default()
        };
        let name = format!("Single_Stage_High_Powered_Rocket_Test_sensors_baro{}hz", baro_hz);
        replay(&format!("{}_cpp_trace.csv", name), &format!("{}_cpp_events.csv", name), settings);
    }

    //harness run: --profile 2 --baro-hz <hz> (default --main-ft 700), harness.cpp:242-258
    fn replay_two_stage(baro_hz: u32){
        let settings = Settings{
            main_deploy_alt_m: 700.0 / 3.2808,
            flight_profile: FlightProfile::TwoStage{booster_separation_delay_us: 500_000, sustainer_fire_delay_us: 500_000},
            pyro_roles: [PyroRole::BoosterSeparation, PyroRole::SustainerIgnition, PyroRole::Apogee, PyroRole::Main],
            ..Settings::default()
        };
        let name = format!("2_Stage_High_Powered_Rocket_Test_sensors_baro{}hz", baro_hz);
        replay(&format!("{}_cpp_trace.csv", name), &format!("{}_cpp_events.csv", name), settings);
    }

    #[test]
    fn replay_single_stage_baro_25hz(){ replay_single_stage(25); }
    #[test]
    fn replay_single_stage_baro_50hz(){ replay_single_stage(50); }
    #[test]
    fn replay_single_stage_baro_100hz(){ replay_single_stage(100); }

    #[test]
    fn replay_two_stage_baro_25hz(){ replay_two_stage(25); }
    #[test]
    fn replay_two_stage_baro_50hz(){ replay_two_stage(50); }
    #[test]
    fn replay_two_stage_baro_100hz(){ replay_two_stage(100); }

    #[test]
    fn liftoff_detected_above_g_trigger(){
        let settings = Settings::default();
        let mut flight = Flight::new(settings);
        let at = |accel_z: i16| SensorInputs{accel_z, rotn_ok: true, ..SensorInputs::default()};
        // exactly at the trigger is not liftoff (strictly greater, like the C++)
        let out = flight.check_events(&at(settings.g_trigger_counts));
        assert_eq!(out.event, None);
        assert_eq!(flight.flight_phase, Phase::Pad);
        let out = flight.check_events(&at(settings.g_trigger_counts + 1));
        assert_eq!(out.event, Some(RadioEvent::Liftoff));
        assert_eq!(flight.flight_phase, Phase::Boost);
        assert!(flight.false_liftoff_check);
    }

    #[test]
    fn check_flight_profile_and_stage_state_eq(){
        let profiles = [
            FlightProfile::Single,
            FlightProfile::Booster,
            FlightProfile::TwoStage{booster_separation_delay_us: 1, sustainer_fire_delay_us: 1},
            FlightProfile::AirStart{
                booster_separation_delay_us: 1,
                airstart1: crate::settings::AirstartConfig{trigger: AirstartTrigger::Burnout, delay_us: 1},
                airstart2: crate::settings::AirstartConfig{trigger: AirstartTrigger::Ignition, delay_us: 1},
            },
        ];
        for profile in profiles{
            let flight = Flight::new(Settings{flight_profile: profile, ..Settings::default()});
            let matches = match (profile, flight.stages){
                (FlightProfile::Single, StageState::Single) => true,
                (FlightProfile::Booster, StageState::Booster) => true,
                (FlightProfile::TwoStage{..}, StageState::TwoStage{booster_separation_time: None, ..}) => true,
                (FlightProfile::AirStart{..}, StageState::AirStart{..}) => true,
                _ => false,
            };
            assert!(matches, "{:?} built {:?}", profile, flight.stages);
        }
    }

    /// Run a minimal two-stage flight up to the sustainer decision with the given
    /// altOK / rotnOK, return the decision event and whether the sustainer pyro fired.
    fn sustainer_decision(alt_ok: bool, rotn_ok: bool) -> (Option<RadioEvent>, bool){
        let settings = Settings{
            flight_profile: FlightProfile::TwoStage{booster_separation_delay_us: 500_000, sustainer_fire_delay_us: 500_000},
            pyro_roles: [PyroRole::BoosterSeparation, PyroRole::SustainerIgnition, PyroRole::Apogee, PyroRole::Main],
            ..Settings::default()
        };
        let g = settings.counts_per_g;
        let mut flight = Flight::new(settings);
        let mut decision = None;
        let mut fired = false;
        for ms in 0..4_000u32{
            let t = ms * 1000;
            // 1 s of 3 g boost, then coasting at ~-1 g (raw counts <= 0)
            let boosting = ms < 1000;
            let input = SensorInputs{
                flight_time_us: t,
                accel_z: if boosting { 3 * g } else { -10 },
                accel_now: if boosting { 2.0 * 9.8 } else { -9.8 },
                accel_vel: 200.0,
                accel_alt: 300.0,
                fusion_vel: 200.0,
                baro_alt: 300.0,
                baro_vel: 200.0,
                alt_ok,
                rotn_ok,
                ..SensorInputs::default()
            };
            let out = flight.check_events(&input);
            if matches!(out.event, Some(RadioEvent::FireSustainer | RadioEvent::NoFireAltLimit
                | RadioEvent::NoFireRotnLimit | RadioEvent::NoFireRotnAltLimit)){
                decision = out.event;
            }
            fired |= out.pyros[1];
        }
        (decision, fired)
    }

    #[test]
    fn sustainer_fires_when_upright_and_high(){
        assert_eq!(sustainer_decision(true, true), (Some(RadioEvent::FireSustainer), true));
    }

    #[test]
    fn rotation_lockout_blocks_sustainer(){
        assert_eq!(sustainer_decision(true, false), (Some(RadioEvent::NoFireRotnLimit), false));
    }

    #[test]
    fn altitude_lockout_blocks_sustainer(){
        assert_eq!(sustainer_decision(false, true), (Some(RadioEvent::NoFireAltLimit), false));
    }

    #[test]
    fn both_lockouts_block_sustainer(){
        assert_eq!(sustainer_decision(false, false), (Some(RadioEvent::NoFireRotnAltLimit), false));
    }

    #[test]
    fn post_flight_codes(){
        assert_eq!(post_flight_code(RadioEvent::FireSustainer), Some(1));
        assert_eq!(post_flight_code(RadioEvent::NoFireAltLimit), Some(2));
        assert_eq!(post_flight_code(RadioEvent::NoFireRotnLimit), Some(3));
        assert_eq!(post_flight_code(RadioEvent::NoFireRotnAltLimit), Some(4));
        assert_eq!(post_flight_code(RadioEvent::Apogee), None);
    }
}
