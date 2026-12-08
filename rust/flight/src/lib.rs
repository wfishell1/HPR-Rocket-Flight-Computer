#![cfg_attr(not(test), no_std)]

pub mod settings;
pub mod event_logic;
pub mod orient;
pub mod rotations;
pub mod speed_trig;
pub mod sd_log;
pub mod telemetry;
mod hop_table;

pub mod baro_samp;
pub mod acceleration;
pub mod flight_clock;
pub mod continuity;
pub mod beeper;
pub mod flight_loop;
pub mod sensors;
pub mod calibration;
pub mod hardware_loop;
