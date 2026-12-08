//! The same OpenRocket flights, read two ways:
//!   - direct: sensor values handed straight to the flight loop (`sim::replay`)
//!   - drivers: values encoded into virtual chips and read back by the real drivers over
//!     fake I2C, through `flight::sensors` and `hardware_loop` (`replay_through_drivers`)
//!
//! If the drivers decode correctly, both make the same decisions. Times differ slightly
//! because the drivers read the barometer at the MS5611's own rate (about 100 Hz pressure,
//! one temperature conversion in eleven, each result 9 ms old), against 100 Hz instantly
//! in the direct replay.

use sim::driver_replay::replay_through_drivers;
use sim::{radio_event_name, read_sensors, replay, Options, Replay};
use std::path::PathBuf;

fn sensors(record: &str) -> Vec<sim::Sample> {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../OpenRocket")
        .join(format!("{}_sensors.csv", record));
    read_sensors(&path).expect("sensors csv")
}

/// Allowed timing difference between the two replays.
const TOL_S: f64 = 0.06;

fn both(record: &str, profile: char) -> (Replay, Replay) {
    let samples = sensors(record);
    let o = Options { profile, baro_hz: 100.0, ..Default::default() };
    (replay(&samples, &o), replay_through_drivers(&samples, &o).expect("drivers come up on the virtual chips"))
}

fn assert_same_decisions(record: &str, profile: char) {
    let (direct, drivers) = both(record, profile);
    let names = |r: &Replay| r.events.iter().map(|e| radio_event_name(e.code)).collect::<Vec<_>>();
    assert_eq!(names(&direct), names(&drivers), "{}: event sequence", record);
    for (d, v) in direct.events.iter().zip(&drivers.events) {
        assert!(
            (d.time_s - v.time_s).abs() <= TOL_S,
            "{}: {} at {:.3} s direct, {:.3} s through drivers",
            record,
            radio_event_name(d.code),
            d.time_s,
            v.time_s
        );
    }
    // pyro pins: same channels, same order, close in time (drivers' edges come from the pins)
    assert_eq!(direct.pyro_edges.len(), drivers.pyro_edges.len(), "{}: pyro edges", record);
    for (d, v) in direct.pyro_edges.iter().zip(&drivers.pyro_edges) {
        assert_eq!((d.1, d.2), (v.1, v.2), "{}: pyro channel/state", record);
        assert!((d.0 - v.0).abs() <= TOL_S, "{}: pyro {} at {:.3} vs {:.3}", record, d.1, d.0, v.0);
    }
    assert_eq!(direct.post_flight_code, drivers.post_flight_code);
    assert!((direct.max_baro_alt_m - drivers.max_baro_alt_m).abs() < 1.0, "{}: max alt", record);
}

#[test]
fn single_stage_same_decisions_through_drivers() {
    assert_same_decisions("Single_Stage_High_Powered_Rocket_Test", 'S');
}

#[test]
fn two_stage_same_decisions_through_drivers() {
    assert_same_decisions("2_Stage_High_Powered_Rocket_Test", '2');
}

/// The single stage pulls past the LSM6DSOX's 16 g range: the loop must switch to the
/// H3LIS331DL. The direct replay has no high-G sensor and stays clipped near 15 g.
#[test]
fn high_g_takes_over_when_the_imu_saturates() {
    let (direct, drivers) = both("Single_Stage_High_Powered_Rocket_Test", 'S');
    let peak = |r: &Replay| r.trace.iter().map(|t| t.accel_now).fold(f32::MIN, f32::max);
    let clipped = peak(&direct);
    assert!(clipped < 15.1 * 9.80665, "direct replay clips: {}", clipped);
    assert!(peak(&drivers) > clipped + 5.0, "high-G reading above the IMU clip: {} vs {}", peak(&drivers), clipped);
}
