//! In-flight ignition lockouts (Event_Logic.ino:94-106): the sustainer must not light if the
//! rocket is tilted past the allowed cone or hasn't reached the minimum altitude. The C++
//! reference sims fly near-vertical, so these paths are only covered here: the same
//! two-stage OpenRocket flight replayed tilted over, or with a raised altitude threshold.

use sim::{read_sensors, replay, Options, Replay};
use std::path::PathBuf;

const FIRE_SUSTAINER: u8 = 9;
const NOFIRE_ROTN: u8 = 18;
const NOFIRE_ALT: u8 = 19;
const NOFIRE_ROTN_ALT: u8 = 20;
const SUSTAINER_PYRO: usize = 1;

fn two_stage(opts: Options) -> Replay {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../OpenRocket/2_Stage_High_Powered_Rocket_Test_sensors.csv");
    let samples = read_sensors(&path).unwrap();
    replay(&samples, &Options { profile: '2', baro_hz: 50.0, ..opts })
}

fn codes(r: &Replay) -> Vec<u8> {
    r.events.iter().map(|e| e.code).collect()
}

fn sustainer_fired(r: &Replay) -> bool {
    r.pyro_edges.iter().any(|e| e.1 == SUSTAINER_PYRO && e.2)
}

#[test]
fn baseline_lights_the_sustainer() {
    let r = two_stage(Options::default());
    assert!(codes(&r).contains(&FIRE_SUSTAINER));
    assert!(sustainer_fired(&r));
    assert_eq!(r.post_flight_code, 1);
}

#[test]
fn tilted_past_max_angle_blocks_sustainer() {
    // OpenRocket's tilt is ~6° at staging; +18° puts it past the 20° cone but under 45°
    let r = two_stage(Options { extra_tilt_deg: 18.0, ..Default::default() });
    let c = codes(&r);
    assert!(c.contains(&NOFIRE_ROTN), "{:?}", c);
    assert!(!c.contains(&FIRE_SUSTAINER));
    assert!(!sustainer_fired(&r));
    assert_eq!(r.post_flight_code, 3);
    // recovery still happens: apogee (4) and main (6) still fire
    assert!(c.contains(&4) && c.contains(&6));
}

#[test]
fn below_altitude_threshold_blocks_sustainer() {
    let r = two_stage(Options { alt_threshold_ft: 20_000.0, ..Default::default() });
    let c = codes(&r);
    assert!(c.contains(&NOFIRE_ALT), "{:?}", c);
    assert!(!sustainer_fired(&r));
    assert_eq!(r.post_flight_code, 2);
}

#[test]
fn tilted_and_low_blocks_with_both_codes() {
    let r = two_stage(Options { extra_tilt_deg: 18.0, alt_threshold_ft: 20_000.0, ..Default::default() });
    assert!(codes(&r).contains(&NOFIRE_ROTN_ALT), "{:?}", codes(&r));
    assert!(!sustainer_fired(&r));
    assert_eq!(r.post_flight_code, 4);
}

#[test]
fn past_45_degrees_latches_rotation_fault() {
    let r = two_stage(Options { extra_tilt_deg: 50.0, ..Default::default() });
    assert!(r.rotation_fault);
    assert!(codes(&r).contains(&NOFIRE_ROTN));
    assert!(!sustainer_fired(&r));
}

#[test]
fn wider_cone_allows_tilted_ignition() {
    // same tilt, but the user allowed 30°
    let r = two_stage(Options { extra_tilt_deg: 18.0, max_angle_deg: 30, ..Default::default() });
    assert!(sustainer_fired(&r));
}
