//! Whole-board runs on fake chips: what the radio, GPS, pyro channels and SD card did.

use sim::driver_replay::{run_board, BoardOptions, TX_FREQ_HZ};
use sim::{read_sensors, Options, BOOT_US};
use std::path::PathBuf;

fn sensors(record: &str) -> Vec<sim::Sample> {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../OpenRocket").join(format!("{}_sensors.csv", record));
    read_sensors(&path).expect("sensors csv")
}

fn secs(us: u32) -> f64 {
    us.wrapping_sub(BOOT_US) as i32 as f64 * 1e-6
}

#[test]
fn single_stage_board() {
    let samples = sensors("Single_Stage_High_Powered_Rocket_Test");
    let run = run_board(&samples, &Options::default(), &BoardOptions::default()).unwrap();

    // radio: steady telemetry on the configured channel, never busy, LoRa time on air
    assert!(run.radio.len() > 300, "{} packets", run.radio.len());
    assert_eq!(run.radio_busy_skips, 0);
    assert!(run.radio.iter().all(|p| (p.freq_hz as i64 - TX_FREQ_HZ as i64).abs() < 100 && p.power_dbm == 13));
    assert!(run.radio.iter().all(|p| &p.bytes[..6] == b"NOCALL"));
    for w in run.radio.windows(2) {
        assert!(w[1].start_us.wrapping_sub(w[0].start_us) >= w[0].airtime_us, "packets overlap on air");
    }

    // GPS: flight configuration accepted, 10 Hz fixes
    assert_eq!((run.gps_acks, run.gps_naks), (10, 0));
    assert_eq!(run.gps_period_us, 100_000);
    assert!(run.gps_fixes > 400);

    // pyro: apogee (3) then main (4), each pulsed once and burned open; 1 and 2 unused
    let fired = |ch: usize| run.ematches[ch].fire_edges.iter().filter(|e| e.1).map(|e| secs(e.0)).collect::<Vec<_>>();
    assert!(fired(0).is_empty() && fired(1).is_empty());
    assert_eq!(fired(2).len(), 1);
    assert_eq!(fired(3).len(), 1);
    assert!(fired(2)[0] > 9.0 && fired(2)[0] < 10.0, "apogee at {:?}", fired(2));
    assert!(fired(3)[0] > fired(2)[0] + 10.0, "main after apogee");
    assert!(run.ematches[2].burned && run.ematches[3].burned);

    // SD: header, one row per loop pass in flight, footer with the settings file
    let log = run.flight_log();
    assert!(log.starts_with("timeStamp,accelX"));
    assert!(log.lines().count() > 80_000);
    assert!(log.contains("Max Baro Alt"));
    assert!(log.trim_end().ends_with(','), "footer settings line written");
    assert!(log.contains("Mach Shock,NOCALL,SIM"));
}

#[test]
fn two_stage_board_fires_all_four_channels_in_order() {
    let samples = sensors("2_Stage_High_Powered_Rocket_Test");
    let run = run_board(&samples, &Options { profile: '2', ..Default::default() }, &BoardOptions::default()).unwrap();
    let first_fire: Vec<f64> = run.ematches.iter().map(|e| secs(e.fire_edges.iter().find(|x| x.1).expect("fired").0)).collect();
    assert!(first_fire.windows(2).all(|w| w[0] < w[1]), "booster sep, sustainer, apogee, main: {:?}", first_fire);
}

/// No e-match on the sustainer channel. Same as the original C++: the profile only falls back
/// to single stage when *every* staging charge is missing, so with booster separation still
/// wired it stays two-stage. The open channel is reported on the pad (beep/report code 2,
/// `C1011` in the log) and its fire pin still pulses in flight, into nothing. Recovery is
/// unaffected.
#[test]
fn missing_sustainer_ematch_is_reported_and_recovery_still_works() {
    let samples = sensors("2_Stage_High_Powered_Rocket_Test");
    let b = BoardOptions { ematch_connected: Some([true, false, true, true]), ..Default::default() };
    let run = run_board(&samples, &Options { profile: '2', ..Default::default() }, &b).unwrap();
    assert!(run.flight_log().contains(",C1011,"), "continuity column shows pyro 2 open");
    assert!(!run.ematches[1].burned, "nothing on pyro 2 to burn");
    assert!(run.ematches[1].fire_edges.iter().any(|e| e.1), "C++ behaviour: the sustainer channel still pulses");
    assert!(run.ematches[2].fire_edges.iter().any(|e| e.1), "apogee still deploys");
    assert!(run.ematches[3].fire_edges.iter().any(|e| e.1), "main still deploys");
}
