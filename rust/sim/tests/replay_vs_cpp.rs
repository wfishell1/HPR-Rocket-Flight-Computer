//! Full-loop check: replay the raw OpenRocket sensor CSVs through the Rust flight computer
//! and compare against the C++ harness output for the same input (`*_cpp_trace.csv`,
//! `*_cpp_events.csv`).
//!
//! The existing event_logic replay feeds the C++-computed velocities and altitudes into
//! `check_events`. This test computes everything from the raw sensors (barometer
//! processing, liftoff, flight clock, integration, fusion, altOK/rotnOK, event logic), so it
//! checks the whole loop port.

use sim::{read_sensors, replay, Options, Replay};
use std::collections::HashMap;
use std::path::PathBuf;

fn openrocket(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../OpenRocket").join(name)
}

struct CppTrace {
    rows: Vec<HashMap<String, f64>>,
}

fn read_cpp_trace(name: &str) -> CppTrace {
    let text = std::fs::read_to_string(openrocket(name)).expect("missing C++ trace");
    let mut lines = text.lines();
    let header: Vec<String> = lines.next().unwrap().split(',').map(String::from).collect();
    let rows = lines
        .map(|l| header.iter().cloned().zip(l.split(',').map(|v| v.parse::<f64>().unwrap())).collect())
        .collect();
    CppTrace { rows }
}

/// (time_s, code) for every RADIO_EVENT line.
fn read_cpp_events(name: &str) -> Vec<(f64, u8)> {
    let text = std::fs::read_to_string(openrocket(name)).expect("missing C++ events");
    text.lines()
        .map(|l| l.split(',').collect::<Vec<_>>())
        .filter(|f| f.len() >= 5 && f[2] == "RADIO_EVENT")
        .map(|f| (f[0].parse().unwrap(), f[4].parse().unwrap()))
        .collect()
}

/// The C++ trace is printed with 6 significant digits; allow for that plus float noise.
fn close(rust: f64, cpp: f64) -> bool {
    let tol = 2e-5 * rust.abs().max(cpp.abs()) + 2e-3;
    (rust - cpp).abs() <= tol
}

fn compare(record: &str, baro_hz: u32, opts: Options) -> Replay {
    let base = format!("{}_sensors", record);
    let samples = read_sensors(&openrocket(&format!("{}.csv", base))).expect("sensors csv");
    let run = replay(&samples, &Options { baro_hz: baro_hz as f64, ..opts });
    let tag = format!("{}_baro{}hz", base, baro_hz);
    let cpp = read_cpp_trace(&format!("{}_cpp_trace.csv", tag));

    assert_eq!(run.trace.len(), cpp.rows.len(), "{}: trace length (both stop at touchdown)", tag);

    let mut worst: HashMap<&str, (f64, f64, f64)> = HashMap::new();
    for (i, (r, c)) in run.trace.iter().zip(&cpp.rows).enumerate() {
        let row = i + 2;
        assert_eq!(r.accel_z_counts as f64, c["accel_z_counts"], "{} row {}: accel counts", tag, row);
        assert_eq!(r.radio_event as f64, c["radio_event"], "{} row {} (t={}): radio event", tag, row, r.time_s);
        assert_eq!(r.alt_ok as u8 as f64, c["altOK"], "{} row {}: altOK", tag, row);
        assert_eq!(r.rotn_ok as u8 as f64, c["rotnOK"], "{} row {}: rotnOK", tag, row);
        assert_eq!(r.off_vert as f64, c["offVert"], "{} row {}: offVert", tag, row);
        assert_eq!(r.baro_touchdown as f64, c["baroTouchdown"], "{} row {}: baroTouchdown", tag, row);
        assert!(close(r.flight_time_s, c["flight_time_s"]), "{} row {}: flight time {} vs {}", tag, row, r.flight_time_s, c["flight_time_s"]);
        for (name, v) in [
            ("accelNow", r.accel_now),
            ("accelVel", r.accel_vel),
            ("accelAlt", r.accel_alt),
            ("fusionVel", r.fusion_vel),
            ("fusionAlt", r.fusion_alt),
            ("baro_Alt", r.baro_alt),
            ("baro_Vel", r.baro_vel),
            ("baro_baseAlt", r.baro_base_alt),
        ] {
            let (rv, cv) = (v as f64, c[name]);
            let d = (rv - cv).abs();
            let w = worst.entry(name).or_insert((0.0, 0.0, 0.0));
            if d > w.0 {
                *w = (d, rv, cv);
            }
            assert!(close(rv, cv), "{} row {} (t={}): {} rust {} vs cpp {}", tag, row, r.time_s, name, rv, cv);
        }
    }
    println!("{}: worst differences {:?}", tag, worst);

    let cpp_events = read_cpp_events(&format!("{}_cpp_events.csv", tag));
    let rust_events: Vec<(f64, u8)> = run.events.iter().map(|e| (e.time_s, e.code)).collect();
    assert_eq!(rust_events.len(), cpp_events.len(), "{}: events\nrust {:?}\ncpp  {:?}", tag, rust_events, cpp_events);
    for (r, c) in rust_events.iter().zip(&cpp_events) {
        assert_eq!(r.1, c.1, "{}: event order\nrust {:?}\ncpp  {:?}", tag, rust_events, cpp_events);
        assert!((r.0 - c.0).abs() < 1e-6, "{}: event {} at {} vs {}", tag, r.1, r.0, c.0);
    }
    run
}

fn single(hz: u32) -> Replay {
    compare("Single_Stage_High_Powered_Rocket_Test", hz, Options { profile: 'S', main_deploy_ft: 656.16, ..Default::default() })
}

fn two_stage(hz: u32) -> Replay {
    compare("2_Stage_High_Powered_Rocket_Test", hz, Options { profile: '2', ..Default::default() })
}

#[test]
fn single_stage_baro_25hz() {
    single(25);
}
#[test]
fn single_stage_baro_50hz() {
    single(50);
}
#[test]
fn single_stage_baro_100hz() {
    single(100);
}
#[test]
fn two_stage_baro_25hz() {
    two_stage(25);
}
#[test]
fn two_stage_baro_50hz() {
    two_stage(50);
}
#[test]
fn two_stage_baro_100hz() {
    two_stage(100);
}

#[test]
fn single_stage_fires_apogee_then_main() {
    let run = single(50);
    // pyro3 apogee, pyro4 main: each fires once and turns off
    let ons: Vec<usize> = run.pyro_edges.iter().filter(|e| e.2).map(|e| e.1).collect();
    assert_eq!(ons, vec![2, 3]);
    assert!(run.max_baro_alt_m > 100.0);
}

#[test]
fn two_stage_fires_all_four_charges_in_order() {
    let run = two_stage(50);
    // booster separation, sustainer ignition, apogee, main
    let ons: Vec<usize> = run.pyro_edges.iter().filter(|e| e.2).map(|e| e.1).collect();
    assert_eq!(ons, vec![0, 1, 2, 3]);
}

/// Integrate the gyro columns through the quaternion code (instead of the harness's
/// OpenRocket tilt). These flights stay inside the 20° cone at staging either way, so the
/// event sequence must still match the C++ run exactly.
///
/// Note: OpenRocket's exported pitch/yaw rates don't integrate to its own zenith angle
/// (a few degrees vs ~27° near apogee), so the gyro tilt isn't compared to the true tilt.
#[test]
fn gyro_integration_gives_same_events() {
    for (record, opts) in [
        ("Single_Stage_High_Powered_Rocket_Test", Options { profile: 'S', main_deploy_ft: 656.16, ..Default::default() }),
        ("2_Stage_High_Powered_Rocket_Test", Options { profile: '2', ..Default::default() }),
    ] {
        let samples = read_sensors(&openrocket(&format!("{}_sensors.csv", record))).unwrap();
        let run = replay(&samples, &Options { baro_hz: 50.0, use_gyro: true, ..opts });
        let cpp = read_cpp_events(&format!("{}_sensors_baro50hz_cpp_events.csv", record));
        let rust: Vec<(f64, u8)> = run.events.iter().map(|e| (e.time_s, e.code)).collect();
        assert_eq!(rust.len(), cpp.len(), "{}\nrust {:?}\ncpp  {:?}", record, rust, cpp);
        for (r, c) in rust.iter().zip(&cpp) {
            assert_eq!(r.1, c.1);
            assert!((r.0 - c.0).abs() < 1e-6);
        }
        // the gyro path really ran: tilt is non-zero, and rotnOK held through boost and staging
        assert!(run.trace.iter().any(|t| t.off_vert > 0));
        assert!(run.trace.iter().filter(|t| t.time_s < 6.0).all(|t| t.rotn_ok));
    }
}
