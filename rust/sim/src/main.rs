//! `cargo run -p sim --release -- <sensors.csv> [options]`
//!
//! Replays a sensors CSV (from Parser/openrocket_to_test.py) through the Rust flight computer
//! and writes `<input>_rust_trace.csv` and `<input>_rust_events.csv` next to it, in the same
//! format as the C++ harness output.

use sim::{events_csv, radio_event_name, read_sensors, replay, trace_csv, Options};
use std::path::PathBuf;
use std::process::exit;

const USAGE: &str = "usage: sim <sensors.csv> [--profile S|2] [--baro-hz 25] [--main-ft 700] [--apogee-delay 0]
           [--alt-threshold-ft 400] [--max-angle 20] [--extra-tilt 0] [--gyro]";

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut o = Options::default();
    let mut input = None;
    let mut i = 0;
    let next = |i: &mut usize| -> String {
        *i += 1;
        args.get(*i).cloned().unwrap_or_else(|| {
            eprintln!("{}", USAGE);
            exit(1)
        })
    };
    while i < args.len() {
        let a = args[i].clone();
        let num = |s: String| s.parse::<f64>().unwrap_or_else(|_| {
            eprintln!("bad number for {}: {}", a, s);
            exit(1)
        });
        match a.as_str() {
            "--profile" => o.profile = next(&mut i).chars().next().unwrap_or('S'),
            "--baro-hz" => o.baro_hz = num(next(&mut i)),
            "--main-ft" => o.main_deploy_ft = num(next(&mut i)),
            "--apogee-delay" => o.apogee_delay_s = num(next(&mut i)),
            "--alt-threshold-ft" => o.alt_threshold_ft = num(next(&mut i)),
            "--max-angle" => o.max_angle_deg = num(next(&mut i)) as i64,
            "--extra-tilt" => o.extra_tilt_deg = num(next(&mut i)),
            "--gyro" => o.use_gyro = true,
            s if s.starts_with('-') => {
                eprintln!("{}", USAGE);
                exit(1)
            }
            _ => input = Some(PathBuf::from(&a)),
        }
        i += 1;
    }
    let Some(input) = input else {
        eprintln!("{}", USAGE);
        exit(1)
    };
    if o.profile != 'S' && o.profile != '2' {
        eprintln!("{}", USAGE);
        exit(1)
    }

    let samples = read_sensors(&input).unwrap_or_else(|e| {
        eprintln!("{}", e);
        exit(1)
    });
    let run = replay(&samples, &o);
    for e in &run.events {
        println!("{:9.3} s  (flight {:7.3} s)  {}", e.time_s, e.flight_time_s, radio_event_name(e.code));
    }
    println!(
        "\nMax baro altitude: {:.1} m ({:.0} ft), max velocity: {:.1} m/s, post-flight code {}",
        run.max_baro_alt_m,
        run.max_baro_alt_m * 3.2808,
        run.max_velocity_mps,
        run.post_flight_code
    );
    let stem = input.with_extension("");
    let trace = PathBuf::from(format!("{}_rust_trace.csv", stem.display()));
    let events = PathBuf::from(format!("{}_rust_events.csv", stem.display()));
    std::fs::write(&trace, trace_csv(&run.trace)).expect("write trace");
    std::fs::write(&events, events_csv(&run.events)).expect("write events");
    println!("Wrote {} and {}", trace.display(), events.display());
}
