//! `cargo run -p sim --release -- <sensors.csv> [options]`
//!
//! Replays a sensors CSV (from Parser/openrocket_to_test.py) through the Rust flight computer
//! and writes `<input>_rust_trace.csv` and `<input>_rust_events.csv` next to it, in the same
//! format as the C++ harness output.

use sim::driver_replay::{run_board, BoardOptions, DriverRun};
use sim::{events_csv, radio_event_name, read_sensors, replay, trace_csv, Options};
use std::path::PathBuf;
use std::process::exit;

const USAGE: &str = "usage: sim <sensors.csv> [--profile S|2] [--baro-hz 25] [--main-ft 700] [--apogee-delay 0]
           [--alt-threshold-ft 400] [--max-angle 20] [--extra-tilt 0] [--gyro] [--drivers] [--ematches MASK]

  --drivers  run on a board of fake chips (rust/fake_chips): real sensor, GPS, radio,
             pyro and SD drivers; also writes the SD card's flight log and the radio packets";

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut o = Options::default();
    let mut input = None;
    let mut drivers = false;
    let mut ematches: Option<[bool; 4]> = None;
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
            "--drivers" => drivers = true,
            "--ematches" => {
                let m = num(next(&mut i)) as u32;
                ematches = Some(core::array::from_fn(|k| m & (1 << k) != 0));
            }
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
    let mut board: Option<DriverRun> = None;
    let run = if drivers {
        println!("Board: fake LSM6DSOX, MS5611, H3LIS331DL, LIS3MDL, u-blox GPS, SX127x radio, pyro e-matches, SD card\n");
        let b = run_board(&samples, &o, &BoardOptions { ematch_connected: ematches, ..BoardOptions::default() }).unwrap_or_else(|e| {
            eprintln!("{}", e);
            exit(1)
        });
        let r = b.replay.clone();
        board = Some(b);
        r
    } else {
        replay(&samples, &o)
    };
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
    let tag = if drivers { "rust_drivers" } else { "rust" };
    let trace = PathBuf::from(format!("{}_{}_trace.csv", stem.display(), tag));
    let events = PathBuf::from(format!("{}_{}_events.csv", stem.display(), tag));
    std::fs::write(&trace, trace_csv(&run.trace)).expect("write trace");
    std::fs::write(&events, events_csv(&run.events)).expect("write events");
    println!("Wrote {} and {}", trace.display(), events.display());
    if let Some(b) = board {
        print_board(&b);
        let log = PathBuf::from(format!("{}_{}_sdcard_{}", stem.display(), tag, b.flight_file));
        std::fs::write(&log, b.flight_log()).expect("write SD log");
        let radio = PathBuf::from(format!("{}_{}_radio.csv", stem.display(), tag));
        let mut csv = String::from("start_s,airtime_ms,freq_hz,power_dbm,sf,bw_hz,implicit,len,hex\n");
        for p in &b.radio {
            let hex: String = p.bytes.iter().map(|x| format!("{:02X}", x)).collect();
            csv.push_str(&format!(
                "{:.6},{:.1},{},{},{},{},{},{},{}\n",
                p.start_us.wrapping_sub(sim::BOOT_US) as i32 as f64 * 1e-6,
                p.airtime_us as f64 / 1000.0,
                p.freq_hz,
                p.power_dbm,
                p.spreading_factor,
                p.bandwidth_hz,
                p.implicit_header as u8,
                p.bytes.len(),
                hex
            ));
        }
        std::fs::write(&radio, csv).expect("write radio log");
        let pyro = PathBuf::from(format!("{}_{}_pyro.csv", stem.display(), tag));
        let mut pcsv = String::from("time_s,channel,level,connected,burned\n");
        for (k, e) in b.ematches.iter().enumerate() {
            for &(t, level) in &e.fire_edges {
                pcsv.push_str(&format!(
                    "{:.6},{},{},{},{}\n",
                    t.wrapping_sub(sim::BOOT_US) as i32 as f64 * 1e-6,
                    k + 1,
                    level as u8,
                    e.connected as u8,
                    e.burned as u8
                ));
            }
        }
        std::fs::write(&pyro, pcsv).expect("write pyro log");
        println!("Wrote {} and {}", log.display(), radio.display());
    }
}

fn print_board(b: &DriverRun) {
    println!("\nBoard activity:");
    println!(
        "  Radio:  {} packets sent ({} skipped while the radio was still busy)",
        b.radio.len(),
        b.radio_busy_skips
    );
    println!(
        "  GPS:    {} fixes decoded, {} config messages ACKed, {} NAKed, final rate {:.1} Hz",
        b.gps_fixes,
        b.gps_acks,
        b.gps_naks,
        1e6 / b.gps_period_us as f64
    );
    for (i, e) in b.ematches.iter().enumerate() {
        if !e.connected && e.fire_edges.is_empty() {
            continue;
        }
        let fired: Vec<String> = e
            .fire_edges
            .iter()
            .filter(|x| x.1)
            .map(|x| format!("{:.3} s", x.0.wrapping_sub(sim::BOOT_US) as i32 as f64 * 1e-6))
            .collect();
        println!(
            "  Pyro {}: e-match {}, fired at [{}]{}",
            i + 1,
            if e.connected { "connected" } else { "NOT connected" },
            fired.join(", "),
            if e.burned { ", burned open" } else { "" }
        );
    }
    let log = b.flight_log();
    println!("  SD:     {} ({} lines, {} bytes)", b.flight_file, log.lines().count(), log.len());
}
