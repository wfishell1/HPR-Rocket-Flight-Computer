//! Rust telemetry vs the real C++ Telemetry.ino (golden file from OpenRocket/harness/telem_oracle.cpp):
//! 356 builds through preflight, inflight and postflight, with and without FHSS. Every
//! frequency change, packet and sync packet must match byte for byte.

use flight::event_logic::Phase;
use flight::telemetry::*;

fn f(s: &str) -> f32 { f32::from_bits(u32::from_str_radix(s, 16).unwrap()) }
fn hex(b: &[u8]) -> String { b.iter().map(|x| format!("{x:02x}")).collect() }

#[test]
fn packets_match_cpp() {
    let text = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/telem_golden.cpp.txt")).unwrap();
    let mut tel = None;
    let mut builds = 0;
    for line in text.lines() {
        let c: Vec<&str> = line.split('\t').collect();
        if c[0] == "BEGIN" {
            tel = Some(Telemetry::new(*b"KD9XYZ", "Mach Shock", c[1] == "1", if c[1] == "1" { 915.1 } else { 433.25 }).unwrap());
            continue;
        }
        let t = tel.as_mut().unwrap();
        let n = |i: usize| c[i].parse::<i32>().unwrap();
        let inp = TelemetryInput {
            event: n(1) as u8, cont_code: n(3) as u8,
            vel_mps: f(c[5]), alt_m: f(c[6]), accel_mps2: f(c[7]), base_alt_m: f(c[8]),
            roll_deg: n(10), off_vert_tenths: n(11),
            max_alt_m: f(c[12]), max_vel_mps: f(c[13]), max_accel_mps2: f(c[14]), max_gps_alt_m: f(c[15]),
            gps: GpsData { fix: n(2) as u8, sats: n(4) as u8, alt_m: f(c[9]), lat: f(c[16]), lon: f(c[17]) },
        };
        let phase = match c[0] { "P" => Phase::Pad, "I" => Phase::Boost, _ => Phase::Landed };
        let step = t.build(phase, &inp);
        let mut got = String::new();
        if let Some(ch) = step.hop_channel { got += &format!(" H{ch}"); }
        if let Some(p) = step.packet { got += &format!(" P{}", hex(p)); }
        let sync_due = step.sync_due;
        if sync_due {
            got += &format!(" S H{} P{}", t.hail_channel().unwrap(), hex(&t.sync_packet().unwrap()));
        }
        assert_eq!(got, c[19], "build {builds}: {line}");
        assert_eq!(t.packet_num() as i32, n(18));
        builds += 1;
    }
    assert_eq!(builds, 356);
}

/// T1/T2: out-of-range values saturate instead of wrapping into a sign flip.
#[test]
fn values_saturate() {
    let mut t = Telemetry::new(*b"KD9XYZ", "x", false, 433.25).unwrap();
    let inp = TelemetryInput { vel_mps: f32::NAN, alt_m: 40_000.0, roll_deg: 40_000, accel_mps2: 150.0 * 9.80665, ..Default::default() };
    for _ in 0..3 { t.build(Phase::Boost, &inp); }
    let p = t.build(Phase::Boost, &inp).packet.unwrap();
    let s = 6 + 33; // 4th sample
    let at = |o: usize| i16::from_le_bytes([p[s + o], p[s + o + 1]]);
    assert_eq!((at(1), at(3), at(5), at(9)), (0, i16::MAX, i16::MAX, i16::MAX));
}

/// T3: FHSS with a 433 MHz frequency is an error (the C++ reads past freqList915).
#[test]
fn fhss_needs_915_band() {
    assert_eq!(Telemetry::new(*b"KD9XYZ", "x", true, 433.25).err(), Some(TelemetryError::FhssFrequencyOutOfBand));
    assert!(Telemetry::new(*b"KD9XYZ", "x", false, 433.25).is_ok());
}

/// No data packet goes out on the hail channel, over the whole 2000-entry sequence.
#[test]
fn data_never_on_hail_channel() {
    for mhz in [902.3, 915.1, 927.9] {
        let mut t = Telemetry::new(*b"KD9XYZ", "x", true, mhz).unwrap();
        let hail = t.hail_channel().unwrap();
        for _ in 0..2100 {
            let ch = t.build(Phase::Landed, &TelemetryInput::default()).hop_channel.unwrap();
            assert!(ch != hail || ch == 0, "{mhz}: data on hail channel {hail}"); // first hop starts at channel 0, as in C++
        }
    }
}

/// T9: a phase change mid-packet starts the next inflight packet from sample 1.
#[test]
fn phase_change_resets_inflight_packet() {
    let mut t = Telemetry::new(*b"KD9XYZ", "x", false, 433.25).unwrap();
    let inp = TelemetryInput::default();
    for _ in 0..2 { t.build(Phase::Boost, &inp); }
    t.build(Phase::Landed, &inp);
    for _ in 0..3 { assert!(t.build(Phase::Coast, &inp).packet.is_none()); }
    assert_eq!(t.build(Phase::Coast, &inp).packet.map(|p| p.len()), Some(62));
}
