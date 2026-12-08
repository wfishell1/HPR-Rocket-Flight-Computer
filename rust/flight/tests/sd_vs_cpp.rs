//! Rust SD port vs the real C++ `Main Code/SD.ino`.
//!
//! The golden files in `tests/sd_golden/*.cpp.txt` were produced by compiling the unmodified
//! SD.ino on a laptop (`OpenRocket/harness/sd_oracle.cpp`, `make sd_golden`) and recording its
//! inputs and output. Each test below feeds the Rust code the same inputs and requires the
//! same bytes, except where a documented bug was fixed; those fixes are tested in the
//! second half of the file, including what the C++ did wrong.

use std::fs;

use drivers::sd::mem::MemStorage;
use drivers::sd::{Storage, StorageFile};
use flight::sd_log::*;
use flight::settings::*;

fn golden(name: &str) -> String {
    let p = format!("{}/tests/sd_golden/{}", env!("CARGO_MANIFEST_DIR"), name);
    fs::read_to_string(&p).unwrap_or_else(|e| panic!("{p}: {e}"))
}

fn f32_hex(s: &str) -> f32 {
    f32::from_bits(u32::from_str_radix(s, 16).unwrap())
}

fn unescape(s: &str) -> String {
    let mut out = String::new();
    let mut it = s.chars();
    while let Some(c) = it.next() {
        if c == '\\' {
            match it.next() {
                Some('r') => out.push('\r'),
                Some('n') => out.push('\n'),
                Some('\\') => out.push('\\'),
                other => panic!("bad escape {other:?}"),
            }
        } else {
            out.push(c);
        }
    }
    out
}

fn trunc(v: f32, d: u8) -> String {
    let mut s = String::new();
    fmt_trunc(&mut s, v, d).unwrap();
    s
}

fn round(v: f32, d: u8) -> String {
    let mut s = String::new();
    fmt_round(&mut s, v, d).unwrap();
    s
}

const SETTINGS_FILES: [&str; 4] = ["original", "2stage_metric", "airstart", "booster"];

fn settings(name: &str) -> SettingsFile {
    SettingsFile::parse(&golden(&format!("settings_{name}.txt"))).unwrap()
}

// ===========================================================================
// Same output as the C++
// ===========================================================================

/// readFlightSettingsSD: every field, every profile, metric and standard units,
/// fractional values that exercise the f32 -> integer truncation.
#[test]
fn settings_match_cpp() {
    for name in SETTINGS_FILES {
        let s = settings(name);
        let cpp: std::collections::HashMap<String, String> = golden(&format!("settings_{name}.cpp.txt"))
            .lines()
            .map(|l| {
                let (k, v) = l.split_once('=').unwrap();
                (k.to_string(), v.to_string())
            })
            .collect();
        let c = |k: &str| cpp[k].as_str();
        let n = |k: &str| c(k).parse::<u64>().unwrap();
        let b = |k: &str| c(k) == "1";
        let ch = |k: &str| c(k).chars().next().unwrap();
        let ctx = format!("settings_{name}");

        assert_eq!(s.rocket_name.as_str(), c("rocketName"), "{ctx}");
        assert_eq!(s.profile.as_char(), ch("fltProfile"), "{ctx}");
        assert_eq!(if s.units == Units::Metric { 'M' } else { 'S' }, ch("units"), "{ctx}");
        assert_eq!(s.report_style, ch("reportStyle"), "{ctx}");
        assert_eq!(s.unit_convert.to_bits(), f32_hex(c("unitConvert")).to_bits(), "{ctx}");
        assert_eq!(s.setup_time_ms as u64, n("setupTime"), "{ctx}");
        assert_eq!(s.main_deploy_alt_m.to_bits(), f32_hex(c("mainDeployAlt")).to_bits(), "{ctx}");
        assert_eq!(s.apogee_delay_us as u64, n("apogeeDelay"), "{ctx}");
        assert_eq!(s.rcd_time_us as u64, n("rcdTime"), "{ctx}");
        assert_eq!(s.silent_mode, b("silentMode"), "{ctx}");
        assert_eq!(s.mag_switch_enable, b("magSwitchEnable"), "{ctx}");
        assert_eq!(s.inflight_recover as u64, n("inflightRecover"), "{ctx}");
        assert_eq!(s.gps_log, b("GPSlog"), "{ctx}");
        assert_eq!(s.fire_time_us as u64, n("fireTime"), "{ctx}");
        for (i, k) in ["pyro1Func", "pyro2Func", "pyro3Func", "pyro4Func"].iter().enumerate() {
            assert_eq!(s.pyro_func[i].as_char(), ch(k), "{ctx} {k}");
        }
        assert_eq!(s.tx_enable, b("TXenable"), "{ctx}");
        assert_eq!(s.tx_pwr as u64, n("TXpwr"), "{ctx}");
        assert_eq!(s.tx_freq_mhz.to_bits(), f32_hex(c("TXfreq")).to_bits(), "{ctx}");
        assert_eq!(s.fhss, b("FHSS"), "{ctx}");
        assert_eq!(s.booster_separation_delay_us as u64, n("boosterSeparationDelay"), "{ctx}");
        assert_eq!(s.sustainer_fire_delay_us as u64, n("sustainerFireDelay"), "{ctx}");
        assert_eq!(s.airstart1_event.as_char(), ch("airStart1Event"), "{ctx}");
        assert_eq!(s.airstart1_delay_us as u64, n("airStart1Delay"), "{ctx}");
        assert_eq!(s.airstart2_event.as_char(), ch("airStart2Event"), "{ctx}");
        assert_eq!(s.airstart2_delay_us as u64, n("airStart2Delay"), "{ctx}");
        assert_eq!(s.alt_threshold_m.to_string(), c("altThreshold"), "{ctx}");
        assert_eq!(s.max_angle_tenths.to_string(), c("maxAngle"), "{ctx}");
        assert_eq!(s.stable_rotn, b("stableRotn"), "{ctx}");
        assert_eq!(s.stable_vert, b("stableVert"), "{ctx}");
        assert_eq!(s.fly_back, b("flyBack"), "{ctx}");
        assert_eq!(s.serial_debug as u64, n("serialDebug"), "{ctx}");
    }
}

/// writeFloatData (truncating) and writeFloatData2 (dtostrf, rounding) on ~15,000
/// value/decimals pairs: hand-picked edge cases plus random values from 1e-6 to 3e4.
#[test]
fn number_formatting_matches_cpp() {
    let text = golden("floats.cpp.txt");
    let mut checked = 0;
    for line in text.lines() {
        let f: Vec<&str> = line.split('\t').collect();
        let v = f32_hex(f[0]);
        let d: u8 = f[1].parse().unwrap();
        if f[2] != "UB" {
            assert_eq!(trunc(v, d), f[2], "writeFloatData({v:e}, {d})");
            checked += 1;
        }
        assert_eq!(round(v, d), f[3], "writeFloatData2({v:e}, {d})");
        checked += 1;
    }
    assert!(checked > 30_000, "only {checked} comparisons");
}

/// createNextFileSD: file numbering (0, 1, 9, 12, 98 existing files), header with
/// and without test mode, GPS log file.
#[test]
fn new_file_names_and_header_match_cpp() {
    let text = golden("header.cpp.txt");
    let mut lines = text.lines().peekable();
    let mut cases = 0;
    while let Some(case) = lines.next() {
        let f: Vec<&str> = case.split('\t').collect();
        assert_eq!(f[0], "CASE");
        let (existing, test_mode, gps): (u16, bool, bool) = (f[1].parse().unwrap(), f[2] == "1", f[3] == "1");

        let card = MemStorage::new();
        for i in 1..=existing {
            card.insert(flight_file_name(i).as_str(), b"old");
        }
        let mut log = SdLog::create(card.clone(), LogLayout::new(test_mode, ProfileCode::Single), gps).unwrap();
        log.sync().unwrap();

        let mut expected_files = 0;
        while let Some(l) = lines.peek().filter(|l| l.starts_with("FILE\t")) {
            let f: Vec<&str> = l.splitn(3, '\t').collect();
            let got = card.contents(f[1]).unwrap_or_else(|| panic!("case {case}: {} not created", f[1]));
            assert_eq!(String::from_utf8(got).unwrap(), unescape(f[2]), "case {case}: {}", f[1]);
            expected_files += 1;
            lines.next();
        }
        let new_files = card.names().len() - existing as usize;
        assert_eq!(new_files, expected_files, "case {case}: created {:?}", card.names());
        cases += 1;
    }
    assert_eq!(cases, 6);
}

/// One parsed golden row: the C++ globals at the time of the call, and its output.
fn row_from_cpp(f: &[&str]) -> LogRow {
    let i = |k: usize| f[k].parse::<i64>().unwrap();
    let flt = |k: usize| f32_hex(f[k]);
    let on = |k: usize| f[k] == "1";
    let bits = |k: usize| -> Vec<bool> { f[k].chars().map(|c| c == '1').collect() };
    let ev = bits(23);
    let nf = bits(11);
    let cont = bits(25);
    let fire = bits(26);
    LogRow {
        time_us: i(0) as u32,
        accel: [i(1) as i16, i(2) as i16, i(3) as i16],
        gyro: [i(4) as i16, i(5) as i16, i(6) as i16],
        high_g: [i(7) as i16, i(8) as i16, i(9) as i16],
        debug: Some(DebugCols {
            cycles_btwn: i(10) as i32,
            new_accel: nf[0],
            new_gyro: nf[1],
            new_high_g: nf[2],
            sample_time_us: i(12) as u32,
            write_time_us: i(13) as u32,
        }),
        high_g_smooth: flt(14),
        roll_z: i(15) as i32,
        yaw_y: i(16) as i32,
        pitch_x: i(17) as i32,
        off_vert: i(18) as i32,
        accel_vel: flt(19),
        accel_alt: flt(20),
        fusion_vel: flt(21),
        fusion_alt: flt(22),
        events: EventFlags {
            liftoff: ev[0], booster_burnout: ev[1], booster_burnout_check: ev[2],
            booster_separation: ev[3], sustainer_fire_check: ev[4], sustainer_fire: ev[5],
            sustainer_ignition: ev[6], sustainer_burnout: ev[7],
            airstart1_check: ev[8], airstart1_fire: ev[9], airstart1_ignition: ev[10], airstart1_burnout: ev[11],
            airstart2_check: ev[12], airstart2_fire: ev[13], airstart2_ignition: ev[14], airstart2_burnout: ev[15],
            apogee: ev[16], apogee_fire: ev[17], main_deploy: ev[18], touchdown: ev[19], timeout: ev[20],
        },
        radio_event: i(24) as u8,
        pyro_cont: [cont[0], cont[1], cont[2], cont[3]],
        pyro_fire: [fire[0], fire[1], fire[2], fire[3]],
        fire_pin: i(27) as u8,
        baro: on(28).then(|| BaroRow { alt_m: flt(29), smooth_alt_m: flt(30), vel_mps: flt(31), pressure_hpa: flt(32) }),
        temp_c: on(33).then(|| flt(34)),
        batt_v: on(35).then(|| flt(36)),
        mag: on(37).then(|| [i(38) as i16, i(39) as i16, i(40) as i16]),
        gnss: on(41).then(|| GnssRow {
            lat_deg: flt(42), lon_deg: flt(43), speed_mph: flt(44), alt_m: flt(45), course_deg: flt(46), satellites: i(47) as u8,
        }),
        packet_num: on(48).then(|| i(49) as i16),
    }
}

/// writeSDflightData: 3,074 rows built from the OpenRocket flight traces (real
/// velocities, altitudes, radio events) plus random sensor values and new-sample
/// flags, and 800 rows of near-limit values; all four profiles, with and without test mode.
#[test]
fn data_rows_match_cpp() {
    let cases = [
        ("rows_S_tm0.cpp.txt", ProfileCode::Single, false),
        ("rows_2_tm1.cpp.txt", ProfileCode::TwoStage, true),
        ("rows_A_tm0.cpp.txt", ProfileCode::AirStart, false),
        ("rows_B_tm1.cpp.txt", ProfileCode::Booster, true),
    ];
    let mut rows = 0;
    for (file, profile, test_mode) in cases {
        let layout = LogLayout::new(test_mode, profile);
        for (n, line) in golden(file).lines().enumerate() {
            let f: Vec<&str> = line.split('\t').collect();
            assert_eq!(f.len(), 51, "{file}:{}", n + 1);
            let mut got = String::new();
            layout.row(&row_from_cpp(&f), &mut got).unwrap();
            assert_eq!(got, format!("{}\r\n", f[50]), "{file}:{}", n + 1);
            rows += 1;
        }
    }
    assert_eq!(rows, 3874, "row count changed: regenerate or update");
}

fn stamp(f: &[&str], at: usize) -> GnssStamp {
    GnssStamp {
        year: f[at].parse().unwrap(),
        month: f[at + 1].parse().unwrap(),
        day: f[at + 2].parse().unwrap(),
        hour: f[at + 3].parse().unwrap(),
        minute: f[at + 4].parse().unwrap(),
        second: f[at + 5].parse().unwrap(),
        alt_m: f32_hex(f[at + 6]),
        lat_deg: f32_hex(f[at + 7]),
        lon_deg: f32_hex(f[at + 8]),
    }
}

/// writeSDfooterClose for every profile: identical to the C++ except the three fixed bugs,
/// which are applied to the C++ text before comparing so every other byte is checked.
#[test]
fn footer_matches_cpp_except_fixes() {
    for name in SETTINGS_FILES {
        let s = settings(name);
        for (n, line) in golden(&format!("footer_{name}.cpp.txt")).lines().enumerate() {
            let f: Vec<&str> = line.split('\t').collect();
            let i16s = |at: usize| [f[at].parse().unwrap(), f[at + 1].parse().unwrap(), f[at + 2].parse().unwrap()];
            let footer = Footer {
                max_baro_alt_m: f32_hex(f[0]),
                max_gps_alt_m: f32_hex(f[1]),
                max_velocity_mps: f32_hex(f[2]),
                max_accel_mps2: f32_hex(f[3]),
                baro_base_alt_m: f32_hex(f[4]),
                pad_time_us: f[5].parse().unwrap(),
                yaw_y0_deg: f32_hex(f[6]),
                pitch_x0_deg: f32_hex(f[7]),
                accel0: i16s(8),
                high_g_z0: f[11].parse().unwrap(),
                mag0: i16s(12),
                gyro_bias: i16s(15),
                accel_bias: i16s(18),
                high_g_bias: i16s(21),
                mag_bias: i16s(24),
                baro_press_offset: f32_hex(f[27]),
                baro_temp_offset: f32_hex(f[28]),
                sea_level_pressure_hpa: f32_hex(f[29]),
                gnss_base_alt_m: f32_hex(f[30]),
                launch: stamp(&f, 31),
                landing: stamp(&f, 40),
                callsign: "KD9XYZ",
                hw_id: "41A",
                code_version: 4.72,
            };
            let mut cpp = unescape(f[49]);

            // fix L5: the landing line printed the liftoff date
            let hdr = "landing date, UTC time, landing altitude, landing latitude, landing longitude\r\n";
            let at = cpp.find(hdr).unwrap() + hdr.len();
            let wrong = format!("{}/{}/{},", footer.launch.day, footer.launch.month, footer.launch.year);
            let right = format!("{}/{}/{},", footer.landing.day, footer.landing.month, footer.landing.year);
            assert!(cpp[at..].starts_with(&wrong), "{name}#{n}: expected the C++ bug (liftoff date on the landing line)");
            cpp.replace_range(at..at + wrong.len(), &right);

            // fix L9: missing comma in the settings header
            cpp = cpp.replace("seaLevelPressureignitionDelay", "seaLevelPressure, ignitionDelay")
                .replace("seaLevelPressureaistart1event", "seaLevelPressure, aistart1event");

            // fix: missing comma after each airstart event letter
            if s.profile == ProfileCode::AirStart {
                let d1 = trunc(s.airstart1_delay_us as f32 * 0.000001, 1);
                let d2 = trunc(s.airstart2_delay_us as f32 * 0.000001, 1);
                let (e1, e2) = (s.airstart1_event.as_char(), s.airstart2_event.as_char());
                let bug = format!(",{e1}{d1},{e2}{d2},");
                assert!(cpp.contains(&bug), "{name}#{n}: expected the C++ bug {bug:?}");
                cpp = cpp.replace(&bug, &format!(",{e1},{d1},{e2},{d2},"));
            }

            let mut got = String::new();
            write_footer(&mut got, &footer, &s).unwrap();
            assert_eq!(got, cpp, "{name}#{n}");
        }
    }
}

// ===========================================================================
// Fixed bugs: what the C++ did, and what the Rust does instead
// ===========================================================================

fn gps_chars(n: usize) -> Vec<u8> {
    (0..n).map(|i| b'A' + (i % 26) as u8).collect()
}

/// L6: the C++ drops the character that arrives when the 1 KB buffer is full, and never
/// writes the last partial buffer. The Rust log keeps every character.
#[test]
fn gps_log_keeps_every_character() {
    let input = gps_chars(2500);
    // the C++ result, from the golden file: chars 1024 and 2049 dropped, last 450 never written
    let cpp = unescape(golden("gpslog_2500.cpp.txt").trim_end_matches('\n'));
    let mut expect_cpp = b"GPS Log\r\n".to_vec();
    expect_cpp.extend_from_slice(&input[..1024]);
    expect_cpp.extend_from_slice(&input[1025..2049]);
    assert_eq!(cpp.as_bytes(), expect_cpp.as_slice(), "C++ GPS log isn't the documented lossy version");

    let card = MemStorage::new();
    let s = settings("original");
    let mut log = SdLog::create(card.clone(), LogLayout::new(false, ProfileCode::Single), true).unwrap();
    for &c in &input {
        log.gps_char(c).unwrap();
    }
    log.close(&Footer::default(), &s).unwrap();
    let mut expect = b"GPS Log\r\n".to_vec();
    expect.extend_from_slice(&input);
    assert_eq!(card.contents("GPSlog01.nmea").unwrap(), expect);
}

/// L2: writeFloatData cast the integer part to int16_t (e.g. a fusion altitude of 40 km).
#[test]
fn large_and_non_finite_floats() {
    assert_eq!(trunc(40000.5, 2), "40000.50");
    assert_eq!(trunc(-98765.25, 2), "-98765.25");
    assert_eq!(trunc(32768.0, 1), "32768.0");
    assert_eq!(trunc(f32::NAN, 2), "nan");
    assert_eq!(trunc(f32::INFINITY, 2), "inf");
    assert_eq!(trunc(f32::NEG_INFINITY, 2), "-inf");
    // unchanged C++ behaviour below the old limit
    assert_eq!(trunc(32767.5, 1), "32767.5");
    assert_eq!(trunc(-0.0, 2), "0.0");
}

/// L3: the C++ name builder breaks at 100 ("FLIGHT10." ). Rust continues to FLIGHT999.
#[test]
fn file_numbers_past_99() {
    let card = MemStorage::new();
    for i in 1..=99 {
        card.insert(flight_file_name(i).as_str(), b"old");
    }
    let log = SdLog::create(card.clone(), LogLayout::new(false, ProfileCode::Single), true).unwrap();
    assert_eq!(log.file_number(), 100);
    assert!(card.contents("FLIGHT100.txt").is_some());
    assert!(card.contents("GPSlog100.nmea").is_some());

    let full = MemStorage::new();
    for i in 1..=MAX_FILE_NUMBER {
        full.insert(flight_file_name(i).as_str(), b"");
    }
    assert_eq!(SdLog::create(full, LogLayout::new(false, ProfileCode::Single), false).err(), Some(LogError::NoFileNumberLeft));
}

/// L6/L7: reopen appends to the last flight file and its GPS log, and refuses when there
/// is no flight file (the C++ opened FLIGHT00.txt).
#[test]
fn reopen_after_reboot() {
    assert_eq!(
        SdLog::reopen(MemStorage::new(), LogLayout::new(false, ProfileCode::Single), false).err(),
        Some(LogError::NoPreviousFile)
    );
    let card = MemStorage::new();
    card.insert("FLIGHT01.txt", b"first\r\n");
    card.insert("FLIGHT02.txt", b"second\r\n");
    card.insert("GPSlog02.nmea", b"GPS Log\r\n");
    let mut log = SdLog::reopen(card.clone(), LogLayout::new(false, ProfileCode::Single), true).unwrap();
    assert_eq!(log.file_number(), 2);
    log.write_row(&LogRow::default()).unwrap();
    log.gps_char(b'$').unwrap();
    log.close(&Footer::default(), &settings("original")).unwrap();
    assert!(String::from_utf8(card.contents("FLIGHT02.txt").unwrap()).unwrap().starts_with("second\r\n0,"));
    assert_eq!(card.contents("GPSlog02.nmea").unwrap(), b"GPS Log\r\n$");
    assert_eq!(card.contents("FLIGHT01.txt").unwrap(), b"first\r\n");
}

/// Rows reach the card only on sync/close, as with SdFat; the event logic's sync_sd
/// is what makes them survive a power loss.
#[test]
fn rows_survive_power_loss_only_after_sync() {
    let card = MemStorage::new();
    let mut log = SdLog::create(card.clone(), LogLayout::new(false, ProfileCode::Single), false).unwrap();
    let header_len = card.contents("FLIGHT01.txt").unwrap().len();
    log.write_row(&LogRow { time_us: 1, ..Default::default() }).unwrap();
    log.sync().unwrap();
    log.write_row(&LogRow { time_us: 2, ..Default::default() }).unwrap();
    drop(log); // power loss
    let text = String::from_utf8(card.contents("FLIGHT01.txt").unwrap()).unwrap();
    assert_eq!(text[header_len..].lines().count(), 1);
    assert!(text[header_len..].starts_with("1,"));
}

/// L13: a line that doesn't fit its buffer is an error, not a memory overrun.
#[test]
fn line_buffer_overflow_is_an_error() {
    use std::fmt::Write;
    let mut b: LineBuf<8> = LineBuf::new();
    assert!(b.write_str("12345678").is_ok());
    assert!(b.write_str("9").is_err());
    assert_eq!(b.as_str(), "12345678");
}

// ----- Settings.txt (S1-S5) -----

fn original_text() -> String {
    golden("settings_original.txt")
}

/// S2: values are matched by key, so reordering the file changes nothing.
#[test]
fn settings_order_does_not_matter() {
    let text = original_text();
    let mut lines: Vec<&str> = text.lines().collect();
    lines.reverse();
    assert_eq!(SettingsFile::parse(&lines.join("\n")).unwrap(), SettingsFile::parse(&text).unwrap());
}

/// S1: a truncated file is an error naming the first missing key (the C++ hangs forever).
#[test]
fn truncated_settings_file_is_an_error() {
    let text = original_text();
    let cut = text.find("TXenable").unwrap();
    assert_eq!(SettingsFile::parse(&text[..cut]), Err(ParseError::MissingKey("TXenable")));
    assert_eq!(SettingsFile::parse(""), Err(ParseError::MissingKey("Rocket Name")));
}

/// S3: a name over 20 characters is rejected (the C++ writes past rocketName[20]).
#[test]
fn long_rocket_name_is_rejected() {
    let text = original_text().replace("Rocket Name = Mach Shock", "Rocket Name = This Name Is Way Too Long");
    assert_eq!(SettingsFile::parse(&text), Err(ParseError::NameTooLong));
    let ok = original_text().replace("Rocket Name = Mach Shock", "Rocket Name = Exactly Twenty Chars");
    assert_eq!(SettingsFile::parse(&ok).unwrap().rocket_name.as_str(), "Exactly Twenty Chars");
}

/// S4: "key=value" and extra spaces parse (the C++ drops exactly one character after '=').
#[test]
fn settings_whitespace_is_trimmed() {
    let text = original_text().replace("mainDeployAlt = 700", "mainDeployAlt=700").replace("TXpwr = 13", "TXpwr   =   13  ");
    let s = SettingsFile::parse(&text).unwrap();
    assert_eq!(s.main_deploy_alt_m, 700.0 / 3.2808);
    assert_eq!(s.tx_pwr, 13);
}

/// S5: maxAngleOffVertical keeps its fraction (the C++ truncates 20.5 to 20 before * 10).
#[test]
fn max_angle_keeps_fraction() {
    let text = original_text().replace("maxAngleOffVertical = 20", "maxAngleOffVertical = 20.5");
    assert_eq!(SettingsFile::parse(&text).unwrap().max_angle_tenths, 205);
}

/// Typos and bad values are errors instead of silently becoming 0 (atof) or shifting
/// every later setting (order-based parsing).
#[test]
fn bad_settings_are_errors() {
    let t = original_text();
    assert!(matches!(SettingsFile::parse(&t.replace("TXpwr = 13", "TXpwer = 13")), Err(ParseError::UnknownKey(_))));
    assert_eq!(SettingsFile::parse(&format!("{t}\nFHSS = 1\n")), Err(ParseError::DuplicateKey("FHSS")));
    assert_eq!(SettingsFile::parse(&t.replace("mainDeployAlt = 700", "mainDeployAlt = 700 ft")), Err(ParseError::BadValue("mainDeployAlt")));
    assert_eq!(SettingsFile::parse(&t.replace("pyro3function = A", "pyro3function = X")), Err(ParseError::BadValue("pyro3function")));
    assert_eq!(SettingsFile::parse(&t.replace("TXpwr = 13", "TXpwr = 300")), Err(ParseError::BadValue("TXpwr")));
    assert_eq!(SettingsFile::parse(&t.replace("apogeeDelay = 0.0", "apogeeDelay = -1")), Err(ParseError::BadValue("apogeeDelay")));
}

/// The parsed file feeds the event logic's Settings.
#[test]
fn settings_file_to_flight_settings() {
    let s = settings("2stage_metric");
    let f = s.flight_settings();
    assert_eq!(f.main_deploy_alt_m, 656.16f32);
    assert_eq!(f.apogee_delay_us, 100_000);
    assert_eq!(f.fire_time_us, 300_000);
    assert_eq!(f.max_angle_tenths, 200);
    assert_eq!(f.pyro_roles, [PyroRole::BoosterSeparation, PyroRole::SustainerIgnition, PyroRole::Apogee, PyroRole::Main]);
    assert_eq!(f.flight_profile, FlightProfile::TwoStage { booster_separation_delay_us: 500_000, sustainer_fire_delay_us: 1_700_000 });
    let a = settings("airstart").flight_settings();
    assert!(matches!(a.flight_profile, FlightProfile::AirStart { airstart1: AirstartConfig { trigger: AirstartTrigger::Ignition, delay_us: 1_250_000 }, .. }));
}

/// Settings.txt read from the card, as at boot.
#[test]
fn load_settings_from_card() {
    let mut card = MemStorage::new();
    card.insert("Settings.txt", original_text().as_bytes());
    let mut buf = [0u8; 8192];
    let s = load_settings(&mut card, &mut buf).unwrap();
    assert_eq!(s.rocket_name.as_str(), "Mach Shock");
    let mut small = [0u8; 100];
    assert_eq!(load_settings(&mut card, &mut small), Err(SettingsLoadError::TooLarge));
    assert!(matches!(load_settings(&mut MemStorage::new(), &mut buf), Err(SettingsLoadError::Storage(_))));
    // check the file is still readable through the trait
    let mut f = card.open_read("Settings.txt").unwrap();
    assert!(f.read(&mut small).unwrap() > 0);
}
