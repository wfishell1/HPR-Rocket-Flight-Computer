//! Flies an OpenRocket flight through the driver tasks, with a minimal stand-in for the flight task
//! so the drivers can be tried before the real one (flight.rs) exists. No SD log.

use crate::messages::*;
use crate::{board, flight, run_for_ms, yield_now};
use ::flight::flight_loop::{self, BaroReading, FlightComputer, GpsFix, SensorFrame};
use ::flight::telemetry::Telemetry;
use drivers::types::Raw3;
use sim::driver_replay::{Attitude, CALLSIGN, ROCKET_NAME, TX_FREQ_HZ, TX_POWER_DBM, board_loop_config, physics_for};
use sim::{Options, Sample, off_vert_override, read_sensors, settings_for};
use std::cell::Cell;
use std::fmt::Write;
use strangelove::time::{Duration, Instant, Timer};
use strangelove::{Spawner, TaskPriority};

const SETUP_MS: u32 = 1000;
const TICK: Duration = Duration::from_millis(1);

thread_local! {
    /// set once the pad is ready, so the flight computer starts on the first sample
    static STARTED: Cell<bool> = const { Cell::new(false) };
    /// OpenRocket's tilt, as the other replays use (its gyro rates don't match its tilt)
    static TILT: Cell<Option<i64>> = const { Cell::new(None) };
}

fn xyz(v: Raw3) -> [i16; 3] { [v.x(), v.y(), v.z()] }

fn spawn_stand_in(spawner: &Spawner) {
    let stand_in = flight::flight::mock(|i2c, spi, gps, pyro, radio, gps_commands, fire| async move {
        let o = Options::default();
        let settings = settings_for(&o);
        let pulse_ms = (settings.fire_time_us / 1000) as u16;
        let _ = radio.send(RadioCommand::SetFrequency(TX_FREQ_HZ)).await;
        let _ = radio.send(RadioCommand::SetPower(TX_POWER_DBM)).await;

        let mut frame = SensorFrame::default();
        let mut computer: Option<FlightComputer> = None;
        let mut pins = [false; 4];
        let mut next_tick = Instant::now();
        loop {
            for event in [i2c.try_recv_without_waiting(), spi.try_recv_without_waiting()].into_iter().flatten() {
                match event.data {
                    SensorData::Imu(s) => {
                        frame.accel = Some(xyz(s.accel()));
                        frame.gyro = Some(xyz(s.gyro()));
                    }
                    SensorData::Pressure(pa) => frame.baro = Some(BaroReading { pressure_hpa: pa as f32 / 100.0, temp_c: None }),
                    SensorData::Mag(v) => frame.mag = Some(xyz(v)),
                    SensorData::HighG(v) => frame.high_g = Some(xyz(v)),
                    SensorData::Fault(_) => {} // no new value: the flight computer keeps the last one
                }
            }
            if let Ok(GpsEvent::Fix { lat, lon, alt_m, sats, .. }) = gps.try_recv_without_waiting() {
                frame.gps = Some(GpsFix { lat, lon, alt_m, sats });
            }
            if let Ok(status) = pyro.try_recv_without_waiting() {
                frame.continuity = status.continuity;
            }

            if STARTED.get() && Instant::now() >= next_tick {
                next_tick = Instant::now() + TICK;
                let computer = computer.get_or_insert_with(|| {
                    let telemetry = Telemetry::new(CALLSIGN, ROCKET_NAME, false, TX_FREQ_HZ as f32 / 1e6).expect("telemetry");
                    let mut c = FlightComputer::new(settings, board_loop_config(&o), Some(telemetry), now_us());
                    c.preflight_check(frame.continuity);
                    c
                });
                frame.now_us = now_us();
                frame.off_vert_override = TILT.get();
                let report = computer.tick(&frame);
                frame = SensorFrame { continuity: frame.continuity, ..SensorFrame::default() };

                for (i, (was, &on)) in pins.iter_mut().zip(&report.pyros).enumerate() {
                    if on && !*was {
                        let _ = fire.send(Fire { channel: i as u8, pulse_ms }).await;
                    }
                    *was = on;
                }
                if let Some(cmd) = report.telemetry.as_ref().and_then(|p| RadioCommand::packet(p.as_slice())) {
                    send_or_drop(&radio, cmd).await;
                }
                match report.gps_command {
                    Some(flight_loop::GpsCommand::ConfigureFlight) => send_or_drop(&gps_commands, GpsCommand::ConfigureFlight).await,
                    Some(flight_loop::GpsCommand::PowerSave) => send_or_drop(&gps_commands, GpsCommand::PowerSave).await,
                    None => {}
                }
            }
            Timer::after(Duration::from_micros(200)).await;
        }
    });
    spawner.spawn(stand_in, TaskPriority::Normal).unwrap();
}

fn expose(s: &Sample, att: Attitude) {
    board::with(|b| {
        let now = b.world.borrow().now_us;
        *b.world.borrow_mut() = physics_for(s, now, att);
    });
    TILT.set(off_vert_override(s, &Options::default()));
}

/// Fly `flight_csv` and write every fire pin change to `pyro_csv`, in OpenRocket time.
pub async fn fly(spawner: &Spawner, flight_csv: &str, pyro_csv: &str) {
    let samples = read_sensors(flight_csv.as_ref()).expect("flight csv");
    let mut att = Attitude::default();
    expose(&samples[0], att);
    spawn_stand_in(spawner);
    run_for_ms(SETUP_MS).await;

    let start = now_us();
    STARTED.set(true);
    let mut last = samples[0].time_us;
    for s in &samples {
        while now_us().wrapping_sub(start) < s.time_us {
            board::advance(50);
            yield_now().await;
        }
        att.off_vert_deg = s.off_vert_deg;
        att.roll_deg += s.gyro_dps[2] * (s.time_us - last) as f64 * 1e-6;
        last = s.time_us;
        expose(s, att);
    }

    let mut out = String::from("time_s,channel,level\n");
    board::with(|b| {
        for (i, e) in b.ematches.iter().enumerate() {
            for &(t, level) in &e.borrow().fire_edges {
                writeln!(out, "{:.6},{},{}", t.wrapping_sub(start) as i32 as f64 * 1e-6, i + 1, level as u8).unwrap();
            }
        }
        println!("{} radio packets", b.radio_log.borrow().sent.len());
    });
    std::fs::write(pyro_csv, out).expect("write pyro csv");
}
