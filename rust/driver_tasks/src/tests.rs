//! Every driver task on the fake board, with a stand-in flight task.

use crate::messages::*;
use crate::{board, flight, run_for_ms, spawn_drivers};
use drivers::lsm6dsox::Sample;
use drivers::types::Raw3;
use std::cell::RefCell;
use strangelove::mailbox::{MailboxEncodeable, Sender};
use strangelove::time::{Duration, Timer};
use strangelove::{Spawner, TaskPriority};

const IMU: u8 = 0x6A;
const BARO: u8 = 0x77;

/// What the stand-in flight task received, and what it should send next.
#[derive(Default)]
struct Link {
    sensors: Vec<SensorEvent>,
    gps: Vec<GpsEvent>,
    pyro: Vec<PyroStatus>,
    radio_out: Vec<RadioCommand>,
    gps_out: Vec<GpsCommand>,
    fire_out: Vec<Fire>,
    hang: bool,
}

thread_local!(static LINK: RefCell<Link> = RefCell::default());

fn link<R>(f: impl FnOnce(&mut Link) -> R) -> R {
    LINK.with(|l| f(&mut l.borrow_mut()))
}

async fn send_all<T: MailboxEncodeable>(tx: &Sender<'_, T>, msgs: Vec<T>) {
    for m in msgs {
        assert!(tx.send(m).await.is_ok());
    }
}

fn start(spawner: &Spawner) {
    spawn_drivers(spawner);
    let stand_in = flight::flight::mock(|i2c, spi, gps, pyro, radio, gps_commands, fire| async move {
        loop {
            let (r, g, f) = link(|l| {
                l.sensors.extend(i2c.try_recv_without_waiting().ok());
                l.sensors.extend(spi.try_recv_without_waiting().ok());
                l.gps.extend(gps.try_recv_without_waiting().ok());
                l.pyro.extend(pyro.try_recv_without_waiting().ok());
                (std::mem::take(&mut l.radio_out), std::mem::take(&mut l.gps_out), std::mem::take(&mut l.fire_out))
            });
            send_all(&radio, r).await;
            send_all(&gps_commands, g).await;
            send_all(&fire, f).await;
            if link(|l| l.hang) {
                core::future::pending::<()>().await;
            }
            Timer::after(Duration::from_micros(200)).await;
        }
    });
    spawner.spawn(stand_in, TaskPriority::Normal).unwrap();
}

fn count(f: impl Fn(&SensorData) -> bool) -> usize {
    link(|l| l.sensors.iter().filter(|e| f(&e.data)).count())
}

fn pressures() -> Vec<i32> {
    link(|l| l.sensors.iter().filter_map(|e| match e.data { SensorData::Pressure(p) => Some(p), _ => None }).collect())
}

fn close_to_sea_level(p: i32) -> bool {
    (p - 101_325).abs() < 20
}

#[strangelove::test(timeout = 60)]
async fn every_sensor_reports_at_its_own_rate(spawner: Spawner) {
    start(&spawner);
    run_for_ms(500).await; // setup
    link(|l| l.sensors.clear());
    run_for_ms(1000).await;

    let imu = count(|d| matches!(d, SensorData::Imu(_)));
    let baro = count(|d| matches!(d, SensorData::Pressure(_)));
    let mag = count(|d| matches!(d, SensorData::Mag(_)));
    let high_g = count(|d| matches!(d, SensorData::HighG(_)));
    println!("imu {imu}, baro {baro}, mag {mag}, high-G {high_g}");
    assert!((1500..=1670).contains(&imu), "imu {imu}");
    assert!((95..=101).contains(&baro), "baro {baro}");
    assert!((38..=41).contains(&mag), "mag {mag}");
    assert!((900..=1001).contains(&high_g), "high-G {high_g}");
    assert_eq!(count(|d| matches!(d, SensorData::Fault(_))), 0);

    // at rest on the pad: 1 g on z, sea level pressure
    assert_eq!(count(|d| matches!(d, SensorData::Imu(s) if (s.accel().z() - 2049).abs() > 3)), 0);
    assert!(pressures().into_iter().all(close_to_sea_level), "{:?}", pressures());
    strangelove::test::pass();
}

#[strangelove::test(timeout = 60)]
async fn dead_imu_is_reported_and_the_rest_of_the_bus_carries_on(spawner: Spawner) {
    start(&spawner);
    run_for_ms(500).await;

    board::silence_i2c(IMU, 0);
    run_for_ms(5).await; // let readings already on the way arrive
    link(|l| l.sensors.clear());
    run_for_ms(500).await;
    assert_eq!(count(|d| matches!(d, SensorData::Imu(_))), 0);
    assert!(count(|d| matches!(d, SensorData::Fault(Part::Imu))) > 700);
    assert!(pressures().len() > 45);
    assert!(count(|d| matches!(d, SensorData::Mag(_))) >= 19);

    board::restore_i2c(IMU);
    run_for_ms(5).await;
    link(|l| l.sensors.clear());
    run_for_ms(100).await;
    assert!(count(|d| matches!(d, SensorData::Imu(_))) > 150, "imu came back");
    assert_eq!(count(|d| matches!(d, SensorData::Fault(_))), 0);
    strangelove::test::pass();
}

#[strangelove::test(timeout = 60)]
async fn imu_that_lost_its_settings_is_set_up_again(spawner: Spawner) {
    start(&spawner);
    run_for_ms(500).await;
    link(|l| l.sensors.clear());
    board::with(|b| b.world.borrow_mut().faults.imu_resets += 1);
    run_for_ms(100).await;
    assert_eq!(count(|d| matches!(d, SensorData::Fault(Part::Imu))), 1);
    assert!(count(|d| matches!(d, SensorData::Imu(_))) > 150);
    assert_eq!(count(|d| matches!(d, SensorData::Imu(s) if *s == Sample::default())), 0, "zeros got through");
    strangelove::test::pass();
}

// Each reading is two transactions: fetch the result, start the next conversion. Cut the bus after
// every possible transaction of the 11-reading pressure/temperature cycle.
#[strangelove::test(timeout = 120)]
async fn barometer_never_reports_a_wrong_pressure_after_a_dropout(spawner: Spawner) {
    start(&spawner);
    run_for_ms(500).await;
    for i in 0..22 {
        link(|l| l.sensors.clear());
        board::silence_i2c(BARO, i);
        run_for_ms(150).await;
        board::restore_i2c(BARO);
        run_for_ms(300).await;
        assert!(count(|d| matches!(d, SensorData::Fault(Part::Baro))) > 0);
        let p = pressures();
        assert!(p.iter().all(|&p| close_to_sea_level(p)), "dropout {i}: {p:?}");
        link(|l| l.sensors.clear());
        run_for_ms(100).await;
        assert!(pressures().len() >= 9, "barometer came back");
    }
    strangelove::test::pass();
}

#[strangelove::test(timeout = 60)]
async fn radio_sends_packets_in_order_on_the_chosen_frequency(spawner: Spawner) {
    start(&spawner);
    link(|l| {
        l.radio_out = vec![
            RadioCommand::SetFrequency(433_250_000),
            RadioCommand::SetPower(13),
            RadioCommand::packet(b"first").unwrap(),
            RadioCommand::packet(b"second").unwrap(),
        ]
    });
    run_for_ms(1000).await;
    board::with(|b| {
        let log = b.radio_log.borrow();
        let sent: Vec<&[u8]> = log.sent.iter().map(|p| &p.bytes[..]).collect();
        assert_eq!(sent, [&b"first"[..], b"second"]);
        assert!(log.sent.iter().all(|p| p.freq_hz.abs_diff(433_250_000) < 100 && p.power_dbm == 13));
    });
    assert_eq!(count(|d| matches!(d, SensorData::Fault(_))), 0);
    strangelove::test::pass();
}

#[strangelove::test(timeout = 60)]
async fn gps_configures_and_reports_fixes(spawner: Spawner) {
    start(&spawner);
    link(|l| l.gps_out = vec![GpsCommand::ConfigureFlight]);
    run_for_ms(1000).await;
    assert!(link(|l| l.gps.contains(&GpsEvent::Configured)));
    link(|l| l.gps.clear());
    run_for_ms(1000).await;
    link(|l| {
        assert!((9..=11).contains(&l.gps.len()), "10 Hz after configuring: {:?}", l.gps);
        for e in &l.gps {
            let GpsEvent::Fix { lat, lon, sats, .. } = *e else { panic!("{e:?}") };
            assert!((lat - 28.61).abs() < 0.001 && (lon + 80.6).abs() < 0.001 && sats == 9);
        }
    });
    link(|l| l.gps_out = vec![GpsCommand::PowerSave]);
    run_for_ms(500).await;
    assert!(link(|l| l.gps.contains(&GpsEvent::PowerSaving)));
    strangelove::test::pass();
}

#[strangelove::test(timeout = 60)]
async fn fire_pulse_ends_even_if_the_flight_task_hangs(spawner: Spawner) {
    start(&spawner);
    run_for_ms(200).await;
    assert_eq!(link(|l| l.pyro.last().copied()), Some(PyroStatus { continuity: [true; 4], firing: [false; 4] }));

    // fire the drogue, then never run again
    link(|l| {
        l.fire_out = vec![Fire { channel: 2, pulse_ms: 500 }];
        l.hang = true;
    });
    run_for_ms(1000).await;
    board::with(|b| {
        let edges = b.ematches[2].borrow().fire_edges.clone();
        let [.., (on, true), (off, false)] = edges[..] else { panic!("{edges:?}") };
        assert!((499_000..=503_000).contains(&(off - on)), "pulse {} us", off - on);
        assert!(b.ematches[2].borrow().burned);
        for i in [0, 1, 3] {
            assert!(b.ematches[i].borrow().fire_edges.iter().all(|e| !e.1), "channel {i} fired");
        }
    });
    strangelove::test::pass();
}

fn round_trip<T: MailboxEncodeable + PartialEq + std::fmt::Debug + Copy>(msg: T) {
    let bytes = msg.encode().unwrap();
    assert_eq!(T::check_and_decode(bytes).unwrap(), msg);
}

#[test]
fn messages_survive_the_mailbox() {
    let (a, b) = (Raw3::new(1, -2, i16::MAX), Raw3::new(i16::MIN, 0, 300));
    for data in [
        SensorData::Imu(Sample::new(a, b)),
        SensorData::Pressure(-101_325),
        SensorData::Mag(a),
        SensorData::HighG(b),
        SensorData::Fault(Part::Imu),
        SensorData::Fault(Part::Baro),
        SensorData::Fault(Part::Mag),
        SensorData::Fault(Part::HighG),
        SensorData::Fault(Part::Radio),
    ] {
        round_trip(SensorEvent { t_us: 0xDEAD_BEEF, data });
    }
    round_trip(RadioCommand::packet(&[7; MAX_PACKET]).unwrap());
    round_trip(RadioCommand::SetFrequency(433_250_000));
    round_trip(RadioCommand::SetPower(-3));
    assert_eq!(RadioCommand::packet(&[0; MAX_PACKET + 1]), None);
    round_trip(GpsEvent::Fix { t_us: 5, lat: 28.61, lon: -80.6, alt_m: 12.5, sats: 9 });
    round_trip(GpsEvent::Configured);
    round_trip(GpsEvent::PowerSaving);
    round_trip(GpsEvent::Fault { t_us: 9 });
    round_trip(GpsCommand::ConfigureFlight);
    round_trip(GpsCommand::PowerSave);
    round_trip(Fire { channel: 3, pulse_ms: 500 });
    round_trip(PyroStatus { continuity: [true, false, true, true], firing: [false, false, true, false] });
}

#[test]
fn corrupt_fire_commands_are_rejected() {
    assert!(Fire { channel: 4, pulse_ms: 500 }.encode().is_err());
    assert!(Fire::check_and_decode([0; 5]).is_err());
    assert!(Fire::check_and_decode([0xFF; 5]).is_err());
    let good = Fire { channel: 2, pulse_ms: 500 }.encode().unwrap();
    for (byte, bit) in [(0, 0), (1, 0), (4, 0)] {
        let mut bad = good;
        bad[byte] ^= 1 << bit;
        assert!(Fire::check_and_decode(bad).is_err());
    }
}
