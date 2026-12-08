//! Every fake chip, driven by the real driver for that part.

use drivers::bus::{I2cBus, SpiBus};
use drivers::h3lis331dl::H3lis331dlDriver;
use drivers::lis3mdl::Lis3mdlDriver;
use drivers::lsm6dsox::{self, Lsm6dsoxDriver};
use drivers::ms5611::Ms5611Driver;
use drivers::pyro::PyroChannel;
use drivers::sd::{Storage, StorageFile};
use drivers::sx127x::{self, Sx127xDriver};
use drivers::ublox::UbloxDriver;
use fake_chips::pins::{igniter, FakeOutputPin};
use fake_chips::sd::FakeSdCard;
use fake_chips::*;

fn advance(w: &World, us: u32) {
    let mut p = w.borrow_mut();
    p.now_us = p.now_us.wrapping_add(us);
}

#[test]
fn imu() {
    let w = world(Physics { accel_mps2: [1.0, -2.0, 5.0 * STANDARD_G], gyro_dps: [10.0, -250.0, 1500.0], ..Default::default() });
    let bus = I2cBus::new(FakeI2c::new(Lsm6dsox::ADDR, Lsm6dsox::new(), w.clone()), Lsm6dsox::ADDR);
    let mut imu = Lsm6dsoxDriver::new(bus).expect("driver accepts the fake chip");
    let s = imu.read().unwrap();
    let a_g = |c: i16| c as f64 * lsm6dsox::ACCEL_SCALE as f64;
    let g_d = |c: i16| c as f64 * lsm6dsox::GYRO_SCALE as f64;
    assert!((a_g(s.accel().z()) - 5.0).abs() < 0.001);
    assert!((a_g(s.accel().x()) * STANDARD_G - 1.0).abs() < 0.01);
    assert!((g_d(s.gyro().y()) + 250.0).abs() < 0.07);
    assert!((g_d(s.gyro().z()) - 1500.0).abs() < 0.07);
    // saturates at full scale like the real ADC
    w.borrow_mut().accel_mps2[2] = 40.0 * STANDARD_G;
    assert_eq!(imu.read().unwrap().accel().z(), i16::MAX);
}

#[test]
fn barometer() {
    for (mbar, temp) in [(1013.25, 15.0), (850.0, 25.0), (700.0, -5.0), (950.0, -20.0)] {
        let w = world(Physics { pressure_mbar: mbar, temp_c: temp, ..Default::default() });
        let bus = I2cBus::new(FakeI2c::new(Ms5611::ADDR, Ms5611::default(), w.clone()), Ms5611::ADDR);
        let mut baro = Ms5611Driver::new(bus, &mut SimDelay(w.clone())).expect("driver accepts the fake chip");
        let mut got = None;
        for _ in 0..3 {
            advance(&w, drivers::ms5611::SAMPLE_PERIOD_US);
            if let Some(p) = baro.poll().unwrap() {
                got = Some(p);
            }
        }
        let p = got.expect("pressure reading") as f64 / 100.0;
        assert!((p - mbar).abs() <= 0.02, "{} mbar at {} C read back as {}", mbar, temp, p);
    }
}

#[test]
fn barometer_read_too_early_returns_zero() {
    let w = world(Physics::default());
    let bus = I2cBus::new(FakeI2c::new(Ms5611::ADDR, Ms5611::default(), w.clone()), Ms5611::ADDR);
    let mut baro = Ms5611Driver::new(bus, &mut SimDelay(w.clone())).unwrap();
    // polled 1 ms into a 9 ms conversion: the chip returns 0 and the driver gets nonsense
    advance(&w, 1000);
    assert!(baro.poll().unwrap().unwrap() <= 0);
}

#[test]
fn high_g_and_magnetometer() {
    let w = world(Physics { accel_mps2: [0.0, 0.0, 50.0 * STANDARD_G], ..Default::default() });
    let bus = I2cBus::new(FakeI2c::new(H3lis331dl::ADDR, H3lis331dl::new(), w.clone()), H3lis331dl::ADDR).with_inc(0x80);
    let mut hg = H3lis331dlDriver::new(bus).unwrap();
    let z = hg.read().unwrap().z() as f64 * drivers::h3lis331dl::ACCEL_SCALE as f64;
    assert!((z - 50.0).abs() < 0.05, "{}", z);

    let bus = I2cBus::new(FakeI2c::new(Lis3mdl::ADDR, Lis3mdl::new(), w.clone()), Lis3mdl::ADDR).with_inc(0x80);
    let mut mag = Lis3mdlDriver::new(bus).unwrap();
    let m = mag.read().unwrap();
    assert!((m.x() as f64 * drivers::lis3mdl::MAG_SCALE as f64 - 0.2).abs() < 0.001);
    assert!((m.z() as f64 * drivers::lis3mdl::MAG_SCALE as f64 + 0.45).abs() < 0.001);
}

#[test]
fn wrong_address_is_not_acknowledged() {
    let w = world(Physics::default());
    let bus = I2cBus::new(FakeI2c::new(Lsm6dsox::ADDR, Lsm6dsox::new(), w), 0x6B);
    assert!(Lsm6dsoxDriver::new(bus).is_err());
}

#[test]
fn radio_sends_packets_with_the_right_timing() {
    let w = world(Physics::default());
    let mut reset = FakeOutputPin::new(w.clone());
    let chip = Sx127x::new();
    let log = chip.log();
    let spi = SpiBus::new(FakeSpi::new(chip, w.clone()), sx127x::MASKS);
    let mut radio = Sx127xDriver::new(spi, &mut reset, &mut SimDelay(w.clone())).expect("driver accepts the fake radio");
    // reset pulsed high -> low -> high
    assert_eq!(reset.edges.iter().map(|e| e.1).collect::<Vec<_>>(), vec![true, false, true]);

    radio.set_frequency(433_250_000).unwrap();
    radio.set_power(13).unwrap();
    let packet: Vec<u8> = (0..62).collect();
    radio.send(&packet).unwrap();
    // busy until the packet's time on air has passed
    assert!(matches!(radio.send(&packet), Err(drivers::sx127x::Error::Busy)));
    assert!(!radio.is_done().unwrap());
    advance(&w, 50_000);
    assert!(!radio.is_done().unwrap(), "62 bytes at SF7/125 kHz take ~118 ms");
    advance(&w, 80_000);
    assert!(radio.is_done().unwrap());
    radio.send(b"second").unwrap();

    // look at what went out
    let log = log.borrow();
    let sent = &log.sent;
    assert_eq!(sent.len(), 2);
    assert_eq!(sent[0].bytes, packet);
    assert_eq!(sent[1].bytes, b"second");
    assert!((sent[0].freq_hz as i64 - 433_250_000).abs() < 100, "{}", sent[0].freq_hz);
    assert_eq!(sent[0].power_dbm, 13);
    assert!((110_000..125_000).contains(&sent[0].airtime_us), "airtime {}", sent[0].airtime_us);
    assert!(log.lora);
}

#[test]
fn gps_configures_and_reports_position() {
    let w = world(Physics { lat_deg: 37.2296, lon_deg: -80.4139, alt_asl_m: 634.5, gps_sats: 11, ..Default::default() });
    let receiver = FakeGps::new(w.clone());
    let log = receiver.log();
    let mut gps = UbloxDriver::new(receiver);
    // out of the box: one fix per second
    let fix = gps.poll().unwrap().expect("first fix");
    assert!((fix.lat() - 37.2296).abs() < 1e-4 && (fix.lon() + 80.4139).abs() < 1e-4, "{:?}", fix);
    assert!((fix.alt_m() - 634.5).abs() < 0.11);
    assert_eq!(fix.sats(), 11);
    advance(&w, 500_000);
    assert!(gps.poll().unwrap().is_none(), "1 Hz before configuration");

    // the flight configuration is acknowledged and switches to 10 Hz
    gps.configure(&mut SimDelay(w.clone())).expect("every UBX message acknowledged");
    advance(&w, 1_000_000);
    gps.poll().unwrap();
    let mut fixes = 0;
    for _ in 0..10 {
        advance(&w, 100_000);
        fixes += gps.poll().unwrap().is_some() as u32;
    }
    assert_eq!(fixes, 10, "10 Hz after configuration");
    assert_eq!(log.borrow().naks, 0);
    assert_eq!(log.borrow().meas_period_us, 100_000);

    // no satellites: sentences keep coming but carry no fix
    w.borrow_mut().gps_sats = 0;
    advance(&w, 100_000);
    assert!(gps.poll().unwrap().is_none());
}

#[test]
fn pyro_channel_fires_and_the_ematch_burns_open() {
    let w = world(Physics::default());
    let (cont, fire, ematch) = igniter(w.clone(), true, Some(fake_chips::pins::EMATCH_BURN_US));
    let mut ch = PyroChannel::new(cont, fire).unwrap();
    assert!(ch.has_continuity().unwrap());
    ch.set_firing(true).unwrap();
    advance(&w, 5_000);
    assert!(ch.has_continuity().unwrap(), "still intact 5 ms in");
    advance(&w, 20_000);
    assert!(!ch.has_continuity().unwrap(), "burned open");
    ch.set_firing(false).unwrap();
    let st = ematch.borrow();
    assert_eq!(st.fire_edges, vec![(0, true), (25_000, false)]);

    // a disconnected e-match never shows continuity
    let (cont, fire, _) = igniter(w, false, None);
    let mut ch = PyroChannel::new(cont, fire).unwrap();
    assert!(!ch.has_continuity().unwrap());
}

#[test]
fn sd_card_keeps_only_flushed_data() {
    let card = FakeSdCard::new();
    let mut fs = card.clone();
    let mut f = fs.open_append("FLIGHT01.CSV").unwrap();
    f.write(b"header\n").unwrap();
    f.flush().unwrap();
    f.write(b"row that never got flushed\n").unwrap();
    drop(f); // power lost
    assert_eq!(card.contents("FLIGHT01.CSV").unwrap(), b"header\n");
}

/// The flight board wires the H3LIS331DL on SPI (EEPROMsettings.txt: highG = S0).
#[test]
fn high_g_over_spi() {
    use drivers::bus::SpiMasks;
    let w = world(Physics { accel_mps2: [0.0, 0.0, 30.0 * STANDARD_G], ..Default::default() });
    let masks = SpiMasks { read: 0x80, write: 0x00, inc: 0x40 };
    let mut hg = H3lis331dlDriver::new(SpiBus::new(FakeSpi::new(H3lis331dl::new(), w.clone()), masks)).expect("driver accepts the fake chip on SPI");
    let z = hg.read().unwrap().z() as f64 * drivers::h3lis331dl::ACCEL_SCALE as f64;
    assert!((z - 30.0).abs() < 0.05, "{}", z);
}
