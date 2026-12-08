//! Glue between the drivers and [`FlightComputer`]: poll the sensors, build a
//! [`SensorFrame`], run one loop pass, drive the pyro and beeper pins.
//! (Sukrit's `process()` from the old `main.rs`, moved onto `FlightComputer`.)

use crate::flight_loop::{BaroReading, FlightComputer, SensorFrame, TickReport};
use crate::sensors::{run_polling, AG_Sensor, SensorSample};
use crate::settings::N;
use drivers::bus::DeviceBus;
use embedded_hal::digital::OutputPin;

/// Sensor array order used by [`crate::sensors::setup_sensors`].
pub const ACCEL: usize = 0;
pub const GYRO: usize = 1;
pub const BARO: usize = 2;
pub const HIGH_G: usize = 3;
pub const MAG: usize = 4;

fn clamp_i16(v: i32) -> i16 {
    v.clamp(i16::MIN as i32, i16::MAX as i32) as i16
}

fn take_vector<I: DeviceBus, P: DeviceBus, H: DeviceBus, M: DeviceBus>(
    sensor: &mut AG_Sensor<'_, I, P, H, M>,
) -> Option<[i16; 3]> {
    match sensor.sample.take() {
        Some(SensorSample::Vector(_)) => sensor.oriented.map(|o| [clamp_i16(o[0]), clamp_i16(o[1]), clamp_i16(o[2])]),
        _ => None,
    }
}

/// Poll every sensor that is due at `now_us` and collect what arrived.
pub fn poll_frame<I: DeviceBus, P: DeviceBus, H: DeviceBus, M: DeviceBus>(
    sensors: &mut [AG_Sensor<'_, I, P, H, M>; 5],
    now_us: u32,
    continuity: [bool; N],
    battery_adc: u16,
) -> SensorFrame {
    run_polling(sensors, || now_us);
    let baro = match sensors[BARO].sample.take() {
        Some(SensorSample::Barometer(pa)) if pa > 0 => Some(BaroReading { pressure_hpa: pa as f32 / 100.0, temp_c: None }),
        _ => None,
    };
    SensorFrame {
        now_us,
        accel: take_vector(&mut sensors[ACCEL]),
        gyro: take_vector(&mut sensors[GYRO]),
        high_g: take_vector(&mut sensors[HIGH_G]),
        mag: take_vector(&mut sensors[MAG]),
        baro,
        continuity,
        battery_adc,
        gps: None,
        off_vert_override: None,
    }
}

/// Set each pin to its requested state.
pub fn drive_pins<O: OutputPin>(pins: &mut [O], states: &[bool]) -> Result<(), O::Error> {
    for (pin, &on) in pins.iter_mut().zip(states) {
        if on {
            pin.set_high()?;
        } else {
            pin.set_low()?;
        }
    }
    Ok(())
}

/// One pass: poll, run the loop, set the pyro and beeper pins. The caller sends the radio
/// packet, writes the SD row and EEPROM from the returned report.
#[allow(clippy::too_many_arguments)]
pub fn process<I: DeviceBus, P: DeviceBus, H: DeviceBus, M: DeviceBus, O: OutputPin>(
    sensors: &mut [AG_Sensor<'_, I, P, H, M>; 5],
    now_us: u32,
    computer: &mut FlightComputer,
    continuity: [bool; N],
    battery_adc: u16,
    pyro_pins: &mut [O; N],
    beeper_pin: &mut O,
) -> Result<TickReport, O::Error> {
    let frame = poll_frame(sensors, now_us, continuity, battery_adc);
    let report = computer.tick(&frame);
    drive_pins(pyro_pins, &report.pyros)?;
    drive_pins(core::slice::from_mut(beeper_pin), &[report.beep])?;
    Ok(report)
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::acceleration::AccelConfig;
    use crate::event_logic::Phase;
    use crate::flight_loop::LoopConfig;
    use crate::sensors::setup_sensors;
    use crate::settings::Settings;
    use core::cell::RefCell;
    use drivers::bus::I2cBus;
    use drivers::h3lis331dl::H3lis331dlDriver;
    use drivers::lis3mdl::Lis3mdlDriver;
    use drivers::lsm6dsox::{self, Lsm6dsoxDriver};
    use drivers::ms5611::Ms5611Driver;
    use drivers::types::Raw3;
    use embedded_hal::digital::ErrorType;
    use embedded_hal_mock::eh1::delay::NoopDelay;
    use embedded_hal_mock::eh1::i2c::{Mock, Transaction};

    #[derive(Default)]
    pub(crate) struct FakeOutputPin {
        pub high: bool,
    }
    impl ErrorType for FakeOutputPin {
        type Error = core::convert::Infallible;
    }
    impl OutputPin for FakeOutputPin {
        fn set_low(&mut self) -> Result<(), Self::Error> {
            self.high = false;
            Ok(())
        }
        fn set_high(&mut self) -> Result<(), Self::Error> {
            self.high = true;
            Ok(())
        }
    }

    pub(crate) fn imu_init_expectations() -> Vec<Transaction> {
        let a = 0x6A;
        vec![
            Transaction::write_read(a, vec![0x0F], vec![0x6C]),
            Transaction::write(a, vec![0x12, 0x44]),
            Transaction::write_read(a, vec![0x12], vec![0x44]),
            Transaction::write(a, vec![0x11, 0b10001100]),
            Transaction::write_read(a, vec![0x11], vec![0b10001100]),
            Transaction::write(a, vec![0x10, 0b10000100]),
            Transaction::write_read(a, vec![0x10], vec![0b10000100]),
        ]
    }

    /// MS5611 reset, PROM read, first temperature, first pressure command.
    pub(crate) fn barometer_init_expectations() -> Vec<Transaction> {
        let a = 0x77;
        let calibration: [u16; 6] = [40127, 36924, 23317, 23282, 33464, 28312];
        let mut tx = vec![Transaction::write(a, vec![0x1E])];
        for (i, v) in calibration.iter().enumerate() {
            tx.push(Transaction::write_read(a, vec![0xA2 + 2 * i as u8], v.to_be_bytes().to_vec()));
        }
        tx.extend([
            Transaction::write(a, vec![0x58]),
            Transaction::write_read(a, vec![0x00], 8569150_u32.to_be_bytes()[1..].to_vec()),
            Transaction::write(a, vec![0x48]),
        ]);
        tx
    }

    /// High-G and magnetometer drivers that return zeros for the given number of reads.
    pub(crate) fn mock_aux_sensors(high_g_reads: usize, mag_reads: usize) -> (
        H3lis331dlDriver<I2cBus<Mock>>, Lis3mdlDriver<I2cBus<Mock>>, Mock, Mock,
    ) {
        let mut high_g = vec![Transaction::write_read(0x18, vec![0x0F], vec![0x32])];
        for (reg, value) in [(0x23, 0x00), (0x20, 0x3F)] {
            high_g.push(Transaction::write(0x18, vec![reg, value]));
            high_g.push(Transaction::write_read(0x18, vec![reg], vec![value]));
        }
        high_g.extend((0..high_g_reads).map(|_| Transaction::write_read(0x18, vec![0xA8], vec![0; 6])));
        let high_g_mock = Mock::new(&high_g);
        let high_g_driver = H3lis331dlDriver::new(I2cBus::new(high_g_mock.clone(), 0x18).with_inc(0x80)).unwrap();
        let mut mag = vec![Transaction::write_read(0x1C, vec![0x0F], vec![0x3D])];
        for (reg, value) in [(0x20, 0x78), (0x21, 0x00), (0x23, 0x0C), (0x22, 0x00)] {
            mag.push(Transaction::write(0x1C, vec![reg, value]));
            mag.push(Transaction::write_read(0x1C, vec![reg], vec![value]));
        }
        mag.extend((0..mag_reads).map(|_| Transaction::write_read(0x1C, vec![0xA8], vec![0; 6])));
        let mag_mock = Mock::new(&mag);
        let mag_driver = Lis3mdlDriver::new(I2cBus::new(mag_mock.clone(), 0x1C).with_inc(0x80)).unwrap();
        (high_g_driver, mag_driver, high_g_mock, mag_mock)
    }

    /// Ideal vertical flight at 100 Hz through mocked I2C sensors: IMU, MS5611, high-G and
    /// magnetometer drivers -> polling -> FlightComputer -> pyro pins. Recovery is scripted
    /// independently of the flight computer's decisions. (Sukrit's test, moved onto
    /// FlightComputer.)
    #[test]
    fn process_complete_single_stage_flight() {
        let settings = Settings {
            main_deploy_alt_m: 100.0,
            apogee_delay_us: 200_000, // keep Apogee observable between ticks
            ..Settings::default()
        };
        let mut expectations = imu_init_expectations();
        let mut barometer_expectations = barometer_init_expectations();
        let mut altitude = 0.0_f64;
        let mut velocity = 0.0_f64;
        let mut ground_time = None;
        let mut peak_altitude = 0.0_f64;
        let dt = 0.01;
        let gain = f64::from(lsm6dsox::ACCEL_SCALE) * 9.80665;
        // Invert the MS5611 pressure equation for the mock's factory coefficients and
        // D2 = 8569150 (20.07 C, no cold compensation).
        let off = (36924_i64 << 16) + ((23282_i64 * 2366) >> 7);
        let sens = (40127_i64 << 15) + ((23317_i64 * 2366) >> 8);
        for tick in 1..=6000_u32 {
            let t = (tick as f64 * dt - 1.0).max(0.0);
            let net_accel = if tick < 100 {
                0.0
            } else if t < 3.0 {
                4096.0 * gain
            } else if t < 10.0 {
                -2048.0 * gain
            } else if altitude > 0.0 {
                let target = if altitude > 80.0 { -8.0 } else { -4.0 };
                ((target - velocity) / dt).clamp(-16.0, 16.0)
            } else {
                0.0
            };
            let accel_z = (2048.0 + net_accel / gain).round() as i16;
            let mut bytes = vec![0; 12]; // zero gyro: ideal non-rotating rocket
            bytes[10..12].copy_from_slice(&accel_z.to_le_bytes());
            for _ in 0..2 {
                // the accelerometer and gyro entries both read the shared IMU
                expectations.push(Transaction::write_read(0x6A, vec![0x22], bytes.clone()));
            }
            let pressure = 101325.0 * (1.0 - altitude / 44330.0).powf(1.0 / 0.1903);
            let raw_pressure = (((pressure * 32768.0 + off as f64) * 2097152.0) / sens as f64).round() as u32;
            assert!(raw_pressure < 1 << 24);
            // every eleventh poll reads temperature, after ten pressures
            let raw = if tick % 11 == 0 { 8569150 } else { raw_pressure };
            barometer_expectations.extend([
                Transaction::write_read(0x77, vec![0x00], raw.to_be_bytes()[1..].to_vec()),
                Transaction::write(0x77, vec![if tick % 11 == 10 { 0x58 } else { 0x48 }]),
            ]);
            altitude += velocity * dt + 0.5 * net_accel * dt * dt;
            velocity += net_accel * dt;
            peak_altitude = peak_altitude.max(altitude);
            if t > 10.0 && altitude <= 0.0 {
                ground_time.get_or_insert((tick + 1) * 10_000);
                altitude = 0.0;
                velocity = 0.0;
            }
        }
        let mut mock = Mock::new(&expectations);
        let imu = RefCell::new(Lsm6dsoxDriver::new(I2cBus::new(mock.clone(), 0x6A)).unwrap());
        let mut barometer_mock = Mock::new(&barometer_expectations);
        let barometer_driver = Ms5611Driver::new(I2cBus::new(barometer_mock.clone(), 0x77), &mut NoopDelay::new()).unwrap();
        // high-G due every tick; the 25 ms magnetometer period lands every third 10 ms tick
        let (high_g, mag, mut high_g_mock, mut mag_mock) = mock_aux_sensors(6000, 2000);
        let identity = (Raw3::new(0, 0, 0), [0, 1, 2], [1, 1, 1]);
        let mut sensors = setup_sensors(&imu, barometer_driver, high_g, mag, identity, identity, identity, identity, 0);

        let config = LoopConfig { accel: AccelConfig::teensy_default(), sea_level_hpa: 1013.25, ..LoopConfig::default() };
        let mut computer = FlightComputer::new(settings, config, None, 0);
        let continuity = [false, false, true, true];
        computer.preflight_check(continuity);
        let mut pyros: [FakeOutputPin; 4] = Default::default();
        let mut beeper = FakeOutputPin::default();

        let mut timeline = vec![(0, Phase::Pad)];
        let mut pyro_edges = Vec::new();
        let mut previous = [false; 4];
        let mut landed_at = None;
        let mut summary = None;
        for tick in 1..=6000_u32 {
            let now_us = tick * 10_000;
            let report = process(&mut sensors, now_us, &mut computer, continuity, 0, &mut pyros, &mut beeper).unwrap();
            if let Some(s) = report.flight_end {
                summary = Some(s);
            }
            let phase = computer.phase();
            if timeline.last().unwrap().1 != phase {
                timeline.push((now_us, phase));
            }
            for ch in 0..4 {
                assert_eq!(pyros[ch].high, report.pyros[ch]);
                if pyros[ch].high != previous[ch] {
                    pyro_edges.push((computer.clock.flight_time_us, ch, pyros[ch].high));
                    previous[ch] = pyros[ch].high;
                }
            }
            if phase == Phase::Landed {
                landed_at.get_or_insert(now_us);
            } else if now_us >= 1_000_000 {
                assert_eq!(computer.clock.flight_time_us, now_us - 1_000_000);
            }
        }
        mock.done();
        barometer_mock.done();
        high_g_mock.done();
        mag_mock.done();

        assert_eq!(
            timeline.iter().map(|e| e.1).collect::<Vec<_>>(),
            vec![Phase::Pad, Phase::Boost, Phase::BurnoutCheck, Phase::Coast, Phase::Apogee, Phase::Drogue, Phase::Main, Phase::Landed]
        );
        let ground_time = ground_time.expect("trajectory must reach the ground");
        let landed_at = landed_at.expect("flight computer must detect touchdown");
        assert!(landed_at >= ground_time && landed_at < ground_time + 1_000_000);
        assert_eq!(computer.flight.flight_end_time_us, Some(landed_at - 1_000_000));
        assert_eq!(pyro_edges.len(), 4, "one pulse per recovery channel: {:?}", pyro_edges);
        for (edges, ch) in pyro_edges.chunks_exact(2).zip([2, 3]) {
            assert_eq!((edges[0].1, edges[0].2), (ch, true));
            assert_eq!((edges[1].1, edges[1].2), (ch, false));
            assert_eq!(edges[1].0 - edges[0].0, settings.fire_time_us + 10_000);
        }
        assert!(computer.flight.sync_apogee && computer.flight.sync_mains);
        assert!(computer.baro.max_alt > 250.0 && computer.baro.max_alt < 280.0, "max alt {}", computer.baro.max_alt);
        assert!(computer.accel.max_velocity > 50.0);
        assert!(computer.accel.accel_alt > 200.0);
        assert!(pyros.iter().all(|p| !p.high));
        let summary = summary.expect("flight end reported");
        assert!((summary.max_baro_alt_m - peak_altitude as f32).abs() < 10.0, "{:?} vs {}", summary, peak_altitude);
        // post-flight: the beeper reports max altitude after landing
        assert!(computer.beeper.post_flight);
    }

    /// Liftoff starts the flight clock and integration on the same pass; fusion and
    /// acceleration values follow the IMU.
    #[test]
    fn process_liftoff_starts_clock_and_integration() {
        let mut expectations = imu_init_expectations();
        for accel_z in [2049_i16, 6147, 6147] {
            let mut bytes = vec![0; 12];
            bytes[10..12].copy_from_slice(&accel_z.to_le_bytes());
            for _ in 0..2 {
                expectations.push(Transaction::write_read(0x6A, vec![0x22], bytes.clone()));
            }
        }
        let mut mock = Mock::new(&expectations);
        let imu = RefCell::new(Lsm6dsoxDriver::new(I2cBus::new(mock.clone(), 0x6A)).unwrap());
        let mut barometer_expectations = barometer_init_expectations();
        // pressure conversions are due at 10 and 20 ms but not at 25 ms (9090 us period)
        for _ in 0..2 {
            barometer_expectations.extend([
                Transaction::write_read(0x77, vec![0x00], 9085466_u32.to_be_bytes()[1..].to_vec()),
                Transaction::write(0x77, vec![0x48]),
            ]);
        }
        let mut barometer_mock = Mock::new(&barometer_expectations);
        let barometer_driver = Ms5611Driver::new(I2cBus::new(barometer_mock.clone(), 0x77), &mut NoopDelay::new()).unwrap();
        let (high_g, mag, mut high_g_mock, mut mag_mock) = mock_aux_sensors(3, 1);
        let identity = (Raw3::new(0, 0, 0), [0, 1, 2], [1, 1, 1]);
        let mut sensors = setup_sensors(&imu, barometer_driver, high_g, mag, identity, identity, identity, identity, 0);
        let mut computer = FlightComputer::new(Settings::default(), LoopConfig::default(), None, 0);
        let mut pyros: [FakeOutputPin; 4] = Default::default();
        let mut beeper = FakeOutputPin::default();
        let gain = computer.config.accel.imu.gain_mps2;

        for now_us in [10_000, 20_000, 25_000] {
            let report = process(&mut sensors, now_us, &mut computer, [true; 4], 0, &mut pyros, &mut beeper).unwrap();
            assert!(report.pyros.iter().all(|p| !p));
            if now_us == 10_000 {
                assert_eq!(computer.phase(), Phase::Pad);
                assert!(!report.liftoff);
                assert_eq!(computer.accel.accel_vel, 0.0);
            } else {
                assert_eq!(computer.phase(), Phase::Boost);
                assert_eq!(report.liftoff, now_us == 20_000);
                assert_eq!(computer.clock.flight_time_us, now_us - 20_000);
                assert!((computer.accel.accel_now - 4098.0 * gain).abs() < 1e-4);
                if now_us == 25_000 {
                    let v = 4098.0 * gain * 5000.0 * 0.000001;
                    assert!((computer.accel.accel_vel - v).abs() < 1e-5, "{}", computer.accel.accel_vel);
                    assert_eq!(computer.accel.fusion_vel, computer.accel.accel_vel);
                    // live pyros at liftoff turn on the warning beeper
                    assert!(computer.beeper.live_pyro_alarm);
                }
            }
        }
        mock.done();
        barometer_mock.done();
        high_g_mock.done();
        mag_mock.done();
    }
}
