//! In-flight acceleration, velocity and altitude: main .ino:1148-1194.
//!
//! - `accelNow` from the IMU, or the high-G accelerometer when the IMU is pegged
//! - acceleration-only velocity/altitude (`accelVel`, `accelAlt`)
//! - sensor-fusion velocity/altitude blended with the barometer (`fusionVel`, `fusionAlt`)
//! - the high-G moving average (`highGsmooth`)
//!
//! The float math follows the C++ operation order (and its `double` literals) so a
//! replay matches the original to print precision.

use crate::baro_samp::BarometerState;

/// Scale for one accelerometer, as `setup()` derives it (main .ino:377-389).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AccelScale {
    /// counts per g (`g` / `high1G`)
    pub counts_per_g: i16,
    /// m/s² per count (`gainZ` after `*= 9.80665`)
    pub gain_mps2: f32,
}

impl AccelScale {
    /// From the driver's g-per-count scale, exactly like `g = (int16_t)(1.0 / gain); gain *= 9.80665`.
    pub fn from_g_per_count(g_per_count: f32) -> Self {
        AccelScale {
            counts_per_g: (1.0 / g_per_count as f64) as i16,
            gain_mps2: g_per_count * 9.80665,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HighGConfig {
    pub scale: AccelScale,
    /// moving-average length (`sizeHighGfilter`, 15 for the H3LIS331DL)
    pub filter_size: usize,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AccelConfig {
    pub imu: AccelScale,
    /// IMU counts at which it's considered pegged (`accel.ADCmax`, 98% of full scale)
    pub adc_max: i16,
    /// `None` if no high-G accelerometer is fitted (`sensors.highG == 0`)
    pub high_g: Option<HighGConfig>,
}

impl AccelConfig {
    /// LSM6DSOX (16 g) + H3LIS331DL (100 g).
    pub fn teensy_default() -> Self {
        AccelConfig {
            imu: AccelScale::from_g_per_count(drivers::lsm6dsox::ACCEL_SCALE),
            adc_max: (0.98f64 * 32768.0) as i16,
            high_g: Some(HighGConfig {
                scale: AccelScale::from_g_per_count(drivers::h3lis331dl::ACCEL_SCALE),
                filter_size: 15,
            }),
        }
    }
}

const HIGH_G_FILTER_CAP: usize = 30;

/// `highGfilter` moving average (integer, like the C++).
#[derive(Debug, Clone, Copy)]
pub struct HighGFilter {
    buffer: [i32; HIGH_G_FILTER_CAP],
    size: usize,
    sum: i64,
    posn: usize,
    full: bool,
    /// `highGsmooth`
    pub smooth: f32,
}

impl HighGFilter {
    pub fn new(size: usize) -> Self {
        assert!(size > 0 && size <= HIGH_G_FILTER_CAP);
        HighGFilter { buffer: [0; HIGH_G_FILTER_CAP], size, sum: 0, posn: 0, full: false, smooth: 0.0 }
    }

    pub fn push(&mut self, z: i16) {
        self.sum -= i64::from(self.buffer[self.posn]);
        self.buffer[self.posn] = i32::from(z);
        self.sum += i64::from(z);
        self.posn += 1;
        if self.posn >= self.size {
            self.posn = 0;
            self.full = true;
        }
        // integer division, as `highGsum / filterPosn` in the C++
        self.smooth = if !self.full {
            (self.sum / self.posn as i64) as f32
        } else {
            (self.sum / self.size as i64) as f32
        };
    }

    pub fn reset(&mut self) {
        *self = HighGFilter::new(self.size);
    }
}

#[derive(Debug, Clone, Copy)]
pub struct AccelerationState {
    pub accel_now: f32,
    pub accel_vel: f32,
    pub accel_alt: f32,
    pub fusion_vel: f32,
    pub fusion_alt: f32,
    /// `maxG` (m/s²)
    pub max_accel: f32,
    /// `maxVelocity`
    pub max_velocity: f32,
    /// `altOK`: fusion altitude has passed the in-flight ignition threshold (latched)
    pub alt_ok: bool,
    pub high_g: HighGFilter,
}

impl AccelerationState {
    pub fn new(config: &AccelConfig) -> Self {
        AccelerationState {
            accel_now: 0.0,
            accel_vel: 0.0,
            accel_alt: 0.0,
            fusion_vel: 0.0,
            fusion_alt: 0.0,
            max_accel: 0.0,
            max_velocity: 0.0,
            alt_ok: false,
            high_g: HighGFilter::new(config.high_g.map_or(HIGH_G_FILTER_CAP, |h| h.filter_size)),
        }
    }

    /// `accelNow` (main .ino:1160-1162): IMU unless pegged, then high-G (raw, not smoothed).
    pub fn compute_accel_now(config: &AccelConfig, accel_z: i16, high_g_z: i16) -> f32 {
        let imu = || (accel_z as i32 - config.imu.counts_per_g as i32) as f32 * config.imu.gain_mps2;
        if (accel_z as i32).abs() < config.adc_max as i32 {
            imu()
        } else if let Some(h) = config.high_g {
            (high_g_z as i32 - h.scale.counts_per_g as i32) as f32 * h.scale.gain_mps2
        } else {
            imu()
        }
    }

    /// One flight tick before apogee fires (`if(!events.apogeeFire){...}`).
    /// `new_baro`: a barometer sample was processed this loop (`baro.newSamp`).
    pub fn integrate(
        &mut self,
        accel_now: f32,
        dt_us: u32,
        baro: &BarometerState,
        new_baro: bool,
        alt_threshold_m: i32,
        test_mode: bool,
    ) {
        const MLNTH: f32 = 0.000001;
        let dt = dt_us as f32;

        if accel_now > self.max_accel {
            self.max_accel = accel_now;
        }
        self.accel_vel += accel_now * dt * MLNTH;
        self.accel_alt += self.accel_vel * dt * MLNTH;

        self.fusion_vel += accel_now * dt * MLNTH;
        if new_baro
            && baro.vel < 300.0
            && baro.vel < baro.max_vel
            && accel_now < 0.2
            && self.fusion_vel < 300.0
            && baro.alt < 13000.0
        {
            self.fusion_vel *= 0.99f32;
            self.fusion_vel += 0.01f32 * baro.vel;
        }
        if self.fusion_vel > self.max_velocity {
            self.max_velocity = self.fusion_vel;
        }

        self.fusion_alt += self.fusion_vel * dt * MLNTH;
        if new_baro && baro.alt < 9000.0 {
            // `fusionAlt *= 0.95; fusionAlt += 0.05 * baro.Alt;` (double literals)
            self.fusion_alt = (self.fusion_alt as f64 * 0.95) as f32;
            self.fusion_alt = (self.fusion_alt as f64 + 0.05 * baro.alt as f64) as f32;
        }
        if !self.alt_ok && (self.fusion_alt > alt_threshold_m as f32 || test_mode) {
            self.alt_ok = true;
        }
    }

    /// After apogee fires (or in test mode) every barometer sample overwrites the fusion
    /// values (processBaroSamp :1727).
    pub fn snap_to_baro(&mut self, baro: &BarometerState) {
        self.fusion_vel = baro.vel;
        self.fusion_alt = baro.smooth_alt;
    }

    /// What the C++ false-liftoff reset clears (Event_Logic.ino:52-60). Fusion values,
    /// maxima and `altOK` are left alone, like the original.
    pub fn reset_false_liftoff(&mut self) {
        self.high_g.reset();
        self.accel_vel = 0.0;
        self.accel_alt = 0.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn config() -> AccelConfig {
        AccelConfig {
            imu: AccelScale::from_g_per_count(1.0 / 2048.0),
            adc_max: 32112,
            high_g: Some(HighGConfig { scale: AccelScale::from_g_per_count(0.049), filter_size: 15 }),
        }
    }

    #[test]
    fn scale_matches_cpp_setup() {
        let s = AccelScale::from_g_per_count(1.0 / 2048.0);
        assert_eq!(s.counts_per_g, 2048);
        assert!((s.gain_mps2 - 9.80665 / 2048.0).abs() < 1e-9);
        assert_eq!(AccelScale::from_g_per_count(0.049).counts_per_g, 20);
        let d = AccelConfig::teensy_default();
        assert_eq!(d.adc_max, 32112);
        assert_eq!(d.imu.counts_per_g, 2049); // (int16_t)(1 / 0.000488)
    }

    #[test]
    fn accel_now_uses_imu_until_pegged() {
        let c = config();
        // 3 g on the IMU -> 2 g net
        let a = AccelerationState::compute_accel_now(&c, 3 * 2048, 0);
        assert!((a - 2.0 * 9.80665).abs() < 1e-3);
        // pegged: 40 g on the high-G (20 counts/g) -> 39 g net
        let a = AccelerationState::compute_accel_now(&c, 32767, 40 * 20);
        assert!((a - 39.0 * 20.0 * 0.049 * 9.80665).abs() < 1e-2, "{}", a);
        // pegged without a high-G: stays on the IMU
        let no_hg = AccelConfig { high_g: None, ..c };
        let a = AccelerationState::compute_accel_now(&no_hg, 32767, 800);
        assert!((a - (32767 - 2048) as f32 * c.imu.gain_mps2).abs() < 1e-3);
    }

    #[test]
    fn integrates_constant_acceleration() {
        let c = config();
        let mut s = AccelerationState::new(&c);
        let baro = BarometerState::new();
        for _ in 0..1000 {
            s.integrate(10.0, 1000, &baro, false, 1000, false);
        }
        // 1 s at 10 m/s²: v = 10, h = 5
        assert!((s.accel_vel - 10.0).abs() < 1e-3);
        assert!((s.accel_alt - 5.0).abs() < 0.02);
        assert!((s.fusion_vel - 10.0).abs() < 1e-3);
        assert_eq!(s.max_accel, 10.0);
        assert!(!s.alt_ok);
    }

    #[test]
    fn alt_ok_latches_past_threshold_or_in_test_mode() {
        let c = config();
        let mut s = AccelerationState::new(&c);
        let baro = BarometerState::new();
        s.fusion_alt = 121.5;
        s.integrate(0.0, 1000, &baro, false, 121, false);
        assert!(s.alt_ok);
        s.fusion_alt = 0.0;
        s.integrate(0.0, 1000, &baro, false, 121, false);
        assert!(s.alt_ok);

        let mut t = AccelerationState::new(&c);
        t.integrate(0.0, 1000, &baro, false, 121, true);
        assert!(t.alt_ok);
    }

    #[test]
    fn fusion_blends_with_baro_only_when_coasting() {
        let c = config();
        let mut baro = BarometerState::new();
        baro.vel = 50.0;
        baro.max_vel = 100.0;
        baro.alt = 1000.0;

        let mut s = AccelerationState::new(&c);
        s.fusion_vel = 60.0;
        s.fusion_alt = 900.0;
        s.integrate(-9.8, 0, &baro, true, 121, false);
        assert!((s.fusion_vel - (60.0 * 0.99 + 0.5)).abs() < 1e-4);
        assert!((s.fusion_alt - (900.0 * 0.95 + 50.0)).abs() < 1e-3);

        // under thrust (accel >= 0.2) the velocity isn't blended
        let mut s = AccelerationState::new(&c);
        s.fusion_vel = 60.0;
        s.integrate(5.0, 0, &baro, true, 121, false);
        assert_eq!(s.fusion_vel, 60.0);
    }

    #[test]
    fn high_g_filter_integer_average() {
        let mut f = HighGFilter::new(3);
        f.push(10);
        assert_eq!(f.smooth, 10.0);
        f.push(11);
        assert_eq!(f.smooth, 10.0); // 21 / 2 = 10
        f.push(12);
        assert_eq!(f.smooth, 11.0); // full: 33 / 3
        f.push(30);
        assert_eq!(f.smooth, 17.0); // (11 + 12 + 30) / 3 = 17
        f.reset();
        f.push(4);
        assert_eq!(f.smooth, 4.0);
    }

    #[test]
    fn false_liftoff_reset_keeps_fusion() {
        let c = config();
        let mut s = AccelerationState::new(&c);
        s.accel_vel = 5.0;
        s.accel_alt = 1.0;
        s.fusion_vel = 5.0;
        s.reset_false_liftoff();
        assert_eq!(s.accel_vel, 0.0);
        assert_eq!(s.accel_alt, 0.0);
        assert_eq!(s.fusion_vel, 5.0);
    }
}
