//! Gyro-integrated orientation: `getQuatRotn()` (Rotation.ino:15-130, the `double` version
//! the Teensy 4.1 compiles) plus the gyro accumulation from `loop()` (main .ino:1196-1212).
//!
//! Canards / return-to-base (`setCanards`, `setRTB`) and the cheaper DCM method are not ported.

use crate::settings::Settings;
use crate::speed_trig::{speed_arc_sin, speed_arc_tan, speed_atan2, speed_tan};

/// Past this tilt (tenths of a degree) the rocket is assumed to be skywriting and every
/// airstart / sustainer ignition is locked out for the rest of the flight.
pub const ROTATION_FAULT_TENTHS: i64 = 450;

/// Quaternion update period in flight time (`rotnRate`, declarations.h:594).
pub const ROTATION_INTERVAL_US: u32 = 10_000;

/// Orientation after the latest update. Angles are in tenths of a degree except `roll_z_deg`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Orientation {
    pub pitch_x: i64,
    pub yaw_y: i64,
    /// unwrapped roll in whole degrees (`rollZ`)
    pub roll_z_deg: i64,
    /// angle off vertical (`offVert`)
    pub off_vert: i64,
}

#[derive(Debug, Clone, Copy)]
pub struct RotationState {
    quat: [f64; 5],
    prev_roll_z: i64,
    quat_roll_z: i64,
    full_roll_z: i64,
    /// `rotnOK`: inside the allowed cone and never faulted
    pub rotn_ok: bool,
    /// `rotationFault`: went past 45°, latched
    pub rotation_fault: bool,
    pub orientation: Orientation,
    max_angle_tenths: i64,
    /// gyro counts x microseconds since the last update (`dx/dy/dz`). i64: an i32 overflows
    /// after a ~75 ms stall at full-scale rate.
    acc: [i64; 3],
    last_update_us: u32,
}

impl RotationState {
    pub fn new(settings: &Settings) -> Self {
        RotationState {
            quat: [0.0, 1.0, 0.0, 0.0, 0.0],
            prev_roll_z: 0,
            quat_roll_z: 0,
            full_roll_z: 0,
            rotn_ok: true, // declarations.h:507
            rotation_fault: false,
            orientation: Orientation::default(),
            max_angle_tenths: settings.max_angle_tenths,
            acc: [0; 3],
            last_update_us: 0,
        }
    }

    /// `dx += gyro.x * fltTime.dt` etc. `gyro` is oriented raw counts.
    pub fn accumulate(&mut self, gyro: [i32; 3], dt_us: u32) {
        for (acc, g) in self.acc.iter_mut().zip(gyro) {
            *acc += i64::from(g) * i64::from(dt_us);
        }
    }

    /// Clear the accumulated gyro without updating (false-liftoff reset).
    pub fn clear_accumulator(&mut self) {
        self.acc = [0; 3];
    }

    /// Run the quaternion update if more than 10 ms of flight time has passed since the last
    /// one (`fltTime.timeCurrent - lastRotn > rotnRate`). Returns true if it ran.
    /// `gyro_gain` is degrees per second per count.
    pub fn update(&mut self, flight_time_us: u32, gyro_gain: f64) -> bool {
        if flight_time_us.wrapping_sub(self.last_update_us) > ROTATION_INTERVAL_US {
            let [dx, dy, dz] = self.acc;
            self.quat_step(dx as f64, dy as f64, dz as f64, gyro_gain);
            self.acc = [0; 3];
            self.last_update_us = flight_time_us;
            true
        } else {
            false
        }
    }

    /// Start the timer over (a new liftoff after a false trigger restarts flight time at 0).
    pub fn restart_timer(&mut self) {
        self.last_update_us = 0;
    }

    /// `getQuatRotn(dx, dy, dz, gyroGain)`: dx/dy/dz are gyro counts x microseconds.
    pub fn quat_step(&mut self, dx: f64, dy: f64, dz: f64, gyro_gain: f64) {
        let q = &mut self.quat;
        // counts*us -> degrees is gain/1e6, -> radians
        let rotn_2_rad = gyro_gain * core::f64::consts::PI / 180.0 / 1_000_000.0;
        let (dx, dy, dz) = (dx * rotn_2_rad, dy * rotn_2_rad, dz * rotn_2_rad);

        let diff = [
            0.0,
            0.5 * (-dx * q[2] - dy * q[3] - dz * q[4]),
            0.5 * (dx * q[1] - dy * q[4] + dz * q[3]),
            0.5 * (dx * q[4] + dy * q[1] - dz * q[2]),
            0.5 * (-dx * q[3] + dy * q[2] + dz * q[1]),
        ];
        for i in 1..5 {
            q[i] += diff[i];
        }

        // re-normalize
        let quat_len = 1.0 / libm::sqrt(q[1] * q[1] + q[2] * q[2] + q[3] * q[3] + q[4] * q[4]);
        for v in q.iter_mut().skip(1) {
            *v *= quat_len;
        }

        let (a, b, c, d) = (q[1], q[2], q[3], q[4]);
        let rotn1_1 = a * a + b * b - c * c - d * d;
        let rotn2_1 = 2.0 * (b * c + a * d);
        let rotn3_1 = 2.0 * (b * d - a * c);
        let rotn3_2 = 2.0 * (c * d + a * b);
        let rotn3_3 = a * a - b * b - c * c + d * d;

        let pitch_x = speed_atan2(rotn3_2, rotn3_3);
        let yaw_y = speed_arc_sin(-rotn3_1);

        self.prev_roll_z = self.quat_roll_z;
        self.quat_roll_z = speed_atan2(rotn2_1, rotn1_1);
        if self.quat_roll_z - self.prev_roll_z > 1800 {
            self.full_roll_z -= 1;
        } else if self.quat_roll_z - self.prev_roll_z < -1800 {
            self.full_roll_z += 1;
        }
        let roll_z_deg = (self.full_roll_z * 3600 + self.quat_roll_z) / 10;

        // angle off vertical (C++ formula; see ISSUES.md §2: reads low at large compound tilts)
        let tan_yaw = speed_tan(yaw_y);
        let tan_pitch = speed_tan(pitch_x);
        let off_vert = speed_arc_tan(libm::sqrt(tan_yaw * tan_yaw + tan_pitch * tan_pitch));

        self.orientation = Orientation { pitch_x, yaw_y, roll_z_deg, off_vert };
        self.apply_off_vert(off_vert);
    }

    /// The `rotnOK` / `rotationFault` rule for a new off-vertical angle. Also used by the
    /// simulator when it feeds OpenRocket's tilt instead of integrating the gyro.
    pub fn apply_off_vert(&mut self, off_vert: i64) {
        self.orientation.off_vert = off_vert;
        self.rotn_ok = !self.rotation_fault && off_vert < self.max_angle_tenths;
        if !self.rotation_fault && off_vert > ROTATION_FAULT_TENTHS {
            self.rotation_fault = true;
            self.rotn_ok = false;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const GAIN: f64 = 0.07; // LSM6DSOX deg/s per count

    fn state() -> RotationState {
        RotationState::new(&Settings::default())
    }

    /// Integrate a constant rate (deg/s) on one axis for `secs` in 10 ms steps.
    fn spin(r: &mut RotationState, axis: usize, dps: f64, secs: f64) {
        let counts = (dps / GAIN).round() as i32;
        let mut gyro = [0; 3];
        gyro[axis] = counts;
        let steps = (secs / 0.01).round() as u32;
        let mut t = 0;
        for _ in 0..steps {
            r.accumulate(gyro, 10_001);
            t += 10_001;
            assert!(r.update(t, GAIN));
        }
    }

    #[test]
    fn starts_vertical_and_ok() {
        let r = state();
        assert!(r.rotn_ok);
        assert!(!r.rotation_fault);
        assert_eq!(r.orientation.off_vert, 0);
    }

    #[test]
    fn update_is_persistent() {
        // regression: getQuatRotn used to take `self` by value and drop every update
        let mut r = state();
        spin(&mut r, 0, 10.0, 1.0);
        assert!(r.orientation.off_vert > 0);
    }

    #[test]
    fn pitch_of_10_degrees() {
        let mut r = state();
        spin(&mut r, 0, 10.0, 1.0);
        assert!((r.orientation.pitch_x - 100).abs() <= 2, "pitch {}", r.orientation.pitch_x);
        assert!((r.orientation.off_vert - 100).abs() <= 2, "off vert {}", r.orientation.off_vert);
        assert!(r.rotn_ok);
    }

    #[test]
    fn yaw_of_15_degrees() {
        let mut r = state();
        spin(&mut r, 1, 15.0, 1.0);
        assert!((r.orientation.yaw_y - 150).abs() <= 2, "yaw {}", r.orientation.yaw_y);
        assert!((r.orientation.off_vert - 150).abs() <= 2);
    }

    #[test]
    fn quaternion_stays_normalized() {
        // regression: normalization used `+=` instead of `*=`
        let mut r = state();
        spin(&mut r, 0, 3.0, 2.0);
        spin(&mut r, 1, 4.0, 2.0);
        spin(&mut r, 2, 200.0, 2.0);
        let q = r.quat;
        let len = q[1] * q[1] + q[2] * q[2] + q[3] * q[3] + q[4] * q[4];
        assert!((len - 1.0).abs() < 1e-9, "len {}", len);
    }

    #[test]
    fn roll_does_not_change_off_vertical_and_unwraps() {
        let mut r = state();
        spin(&mut r, 2, 360.0, 2.5); // 2.5 revolutions
        assert!(r.orientation.off_vert <= 2);
        assert!((r.orientation.roll_z_deg.abs() - 900).abs() <= 3, "roll {}", r.orientation.roll_z_deg);
    }

    #[test]
    fn past_max_angle_clears_rotn_ok_but_recovers() {
        let mut r = state(); // max angle 20°
        spin(&mut r, 0, 25.0, 1.0);
        assert!(!r.rotn_ok);
        assert!(!r.rotation_fault);
        spin(&mut r, 0, -25.0, 1.0);
        assert!(r.rotn_ok);
    }

    #[test]
    fn past_45_degrees_latches_fault() {
        let mut r = state();
        spin(&mut r, 0, 50.0, 1.0);
        assert!(r.rotation_fault);
        assert!(!r.rotn_ok);
        spin(&mut r, 0, -50.0, 1.0); // back to vertical
        assert!(r.rotation_fault);
        assert!(!r.rotn_ok);
    }

    #[test]
    fn update_waits_for_10ms() {
        let mut r = state();
        r.accumulate([100, 0, 0], 5_000);
        assert!(!r.update(5_000, GAIN));
        assert!(!r.update(10_000, GAIN));
        assert!(r.update(10_001, GAIN));
        assert_eq!(r.acc, [0; 3]);
    }

    #[test]
    fn accumulator_does_not_overflow_on_long_stall() {
        let mut r = state();
        r.accumulate([32767, 32767, 32767], 1_000_000); // 1 s stall at full scale
        assert_eq!(r.acc[0], 32_767_000_000);
    }

    #[test]
    fn apply_off_vert_rule() {
        let mut r = state();
        r.apply_off_vert(199);
        assert!(r.rotn_ok);
        r.apply_off_vert(200);
        assert!(!r.rotn_ok);
        r.apply_off_vert(451);
        assert!(r.rotation_fault);
        r.apply_off_vert(0);
        assert!(!r.rotn_ok);
    }
}
