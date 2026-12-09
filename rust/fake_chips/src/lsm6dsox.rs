//! Fake LSM6DSOX 6-axis IMU (accelerometer + gyro), I2C 0x6A.
//!
//! Full-scale ranges come from CTRL1_XL / CTRL2_G as the driver wrote them; outputs read 0
//! while powered down; auto-increment follows CTRL3_C.IF_INC.

use crate::registers::{counts, Registers};
use crate::{I2cChip, Physics, STANDARD_G};

pub struct Lsm6dsox {
    r: Registers,
    /// `Faults::imu_resets` already applied
    resets: u32,
}

impl Lsm6dsox {
    pub const ADDR: u8 = 0x6A;
    const WHO_AM_I: u8 = 0x0F;
    const CTRL1_XL: u8 = 0x10;
    const CTRL2_G: u8 = 0x11;
    const CTRL3_C: u8 = 0x12;
    const OUTX_L_G: u8 = 0x22;
    const OUTX_L_A: u8 = 0x28;

    pub fn new() -> Self {
        let mut r = Registers::new();
        r.regs[Self::WHO_AM_I as usize] = 0x6C;
        r.regs[Self::CTRL3_C as usize] = 0x04; // reset value: IF_INC set
        Lsm6dsox { r, resets: 0 }
    }

    /// A voltage dip puts every register back to its power-on value: both sensors off.
    fn apply_reset(&mut self, p: &Physics) {
        if self.resets != p.faults.imu_resets {
            *self = Lsm6dsox { resets: p.faults.imu_resets, ..Self::new() };
        }
    }

    /// g per count for the accelerometer full scale in CTRL1_XL (None while powered down)
    fn accel_g_per_count(&self) -> Option<f64> {
        let ctrl = self.r.regs[Self::CTRL1_XL as usize];
        if ctrl >> 4 == 0 {
            return None;
        }
        Some(match (ctrl >> 2) & 0b11 {
            0b00 => 0.061e-3,
            0b01 => 0.488e-3,
            0b10 => 0.122e-3,
            _ => 0.244e-3,
        })
    }

    /// deg/s per count for the gyro full scale in CTRL2_G (None while powered down)
    fn gyro_dps_per_count(&self) -> Option<f64> {
        let ctrl = self.r.regs[Self::CTRL2_G as usize];
        if ctrl >> 4 == 0 {
            return None;
        }
        if ctrl & 0b10 != 0 {
            return Some(4.375e-3);
        }
        Some(match (ctrl >> 2) & 0b11 {
            0b00 => 8.75e-3,
            0b01 => 17.5e-3,
            0b10 => 35e-3,
            _ => 70e-3,
        })
    }

    fn sample(&mut self, p: &Physics) {
        let gyro = self.gyro_dps_per_count();
        let accel = self.accel_g_per_count();
        for i in 0..3 {
            let g = gyro.map_or(0, |s| counts(p.gyro_dps[i], s));
            let a = accel.map_or(0, |s| counts(p.accel_mps2[i] / STANDARD_G, s));
            self.r.put_i16_le(Self::OUTX_L_G + 2 * i as u8, g);
            self.r.put_i16_le(Self::OUTX_L_A + 2 * i as u8, a);
        }
    }
}

impl Default for Lsm6dsox {
    fn default() -> Self {
        Self::new()
    }
}

impl I2cChip for Lsm6dsox {
    fn write(&mut self, data: &[u8], p: &Physics) {
        self.apply_reset(p);
        self.r.write(data, false);
        self.r.auto_inc = self.r.regs[Self::CTRL3_C as usize] & 0x04 != 0;
    }

    fn read(&mut self, buf: &mut [u8], p: &Physics) {
        if (Self::OUTX_L_G..Self::OUTX_L_A + 6).contains(&self.r.ptr) {
            self.sample(p);
        }
        self.r.read(buf);
    }
}

