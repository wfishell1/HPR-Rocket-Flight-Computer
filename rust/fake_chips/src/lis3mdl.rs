//! Fake LIS3MDL magnetometer, I2C 0x1C.
//!
//! Range from CTRL2.FS; reads 0 unless CTRL3 selects continuous conversion.

use crate::registers::{counts, Registers};
use crate::{I2cChip, Physics};

pub struct Lis3mdl {
    r: Registers,
}

impl Lis3mdl {
    pub const ADDR: u8 = 0x1C;
    const CTRL2: u8 = 0x21;
    const CTRL3: u8 = 0x22;
    const OUT_X_L: u8 = 0x28;

    pub fn new() -> Self {
        let mut r = Registers::new();
        r.regs[0x0F] = 0x3D;
        r.regs[Self::CTRL3 as usize] = 0x03; // reset value: power-down
        Lis3mdl { r }
    }

    fn counts_per_gauss(&self) -> Option<f64> {
        if self.r.regs[Self::CTRL3 as usize] & 0b11 != 0 {
            return None; // not in continuous-conversion mode
        }
        Some(match (self.r.regs[Self::CTRL2 as usize] >> 5) & 0b11 {
            0b00 => 6842.0,
            0b01 => 3421.0,
            0b10 => 2281.0,
            _ => 1711.0,
        })
    }

    fn sample(&mut self, p: &Physics) {
        let scale = self.counts_per_gauss();
        for i in 0..3 {
            let c = scale.map_or(0, |s| counts(p.mag_gauss[i], 1.0 / s));
            self.r.put_i16_le(Self::OUT_X_L + 2 * i as u8, c);
        }
    }
}

impl Default for Lis3mdl {
    fn default() -> Self {
        Self::new()
    }
}

impl I2cChip for Lis3mdl {
    fn write(&mut self, data: &[u8], _p: &Physics) {
        self.r.write(data, true);
    }

    fn read(&mut self, buf: &mut [u8], p: &Physics) {
        if (Self::OUT_X_L..Self::OUT_X_L + 6).contains(&self.r.ptr) {
            self.sample(p);
        }
        self.r.read(buf);
    }
}

