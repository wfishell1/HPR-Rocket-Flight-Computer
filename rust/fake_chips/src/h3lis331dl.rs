//! Fake H3LIS331DL high-g accelerometer, I2C 0x18.
//!
//! 12-bit left-justified output, range from CTRL4.FS. On I2C, auto-increment is the
//! sub-address MSB; on SPI ([`SpiRegChip`]) bit 7 = read and bit 6 = auto-increment.

use crate::registers::{Registers};
use crate::{I2cChip, Physics, SpiAddress, SpiRegChip, STANDARD_G};

pub struct H3lis331dl {
    r: Registers,
}

impl H3lis331dl {
    pub const ADDR: u8 = 0x18;
    const CTRL1: u8 = 0x20;
    const CTRL4: u8 = 0x23;
    const OUT_X_L: u8 = 0x28;

    pub fn new() -> Self {
        let mut r = Registers::new();
        r.regs[0x0F] = 0x32;
        r.regs[Self::CTRL1 as usize] = 0x07;
        H3lis331dl { r }
    }

    fn g_per_count(&self) -> Option<f64> {
        if self.r.regs[Self::CTRL1 as usize] >> 5 == 0 {
            return None; // power-down
        }
        Some(match (self.r.regs[Self::CTRL4 as usize] >> 4) & 0b11 {
            0b00 => 0.049,
            0b01 => 0.098,
            _ => 0.195,
        })
    }

    fn sample(&mut self, p: &Physics) {
        let scale = self.g_per_count();
        for i in 0..3 {
            // 12-bit result, left-justified in the 16-bit output register
            let c = scale.map_or(0, |s| (p.accel_mps2[i] / STANDARD_G / s).round().clamp(-2048.0, 2047.0) as i16);
            self.r.put_i16_le(Self::OUT_X_L + 2 * i as u8, c << 4);
        }
    }
}

impl Default for H3lis331dl {
    fn default() -> Self {
        Self::new()
    }
}

impl I2cChip for H3lis331dl {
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


impl SpiRegChip for H3lis331dl {
    fn decode(&self, byte: u8) -> SpiAddress {
        SpiAddress { reg: byte & 0x3F, write: byte & 0x80 == 0, increment: byte & 0x40 != 0 }
    }

    fn write_reg(&mut self, reg: u8, val: u8, _p: &Physics) {
        self.r.regs[reg as usize] = val;
    }

    fn read_reg(&mut self, reg: u8, p: &Physics) -> u8 {
        if reg == Self::OUT_X_L {
            self.sample(p); // latch all three axes at the start of a burst
        }
        self.r.regs[reg as usize]
    }
}
