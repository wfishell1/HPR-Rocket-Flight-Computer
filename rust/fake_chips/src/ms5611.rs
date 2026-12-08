//! Fake MS5611 barometer, I2C 0x77.

use crate::{I2cChip, Physics};

/// Command-driven: reset, PROM read, start a pressure (D1) or temperature (D2) conversion,
/// read the 24-bit ADC result. Like the real chip, the result captures the conditions when
/// the conversion *started*, reads 0 if fetched before the conversion time has passed, and
/// is cleared once read.
pub struct Ms5611 {
    /// PROM words 0..7: factory data, C1..C6, CRC
    prom: [u16; 8],
    /// what the next read returns
    pending: Pending,
    /// conversion result and the time it becomes valid
    adc: Option<(u32, u32)>,
}

enum Pending {
    Nothing,
    Prom(usize),
    Adc,
}

impl Ms5611 {
    pub const ADDR: u8 = 0x77;
    /// datasheet example coefficients C1..C6
    pub const DATASHEET_C: [u16; 6] = [40127, 36924, 23317, 23282, 33464, 28312];

    pub fn new(c: [u16; 6]) -> Self {
        let mut prom = [0u16; 8];
        prom[1..7].copy_from_slice(&c);
        Ms5611 { prom, pending: Pending::Nothing, adc: None }
    }

    fn c(&self, i: usize) -> i64 {
        self.prom[i] as i64
    }

    /// conversion time for an OSR command (low nibble 0,2,4,6,8 = OSR 256..4096), us
    fn conversion_us(cmd: u8) -> u32 {
        match (cmd & 0x0F) >> 1 {
            0 => 600,
            1 => 1170,
            2 => 2280,
            3 => 4540,
            _ => 9040,
        }
    }

    /// D2 (raw temperature) for `temp_c`. Returns (D2, dT, TEMP in 0.01 C as the chip computes it).
    pub fn encode_temperature(&self, temp_c: f64) -> (u32, i64, i64) {
        let target = (temp_c * 100.0).round() as i64;
        let dt = ((target - 2000) << 23) / self.c(6);
        let d2 = (self.c(5) << 8) + dt;
        let d2 = d2.clamp(0, (1 << 24) - 1);
        let dt = d2 - (self.c(5) << 8);
        let temp = 2000 + ((dt * self.c(6)) >> 23);
        (d2 as u32, dt, temp)
    }

    /// D1 (raw pressure) for `pressure_mbar` at temperature `temp_c`, inverting the datasheet
    /// compensation including the second-order (low temperature) terms.
    pub fn encode_pressure(&self, pressure_mbar: f64, temp_c: f64) -> u32 {
        let (_, dt, mut temp) = self.encode_temperature(temp_c);
        let mut off = (self.c(2) << 16) + ((self.c(4) * dt) >> 7);
        let mut sens = (self.c(1) << 15) + ((self.c(3) * dt) >> 8);
        if temp < 2000 {
            temp -= (dt * dt) >> 31;
            let t = temp - 2000;
            let mut off2 = 5 * t * t / 2;
            let mut sens2 = 5 * t * t / 4;
            if temp < -1500 {
                let t = temp + 1500;
                off2 += 7 * t * t;
                sens2 += 11 * t * t / 2;
            }
            off -= off2;
            sens -= sens2;
        }
        // P = (D1 * SENS / 2^21 - OFF) / 2^15, P in 0.01 mbar
        let p = pressure_mbar * 100.0;
        let d1 = ((p * 32768.0 + off as f64) * 2_097_152.0 / sens as f64).round();
        d1.clamp(0.0, ((1u32 << 24) - 1) as f64) as u32
    }
}

impl Default for Ms5611 {
    fn default() -> Self {
        Self::new(Self::DATASHEET_C)
    }
}

impl I2cChip for Ms5611 {
    fn write(&mut self, data: &[u8], p: &Physics) {
        let Some(&cmd) = data.first() else { return };
        match cmd {
            0x1E => {
                self.pending = Pending::Nothing;
                self.adc = None;
            }
            0xA0..=0xAE if cmd & 1 == 0 => self.pending = Pending::Prom(((cmd - 0xA0) / 2) as usize),
            0x40..=0x48 | 0x50..=0x58 if cmd & 1 == 0 => {
                let raw = if cmd < 0x50 {
                    self.encode_pressure(p.pressure_mbar, p.temp_c)
                } else {
                    self.encode_temperature(p.temp_c).0
                };
                self.adc = Some((raw, p.now_us.wrapping_add(Self::conversion_us(cmd))));
                self.pending = Pending::Nothing;
            }
            0x00 => self.pending = Pending::Adc,
            _ => {}
        }
    }

    fn read(&mut self, buf: &mut [u8], p: &Physics) {
        match self.pending {
            Pending::Prom(i) => {
                let bytes = self.prom[i].to_be_bytes();
                for (b, v) in buf.iter_mut().zip(bytes.iter().chain(std::iter::repeat(&0))) {
                    *b = *v;
                }
            }
            Pending::Adc => {
                let raw = match self.adc.take() {
                    // reading before the conversion is done returns 0 (and aborts it)
                    Some((raw, ready)) if p.now_us.wrapping_sub(ready) as i32 >= 0 => raw,
                    _ => 0,
                };
                let bytes = raw.to_be_bytes();
                for (b, v) in buf.iter_mut().zip(bytes[1..].iter().chain(std::iter::repeat(&0))) {
                    *b = *v;
                }
            }
            Pending::Nothing => buf.fill(0),
        }
    }
}

