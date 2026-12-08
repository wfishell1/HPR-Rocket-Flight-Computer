//! Shared helpers for register-based chips.

/// Real-valued reading -> two's complement output count, saturating like the ADC.
pub(crate) fn counts(value: f64, per_count: f64) -> i16 {
    (value / per_count).round().clamp(i16::MIN as f64, i16::MAX as f64) as i16
}

/// ST-style register file: a write sets the address pointer then stores bytes; reads stream
/// out from the pointer. `auto_inc` says whether the pointer advances on multi-byte access.
pub(crate) struct Registers {
    pub(crate) regs: [u8; 128],
    pub(crate) ptr: u8,
    pub(crate) auto_inc: bool,
}

impl Registers {
    pub(crate) fn new() -> Self {
        Registers { regs: [0; 128], ptr: 0, auto_inc: false }
    }

    /// `sub_inc_bit`: chips that select auto-increment with the sub-address MSB over I2C
    pub(crate) fn write(&mut self, data: &[u8], sub_inc_bit: bool) {
        let Some((&sub, values)) = data.split_first() else { return };
        if sub_inc_bit {
            self.auto_inc = sub & 0x80 != 0;
            self.ptr = sub & 0x7F;
        } else {
            self.ptr = sub & 0x7F;
        }
        for &v in values {
            self.regs[self.ptr as usize] = v;
            if self.auto_inc {
                self.ptr = (self.ptr + 1) & 0x7F;
            }
        }
    }

    pub(crate) fn read(&mut self, buf: &mut [u8]) {
        for b in buf {
            *b = self.regs[self.ptr as usize];
            if self.auto_inc {
                self.ptr = (self.ptr + 1) & 0x7F;
            }
        }
    }

    pub(crate) fn put_i16_le(&mut self, at: u8, v: i16) {
        let [lo, hi] = v.to_le_bytes();
        self.regs[at as usize] = lo;
        self.regs[at as usize + 1] = hi;
    }
}

