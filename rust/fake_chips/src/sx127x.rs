//! Fake SX127x (SX1276/77/78) LoRa radio on SPI.
//!
//! Models what the driver relies on:
//! - VERSION reads 0x12; registers read back what was written
//! - the LoRa bit in OP_MODE only changes while the chip is asleep
//! - FIFO writes go to the FIFO buffer at FIFO_PTR (the address doesn't advance)
//! - IRQ_FLAGS bits are cleared by writing 1s
//! - entering TX sends `PAYLOAD_LEN` bytes from FIFO_TX_BASE: the packet is recorded with
//!   its frequency and power, TX_DONE is raised once the LoRa time-on-air (from the modem
//!   settings) has passed, and the chip returns to standby
//! - leaving TX early (standby/sleep) aborts the packet
//!
//! - DIO0 ([`Sx127x::dio0`]) goes high on TxDone when mapped to it, for interrupt-driven drivers
//!
//! Not modelled: receive, the reset pin (the driver's reset pulse is accepted but doesn't
//! clear registers).

use crate::{Physics, SpiRegChip};
use std::cell::RefCell;
use std::rc::Rc;

mod reg {
    pub const FIFO: u8 = 0x00;
    pub const OP_MODE: u8 = 0x01;
    pub const FRF_MSB: u8 = 0x06;
    pub const PA_CONFIG: u8 = 0x09;
    pub const FIFO_PTR: u8 = 0x0D;
    pub const FIFO_TX_BASE: u8 = 0x0E;
    pub const IRQ_FLAGS: u8 = 0x12;
    pub const MODEM_CONFIG1: u8 = 0x1D;
    pub const MODEM_CONFIG2: u8 = 0x1E;
    pub const PREAMBLE_MSB: u8 = 0x20;
    pub const PREAMBLE_LSB: u8 = 0x21;
    pub const PAYLOAD_LEN: u8 = 0x22;
    pub const MODEM_CONFIG3: u8 = 0x26;
    pub const VERSION: u8 = 0x42;
    pub const PA_DAC: u8 = 0x4D;
}

const LORA: u8 = 0x80;
const MODE_MASK: u8 = 0x07;
const MODE_SLEEP: u8 = 0x00;
const MODE_STANDBY: u8 = 0x01;
const MODE_TX: u8 = 0x03;
const TX_DONE: u8 = 0x08;

/// One transmitted packet.
#[derive(Debug, Clone, PartialEq)]
pub struct TxPacket {
    pub start_us: u32,
    pub airtime_us: u32,
    pub freq_hz: u32,
    pub power_dbm: i8,
    /// modem settings the packet went out with
    pub spreading_factor: u8,
    pub bandwidth_hz: u32,
    pub implicit_header: bool,
    pub bytes: Vec<u8>,
}

/// What the radio put on the air. Shared, so it can be read while the driver owns the chip.
#[derive(Debug, Default)]
pub struct RadioLog {
    /// every packet that went out
    pub sent: Vec<TxPacket>,
    /// packets cut short by a mode change
    pub aborted: u32,
    /// modem settings after configuration: LoRa mode on?
    pub lora: bool,
}

pub type RadioLogHandle = Rc<RefCell<RadioLog>>;

pub struct Sx127x {
    regs: [u8; 128],
    fifo: [u8; 256],
    /// end of the packet on air
    tx_done_at: Option<u32>,
    log: RadioLogHandle,
}

impl Default for Sx127x {
    fn default() -> Self {
        Self::new()
    }
}

impl Sx127x {
    pub fn new() -> Self {
        let mut regs = [0u8; 128];
        regs[reg::OP_MODE as usize] = MODE_STANDBY; // FSK standby after power-on
        regs[0x06] = 0x6C; // 434 MHz reset frequency
        regs[0x07] = 0x80;
        regs[reg::PA_CONFIG as usize] = 0x4F;
        regs[reg::MODEM_CONFIG1 as usize] = 0x72;
        regs[reg::MODEM_CONFIG2 as usize] = 0x70;
        regs[reg::PREAMBLE_LSB as usize] = 0x08;
        regs[reg::PAYLOAD_LEN as usize] = 0x01;
        regs[reg::VERSION as usize] = 0x12;
        regs[reg::PA_DAC as usize] = 0x84;
        Sx127x { regs, fifo: [0; 256], tx_done_at: None, log: Rc::default() }
    }

    /// Handle to the transmit log (keep it before giving the chip to the driver).
    pub fn log(&self) -> RadioLogHandle {
        self.log.clone()
    }

    fn r(&self, reg: u8) -> u8 {
        self.regs[reg as usize]
    }

    pub fn mode(&self) -> u8 {
        self.r(reg::OP_MODE) & MODE_MASK
    }

    pub fn is_lora(&self) -> bool {
        self.r(reg::OP_MODE) & LORA != 0
    }

    /// carrier frequency from FRF (32 MHz crystal)
    pub fn freq_hz(&self) -> u32 {
        let frf = u32::from_be_bytes([0, self.r(reg::FRF_MSB), self.r(reg::FRF_MSB + 1), self.r(reg::FRF_MSB + 2)]);
        (frf as u64 * 32_000_000 / (1 << 19)) as u32
    }

    /// output power on PA_BOOST: 2 + OutputPower dBm, +3 with the high-power DAC
    pub fn power_dbm(&self) -> i8 {
        let pa = self.r(reg::PA_CONFIG);
        let base = if pa & 0x80 != 0 { 2 + (pa & 0x0F) as i8 } else { -1 + (pa & 0x0F) as i8 };
        if self.r(reg::PA_DAC) & 0x07 == 0x07 {
            base + 3
        } else {
            base
        }
    }

    /// (spreading factor, bandwidth in Hz, implicit header)
    pub fn modem(&self) -> (u8, u32, bool) {
        const BW: [u32; 10] = [7_800, 10_400, 15_600, 20_800, 31_250, 41_700, 62_500, 125_000, 250_000, 500_000];
        let mc1 = self.r(reg::MODEM_CONFIG1);
        (self.r(reg::MODEM_CONFIG2) >> 4, BW.get((mc1 >> 4) as usize).copied().unwrap_or(125_000), mc1 & 1 != 0)
    }

    /// DIO0 pin level. With DIO_MAPPING1 = 01xxxxxx (LoRa) it signals TxDone, unless masked.
    pub fn dio0(&mut self, p: &Physics) -> bool {
        self.update(p);
        let mapping = self.r(0x40) >> 6;
        let masked = self.r(0x11) & TX_DONE != 0;
        mapping == 0b01 && !masked && self.r(reg::IRQ_FLAGS) & TX_DONE != 0
    }

    /// LoRa time on air for `len` bytes with the current modem settings (Semtech AN1200.13).
    pub fn airtime_us(&self, len: usize) -> u32 {
        let mc1 = self.r(reg::MODEM_CONFIG1);
        let mc2 = self.r(reg::MODEM_CONFIG2);
        let mc3 = self.r(reg::MODEM_CONFIG3);
        const BW: [f64; 10] = [7.8e3, 10.4e3, 15.6e3, 20.8e3, 31.25e3, 41.7e3, 62.5e3, 125e3, 250e3, 500e3];
        let bw = BW.get((mc1 >> 4) as usize).copied().unwrap_or(125e3);
        let cr = ((mc1 >> 1) & 0x07).clamp(1, 4) as f64; // 4/(4+cr)
        let implicit = mc1 & 1 != 0;
        let sf = ((mc2 >> 4) as f64).clamp(6.0, 12.0);
        let crc = mc2 & 0x04 != 0;
        let low_dr = mc3 & 0x08 != 0;
        let preamble = u16::from_be_bytes([self.r(reg::PREAMBLE_MSB), self.r(reg::PREAMBLE_LSB)]) as f64;
        let t_sym = 2f64.powf(sf) / bw;
        let t_preamble = (preamble + 4.25) * t_sym;
        let num = 8.0 * len as f64 - 4.0 * sf + 28.0 + if crc { 16.0 } else { 0.0 } - if implicit { 20.0 } else { 0.0 };
        let den = 4.0 * (sf - if low_dr { 2.0 } else { 0.0 });
        let payload_symbols = 8.0 + ((num / den).ceil() * (cr + 4.0)).max(0.0);
        ((t_preamble + payload_symbols * t_sym) * 1e6).round() as u32
    }

    /// TX finishes once its time on air has passed.
    fn update(&mut self, p: &Physics) {
        if let Some(done) = self.tx_done_at {
            if p.now_us.wrapping_sub(done) as i32 >= 0 {
                self.tx_done_at = None;
                self.regs[reg::IRQ_FLAGS as usize] |= TX_DONE;
                let op = self.r(reg::OP_MODE);
                self.regs[reg::OP_MODE as usize] = (op & !MODE_MASK) | MODE_STANDBY;
            }
        }
    }

    fn start_tx(&mut self, p: &Physics) {
        let len = self.r(reg::PAYLOAD_LEN) as usize;
        let base = self.r(reg::FIFO_TX_BASE) as usize;
        let bytes: Vec<u8> = (0..len).map(|i| self.fifo[(base + i) & 0xFF]).collect();
        let airtime_us = self.airtime_us(len);
        let (sf, bw, implicit) = self.modem();
        self.log.borrow_mut().sent.push(TxPacket {
            start_us: p.now_us,
            airtime_us,
            freq_hz: self.freq_hz(),
            power_dbm: self.power_dbm(),
            spreading_factor: sf,
            bandwidth_hz: bw,
            implicit_header: implicit,
            bytes,
        });
        self.tx_done_at = Some(p.now_us.wrapping_add(airtime_us));
    }
}

impl SpiRegChip for Sx127x {
    fn write_reg(&mut self, r: u8, v: u8, p: &Physics) {
        self.update(p);
        match r {
            reg::FIFO => {
                let ptr = self.r(reg::FIFO_PTR);
                self.fifo[ptr as usize] = v;
                self.regs[reg::FIFO_PTR as usize] = ptr.wrapping_add(1);
            }
            reg::OP_MODE => {
                let old = self.r(reg::OP_MODE);
                // LongRangeMode only changes on a write that keeps the chip asleep. The datasheet
                // says "only in Sleep mode"; the original firmware writes plain StandbyMode
                // (0x01) from LoRa sleep and checks that LoRa mode survived, so a write that
                // also leaves sleep keeps the old bit.
                let v = if old & MODE_MASK == MODE_SLEEP && v & MODE_MASK == MODE_SLEEP { v } else { (v & !LORA) | (old & LORA) };
                if self.tx_done_at.is_some() && v & MODE_MASK != MODE_TX {
                    self.tx_done_at = None;
                    self.log.borrow_mut().aborted += 1;
                }
                self.regs[reg::OP_MODE as usize] = v;
                self.log.borrow_mut().lora = v & LORA != 0;
                if v & LORA != 0 && v & MODE_MASK == MODE_TX && old & MODE_MASK != MODE_TX {
                    self.start_tx(p);
                }
            }
            reg::IRQ_FLAGS => self.regs[reg::IRQ_FLAGS as usize] &= !v,
            reg::VERSION => {}
            _ => self.regs[r as usize] = v,
        }
    }

    fn read_reg(&mut self, r: u8, p: &Physics) -> u8 {
        self.update(p);
        match r {
            reg::FIFO => {
                let ptr = self.r(reg::FIFO_PTR);
                self.regs[reg::FIFO_PTR as usize] = ptr.wrapping_add(1);
                self.fifo[ptr as usize]
            }
            _ => self.r(r),
        }
    }

    fn holds_address(&self, r: u8) -> bool {
        r == reg::FIFO
    }
}
