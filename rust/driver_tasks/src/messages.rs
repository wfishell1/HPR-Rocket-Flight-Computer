//! What the driver tasks and the flight task say to each other.

use drivers::lsm6dsox::Sample;
use drivers::types::Raw3;
use drivers::ublox::GpsReading;
use strangelove::mailbox::{MailboxEncodeable, Sender};
use strangelove::time::{Duration, Instant, with_timeout};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Invalid;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Part { Imu, Baro, Mag, HighG, Radio }

/// A sensor reading, or the news that a part didn't answer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SensorEvent {
    pub t_us: u32,
    pub data: SensorData,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SensorData {
    Imu(Sample),
    Pressure(i32),
    Mag(Raw3),
    HighG(Raw3),
    Fault(Part),
}

pub const MAX_PACKET: usize = 128;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RadioCommand {
    Send { len: u8, bytes: [u8; MAX_PACKET] },
    SetFrequency(u32),
    SetPower(i8),
}

impl RadioCommand {
    /// None if the packet is too long.
    pub fn packet(data: &[u8]) -> Option<Self> {
        let mut bytes = [0; MAX_PACKET];
        bytes.get_mut(..data.len())?.copy_from_slice(data);
        Some(RadioCommand::Send { len: data.len() as u8, bytes })
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum GpsEvent {
    Fix { t_us: u32, lat: f32, lon: f32, alt_m: f32, sats: u8 },
    Configured,
    PowerSaving,
    Fault { t_us: u32 },
}

impl GpsEvent {
    pub fn fix(r: &GpsReading) -> Self {
        GpsEvent::Fix { t_us: now_us(), lat: r.lat(), lon: r.lon(), alt_m: r.alt_m(), sats: r.sats() }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GpsCommand { ConfigureFlight, PowerSave }

/// Fire one channel (0-3). The pyro task switches it off again by itself.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Fire {
    pub channel: u8,
    pub pulse_ms: u16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PyroStatus {
    pub continuity: [bool; 4],
    pub firing: [bool; 4],
}

/// The task clock in the form the flight code uses (wraps like `micros()`).
pub fn now_us() -> u32 {
    Instant::now().as_micros() as u32
}

/// Send, but never let a slow receiver hold up a driver: give up if there's no room soon.
pub async fn send_or_drop<T: MailboxEncodeable>(tx: &Sender<'_, T>, msg: T) {
    let _ = with_timeout(Duration::from_micros(500), tx.send(msg)).await;
}

// ---- byte encodings ----

fn put_raw3(out: &mut [u8], v: Raw3) {
    out[0..2].copy_from_slice(&v.x().to_le_bytes());
    out[2..4].copy_from_slice(&v.y().to_le_bytes());
    out[4..6].copy_from_slice(&v.z().to_le_bytes());
}

fn get_raw3(b: &[u8]) -> Raw3 {
    let word = |i: usize| i16::from_le_bytes([b[i], b[i + 1]]);
    Raw3::new(word(0), word(2), word(4))
}

fn get4(b: &[u8], at: usize) -> [u8; 4] {
    [b[at], b[at + 1], b[at + 2], b[at + 3]]
}

// tag | t_us | payload
impl MailboxEncodeable for SensorEvent {
    type Bytes = [u8; 17];
    type EncodeError = Invalid;
    type DecodeError = Invalid;

    fn encode(&self) -> Result<[u8; 17], Invalid> {
        let mut b = [0; 17];
        b[1..5].copy_from_slice(&self.t_us.to_le_bytes());
        b[0] = match self.data {
            SensorData::Imu(s) => {
                put_raw3(&mut b[5..11], s.gyro());
                put_raw3(&mut b[11..17], s.accel());
                0
            }
            SensorData::Pressure(p) => {
                b[5..9].copy_from_slice(&p.to_le_bytes());
                1
            }
            SensorData::Mag(v) => {
                put_raw3(&mut b[5..11], v);
                2
            }
            SensorData::HighG(v) => {
                put_raw3(&mut b[5..11], v);
                3
            }
            SensorData::Fault(part) => {
                b[5] = part as u8;
                4
            }
        };
        Ok(b)
    }

    fn check_and_decode(b: [u8; 17]) -> Result<Self, Invalid> {
        let data = match b[0] {
            0 => SensorData::Imu(Sample::new(get_raw3(&b[5..11]), get_raw3(&b[11..17]))),
            1 => SensorData::Pressure(i32::from_le_bytes(get4(&b, 5))),
            2 => SensorData::Mag(get_raw3(&b[5..11])),
            3 => SensorData::HighG(get_raw3(&b[5..11])),
            4 => SensorData::Fault(match b[5] {
                0 => Part::Imu,
                1 => Part::Baro,
                2 => Part::Mag,
                3 => Part::HighG,
                4 => Part::Radio,
                _ => return Err(Invalid),
            }),
            _ => return Err(Invalid),
        };
        Ok(SensorEvent { t_us: u32::from_le_bytes(get4(&b, 1)), data })
    }
}

// tag | len | packet or number
impl MailboxEncodeable for RadioCommand {
    type Bytes = [u8; MAX_PACKET + 2];
    type EncodeError = Invalid;
    type DecodeError = Invalid;

    fn encode(&self) -> Result<Self::Bytes, Invalid> {
        let mut b = [0; MAX_PACKET + 2];
        match self {
            RadioCommand::Send { len, .. } if *len as usize > MAX_PACKET => return Err(Invalid),
            RadioCommand::Send { len, bytes } => {
                b[1] = *len;
                b[2..].copy_from_slice(bytes);
            }
            RadioCommand::SetFrequency(hz) => {
                b[0] = 1;
                b[2..6].copy_from_slice(&hz.to_le_bytes());
            }
            RadioCommand::SetPower(dbm) => {
                b[0] = 2;
                b[2] = *dbm as u8;
            }
        }
        Ok(b)
    }

    fn check_and_decode(b: Self::Bytes) -> Result<Self, Invalid> {
        match b[0] {
            0 if b[1] as usize <= MAX_PACKET => RadioCommand::packet(&b[2..2 + b[1] as usize]).ok_or(Invalid),
            1 => Ok(RadioCommand::SetFrequency(u32::from_le_bytes(get4(&b, 2)))),
            2 => Ok(RadioCommand::SetPower(b[2] as i8)),
            _ => Err(Invalid),
        }
    }
}

// tag | t_us | lat | lon | alt | sats
impl MailboxEncodeable for GpsEvent {
    type Bytes = [u8; 18];
    type EncodeError = Invalid;
    type DecodeError = Invalid;

    fn encode(&self) -> Result<[u8; 18], Invalid> {
        let mut b = [0; 18];
        match self {
            GpsEvent::Fix { t_us, lat, lon, alt_m, sats } => {
                b[1..5].copy_from_slice(&t_us.to_le_bytes());
                b[5..9].copy_from_slice(&lat.to_le_bytes());
                b[9..13].copy_from_slice(&lon.to_le_bytes());
                b[13..17].copy_from_slice(&alt_m.to_le_bytes());
                b[17] = *sats;
            }
            GpsEvent::Configured => b[0] = 1,
            GpsEvent::PowerSaving => b[0] = 2,
            GpsEvent::Fault { t_us } => {
                b[0] = 3;
                b[1..5].copy_from_slice(&t_us.to_le_bytes());
            }
        }
        Ok(b)
    }

    fn check_and_decode(b: [u8; 18]) -> Result<Self, Invalid> {
        let t_us = u32::from_le_bytes(get4(&b, 1));
        let float = |at| f32::from_le_bytes(get4(&b, at));
        match b[0] {
            0 => Ok(GpsEvent::Fix { t_us, lat: float(5), lon: float(9), alt_m: float(13), sats: b[17] }),
            1 => Ok(GpsEvent::Configured),
            2 => Ok(GpsEvent::PowerSaving),
            3 => Ok(GpsEvent::Fault { t_us }),
            _ => Err(Invalid),
        }
    }
}

// not 0, so a zeroed mailbox is never a valid command
impl MailboxEncodeable for GpsCommand {
    type Bytes = [u8; 1];
    type EncodeError = Invalid;
    type DecodeError = Invalid;

    fn encode(&self) -> Result<[u8; 1], Invalid> {
        Ok([match self { GpsCommand::ConfigureFlight => 1, GpsCommand::PowerSave => 2 }])
    }

    fn check_and_decode(b: [u8; 1]) -> Result<Self, Invalid> {
        match b[0] {
            1 => Ok(GpsCommand::ConfigureFlight),
            2 => Ok(GpsCommand::PowerSave),
            _ => Err(Invalid),
        }
    }
}

const FIRE_MAGIC: u8 = 0xA5;

// magic | channel | pulse | !channel, so corrupted memory can't fire a charge by accident
impl MailboxEncodeable for Fire {
    type Bytes = [u8; 5];
    type EncodeError = Invalid;
    type DecodeError = Invalid;

    fn encode(&self) -> Result<[u8; 5], Invalid> {
        if self.channel > 3 {
            return Err(Invalid);
        }
        let [lo, hi] = self.pulse_ms.to_le_bytes();
        Ok([FIRE_MAGIC, self.channel, lo, hi, !self.channel])
    }

    fn check_and_decode(b: [u8; 5]) -> Result<Self, Invalid> {
        if b[0] != FIRE_MAGIC || b[1] > 3 || b[4] != !b[1] {
            return Err(Invalid);
        }
        Ok(Fire { channel: b[1], pulse_ms: u16::from_le_bytes([b[2], b[3]]) })
    }
}

impl MailboxEncodeable for PyroStatus {
    type Bytes = [u8; 8];
    type EncodeError = Invalid;
    type DecodeError = Invalid;

    fn encode(&self) -> Result<[u8; 8], Invalid> {
        Ok(core::array::from_fn(|i| if i < 4 { self.continuity[i] as u8 } else { self.firing[i - 4] as u8 }))
    }

    fn check_and_decode(b: [u8; 8]) -> Result<Self, Invalid> {
        if b.iter().any(|&x| x > 1) {
            return Err(Invalid);
        }
        Ok(PyroStatus {
            continuity: core::array::from_fn(|i| b[i] == 1),
            firing: core::array::from_fn(|i| b[i + 4] == 1),
        })
    }
}
