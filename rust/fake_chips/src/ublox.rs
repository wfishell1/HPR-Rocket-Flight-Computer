//! Fake u-blox M8Q GNSS receiver on a serial port (`embedded_io` Read / Write / ReadReady).
//!
//! - Outputs `$GNGGA` and `$GNRMC` sentences every measurement period (1 Hz out of the box, as the real
//!   module), from [`Physics`] position and satellite count; quality 0 when `gps_sats == 0`.
//! - Parses UBX frames the driver writes; answers each with ACK-ACK, or ACK-NAK if the
//!   checksum is wrong.
//! - Applies CFG-RATE (measurement period), so the driver's 10 Hz flight config and 0.1 Hz
//!   power-save config change how often fixes arrive.
//!
//! Not modelled: baud rate changes, other NMEA sentences, time to first fix, ground speed.

use crate::{Physics, World};
use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SerialError;

impl embedded_io::Error for SerialError {
    fn kind(&self) -> embedded_io::ErrorKind {
        embedded_io::ErrorKind::Other
    }
}

/// What the receiver saw and sent. Shared, so it can be read while the driver owns it.
#[derive(Debug, Default)]
pub struct GpsLog {
    /// UBX messages acknowledged / rejected
    pub acks: u32,
    pub naks: u32,
    /// (class, id) of every UBX message received
    pub ubx_received: Vec<(u8, u8)>,
    /// GGA sentences sent
    pub sentences: u32,
    /// current measurement period
    pub meas_period_us: u32,
}

pub type GpsLogHandle = Rc<RefCell<GpsLog>>;

pub struct FakeGps {
    world: World,
    /// bytes waiting for the driver to read
    rx: VecDeque<u8>,
    /// bytes from the driver not yet forming a complete UBX frame
    tx: Vec<u8>,
    meas_period_us: u32,
    next_fix_us: Option<u32>,
    log: GpsLogHandle,
}

impl FakeGps {
    pub fn new(world: World) -> Self {
        FakeGps {
            world,
            rx: VecDeque::new(),
            tx: Vec::new(),
            meas_period_us: 1_000_000,
            next_fix_us: None,
            log: Rc::new(RefCell::new(GpsLog { meas_period_us: 1_000_000, ..Default::default() })),
        }
    }

    /// Handle to the receiver's log (keep it before giving the receiver to the driver).
    pub fn log(&self) -> GpsLogHandle {
        self.log.clone()
    }

    /// Queue every sentence due by now.
    fn generate(&mut self) {
        let p = *self.world.borrow();
        let next = *self.next_fix_us.get_or_insert(p.now_us);
        let mut next = next;
        // don't replay a long gap (e.g. setup) as a burst of stale fixes
        if p.now_us.wrapping_sub(next) as i32 > 2 * self.meas_period_us as i32 {
            next = p.now_us;
        }
        while p.now_us.wrapping_sub(next) as i32 >= 0 {
            let s = gga(&p);
            self.rx.extend(s.as_bytes());
            self.rx.extend(rmc(&p).as_bytes());
            self.log.borrow_mut().sentences += 1;
            next = next.wrapping_add(self.meas_period_us);
        }
        self.next_fix_us = Some(next);
    }

    fn take_frames(&mut self) {
        loop {
            // drop anything before a sync
            while self.tx.len() >= 2 && !(self.tx[0] == 0xB5 && self.tx[1] == 0x62) {
                self.tx.remove(0);
            }
            if self.tx.len() < 8 {
                return;
            }
            let len = u16::from_le_bytes([self.tx[4], self.tx[5]]) as usize;
            let total = 6 + len + 2;
            if self.tx.len() < total {
                return;
            }
            let frame: Vec<u8> = self.tx.drain(..total).collect();
            let (class, id) = (frame[2], frame[3]);
            self.log.borrow_mut().ubx_received.push((class, id));
            let ok = checksum(&frame[2..6 + len]) == (frame[6 + len], frame[7 + len]);
            if ok {
                self.apply(class, id, &frame[6..6 + len]);
                self.log.borrow_mut().acks += 1;
            } else {
                self.log.borrow_mut().naks += 1;
            }
            let ack_id = if ok { 0x01 } else { 0x00 };
            let mut ack = vec![0xB5, 0x62, 0x05, ack_id, 0x02, 0x00, class, id];
            let (a, b) = checksum(&ack[2..]);
            ack.extend([a, b]);
            self.rx.extend(ack);
        }
    }

    fn apply(&mut self, class: u8, id: u8, payload: &[u8]) {
        // CFG-RATE: measRate (ms) in the first two payload bytes
        if (class, id) == (0x06, 0x08) && payload.len() >= 2 {
            let ms = u16::from_le_bytes([payload[0], payload[1]]) as u32;
            if ms > 0 {
                self.meas_period_us = ms * 1000;
                self.log.borrow_mut().meas_period_us = ms * 1000;
            }
        }
    }
}

/// UBX Fletcher checksum over class, id, length, payload.
fn checksum(bytes: &[u8]) -> (u8, u8) {
    bytes.iter().fold((0u8, 0u8), |(a, b), &x| {
        let a = a.wrapping_add(x);
        (a, b.wrapping_add(a))
    })
}

/// degrees -> NMEA ddmm.mmmmm / dddmm.mmmmm
fn ddmm(deg: f64, deg_digits: usize) -> String {
    let d = deg.abs();
    let whole = d.trunc();
    let minutes = (d - whole) * 60.0;
    format!("{:0w$}{:08.5}", whole as u32, minutes, w = deg_digits)
}

fn nmea(body: &str) -> String {
    let sum = body.bytes().fold(0u8, |acc, b| acc ^ b);
    format!("${}*{:02X}\r\n", body, sum)
}

/// One `$GNRMC` sentence (time, date, position, ground speed 0, course 0).
pub fn rmc(p: &Physics) -> String {
    let t = p.now_us as u64 / 10_000;
    let (h, m, s, cs) = (12 + t / 360_000 % 24, t / 6000 % 60, t / 100 % 60, t % 100);
    let status = if p.gps_sats > 0 { 'A' } else { 'V' };
    nmea(&format!(
        "GNRMC,{:02}{:02}{:02}.{:02},{},{},{},{},{},0.00,0.00,080626,,,A",
        h % 24,
        m,
        s,
        cs,
        status,
        ddmm(p.lat_deg, 2),
        if p.lat_deg < 0.0 { 'S' } else { 'N' },
        ddmm(p.lon_deg, 3),
        if p.lon_deg < 0.0 { 'W' } else { 'E' }
    ))
}

/// One `$GNGGA` sentence for the current position.
pub fn gga(p: &Physics) -> String {
    let t = p.now_us as u64 / 10_000; // hundredths of a second
    let (h, m, s, cs) = (12 + t / 360_000 % 24, t / 6000 % 60, t / 100 % 60, t % 100);
    let quality = if p.gps_sats > 0 { 1 } else { 0 };
    let body = format!(
        "GNGGA,{:02}{:02}{:02}.{:02},{},{},{},{},{},{:02},0.9,{:.1},M,0.0,M,,",
        h % 24,
        m,
        s,
        cs,
        ddmm(p.lat_deg, 2),
        if p.lat_deg < 0.0 { 'S' } else { 'N' },
        ddmm(p.lon_deg, 3),
        if p.lon_deg < 0.0 { 'W' } else { 'E' },
        quality,
        p.gps_sats,
        p.alt_asl_m
    );
    let sum = body.bytes().fold(0u8, |acc, b| acc ^ b);
    format!("${}*{:02X}\r\n", body, sum)
}

impl embedded_io::ErrorType for FakeGps {
    type Error = SerialError;
}

impl embedded_io::Read for FakeGps {
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, SerialError> {
        self.generate();
        let n = buf.len().min(self.rx.len());
        for b in buf.iter_mut().take(n) {
            *b = self.rx.pop_front().unwrap_or(0);
        }
        Ok(n)
    }
}

impl embedded_io::ReadReady for FakeGps {
    fn read_ready(&mut self) -> Result<bool, SerialError> {
        self.generate();
        Ok(!self.rx.is_empty())
    }
}

impl embedded_io::Write for FakeGps {
    fn write(&mut self, buf: &[u8]) -> Result<usize, SerialError> {
        self.tx.extend_from_slice(buf);
        self.take_frames();
        Ok(buf.len())
    }

    fn flush(&mut self) -> Result<(), SerialError> {
        Ok(())
    }
}
