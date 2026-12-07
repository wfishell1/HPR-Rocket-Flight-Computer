//! Radio telemetry packets: port of `Main Code/Telemetry.ino`.
//!
//! Builds the same bytes as the C++ (checked against it in `tests/telemetry_vs_cpp.rs`); the
//! caller hands them to Matthew's `Sx127xDriver` (`set_frequency(channel_hz(ch))`, `send`).
//! Inputs are in physical units (Sukrit's `AccelerationState` / `BarometerState`, Matthew's
//! `GpsReading`); the int16 conversions the main .ino does (:1183, :1194, :1284-1287, :1448,
//! :1680) happen here.
//!
//! Fixes (rust/TELEMETRY_TRANSLATION.md): T1/T2 values outside int16 saturate instead of
//! wrapping into a sign flip (NaN -> 0); T3 an FHSS frequency outside the 915 band is an
//! error instead of an out-of-bounds read; T7 the sync packet has its own buffer; T9 a phase
//! change resets a half-built inflight packet. Kept for ground-station compatibility: the hail
//! channel formula (base 902.3 MHz against a channel list starting at 902.1, truncated).
//! Not here: build/send timing (the caller's loop, Sukrit's main.rs) and radio busy handling.

use crate::event_logic::Phase;
use crate::hop_table::HOP_SEQUENCE;

pub fn channel_hz(ch: u8) -> u32 {
    902_100_000 + 200_000 * ch as u32 // freqList915[ch]
}

#[derive(Debug, Clone, Copy, Default)]
pub struct GpsData { pub fix: u8, pub lat: f32, pub lon: f32, pub alt_m: f32, pub sats: u8 }

#[derive(Debug, Clone, Copy, Default)]
pub struct TelemetryInput {
    pub event: u8,
    pub cont_code: u8,
    pub base_alt_m: f32,
    /// fusion before apogee, barometric after
    pub vel_mps: f32,
    pub alt_m: f32,
    pub roll_deg: i32,
    pub off_vert_tenths: i32,
    pub accel_mps2: f32,
    pub max_alt_m: f32,
    pub max_vel_mps: f32,
    pub max_accel_mps2: f32,
    pub max_gps_alt_m: f32,
    pub gps: GpsData,
}

/// What to do with the radio after one build, in order: tune, send, then (if due) sync.
#[derive(Debug, Default)]
pub struct Step<'a> {
    pub hop_channel: Option<u8>,
    pub packet: Option<&'a [u8]>,
    pub sync_due: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TelemetryError { FhssFrequencyOutOfBand }

#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind { Pre, In, Post }

struct Fhss { hail: u8, current: u8, next: u8, next_hop: usize, hop_now: bool }

impl Fhss {
    fn hop(&mut self) -> u8 {
        self.current = self.next;
        loop { // T4: the C++ skips the hail channel only once
            self.next_hop = (self.next_hop + 1) % HOP_SEQUENCE.len();
            if HOP_SEQUENCE[self.next_hop] != self.hail { break; }
        }
        self.next = HOP_SEQUENCE[self.next_hop];
        self.hop_now = false;
        self.current
    }
}

pub struct Telemetry {
    pkt: [u8; 62],
    name: [u8; 20],
    fhss: Option<Fhss>,
    samples: usize,
    packet_num: i16,
    gnd_pkt_num: i16,
    last_kind: Option<Kind>,
}

fn put16(b: &mut [u8], at: usize, v: i16) { b[at..at + 2].copy_from_slice(&v.to_le_bytes()); }
fn put32(b: &mut [u8], at: usize, v: f32) { b[at..at + 4].copy_from_slice(&v.to_le_bytes()); }

impl Telemetry {
    /// beginTelemetry. `tx_freq_mhz` only matters with FHSS (it picks the hail channel).
    pub fn new(callsign: [u8; 6], rocket_name: &str, fhss: bool, tx_freq_mhz: f32) -> Result<Self, TelemetryError> {
        let fhss = if fhss {
            let ch = 5.0 * (tx_freq_mhz - 902.3);
            if !(0.0..130.0).contains(&ch) { return Err(TelemetryError::FhssFrequencyOutOfBand); }
            Some(Fhss { hail: ch as u8, current: 0, next: 0, next_hop: 1, hop_now: true })
        } else { None };
        let mut pkt = [0; 62];
        pkt[..6].copy_from_slice(&callsign);
        let mut name = [0; 20];
        let n = rocket_name.len().min(20);
        name[..n].copy_from_slice(&rocket_name.as_bytes()[..n]);
        Ok(Self { pkt, name, fhss, samples: 0, packet_num: 0, gnd_pkt_num: 0, last_kind: None })
    }

    pub fn hail_channel(&self) -> Option<u8> { self.fhss.as_ref().map(|f| f.hail) }
    /// Last inflight packet number (the SD log's radioPacketNum column).
    pub fn packet_num(&self) -> i16 { self.packet_num }

    /// buildTelmetryPkt: one call per build tick (1 s pad, 50 ms per inflight sample, 10 s landed).
    pub fn build(&mut self, phase: Phase, inp: &TelemetryInput) -> Step<'_> {
        let kind = match phase { Phase::Pad => Kind::Pre, Phase::Landed | Phase::TimedOut => Kind::Post, _ => Kind::In };
        if self.last_kind != Some(kind) { self.samples = 0; } // T9
        self.last_kind = Some(kind);
        let mut step = Step::default();
        let p = &mut self.pkt;
        match kind {
            Kind::Pre => {
                step.hop_channel = self.fhss.as_mut().map(Fhss::hop);
                p[6] = inp.event;
                p[7] = inp.gps.fix;
                p[8] = inp.cont_code;
                p[9..29].copy_from_slice(&self.name);
                put16(p, 29, inp.base_alt_m as i16);
                put16(p, 31, inp.gps.alt_m as i16);
                put32(p, 33, inp.gps.lat);
                put32(p, 37, inp.gps.lon);
                p[41] = inp.gps.sats;
                step.packet = Some(&self.pkt[..42]);
                if self.fhss.is_some() {
                    self.gnd_pkt_num += 1;
                    if self.gnd_pkt_num % 4 == 0 { step.sync_due = true; self.gnd_pkt_num = 0; }
                }
            }
            Kind::In => {
                self.samples += 1;
                let at = 6 + 11 * (self.samples - 1);
                if self.samples == 4 {
                    if let Some(f) = self.fhss.as_mut().filter(|f| f.hop_now) { step.hop_channel = Some(f.hop()); }
                }
                p[at] = inp.event;
                put16(p, at + 1, inp.vel_mps as i16);
                put16(p, at + 3, inp.alt_m as i16);
                put16(p, at + 5, inp.roll_deg.clamp(i16::MIN as i32, i16::MAX as i32) as i16);
                put16(p, at + 7, inp.off_vert_tenths.clamp(i16::MIN as i32, i16::MAX as i32) as i16);
                put16(p, at + 9, (inp.accel_mps2 as f64 * 33.41406087) as i16);
                if self.samples == 4 {
                    self.samples = 0;
                    self.packet_num = self.packet_num.wrapping_add(1);
                    put16(p, 50, self.packet_num);
                    put16(p, 52, inp.gps.alt_m as i16);
                    put32(p, 54, inp.gps.lat);
                    put32(p, 58, inp.gps.lon);
                    step.packet = Some(&self.pkt[..62]);
                    if let Some(f) = self.fhss.as_mut() {
                        if self.packet_num % 3 == 0 { f.hop_now = true; }
                        step.sync_due = self.packet_num % 12 == 0;
                    }
                }
            }
            Kind::Post => {
                step.hop_channel = self.fhss.as_mut().map(Fhss::hop);
                p[6] = inp.event;
                put16(p, 7, inp.max_alt_m as i16);
                put16(p, 9, inp.max_vel_mps as i16);
                put16(p, 11, (inp.max_accel_mps2 as f64 / 0.980665) as i16);
                put16(p, 13, inp.max_gps_alt_m as i16);
                p[15] = inp.gps.fix;
                put16(p, 16, inp.gps.alt_m as i16);
                put32(p, 18, inp.gps.lat);
                put32(p, 22, inp.gps.lon);
                step.packet = Some(&self.pkt[..26]);
                step.sync_due = self.fhss.is_some();
            }
        }
        step
    }

    /// syncPkt: send these 10 bytes on `channel_hz(hail_channel)`. `None` without FHSS.
    pub fn sync_packet(&self) -> Option<[u8; 10]> {
        let f = self.fhss.as_ref()?;
        let mut s = [0; 10];
        s[..6].copy_from_slice(&self.pkt[..6]);
        s[6] = 255;
        s[7] = f.current;
        s[8..10].copy_from_slice(&(f.next_hop as u16).to_le_bytes());
        Some(s)
    }
}
