//! Barometric altitude processing: `processBaroSamp()` (HPR_Rocket_Flight_PC_V4_7_2.ino:1662-1738).
//!
//! Each new barometer reading updates the pad baseline (on the ground only), the
//! altitude above the pad, a 10-sample smoothed altitude, the barometric velocity and
//! the touchdown counter.

/// Rolling-average helper shared with the high-G filter.
/// Replaces the oldest sample at `index`, returns `(sum / count, new_sum, next_index)`.
pub(crate) fn update_average<const N: usize>(
    buffer: &mut [f32; N],
    sum: f32,
    index: usize,
    sample: f32,
    sample_count: usize,
) -> (f32, f32, usize) {
    let new_sum = sum - buffer[index] + sample;
    buffer[index] = sample;
    let next_index = (index + 1) % N;
    (new_sum / sample_count as f32, new_sum, next_index)
}

#[derive(Debug, Clone, Copy)]
struct AltitudeHistory<const N: usize> {
    buffer: [f32; N],
    sum: f32,
    index: usize,
}

impl<const N: usize> AltitudeHistory<N> {
    fn new() -> Self {
        assert!(N > 0);
        Self { buffer: [0.0; N], sum: 0.0, index: 0 }
    }

    fn update(&mut self, sample: f32) -> f32 {
        let average;
        (average, self.sum, self.index) = update_average(&mut self.buffer, self.sum, self.index, sample, N);
        average
    }
}

/// `altAvgBuff` / `baroTimeBuff`: smoothed altitudes and their timestamps.
#[derive(Debug, Clone, Copy)]
struct VelocityHistory<const N: usize> {
    altitudes: [f32; N],
    timestamps_us: [u32; N],
    index: usize,
}

impl<const N: usize> VelocityHistory<N> {
    fn new() -> Self {
        assert!(N > 10);
        Self { altitudes: [0.0; N], timestamps_us: [0; N], index: 0 }
    }

    /// Velocity from the sample 10 back (before apogee) or the oldest sample (after apogee),
    /// then store this sample.
    fn update(&mut self, smooth_alt: f32, time_us: u32, apogee: bool) -> f32 {
        let from = if apogee { self.index } else { (N + self.index - 10) % N };
        let elapsed_s = time_us.wrapping_sub(self.timestamps_us[from]) as f32 * 1e-6;
        let vel = (smooth_alt - self.altitudes[from]) / elapsed_s;
        self.altitudes[self.index] = smooth_alt;
        self.timestamps_us[self.index] = time_us;
        self.index = (self.index + 1) % N;
        vel
    }
}

/// Flight state that `processBaroSamp()` reads from `events`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct BaroFlags {
    /// `events.preLiftoff || events.touchdown || events.timeOut`: keep updating the pad baseline
    pub on_ground: bool,
    /// `events.apogee`
    pub apogee: bool,
    /// `events.mainDeploy`
    pub main_deployed: bool,
}

#[derive(Debug, Clone, Copy)]
pub struct BarometerState {
    /// pad altitude above sea level (m), averaged over 30 samples
    pub base_alt: f32,
    /// altitude above the pad (m)
    pub alt: f32,
    /// 10-sample average of `alt`
    pub smooth_alt: f32,
    /// barometric vertical velocity (m/s)
    pub vel: f32,
    pub max_vel: f32,
    pub max_alt: f32,
    /// consecutive samples under main with |vel| < 1 m/s (`baroTouchdown`, wraps like the C++ uint8_t)
    pub touchdown_count: u8,
    baseline_history: AltitudeHistory<30>,
    altitude_history: AltitudeHistory<10>,
    velocity_history: VelocityHistory<30>,
}

impl Default for BarometerState {
    fn default() -> Self {
        Self::new()
    }
}

impl BarometerState {
    pub fn new() -> Self {
        Self {
            base_alt: 10.0, // declarations.h:543
            alt: 0.0,
            smooth_alt: 0.0,
            vel: 0.0,
            max_vel: 0.0,
            max_alt: 0.0,
            touchdown_count: 0,
            baseline_history: AltitudeHistory::new(),
            altitude_history: AltitudeHistory::new(),
            velocity_history: VelocityHistory::new(),
        }
    }

    /// One new barometer reading. `raw_altitude_m` is altitude above sea level from pressure,
    /// `time_us` is the loop clock (`baro.timeLastSamp`).
    pub fn process_sample(&mut self, raw_altitude_m: f32, time_us: u32, flags: BaroFlags) {
        if flags.on_ground {
            self.base_alt = self.baseline_history.update(raw_altitude_m);
        }

        self.alt = raw_altitude_m - self.base_alt;
        if self.alt > self.max_alt && !flags.apogee {
            self.max_alt = self.alt;
        }
        self.smooth_alt = self.altitude_history.update(self.alt);

        self.vel = self.velocity_history.update(self.smooth_alt, time_us, flags.apogee);
        if self.vel > self.max_vel {
            self.max_vel = self.vel;
        }

        if flags.main_deployed && libm::fabsf(self.vel) < 1.0 {
            self.touchdown_count = self.touchdown_count.wrapping_add(1);
        } else {
            self.touchdown_count = 0;
        }
    }
}

/// Pressure (hPa / mbar) to altitude above sea level (m), Device_Drivers.ino:2065.
pub fn pressure_to_altitude(pressure_hpa: f32, sea_level_hpa: f32) -> f32 {
    (44330.0 * (1.0 - libm::pow((pressure_hpa / sea_level_hpa) as f64, 0.1903))) as f32
}

#[cfg(test)]
mod tests {
    use super::*;

    const GROUND: BaroFlags = BaroFlags { on_ground: true, apogee: false, main_deployed: false };
    const FLYING: BaroFlags = BaroFlags { on_ground: false, apogee: false, main_deployed: false };

    #[test]
    fn baseline_averages_30_samples_on_the_ground() {
        let mut b = BarometerState::new();
        for i in 0..30 {
            b.process_sample(100.0, 10_000_000 + i * 10_000, GROUND);
        }
        assert!((b.base_alt - 100.0).abs() < 1e-3);
        assert!(b.alt.abs() < 1e-3);
    }

    #[test]
    fn baseline_freezes_in_flight() {
        let mut b = BarometerState::new();
        for i in 0..30 {
            b.process_sample(100.0, 10_000_000 + i * 10_000, GROUND);
        }
        b.process_sample(150.0, 10_400_000, FLYING);
        assert!((b.base_alt - 100.0).abs() < 1e-3);
        assert!((b.alt - 50.0).abs() < 1e-3);
    }

    #[test]
    fn max_alt_includes_pad_samples_while_baseline_fills() {
        // Same as the C++ (maxAlt is never reset): the first pad sample, before the 30-sample
        // baseline fills, reads as ~29/30 of the pad elevation. See ISSUES.md.
        let mut b = BarometerState::new();
        b.process_sample(600.0, 10_000_000, GROUND);
        assert!((b.max_alt - 580.0).abs() < 1e-3, "max_alt {}", b.max_alt);
    }

    #[test]
    fn velocity_uses_sample_ten_back_before_apogee() {
        let mut b = BarometerState::new();
        // steady climb of 1 m per 10 ms sample = 100 m/s, after the smoothing buffer fills
        let mut t = 10_000_000u32;
        for _ in 0..30 {
            b.process_sample(0.0, t, GROUND);
            t += 10_000;
        }
        for i in 1..=40 {
            b.process_sample(i as f32, t, FLYING);
            t += 10_000;
        }
        assert!((b.vel - 100.0).abs() < 0.5, "vel {}", b.vel);
        assert!(b.max_vel >= b.vel);
    }

    #[test]
    fn max_alt_frozen_after_apogee() {
        let mut b = BarometerState::new();
        b.process_sample(0.0, 10_000_000, GROUND);
        b.process_sample(500.0, 10_010_000, FLYING);
        let apogee = BaroFlags { apogee: true, ..FLYING };
        b.process_sample(600.0, 10_020_000, apogee);
        // one ground sample of 0 m averaged over 30 slots: base_alt = 0
        assert_eq!(b.base_alt, 0.0);
        assert_eq!(b.max_alt, 500.0);
        assert_eq!(b.alt, 600.0);
    }

    #[test]
    fn touchdown_counts_only_under_main_and_resets() {
        let mut b = BarometerState::new();
        let mut t = 10_000_000u32;
        for _ in 0..30 {
            b.process_sample(0.0, t, GROUND);
            t += 10_000;
        }
        let main = BaroFlags { apogee: true, main_deployed: true, ..FLYING };
        // stationary: |vel| < 1
        for n in 1..=5u8 {
            b.process_sample(0.0, t, main);
            t += 10_000;
            assert_eq!(b.touchdown_count, n);
        }
        // a big jump makes |vel| > 1 and resets the count
        b.process_sample(50.0, t, main);
        assert_eq!(b.touchdown_count, 0);
        // without main deployed it never counts
        let mut b2 = BarometerState::new();
        b2.process_sample(0.0, 10_000_000, FLYING);
        b2.process_sample(0.0, 10_010_000, FLYING);
        assert_eq!(b2.touchdown_count, 0);
    }

    #[test]
    fn pressure_altitude_matches_standard_atmosphere() {
        assert!(pressure_to_altitude(1013.25, 1013.25).abs() < 1e-3);
        // ~1000 ft at 977.17 hPa
        assert!((pressure_to_altitude(977.17, 1013.25) - 304.8).abs() < 2.0);
    }
}
