//! Analog front-end (AFE): the receive-side conditioning that runs *before*
//! sync and demod. Two blocks the plan calls out:
//!
//!   - **Band-pass filter**: reject out-of-band energy (DC rumble, hum, hiss
//!     above the active band) so the matched filter and FFT see mostly signal.
//!     A cascade of biquad sections (high-pass + low-pass) approximates the
//!     usable acoustic band.
//!   - **AGC (automatic gain control)**: the mic level is unknown and varies
//!     with distance/volume, but the equalizer and soft-demap want a roughly
//!     unit-scale signal. The AGC tracks the running RMS and applies a smoothed
//!     gain toward a target level. It's a streaming, allocation-free state
//!     machine so it runs in the real-time DSP thread.
//!
//! Both are `no_std` and operate in place on `f32` buffers.

use crate::math::{cosf, sinf, sqrtf};
use crate::Sample;

/// A single biquad (direct-form-I) section.
#[derive(Clone, Copy, Debug)]
pub struct Biquad {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    x1: f32,
    x2: f32,
    y1: f32,
    y2: f32,
}

impl Biquad {
    /// RBJ cookbook high-pass at `fc` Hz with quality `q`.
    pub fn highpass(fc: f32, q: f32, fs: f32) -> Self {
        let w0 = 2.0 * core::f32::consts::PI * fc / fs;
        let cw = cosf(w0);
        let sw = sinf(w0);
        let alpha = sw / (2.0 * q);
        let b0 = (1.0 + cw) / 2.0;
        let b1 = -(1.0 + cw);
        let b2 = (1.0 + cw) / 2.0;
        let a0 = 1.0 + alpha;
        let a1 = -2.0 * cw;
        let a2 = 1.0 - alpha;
        Self::normalized(b0, b1, b2, a0, a1, a2)
    }

    /// RBJ cookbook low-pass at `fc` Hz with quality `q`.
    pub fn lowpass(fc: f32, q: f32, fs: f32) -> Self {
        let w0 = 2.0 * core::f32::consts::PI * fc / fs;
        let cw = cosf(w0);
        let sw = sinf(w0);
        let alpha = sw / (2.0 * q);
        let b1 = 1.0 - cw;
        let b0 = b1 / 2.0;
        let b2 = b1 / 2.0;
        let a0 = 1.0 + alpha;
        let a1 = -2.0 * cw;
        let a2 = 1.0 - alpha;
        Self::normalized(b0, b1, b2, a0, a1, a2)
    }

    fn normalized(b0: f32, b1: f32, b2: f32, a0: f32, a1: f32, a2: f32) -> Self {
        Self {
            b0: b0 / a0,
            b1: b1 / a0,
            b2: b2 / a0,
            a1: a1 / a0,
            a2: a2 / a0,
            x1: 0.0,
            x2: 0.0,
            y1: 0.0,
            y2: 0.0,
        }
    }

    #[inline]
    pub fn process_one(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.b1 * self.x1 + self.b2 * self.x2
            - self.a1 * self.y1
            - self.a2 * self.y2;
        self.x2 = self.x1;
        self.x1 = x;
        self.y2 = self.y1;
        self.y1 = y;
        y
    }

    /// Reset internal state (call between independent buffers).
    pub fn reset(&mut self) {
        self.x1 = 0.0;
        self.x2 = 0.0;
        self.y1 = 0.0;
        self.y2 = 0.0;
    }
}

/// Band-pass = high-pass then low-pass, applied in place. Stateless across
/// calls (filters are constructed fresh) — for streaming use [`BandPass`].
pub fn band_pass(buf: &mut [Sample], lo_hz: f32, hi_hz: f32, fs: f32) {
    let mut bp = BandPass::new(lo_hz, hi_hz, fs);
    for s in buf.iter_mut() {
        *s = bp.process_one(*s);
    }
}

/// Streaming band-pass with persistent filter state.
#[derive(Clone, Debug)]
pub struct BandPass {
    hp: Biquad,
    lp: Biquad,
}

impl BandPass {
    pub fn new(lo_hz: f32, hi_hz: f32, fs: f32) -> Self {
        Self {
            hp: Biquad::highpass(lo_hz, core::f32::consts::FRAC_1_SQRT_2, fs),
            lp: Biquad::lowpass(hi_hz, core::f32::consts::FRAC_1_SQRT_2, fs),
        }
    }

    #[inline]
    pub fn process_one(&mut self, x: f32) -> f32 {
        self.lp.process_one(self.hp.process_one(x))
    }

    pub fn process(&mut self, buf: &mut [Sample]) {
        for s in buf.iter_mut() {
            *s = self.process_one(*s);
        }
    }

    pub fn reset(&mut self) {
        self.hp.reset();
        self.lp.reset();
    }
}

/// Streaming automatic gain control. Tracks running RMS with a one-pole filter
/// and pushes the output toward `target_rms`. Allocation-free, real-time-safe.
#[derive(Clone, Debug)]
pub struct Agc {
    target_rms: f32,
    /// Smoothing coefficient for the RMS estimate (0..1, closer to 1 = slower).
    alpha: f32,
    /// Current power (mean-square) estimate.
    power: f32,
    /// Max gain to avoid blowing up silence into noise.
    max_gain: f32,
}

impl Agc {
    /// `target_rms` is the desired output RMS (≈0.2 leaves headroom). `alpha`
    /// in (0,1) sets the adaptation speed; `attack_samples` is a convenient way
    /// to pick it.
    pub fn new(target_rms: f32, attack_samples: f32) -> Self {
        let alpha = (-1.0 / attack_samples.max(1.0)).exp_approx();
        Self {
            target_rms,
            alpha,
            power: target_rms * target_rms,
            max_gain: 1000.0,
        }
    }

    #[inline]
    pub fn process_one(&mut self, x: f32) -> f32 {
        self.power = self.alpha * self.power + (1.0 - self.alpha) * x * x;
        let rms = sqrtf(self.power).max(1e-9);
        let gain = (self.target_rms / rms).min(self.max_gain);
        x * gain
    }

    pub fn process(&mut self, buf: &mut [Sample]) {
        for s in buf.iter_mut() {
            *s = self.process_one(*s);
        }
    }
}

/// Tiny `exp` for the AGC coefficient (no_std-safe; std uses the real one).
trait ExpApprox {
    fn exp_approx(self) -> f32;
}
impl ExpApprox for f32 {
    #[cfg(feature = "std")]
    fn exp_approx(self) -> f32 {
        self.exp()
    }
    #[cfg(not(feature = "std"))]
    fn exp_approx(self) -> f32 {
        libm::expf(self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sine(freq: f32, fs: f32, n: usize, amp: f32) -> Vec<f32> {
        (0..n)
            .map(|i| amp * (2.0 * core::f32::consts::PI * freq * i as f32 / fs).sin())
            .collect()
    }

    fn rms(buf: &[f32]) -> f32 {
        sqrtf(buf.iter().map(|x| x * x).sum::<f32>() / buf.len() as f32)
    }

    #[test]
    fn bandpass_passes_inband_rejects_outofband() {
        let fs = 48_000.0;
        let mut inband = sine(3000.0, fs, 4800, 1.0);
        let mut low = sine(60.0, fs, 4800, 1.0); // rumble below band
        let mut high = sine(18_000.0, fs, 4800, 1.0); // hiss above band

        band_pass(&mut inband, 1000.0, 9000.0, fs);
        band_pass(&mut low, 1000.0, 9000.0, fs);
        band_pass(&mut high, 1000.0, 9000.0, fs);

        // Skip filter warm-up transient.
        let inband_rms = rms(&inband[500..]);
        let low_rms = rms(&low[500..]);
        let high_rms = rms(&high[500..]);

        assert!(inband_rms > 0.5, "in-band attenuated: {inband_rms}");
        assert!(low_rms < 0.1, "low not rejected: {low_rms}");
        assert!(high_rms < 0.1, "high not rejected: {high_rms}");
    }

    #[test]
    fn agc_drives_toward_target_rms() {
        let fs = 48_000.0;
        // A quiet signal should be amplified up to the target RMS.
        let mut quiet = sine(2000.0, fs, 48_000, 0.01);
        let mut agc = Agc::new(0.2, 2000.0);
        agc.process(&mut quiet);
        // Measure the tail (after AGC converges).
        let tail_rms = rms(&quiet[40_000..]);
        assert!(
            (tail_rms - 0.2).abs() < 0.05,
            "AGC didn't reach target: {tail_rms}"
        );
    }

    #[test]
    fn agc_attenuates_loud_signal() {
        let fs = 48_000.0;
        let mut loud = sine(2000.0, fs, 48_000, 3.0);
        let mut agc = Agc::new(0.2, 2000.0);
        agc.process(&mut loud);
        let tail_rms = rms(&loud[40_000..]);
        assert!(tail_rms < 0.4, "AGC didn't attenuate loud: {tail_rms}");
    }

    #[test]
    fn bandpass_is_finite_and_stable() {
        let fs = 48_000.0;
        let mut buf = sine(5000.0, fs, 96_000, 1.0);
        band_pass(&mut buf, 1000.0, 9000.0, fs);
        assert!(buf.iter().all(|s| s.is_finite()), "filter went unstable");
    }
}
