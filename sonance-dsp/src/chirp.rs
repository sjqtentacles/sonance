//! Linear chirp generation and matched-filter detection.
//!
//! A linear (swept-frequency) chirp is the sonance preamble. Its near-ideal
//! autocorrelation gives a sharp timing spike that survives reverb and noise —
//! validated in Spike 0 down to -5 dB SNR over a reverberant room IR with
//! 0-sample timing error, and over a real laptop speaker/mic air path.
//!
//! This module is `no_std`: it uses `libm` for transcendental functions and
//! takes caller-provided output buffers on the hot path where possible.

#[cfg(not(feature = "std"))]
use alloc::vec::Vec;

use core::f32::consts::PI;

#[cfg(feature = "std")]
#[inline]
fn sinf(x: f32) -> f32 {
    x.sin()
}
#[cfg(feature = "std")]
#[inline]
fn cosf(x: f32) -> f32 {
    x.cos()
}
#[cfg(not(feature = "std"))]
#[inline]
fn sinf(x: f32) -> f32 {
    libm::sinf(x)
}
#[cfg(not(feature = "std"))]
#[inline]
fn cosf(x: f32) -> f32 {
    libm::cosf(x)
}

#[cfg(feature = "std")]
#[inline]
fn roundf(x: f32) -> f32 {
    x.round()
}
#[cfg(not(feature = "std"))]
#[inline]
fn roundf(x: f32) -> f32 {
    libm::roundf(x)
}

/// Parameters describing a linear chirp preamble.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Chirp {
    /// Start frequency (Hz).
    pub f0: f32,
    /// End frequency (Hz).
    pub f1: f32,
    /// Duration (seconds).
    pub dur_s: f32,
    /// Sample rate (Hz).
    pub sample_rate: f32,
}

impl Chirp {
    pub const fn new(f0: f32, f1: f32, dur_s: f32, sample_rate: f32) -> Self {
        Self {
            f0,
            f1,
            dur_s,
            sample_rate,
        }
    }

    /// Number of samples the chirp occupies.
    pub fn len(&self) -> usize {
        roundf(self.dur_s * self.sample_rate) as usize
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Render the chirp into `out` (cleared and resized to `len()`).
    ///
    /// A Hann taper is applied to limit spectral splatter at the edges, which
    /// keeps the preamble inside its intended band and improves matched-filter
    /// sidelobes.
    pub fn render(&self, out: &mut Vec<Sample>) {
        let n = self.len();
        out.clear();
        out.reserve(n);
        let k = (self.f1 - self.f0) / self.dur_s; // sweep rate (Hz/s)
        let denom = (n.max(2) - 1) as f32;
        for i in 0..n {
            let t = i as f32 / self.sample_rate;
            let phase = 2.0 * PI * (self.f0 * t + 0.5 * k * t * t);
            let w = 0.5 - 0.5 * cosf(2.0 * PI * i as f32 / denom);
            out.push(sinf(phase) * w);
        }
    }

    /// Convenience: allocate and render.
    pub fn to_vec(&self) -> Vec<Sample> {
        let mut v = Vec::new();
        self.render(&mut v);
        v
    }
}

use crate::Sample;

/// Result of a matched-filter scan.
#[derive(Clone, Copy, Debug)]
pub struct Detection {
    /// Lag (sample offset into the searched signal) of the best correlation.
    pub lag: usize,
    /// Peak normalized-correlation metric in [-1, 1].
    pub peak: f32,
    /// Mean metric across all lags (the "floor" the peak must beat).
    pub mean: f32,
}

impl Detection {
    /// Whether this looks like a genuine detection: peak above an absolute
    /// threshold and well above the local mean.
    pub fn is_detected(&self, abs_threshold: f32, ratio: f32) -> bool {
        self.peak > abs_threshold && self.peak > self.mean * ratio
    }
}

/// Normalized matched filter: slide `template` across `rx` and find the lag of
/// maximum normalized cross-correlation. O(rx.len * template.len); used for
/// preamble acquisition where the search region is bounded. M2 will add an
/// FFT-based fast path for live decoding.
pub fn matched_filter(rx: &[Sample], template: &[Sample]) -> Detection {
    let m = template.len();
    if m == 0 || rx.len() < m {
        return Detection {
            lag: 0,
            peak: 0.0,
            mean: 0.0,
        };
    }
    let t_energy: f32 = template.iter().map(|v| v * v).sum();
    let t_norm = sqrtf(t_energy).max(1e-12);

    let mut best_lag = 0usize;
    let mut best = f32::MIN;
    let mut sum = 0.0f64;
    let mut count = 0u64;

    for lag in 0..=(rx.len() - m) {
        let window = &rx[lag..lag + m];
        let mut dot = 0.0f32;
        let mut w_energy = 0.0f32;
        for i in 0..m {
            dot += window[i] * template[i];
            w_energy += window[i] * window[i];
        }
        let metric = dot / (t_norm * sqrtf(w_energy).max(1e-12));
        sum += metric as f64;
        count += 1;
        if metric > best {
            best = metric;
            best_lag = lag;
        }
    }
    Detection {
        lag: best_lag,
        peak: best,
        mean: (sum / count as f64) as f32,
    }
}

#[cfg(feature = "std")]
#[inline]
fn sqrtf(x: f32) -> f32 {
    x.sqrt()
}
#[cfg(not(feature = "std"))]
#[inline]
fn sqrtf(x: f32) -> f32 {
    libm::sqrtf(x)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chirp_len_matches_duration() {
        let c = Chirp::new(1000.0, 8000.0, 0.040, 48_000.0);
        assert_eq!(c.len(), 1920);
        assert_eq!(c.to_vec().len(), 1920);
    }

    #[test]
    fn chirp_is_tapered_at_edges() {
        // Hann taper => endpoints near zero.
        let c = Chirp::new(1000.0, 8000.0, 0.040, 48_000.0);
        let v = c.to_vec();
        assert!(v[0].abs() < 1e-3, "start not tapered: {}", v[0]);
        assert!(
            v[v.len() - 1].abs() < 1e-3,
            "end not tapered: {}",
            v[v.len() - 1]
        );
    }

    #[test]
    fn autocorrelation_peaks_at_zero_lag() {
        // The matched filter against itself must peak exactly at lag 0 with
        // metric ~1.0 — this is the property that gives clean timing.
        let c = Chirp::new(1000.0, 8000.0, 0.040, 48_000.0);
        let tmpl = c.to_vec();
        // Embed template in a longer zero-padded buffer at a known offset.
        let offset = 777;
        let mut rx = vec![0.0f32; offset];
        rx.extend_from_slice(&tmpl);
        rx.extend(core::iter::repeat_n(0.0, 500));
        let d = matched_filter(&rx, &tmpl);
        assert_eq!(d.lag, offset, "timing off");
        assert!(d.peak > 0.999, "self-correlation peak too low: {}", d.peak);
        assert!(d.is_detected(0.2, 3.0));
    }

    #[test]
    fn no_detection_in_pure_noise_baseline() {
        // Against unrelated content the peak should be modest. (Deterministic
        // pseudo-noise so the test is reproducible.)
        let c = Chirp::new(1000.0, 8000.0, 0.040, 48_000.0);
        let tmpl = c.to_vec();
        let mut x = 12345u64;
        let rx: Vec<f32> = (0..6000)
            .map(|_| {
                x = x.wrapping_mul(6364136223846793005).wrapping_add(1);
                ((x >> 33) as f32 / u32::MAX as f32) * 2.0 - 1.0
            })
            .collect();
        let d = matched_filter(&rx, &tmpl);
        // A random buffer can have a non-trivial best lag, but it should not
        // look like a strong, clean detection.
        assert!(d.peak < 0.5, "spurious strong peak in noise: {}", d.peak);
    }
}
