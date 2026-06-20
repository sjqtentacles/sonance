//! Frame synchronization: chirp preamble acquisition + Schmidl-Cox CFO.
//!
//! Sync is the make-or-break of data-over-sound (Spike 0 proved chirp matched
//! filtering works to -5 dB SNR over reverb). The pipeline:
//!   1. **Chirp matched filter** ([`crate::chirp`]) finds the coarse frame start
//!      — robust to reverb and noise.
//!   2. **Schmidl-Cox** estimates the fractional carrier frequency offset (CFO)
//!      from a training symbol made of two identical halves: the phase of the
//!      autocorrelation between the halves is proportional to the CFO.
//!
//! Residual CFO/SFO *tracking* across the payload (via pilots) is M2; this
//! module establishes the one-shot acquisition M1 needs.

#[cfg(not(feature = "std"))]
use alloc::{vec, vec::Vec};

use core::f32::consts::PI;
use num_complex::Complex32;

use crate::fft::Fft;
use crate::math::{atan2f, cosf, sinf};
use crate::Sample;

/// Generate a Schmidl-Cox training symbol: a length-`n` real signal whose first
/// and second halves are identical. Built by placing a pseudo-random BPSK
/// sequence on the *even* subcarriers only (which produces two identical
/// time-domain halves), via a tiny inverse DFT. `n` must be even.
pub fn schmidl_cox_preamble(n: usize, band_lo: usize, band_hi: usize) -> Vec<Sample> {
    assert!(n % 2 == 0);
    let mut spectrum = vec![Complex32::new(0.0, 0.0); n];
    // Only even bins => repetition of period n/2 in time.
    let mut k = band_lo + (band_lo & 1); // first even bin >= band_lo
    while k <= band_hi && k < n / 2 {
        let h = (k as u32).wrapping_mul(2654435761) ^ 0x1234_5678;
        let s = if (h >> 20) & 1 == 0 { 1.0 } else { -1.0 };
        let v = Complex32::new(s, 0.0);
        spectrum[k] = v;
        spectrum[n - k] = v.conj();
        k += 2;
    }
    // Inverse DFT (direct; preamble is generated once, not on the hot path).
    let mut out = vec![0.0f32; n];
    for (t, o) in out.iter_mut().enumerate() {
        let mut acc = Complex32::new(0.0, 0.0);
        for (f, &sp) in spectrum.iter().enumerate() {
            if sp == Complex32::new(0.0, 0.0) {
                continue;
            }
            let ang = 2.0 * PI * (f as f32) * (t as f32) / n as f32;
            acc += sp * Complex32::new(cosf(ang), sinf(ang));
        }
        *o = acc.re / n as f32;
    }
    // Normalize to unit peak for predictable transmit level.
    let peak = out.iter().fold(0.0f32, |m, &v| m.max(v.abs())).max(1e-9);
    for v in out.iter_mut() {
        *v /= peak;
    }
    out
}

/// Schmidl-Cox metric + CFO estimate at a hypothesized symbol start.
///
/// Given a window starting at `start` of a two-identical-halves training
/// symbol of length `n`, computes:
///   - `P = sum conj(r[start+m]) * r[start+m+n/2]` (autocorrelation of halves),
///   - `R = sum |r[start+m+n/2]|^2` (energy),
///   - timing metric `M = |P|^2 / R^2` in [0,1] (≈1 at the right start),
///   - fractional CFO (in cycles/sample) from `angle(P) / (pi * n)`.
pub struct ScResult {
    pub metric: f32,
    pub cfo_cycles_per_sample: f32,
}

pub fn schmidl_cox_estimate(rx: &[Sample], start: usize, n: usize) -> ScResult {
    let half = n / 2;
    if start + n > rx.len() {
        return ScResult {
            metric: 0.0,
            cfo_cycles_per_sample: 0.0,
        };
    }
    // Form the analytic (complex) signal of the training window so the CFO —
    // which lives in the *phase* between the two identical halves — is visible.
    // A real-only autocorrelation has zero imaginary part and reports CFO≈0, so
    // the coarse correction was effectively dead; the Hilbert transform fixes it.
    let analytic = analytic_signal(&rx[start..start + n]);
    let mut p = Complex32::new(0.0, 0.0);
    let mut r = 0.0f32;
    for m in 0..half {
        let a = analytic[m];
        let b = analytic[m + half];
        p += a.conj() * b;
        r += b.norm_sqr();
    }
    let metric = if r > 1e-12 {
        p.norm_sqr() / (r * r)
    } else {
        0.0
    };
    // CFO: angle(P) is the phase accumulated over n/2 samples between the two
    // identical halves. With the analytic signal, a positive CFO advances that
    // phase, so angle(P)/(pi*n) recovers the offset (cycles/sample) directly,
    // matching the sense `correct_cfo` removes.
    let angle = atan2f(p.im, p.re);
    let cfo = angle / (PI * n as f32);
    ScResult {
        metric,
        cfo_cycles_per_sample: cfo,
    }
}

/// Compute the analytic signal (real + j·Hilbert transform) of a real window
/// via FFT: zero the negative frequencies and double the positive ones. The
/// real part of the result equals the input; the imaginary part is its Hilbert
/// transform. Used by both the CFO estimator/corrector here and the channel
/// simulator's single-sideband CFO model (`sonance-sim`), so it lives here as
/// the one shared implementation.
///
/// The input is zero-padded up to the next power of two for the FFT and the
/// result truncated back to `x.len()`, so any length is accepted (the padding
/// adds negligible leakage at the tail for the long signals this is used on).
pub fn analytic_signal(x: &[Sample]) -> Vec<Complex32> {
    let n = x.len();
    let nfft = n.next_power_of_two();
    let fft = Fft::new(nfft);
    let mut spec: Vec<Complex32> = Vec::with_capacity(nfft);
    spec.extend(x.iter().map(|&s| Complex32::new(s, 0.0)));
    spec.resize(nfft, Complex32::new(0.0, 0.0));
    fft.forward(&mut spec);
    let half = nfft / 2;
    for (k, s) in spec.iter_mut().enumerate() {
        if k == 0 || k == half {
            // unchanged
        } else if k < half {
            *s *= 2.0;
        } else {
            *s = Complex32::new(0.0, 0.0);
        }
    }
    fft.inverse(&mut spec);
    spec.truncate(n);
    spec
}

/// Apply a carrier frequency offset correction of `-cfo` cycles/sample to a
/// real signal in place, returning a complex baseband-corrected copy is
/// overkill for M1; instead we de-rotate by mixing. For real-valued passband
/// OFDM the correction is applied per-subcarrier in M2. This helper exists so
/// tests can verify the CFO estimate's sign/magnitude.
pub fn apply_cfo(signal: &mut [Sample], cfo_cycles_per_sample: f32) {
    for (i, s) in signal.iter_mut().enumerate() {
        let ang = 2.0 * PI * cfo_cycles_per_sample * i as f32;
        *s *= cosf(ang);
    }
}

/// Correct a carrier frequency offset of `cfo_cycles_per_sample` on a real
/// passband signal by rotating its analytic signal by `-cfo` and taking the
/// real part — the inverse of a true single-sideband frequency shift. Unlike
/// [`apply_cfo`] (a lossy real `cos` mixer kept for sign/magnitude tests), this
/// actually removes the offset, which is what the decoder needs after the
/// Schmidl-Cox estimate.
pub fn correct_cfo(signal: &mut [Sample], cfo_cycles_per_sample: f32) {
    if cfo_cycles_per_sample == 0.0 || signal.len() < 2 {
        return;
    }
    let analytic = analytic_signal(signal);
    for (i, s) in signal.iter_mut().enumerate() {
        let ang = -2.0 * PI * cfo_cycles_per_sample * i as f32;
        let rot = Complex32::new(cosf(ang), sinf(ang));
        *s = (analytic[i] * rot).re;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn analytic_signal_real_part_is_input_and_is_analytic() {
        // Contract pinned so both the dsp CFO path and the sim's SSB CFO model
        // can rely on it: Re(analytic(x)) == x, and the analytic signal has no
        // negative-frequency content (its spectrum's upper half is ~0).
        let n = 512;
        let x: Vec<Sample> = (0..n)
            .map(|i| (2.0 * PI * 5.0 * i as f32 / n as f32).sin() + 0.3)
            .collect();
        let a = analytic_signal(&x);
        assert_eq!(a.len(), n);
        let mut max_re_err = 0.0f32;
        for (i, &ai) in a.iter().enumerate() {
            max_re_err = max_re_err.max((ai.re - x[i]).abs());
        }
        assert!(max_re_err < 1e-3, "Re(analytic) != input: {max_re_err}");

        // Negative-frequency energy should be negligible vs positive.
        let fft = Fft::new(n);
        let mut spec = a.clone();
        fft.forward(&mut spec);
        let half = n / 2;
        let pos: f32 = spec[1..half].iter().map(|s| s.norm_sqr()).sum();
        let neg: f32 = spec[half + 1..].iter().map(|s| s.norm_sqr()).sum();
        assert!(
            neg < pos * 1e-3,
            "analytic signal has negative freqs: pos {pos} neg {neg}"
        );
    }

    #[test]
    fn preamble_has_two_identical_halves() {
        let n = 512;
        let p = schmidl_cox_preamble(n, 20, 200);
        let half = n / 2;
        let mut max_diff = 0.0f32;
        for i in 0..half {
            max_diff = max_diff.max((p[i] - p[i + half]).abs());
        }
        assert!(max_diff < 1e-3, "halves differ by {max_diff}");
    }

    #[test]
    fn schmidl_cox_metric_high_on_plateau_low_far_away() {
        // The Schmidl-Cox metric famously has a *plateau* (it stays ~1 across
        // the cyclic-prefix region), so sharp timing comes from the chirp
        // matched filter, not from S&C. Here we verify the metric is high on
        // the symbol and falls off once the window slides well off the symbol.
        let n = 512;
        let p = schmidl_cox_preamble(n, 20, 200);
        let offset = 333;
        let mut rx = vec![0.0f32; offset];
        rx.extend_from_slice(&p);
        rx.extend(core::iter::repeat_n(0.0, 600));

        let at_start = schmidl_cox_estimate(&rx, offset, n).metric;
        // Far away (window mostly over silence/non-repeating content).
        let far = schmidl_cox_estimate(&rx, offset + n, n).metric;

        assert!(at_start > 0.9, "metric on symbol too low: {at_start}");
        assert!(far < 0.3, "metric should collapse off-symbol: {far}");
    }

    #[test]
    fn schmidl_cox_estimates_cfo() {
        // Impose a known small CFO and confirm the estimate recovers it
        // (sign + rough magnitude). We model CFO as a phase ramp on the analytic
        // signal; for the real-valued repetition test we use a complex synthesis.
        let n = 512;
        let half = n / 2;
        let cfo_true = 0.002f32; // cycles/sample

        // Build a complex two-halves signal with CFO, then test the complex form
        // directly via a local estimator mirroring schmidl_cox_estimate.
        let base: Vec<f32> = schmidl_cox_preamble(n, 20, 200);
        let withc: Vec<Complex32> = base
            .iter()
            .enumerate()
            .map(|(i, &s)| {
                let ang = 2.0 * PI * cfo_true * i as f32;
                Complex32::new(s, 0.0) * Complex32::new(ang.cos(), ang.sin())
            })
            .collect();

        let mut p = Complex32::new(0.0, 0.0);
        for m in 0..half {
            p += withc[m].conj() * withc[m + half];
        }
        let angle = atan2f(p.im, p.re);
        let cfo_est = -angle / (PI * n as f32);
        assert!(
            (cfo_est - cfo_true).abs() < 2e-4,
            "cfo est {cfo_est} vs true {cfo_true}"
        );
    }

    #[test]
    fn analytic_estimate_recovers_real_signal_cfo() {
        // The real fix: `schmidl_cox_estimate` must recover a CFO imposed on a
        // *real passband* training symbol (not a synthetic complex one). The
        // old real-only autocorrelation reported ~0 here. We impose the offset
        // with a true single-sideband shift (analytic rotate, take real part).
        let n = 1024;
        let preamble = schmidl_cox_preamble(n, 20, 200);
        let cfo_true = 0.0005f32;

        // SSB-shift the real preamble by cfo_true.
        let analytic = analytic_signal(&preamble);
        let shifted: Vec<Sample> = analytic
            .iter()
            .enumerate()
            .map(|(i, &a)| {
                let ang = 2.0 * PI * cfo_true * i as f32;
                (a * Complex32::new(ang.cos(), ang.sin())).re
            })
            .collect();

        let est = schmidl_cox_estimate(&shifted, 0, n);
        assert!(est.metric > 0.8, "metric collapsed: {}", est.metric);
        assert!(
            (est.cfo_cycles_per_sample - cfo_true).abs() < 2e-4,
            "analytic S&C cfo est {} vs true {cfo_true}",
            est.cfo_cycles_per_sample
        );
    }

    #[test]
    fn correct_cfo_undoes_an_imposed_offset() {
        // `correct_cfo(x, c)` must remove a CFO of +c imposed by an SSB shift,
        // restoring the original real signal to within reconstruction noise.
        let n = 1024;
        let base = schmidl_cox_preamble(n, 20, 200);
        let cfo = 0.0005f32;

        let analytic = analytic_signal(&base);
        let mut shifted: Vec<Sample> = analytic
            .iter()
            .enumerate()
            .map(|(i, &a)| {
                let ang = 2.0 * PI * cfo * i as f32;
                (a * Complex32::new(ang.cos(), ang.sin())).re
            })
            .collect();

        correct_cfo(&mut shifted, cfo);
        // Compare interior samples (Hilbert edges are least accurate).
        let mut max_err = 0.0f32;
        for i in 64..n - 64 {
            max_err = max_err.max((shifted[i] - base[i]).abs());
        }
        assert!(max_err < 0.05, "correct_cfo left residual {max_err}");
    }
}
