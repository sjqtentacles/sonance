//! Motion impairment — a slowly time-varying channel gain and phase.
//!
//! The static `RoomIr` convolution models a *fixed* geometry: speaker, mic, and
//! reflectors all stationary. Real links move — a talker walks, a phone is
//! picked up — so the channel's complex gain drifts over the span of a frame.
//! To first order that drift is:
//!   - a slow **amplitude ramp** (the path loss changes as distance changes), and
//!   - a slow **phase rotation** that *accelerates* with motion (a Doppler-like
//!     carrier drift): the instantaneous phase is `2*pi * (f0*n + 0.5*rate*n^2)`
//!     so the per-sample frequency offset itself ramps across the frame.
//!
//! This is precisely the impairment a *stateless* per-symbol equalizer handles
//! well (it re-estimates every symbol) but that a naive fixed-reference tracker
//! must actively follow — the C-workstream A/B case. Modeled as a real-passband
//! single-sideband operation (via the analytic signal) so it adds no spurious
//! mirror image, matching [`super::apply_cfo`].

use num_complex::Complex32;
use sonance_dsp::sync::analytic_signal;

/// Apply a time-varying gain ramp and an accelerating phase drift to a real
/// passband signal, in place.
///
/// - `gain_start` .. `gain_end`: linear amplitude envelope across the buffer
///   (1.0, 1.0 = no amplitude motion).
/// - `doppler_rate_cps2`: rate of change of the carrier frequency offset, in
///   cycles per sample², so the accumulated phase is quadratic in `n`
///   (`0.0` = no Doppler / constant channel phase).
///
/// Deterministic. With `gain_start == gain_end == 1.0` and
/// `doppler_rate_cps2 == 0.0` this is the identity.
pub fn apply_motion(x: &mut [f32], gain_start: f32, gain_end: f32, doppler_rate_cps2: f32) {
    if x.len() < 2 {
        return;
    }
    let identity = gain_start == 1.0 && gain_end == 1.0 && doppler_rate_cps2 == 0.0;
    if identity {
        return;
    }
    let spec = analytic_signal(x);
    let two_pi = 2.0 * core::f32::consts::PI;
    let n_last = (x.len() - 1) as f32;
    for (i, xi) in x.iter_mut().enumerate() {
        let t = i as f32 / n_last; // 0..1 across the buffer
        let gain = gain_start + (gain_end - gain_start) * t;
        // Accelerating phase: instantaneous freq = doppler_rate * n, so phase =
        // 2*pi * 0.5 * doppler_rate * n^2.
        let n = i as f32;
        let ang = two_pi * 0.5 * doppler_rate_cps2 * n * n;
        let rot = Complex32::new(ang.cos(), ang.sin());
        *xi = (spec[i] * rot).re * gain;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f32::consts::PI;

    fn tone(freq: f32, fs: f32, n: usize) -> Vec<f32> {
        (0..n)
            .map(|i| (2.0 * PI * freq * i as f32 / fs).sin())
            .collect()
    }

    #[test]
    fn identity_when_no_motion() {
        let mut x = tone(1000.0, 48_000.0, 4096);
        let orig = x.clone();
        apply_motion(&mut x, 1.0, 1.0, 0.0);
        assert_eq!(x, orig, "no-motion must be identity");
    }

    #[test]
    fn gain_ramp_tracks_the_envelope() {
        // CAPABILITY PROOF: the output amplitude envelope must follow the
        // commanded gain ramp. Feed a constant-amplitude tone, ramp the gain
        // from 1.0 down to 0.25, and confirm the local RMS at the end is ~1/4
        // of the start (independent of the modem).
        let fs = 48_000.0;
        let mut x = tone(2000.0, fs, 48_000);
        apply_motion(&mut x, 1.0, 0.25, 0.0);

        let rms = |s: &[f32]| (s.iter().map(|v| v * v).sum::<f32>() / s.len() as f32).sqrt();
        let head = rms(&x[..4000]);
        let tail = rms(&x[x.len() - 4000..]);
        let ratio = tail / head;
        // Expected ratio = mean gain over the tail window / mean gain over the
        // head window, using the linear ramp gain(t) = 1 - 0.75*t, t = n/(N-1).
        let n_last = (x.len() - 1) as f32;
        let mean_gain = |a: usize, b: usize| {
            let g = |n: usize| 1.0 - 0.75 * (n as f32 / n_last);
            (g(a) + g(b - 1)) / 2.0
        };
        let expected = mean_gain(x.len() - 4000, x.len()) / mean_gain(0, 4000);
        assert!(
            (ratio - expected).abs() < 0.03,
            "gain ramp not tracked: tail/head = {ratio} (want ~{expected})"
        );
    }

    #[test]
    fn doppler_actually_drifts_the_phase() {
        // CAPABILITY PROOF: a nonzero Doppler rate must rotate the signal
        // progressively more toward the end of the buffer than at the start.
        // Compare against the original tone via the analytic-signal phase: the
        // accumulated phase error must grow with n (quadratically), so the late
        // phase deviation is much larger than the early one.
        let fs = 48_000.0;
        let orig = tone(2000.0, fs, 16_384);
        let mut x = orig.clone();
        let rate = 1e-8; // cycles/sample^2
        apply_motion(&mut x, 1.0, 1.0, rate);

        let a_orig = analytic_signal(&orig);
        let a_x = analytic_signal(&x);
        // Phase difference between moved and original at a point n.
        let phase_dev = |n: usize| {
            let d = a_x[n] * a_orig[n].conj();
            d.im.atan2(d.re).abs()
        };
        // Average |phase dev| over an early window vs a late window.
        let win = 1000;
        let early: f32 = (2000..2000 + win).map(phase_dev).sum::<f32>() / win as f32;
        let late: f32 = (15000..15000 + win).map(phase_dev).sum::<f32>() / win as f32;
        assert!(
            late > early + 0.2,
            "Doppler phase did not accelerate: early {early} vs late {late}"
        );
    }
}
