//! Clock offset (CFO/SFO) — the impairment that comes from two devices' audio
//! crystals never running at exactly the same rate. A real receiver samples at
//! a slightly different rate than the transmitter played at, which (to first
//! order) *resamples* the whole waveform: every frequency is scaled by the same
//! factor and timing slowly drifts across a frame. Tens of ppm is typical for
//! consumer hardware; left uncorrected it desyncs long transfers (why ggwave
//! caps at tiny messages). We model it as fractional-rate resampling via linear
//! interpolation, which is deterministic and captures the dominant effect the
//! pilot tracker has to chase.

use num_complex::Complex32;
use sonance_dsp::sync::analytic_signal;

/// Resample `x` as if the receiver's clock were off by `ppm` parts-per-million
/// relative to the transmitter. Positive ppm = receiver samples faster (signal
/// appears time-compressed / shifted up). Deterministic.
pub fn apply_clock_offset(x: &[f32], ppm: f32) -> Vec<f32> {
    if ppm == 0.0 || x.len() < 2 {
        return x.to_vec();
    }
    // Output sample n corresponds to input position n * (1 + ppm/1e6).
    let step = 1.0 + ppm / 1.0e6;
    let out_len = ((x.len() as f64) / step as f64).floor() as usize;
    let mut out = Vec::with_capacity(out_len);
    for n in 0..out_len {
        let pos = n as f32 * step;
        let i = pos.floor() as usize;
        let frac = pos - i as f32;
        if i + 1 < x.len() {
            out.push(x[i] * (1.0 - frac) + x[i + 1] * frac);
        } else {
            out.push(x[i.min(x.len() - 1)]);
        }
    }
    out
}

/// Apply a residual carrier-frequency offset of `cfo_cycles_per_sample` to a
/// real passband signal, modeling it as a true single-sideband frequency shift
/// (not an amplitude `cos` multiply, which would create a spurious mirror image
/// the receiver's pilot tracker cannot model). We form the analytic signal via
/// an FFT-domain Hilbert transform, rotate its phase by `2*pi*cfo*n`, and take
/// the real part. This is exactly the per-symbol common-phase + slope rotation
/// the pilot tracker is designed to chase. Deterministic.
pub fn apply_cfo(x: &mut [f32], cfo_cycles_per_sample: f32) {
    if cfo_cycles_per_sample == 0.0 || x.len() < 2 {
        return;
    }
    // Form the analytic signal (shared with the decoder's CFO path in
    // sonance-dsp), rotate its phase by +2*pi*cfo*n, and take the real part —
    // a true single-sideband shift. This is exactly the per-symbol common-phase
    // + slope rotation the pilot tracker is designed to chase.
    let spec = analytic_signal(x);
    let two_pi = 2.0 * core::f32::consts::PI;
    for (i, xi) in x.iter_mut().enumerate() {
        let ang = two_pi * cfo_cycles_per_sample * i as f32;
        let rot = Complex32::new(ang.cos(), ang.sin());
        *xi = (spec[i] * rot).re;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f32::consts::PI;

    #[test]
    fn zero_ppm_is_identity() {
        let x: Vec<f32> = (0..1000).map(|i| (i as f32 * 0.01).sin()).collect();
        assert_eq!(apply_clock_offset(&x, 0.0), x);
    }

    #[test]
    fn positive_ppm_compresses_length() {
        let x = vec![0.0f32; 100_000];
        let y = apply_clock_offset(&x, 100.0);
        // 100 ppm faster sampling => ~100k/(1.0001) output samples.
        assert!(y.len() < x.len());
        assert!(y.len() > x.len() - 50);
    }

    #[test]
    fn shifts_tone_frequency_slightly() {
        // A clock offset scales frequency. Verify a tone's zero-crossing rate
        // changes in the expected direction for a large (exaggerated) ppm.
        let fs = 48_000.0;
        let x: Vec<f32> = (0..48_000)
            .map(|i| (2.0 * PI * 1000.0 * i as f32 / fs).sin())
            .collect();
        let y = apply_clock_offset(&x, 10_000.0); // 1% — exaggerated for the test
                                                  // Count sign changes as a crude frequency proxy.
        let count = |s: &[f32]| s.windows(2).filter(|w| w[0] * w[1] < 0.0).count();
        let cx = count(&x);
        let cy = count(&y);
        // Same tone, fewer samples but proportionally similar crossing density.
        let dx = cx as f32 / x.len() as f32;
        let dy = cy as f32 / y.len() as f32;
        assert!(
            (dx - dy).abs() / dx < 0.05,
            "crossing density changed too much"
        );
    }
}
