//! Additive white Gaussian noise at a controlled SNR, plus SNR measurement.

use rand::Rng;
use rand_chacha::ChaCha8Rng;
use std::f32::consts::PI;

/// Mean signal power (mean of squares).
fn power(x: &[f32]) -> f32 {
    if x.is_empty() {
        return 0.0;
    }
    x.iter().map(|v| v * v).sum::<f32>() / x.len() as f32
}

/// Add white Gaussian noise to `x` so that the resulting signal-to-noise ratio
/// is approximately `snr_db`, measured against the current signal power.
///
/// Uses Box-Muller from the provided seeded RNG so CI is reproducible.
pub fn add_awgn(x: &mut [f32], snr_db: f32, rng: &mut ChaCha8Rng) {
    let p_sig = power(x);
    if p_sig <= 0.0 {
        return;
    }
    let snr_lin = 10f32.powf(snr_db / 10.0);
    let p_noise = p_sig / snr_lin;
    let sigma = p_noise.sqrt();
    for v in x.iter_mut() {
        let u1: f32 = rng.gen_range(1e-9f32..1.0);
        let u2: f32 = rng.gen_range(0.0f32..1.0);
        let g = (-2.0 * u1.ln()).sqrt() * (2.0 * PI * u2).cos();
        *v += sigma * g;
    }
}

/// Estimate SNR (dB) given a clean reference and the noisy observation,
/// assuming `noisy[i] ~= clean[i] + noise[i]`. Used by tests to verify the
/// channel produced the SNR it promised.
pub fn measure_snr_db(clean: &[f32], noisy: &[f32]) -> f32 {
    assert_eq!(clean.len(), noisy.len());
    let p_sig = power(clean);
    let noise: Vec<f32> = clean.iter().zip(noisy).map(|(&c, &n)| n - c).collect();
    let p_noise = power(&noise).max(1e-20);
    10.0 * (p_sig / p_noise).log10()
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand::SeedableRng;

    /// The channel must deliver the SNR it claims: known SNR in -> measured SNR
    /// out within tolerance. This is the M0 "channel sim is itself unit-tested"
    /// requirement.
    #[test]
    fn awgn_hits_target_snr() {
        let fs = 48_000.0f32;
        // A 1 kHz tone as the clean reference.
        let clean: Vec<f32> = (0..48_000)
            .map(|i| (2.0 * PI * 1000.0 * i as f32 / fs).sin())
            .collect();

        for &target in &[20.0f32, 10.0, 0.0, -5.0] {
            let mut rng = ChaCha8Rng::seed_from_u64(42);
            let mut noisy = clean.clone();
            add_awgn(&mut noisy, target, &mut rng);
            let measured = measure_snr_db(&clean, &noisy);
            assert!(
                (measured - target).abs() < 0.5,
                "target {target} dB but measured {measured:.2} dB"
            );
        }
    }

    #[test]
    fn awgn_is_deterministic_for_seed() {
        let clean: Vec<f32> = (0..1000).map(|i| (i as f32 * 0.01).sin()).collect();
        let mut a = clean.clone();
        let mut b = clean.clone();
        add_awgn(&mut a, 10.0, &mut ChaCha8Rng::seed_from_u64(7));
        add_awgn(&mut b, 10.0, &mut ChaCha8Rng::seed_from_u64(7));
        assert_eq!(a, b, "same seed must give identical noise");
    }

    #[test]
    fn different_seeds_differ() {
        let clean: Vec<f32> = (0..1000).map(|i| (i as f32 * 0.01).sin()).collect();
        let mut a = clean.clone();
        let mut b = clean.clone();
        add_awgn(&mut a, 10.0, &mut ChaCha8Rng::seed_from_u64(7));
        add_awgn(&mut b, 10.0, &mut ChaCha8Rng::seed_from_u64(8));
        assert_ne!(a, b);
    }
}
