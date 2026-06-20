//! SNR-probe tests — M4. The probe reads effective post-equalization SNR from a
//! received OFDM symbol's pilots; the adaptive rate ladder consumes this number.
//! We require it to (a) track the true channel SNR monotonically and (b) land
//! within a few dB of the truth on an AWGN channel.

use sonance_dsp::ofdm::{OfdmDemod, OfdmMod, OfdmPlan};
use sonance_dsp::qam::Qam;
use sonance_dsp::Sample;

use rand::{Rng, SeedableRng};
use rand_chacha::ChaCha8Rng;

fn plan() -> OfdmPlan {
    OfdmPlan::balanced(2048, 512, 48_000.0, 1000.0, 9000.0)
}

/// Build one clean QPSK symbol with a deterministic bit pattern.
fn clean_symbol() -> Vec<Sample> {
    let m = OfdmMod::new(plan(), Qam::Qpsk);
    let bits: Vec<u8> = (0..m.bits_per_symbol()).map(|i| (i % 2) as u8).collect();
    let mut out = Vec::new();
    m.modulate_symbol(&bits, &mut out);
    out
}

/// Standard-normal sample via Box-Muller (avoids an extra dev-dependency).
fn randn(rng: &mut ChaCha8Rng) -> f32 {
    let u1: f32 = rng.gen_range(1e-7f32..1.0);
    let u2: f32 = rng.gen_range(0.0f32..1.0);
    (-2.0 * u1.ln()).sqrt() * (2.0 * std::f32::consts::PI * u2).cos()
}

/// Add AWGN to reach an approximate per-sample SNR (dB).
fn add_awgn(sig: &[Sample], snr_db: f32, seed: u64) -> Vec<Sample> {
    let sig_pow: f32 = sig.iter().map(|s| s * s).sum::<f32>() / sig.len() as f32;
    let noise_pow = sig_pow / 10f32.powf(snr_db / 10.0);
    let sigma = noise_pow.sqrt();
    let mut rng = ChaCha8Rng::seed_from_u64(seed);
    sig.iter().map(|&s| s + sigma * randn(&mut rng)).collect()
}

#[test]
fn probe_tracks_snr_monotonically() {
    let demod = OfdmDemod::new(plan(), Qam::Qpsk);
    let sym = clean_symbol();

    let mut last = f32::MIN;
    for &snr in &[0.0f32, 6.0, 12.0, 18.0, 24.0, 30.0] {
        // Average a few noise seeds to damp estimator variance.
        let est: f32 = (0..8)
            .map(|s| {
                let noisy = add_awgn(&sym, snr, 1000 + s);
                demod.probe_snr_db(&noisy).unwrap()
            })
            .sum::<f32>()
            / 8.0;
        assert!(
            est > last,
            "probe not monotonic: at {snr} dB got {est}, previous {last}"
        );
        last = est;
    }
}

#[test]
fn probe_is_roughly_accurate_on_awgn() {
    let demod = OfdmDemod::new(plan(), Qam::Qpsk);
    let sym = clean_symbol();
    for &snr in &[6.0f32, 15.0, 24.0] {
        let est: f32 = (0..16)
            .map(|s| {
                let noisy = add_awgn(&sym, snr, 7000 + s);
                demod.probe_snr_db(&noisy).unwrap()
            })
            .sum::<f32>()
            / 16.0;
        assert!(
            (est - snr).abs() < 6.0,
            "probe off by >6 dB: true {snr}, estimated {est}"
        );
    }
}

#[test]
fn probe_reports_high_snr_on_clean_channel() {
    let demod = OfdmDemod::new(plan(), Qam::Qpsk);
    let sym = clean_symbol();
    let est = demod.probe_snr_db(&sym).unwrap();
    assert!(est > 30.0, "clean channel should read high SNR, got {est}");
}
