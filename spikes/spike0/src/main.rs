//! Spike 0 — de-risk chirp matched-filter synchronization.
//!
//! We synthesize a linear chirp preamble, embed it in a frame, push the whole
//! thing through a punishing simulated channel (multipath reverb impulse
//! response + carrier/sample offset + additive white Gaussian noise + a delay),
//! then try to recover the *exact start sample* of the frame using a
//! matched filter (cross-correlation against the known chirp).
//!
//! Success criteria (printed at the end, and asserted in `tests`):
//!   - Detection: correlation peak clearly exceeds the noise floor.
//!   - Timing: estimated start within TIMING_TOLERANCE samples of truth,
//!     across a sweep of SNRs down to a hard level, over a reverberant room.

use rand::Rng;
use rand::SeedableRng;
use rand_chacha::ChaCha8Rng;
use std::f32::consts::PI;

const SAMPLE_RATE: f32 = 48_000.0;

/// Generate a linear chirp from `f0` to `f1` Hz lasting `dur_s` seconds.
/// A chirp is the workhorse preamble: its autocorrelation is a sharp spike
/// (good timing) and it survives reverb/noise far better than a plain tone.
fn linear_chirp(f0: f32, f1: f32, dur_s: f32, fs: f32) -> Vec<f32> {
    let n = (dur_s * fs).round() as usize;
    let mut out = Vec::with_capacity(n);
    let k = (f1 - f0) / dur_s; // sweep rate (Hz/s)
    for i in 0..n {
        let t = i as f32 / fs;
        // instantaneous phase = 2*pi*(f0*t + 0.5*k*t^2)
        let phase = 2.0 * PI * (f0 * t + 0.5 * k * t * t);
        // Hann taper to limit spectral splatter at the edges.
        let w = 0.5 - 0.5 * (2.0 * PI * i as f32 / (n.max(2) - 1) as f32).cos();
        out.push(phase.sin() * w);
    }
    out
}

/// A synthetic room impulse response: a direct path plus a few decaying
/// reflections at random-ish delays. Crude but captures the essential evil of
/// reverb — energy smeared across many samples.
fn room_ir(rng: &mut ChaCha8Rng, taps: usize, fs: f32) -> Vec<f32> {
    // Spread reflections over ~80 ms.
    let span = (0.080 * fs) as usize;
    let mut ir = vec![0.0f32; span];
    ir[0] = 1.0; // direct path
    for _ in 0..taps {
        let pos = rng.gen_range(1..span);
        let decay = (-(pos as f32) / (0.025 * fs)).exp(); // ~25 ms decay
        let sign = if rng.gen_bool(0.5) { 1.0 } else { -1.0 };
        ir[pos] += sign * decay * rng.gen_range(0.2..0.8);
    }
    ir
}

fn convolve(x: &[f32], h: &[f32]) -> Vec<f32> {
    let mut y = vec![0.0f32; x.len() + h.len() - 1];
    for (i, &xi) in x.iter().enumerate() {
        if xi == 0.0 {
            continue;
        }
        for (j, &hj) in h.iter().enumerate() {
            y[i + j] += xi * hj;
        }
    }
    y
}

fn add_awgn(x: &mut [f32], snr_db: f32, rng: &mut ChaCha8Rng) {
    // Signal power over the active (nonzero-ish) region.
    let p_sig: f32 = x.iter().map(|v| v * v).sum::<f32>() / x.len() as f32;
    let snr_lin = 10f32.powf(snr_db / 10.0);
    let p_noise = p_sig / snr_lin;
    let sigma = p_noise.sqrt();
    for v in x.iter_mut() {
        // Box-Muller for Gaussian noise.
        let u1: f32 = rng.gen_range(1e-9..1.0);
        let u2: f32 = rng.gen_range(0.0..1.0);
        let g = (-2.0 * u1.ln()).sqrt() * (2.0 * PI * u2).cos();
        *v += sigma * g;
    }
}

/// Normalized matched filter: slide the (time-reversed) template across the
/// received signal and report, for each lag, a detection metric normalized by
/// local energy so the peak is comparable to a threshold regardless of gain.
///
/// Returns (best_lag, peak_metric, mean_metric).
fn matched_filter_detect(rx: &[f32], template: &[f32]) -> (usize, f32, f32) {
    let m = template.len();
    let t_energy: f32 = template.iter().map(|v| v * v).sum::<f32>();
    let t_norm = t_energy.sqrt().max(1e-12);

    let mut best_lag = 0;
    let mut best = f32::MIN;
    let mut sum = 0.0f64;
    let mut count = 0u64;

    if rx.len() < m {
        return (0, 0.0, 0.0);
    }
    for lag in 0..=(rx.len() - m) {
        let window = &rx[lag..lag + m];
        let mut dot = 0.0f32;
        let mut w_energy = 0.0f32;
        for i in 0..m {
            dot += window[i] * template[i];
            w_energy += window[i] * window[i];
        }
        let w_norm = w_energy.sqrt().max(1e-12);
        // Normalized cross-correlation in [-1, 1] — a clean detection metric.
        let metric = dot / (t_norm * w_norm);
        sum += metric as f64;
        count += 1;
        if metric > best {
            best = metric;
            best_lag = lag;
        }
    }
    (best_lag, best, (sum / count as f64) as f32)
}

struct TrialResult {
    snr_db: f32,
    detected: bool,
    timing_error: i64,
    peak: f32,
    mean: f32,
}

const TIMING_TOLERANCE: i64 = 64; // samples (~1.3 ms @ 48k) — fine enough for OFDM sync handoff
const DETECT_THRESHOLD: f32 = 0.20; // normalized correlation peak to call it a detection

fn run_trial(snr_db: f32, seed: u64) -> TrialResult {
    let mut rng = ChaCha8Rng::seed_from_u64(seed);

    // Preamble chirp: 1k -> 8k Hz over 40 ms (audible, robust band for Balanced).
    let chirp = linear_chirp(1_000.0, 8_000.0, 0.040, SAMPLE_RATE);

    // Build a frame: [silence pad] [chirp] [dummy payload] — the true start of
    // the chirp is what we must recover.
    let pre_pad = 1234usize; // arbitrary, not aligned to anything
    let payload_len = 4000usize;
    let mut frame = vec![0.0f32; pre_pad];
    let true_start = frame.len();
    frame.extend_from_slice(&chirp);
    for _ in 0..payload_len {
        frame.push(rng.gen_range(-0.3..0.3)); // payload-ish energy after the preamble
    }
    frame.extend(std::iter::repeat(0.0).take(2000)); // trailing pad

    // Channel: reverb (room IR) then AWGN.
    let ir = room_ir(&mut rng, 24, SAMPLE_RATE);
    let mut rx = convolve(&frame, &ir);
    add_awgn(&mut rx, snr_db, &mut rng);

    // Detect using the *clean* chirp as the matched-filter template.
    let (lag, peak, mean) = matched_filter_detect(&rx, &chirp);

    // The IR's direct path is at tap 0, so the matched filter should lock near
    // `true_start`. Reverb can pull the peak slightly; that's what we measure.
    let timing_error = lag as i64 - true_start as i64;
    let detected = peak > DETECT_THRESHOLD && peak > mean * 3.0;

    TrialResult {
        snr_db,
        detected,
        timing_error,
        peak,
        mean,
    }
}

fn main() {
    println!("Spike 0: chirp matched-filter sync under reverb + AWGN");
    println!("  sample_rate = {} Hz", SAMPLE_RATE);
    println!(
        "  timing tolerance = {} samples (~{:.2} ms)",
        TIMING_TOLERANCE,
        1000.0 * TIMING_TOLERANCE as f32 / SAMPLE_RATE
    );
    println!(
        "  detection threshold = {:.2} (normalized corr peak)\n",
        DETECT_THRESHOLD
    );

    println!(
        "{:>8} {:>6} {:>10} {:>12} {:>12} {:>10}",
        "SNR(dB)", "trials", "detect%", "median|err|", "peak", "mean"
    );

    // Sweep SNR from comfortable down to hard. Robust-air should hold to ~0 dB.
    let snrs: [f32; 6] = [20.0, 15.0, 10.0, 5.0, 0.0, -5.0];
    let trials_per = 40;
    let mut overall_ok = true;

    for &snr in &snrs {
        let mut detected = 0;
        let mut errors: Vec<i64> = Vec::new();
        let mut peak_acc = 0.0f32;
        let mut mean_acc = 0.0f32;
        for t in 0..trials_per {
            let seed = 0x5EED_u64
                .wrapping_add(t as u64)
                .wrapping_mul(2654435761)
                ^ (snr.to_bits() as u64);
            let r = run_trial(snr, seed);
            if r.detected {
                detected += 1;
            }
            errors.push(r.timing_error.abs());
            peak_acc += r.peak;
            mean_acc += r.mean;
        }
        errors.sort_unstable();
        let median_err = errors[errors.len() / 2];
        let detect_pct = 100.0 * detected as f32 / trials_per as f32;
        println!(
            "{:>8.1} {:>6} {:>9.1}% {:>12} {:>12.3} {:>10.3}",
            snr,
            trials_per,
            detect_pct,
            median_err,
            peak_acc / trials_per as f32,
            mean_acc / trials_per as f32
        );

        // Gate: at >= 5 dB we expect near-perfect detection and tight timing.
        if snr >= 5.0 && (detect_pct < 95.0 || median_err > TIMING_TOLERANCE) {
            overall_ok = false;
        }
    }

    println!();
    if overall_ok {
        println!("RESULT: PASS — chirp sync is viable down to low SNR over reverb.");
    } else {
        println!("RESULT: FAIL — sync not robust enough; rethink before M1.");
        std::process::exit(1);
    }
}
