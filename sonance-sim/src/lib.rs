//! `sonance-sim` — deterministic acoustic channel simulator.
//!
//! This is the bedrock of the test-first methodology: a *reproducible* (seeded)
//! model of everything that mangles a data-over-sound signal between speaker
//! and microphone. The codec core is tested by piping `Encoder` output through
//! this channel into `Decoder` and asserting BER/PER thresholds — no hardware,
//! fully deterministic in CI.
//!
//! Modeled impairments, in physical signal-chain order:
//!   1. Gain (transmit level).
//!   2. Multipath / reverb — convolution with a room impulse response.
//!   3. Speaker harmonic distortion (mild polynomial nonlinearity).
//!   4. Hard clipping (amplifier/ADC saturation).
//!   5. Band-limiting (approximates speaker/mic roll-off + an OS voice-DSP
//!      chain, which is the silent killer of data-over-sound).
//!   6. Additive white Gaussian noise at a specified SNR.
//!
//! What it deliberately does *not* try to do: faithfully reproduce a real OS
//! voice-processing chain (AEC/NS/AGC). That is impossible to simulate; the
//! plan handles it with a corpus of real recorded captures (see
//! [`replay`]). Here we only *approximate* its band-limiting effect.
//!
//! Every impairment is independently unit-tested (known input -> measured
//! output property), per M0's "the channel sim is itself unit-tested" rule.

mod awgn;
mod clip;
mod clock;
mod distortion;
mod filter;
mod ir;
mod motion;

pub mod replay;

pub use awgn::{add_awgn, measure_snr_db};
pub use clip::hard_clip;
pub use clock::{apply_cfo, apply_clock_offset};
pub use distortion::harmonic_distortion;
pub use filter::band_limit;
pub use ir::{convolve, RoomIr, RoomKind};
pub use motion::apply_motion;
use rand::SeedableRng;
use rand_chacha::ChaCha8Rng;

/// A full channel configuration. Build one, then `process` a clean signal
/// through it. Deterministic given `seed`.
#[derive(Clone, Debug)]
pub struct Channel {
    /// Linear transmit gain applied first.
    pub tx_gain: f32,
    /// Optional room impulse response (multipath/reverb). `None` = direct path.
    pub room: Option<RoomIr>,
    /// 2nd/3rd-order harmonic distortion amount in [0, 1]. 0 = linear.
    pub distortion: f32,
    /// Hard-clip threshold (absolute). `None` = no clipping.
    pub clip: Option<f32>,
    /// Optional band-pass (low_hz, high_hz, sample_rate) to approximate
    /// hardware roll-off / OS DSP band-limiting.
    pub band: Option<(f32, f32, f32)>,
    /// Clock offset in parts-per-million (SFO from crystal mismatch, modeled as
    /// a resample). 0 = perfectly matched sample rates.
    pub clock_ppm: f32,
    /// Residual carrier-frequency offset in cycles/sample, applied as a pure
    /// passband rotation *independent* of the resample. This is the drift the
    /// pilot tracker has to chase that a one-shot CFO acquisition leaves behind.
    /// 0 = no residual CFO.
    pub cfo_cycles_per_sample: f32,
    /// Time-varying channel gain envelope `(start, end)` applied across the
    /// whole signal (models a moving talker's slowly-changing path loss).
    /// `(1.0, 1.0)` = no amplitude motion.
    pub motion_gain: (f32, f32),
    /// Doppler-like accelerating carrier drift in cycles/sample² (the
    /// instantaneous CFO ramps across the frame). 0 = no Doppler.
    pub doppler_rate_cps2: f32,
    /// Target SNR in dB for the AWGN stage. `None` = noiseless.
    pub snr_db: Option<f32>,
    /// Seed for all randomness (noise + IR generation).
    pub seed: u64,
}

impl Default for Channel {
    fn default() -> Self {
        Self {
            tx_gain: 1.0,
            room: None,
            distortion: 0.0,
            clip: None,
            band: None,
            clock_ppm: 0.0,
            cfo_cycles_per_sample: 0.0,
            motion_gain: (1.0, 1.0),
            doppler_rate_cps2: 0.0,
            snr_db: None,
            seed: 0,
        }
    }
}

impl Channel {
    /// An ideal (lossless) channel — used for the first end-to-end "green".
    pub fn ideal() -> Self {
        Self::default()
    }

    /// A pure AWGN channel at the given SNR.
    pub fn awgn(snr_db: f32, seed: u64) -> Self {
        Self {
            snr_db: Some(snr_db),
            seed,
            ..Self::default()
        }
    }

    /// A pure multipath/reverb channel (no distortion/clip/band-limit) at the
    /// given SNR — isolates the equalizer's ability to handle multipath, which
    /// is the M1 reverb claim. The full `room` adds the rest for M2.
    pub fn reverb_only(kind: RoomKind, sample_rate: f32, snr_db: f32, seed: u64) -> Self {
        let mut rng = ChaCha8Rng::seed_from_u64(seed ^ 0x12345);
        Self {
            tx_gain: 1.0,
            room: Some(RoomIr::synthesize(kind, sample_rate, &mut rng)),
            distortion: 0.0,
            clip: None,
            band: None,
            clock_ppm: 0.0,
            cfo_cycles_per_sample: 0.0,
            motion_gain: (1.0, 1.0),
            doppler_rate_cps2: 0.0,
            snr_db: Some(snr_db),
            seed,
        }
    }

    /// A realistic "normal room across the table" channel: moderate reverb,
    /// mild distortion, band-limited, with a small clock offset, at the given
    /// SNR. This is the M2 "survive the real world" channel.
    pub fn room(kind: RoomKind, sample_rate: f32, snr_db: f32, seed: u64) -> Self {
        let mut rng = ChaCha8Rng::seed_from_u64(seed ^ 0x5EED_C0DE_u64);
        Self {
            tx_gain: 0.8,
            room: Some(RoomIr::synthesize(kind, sample_rate, &mut rng)),
            distortion: 0.05,
            clip: Some(0.98),
            band: Some((300.0, 9_000.0, sample_rate)),
            clock_ppm: 20.0,
            cfo_cycles_per_sample: 0.0,
            motion_gain: (1.0, 1.0),
            doppler_rate_cps2: 0.0,
            snr_db: Some(snr_db),
            seed,
        }
    }

    /// A `room` channel with explicit residual CFO/SFO on top — the stress case
    /// for the pilot tracker. `sfo_ppm` is the resample offset (crystal
    /// mismatch) and `cfo_cycles_per_sample` is the leftover carrier rotation a
    /// one-shot acquisition fails to remove. Use this to gate cross-symbol
    /// phase/timing tracking over a long payload.
    pub fn with_residual_cfo_sfo(
        kind: RoomKind,
        sample_rate: f32,
        snr_db: f32,
        sfo_ppm: f32,
        cfo_cycles_per_sample: f32,
        seed: u64,
    ) -> Self {
        let mut ch = Self::room(kind, sample_rate, snr_db, seed);
        ch.clock_ppm = sfo_ppm;
        ch.cfo_cycles_per_sample = cfo_cycles_per_sample;
        ch
    }

    /// A `room` channel with a moving talker on top — a slow gain ramp
    /// `(gain_start, gain_end)` and an accelerating Doppler carrier drift
    /// (`doppler_rate_cps2`, cycles/sample²). This is the time-varying stress
    /// case that a stateless per-symbol equalizer handles but a naive
    /// fixed-reference tracker must actively follow (Workstream C).
    pub fn with_motion(
        kind: RoomKind,
        sample_rate: f32,
        snr_db: f32,
        gain_start: f32,
        gain_end: f32,
        doppler_rate_cps2: f32,
        seed: u64,
    ) -> Self {
        let mut ch = Self::room(kind, sample_rate, snr_db, seed);
        ch.motion_gain = (gain_start, gain_end);
        ch.doppler_rate_cps2 = doppler_rate_cps2;
        ch
    }

    /// Push a clean signal through the full impairment chain. Deterministic.
    pub fn process(&self, clean: &[f32]) -> Vec<f32> {        let mut rng = ChaCha8Rng::seed_from_u64(self.seed);

        // 1. transmit gain
        let mut x: Vec<f32> = clean.iter().map(|&s| s * self.tx_gain).collect();

        // 2. reverb / multipath
        if let Some(room) = &self.room {
            x = convolve(&x, &room.taps);
        }

        // 3. harmonic distortion
        if self.distortion > 0.0 {
            harmonic_distortion(&mut x, self.distortion);
        }

        // 4. hard clipping
        if let Some(th) = self.clip {
            hard_clip(&mut x, th);
        }

        // 5. band-limiting
        if let Some((lo, hi, fs)) = self.band {
            band_limit(&mut x, lo, hi, fs);
        }

        // 6. clock offset (SFO from crystal mismatch) — a resample.
        if self.clock_ppm != 0.0 {
            x = apply_clock_offset(&x, self.clock_ppm);
        }

        // 6b. residual carrier-frequency offset — a pure passband rotation the
        // one-shot S&C acquisition leaves behind for the pilot tracker to chase.
        if self.cfo_cycles_per_sample != 0.0 {
            apply_cfo(&mut x, self.cfo_cycles_per_sample);
        }

        // 6c. motion: a slow gain ramp + accelerating Doppler carrier drift
        // (a moving talker). Time-varying, so a fixed-reference equalizer must
        // track it; a stateless per-symbol re-estimate handles it implicitly.
        if self.motion_gain != (1.0, 1.0) || self.doppler_rate_cps2 != 0.0 {
            motion::apply_motion(
                &mut x,
                self.motion_gain.0,
                self.motion_gain.1,
                self.doppler_rate_cps2,
            );
        }

        // 7. AWGN
        if let Some(snr) = self.snr_db {
            add_awgn(&mut x, snr, &mut rng);
        }

        x
    }
}

/// Superpose several independently-shaped signals into one buffer — the
/// medium-level capability behind true overlapped-body multi-sender (CDMA SIC).
///
/// Each entry is `(samples, delay, gain)`: the signal is scaled by `gain` and
/// added starting at sample offset `delay`. This is a *linear* mix — exactly
/// what the air does when two speakers play at once into one microphone — and
/// is deliberately separate from [`Channel::process`] so a caller can run each
/// sender through its own `Channel` (own room/SNR/CFO) and then sum the results
/// at chosen relative delays/gains. The output length spans the latest-ending
/// contribution.
pub fn superpose(signals: &[(Vec<f32>, usize, f32)]) -> Vec<f32> {
    let total = signals
        .iter()
        .map(|(s, delay, _)| delay + s.len())
        .max()
        .unwrap_or(0);
    let mut out = vec![0.0f32; total];
    for (sig, delay, gain) in signals {
        for (i, &s) in sig.iter().enumerate() {
            out[delay + i] += s * gain;
        }
    }
    out
}

#[cfg(test)]
mod cfo_sfo_tests {
    use super::*;

    fn tone(freq: f32, fs: f32, n: usize) -> Vec<f32> {
        (0..n)
            .map(|i| (2.0 * core::f32::consts::PI * freq * i as f32 / fs).sin())
            .collect()
    }

    #[test]
    fn sfo_knob_resamples_but_cfo_knob_does_not() {
        // SFO is a resample => output length shrinks/grows; CFO is a pure
        // in-place rotation => length is preserved. This is the defining
        // difference between the two knobs.
        let x = tone(1000.0, 48_000.0, 48_000);

        let sfo = Channel {
            clock_ppm: 5_000.0, // exaggerated for a visible length change
            ..Default::default()
        };
        let y_sfo = sfo.process(&x);
        assert!(y_sfo.len() < x.len(), "SFO should resample (shrink) length");

        let cfo = Channel {
            cfo_cycles_per_sample: 0.001,
            ..Default::default()
        };
        let y_cfo = cfo.process(&x);
        assert_eq!(y_cfo.len(), x.len(), "CFO must preserve length");
    }

    #[test]
    fn cfo_knob_rotates_the_passband() {
        // A nonzero CFO multiplies the signal by cos(2*pi*f*n), which must
        // actually change the samples (vs the no-CFO identity path).
        let x = tone(1000.0, 48_000.0, 4_096);

        let none = Channel::default();
        let y0 = none.process(&x);
        assert_eq!(y0, x, "default channel is identity");

        let cfo = Channel {
            cfo_cycles_per_sample: 0.01,
            ..Default::default()
        };
        let y = cfo.process(&x);
        let max_diff = y
            .iter()
            .zip(&x)
            .fold(0.0f32, |m, (&a, &b)| m.max((a - b).abs()));
        assert!(max_diff > 0.1, "CFO rotation barely changed signal: {max_diff}");
    }

    #[test]
    fn knobs_are_independent() {
        // Setting only SFO must not impose CFO and vice versa: the combined
        // result equals applying the resample then the rotation.
        let x = tone(1500.0, 48_000.0, 8_192);

        let sfo_only = Channel {
            clock_ppm: 30.0,
            ..Default::default()
        }
        .process(&x);

        let both = Channel {
            clock_ppm: 30.0,
            cfo_cycles_per_sample: 0.002,
            ..Default::default()
        }
        .process(&x);

        // Same length (CFO doesn't resample) but different samples (CFO rotates).
        assert_eq!(sfo_only.len(), both.len());
        let mut expected = sfo_only.clone();
        apply_cfo(&mut expected, 0.002);
        for (a, b) in both.iter().zip(&expected) {
            assert!((a - b).abs() < 1e-6, "CFO not applied after SFO as expected");
        }
    }

    #[test]
    fn with_residual_cfo_sfo_sets_both_over_room() {
        let ch = Channel::with_residual_cfo_sfo(
            RoomKind::Normal,
            48_000.0,
            25.0,
            30.0,
            0.001,
            42,
        );
        assert_eq!(ch.clock_ppm, 30.0);
        assert_eq!(ch.cfo_cycles_per_sample, 0.001);
        assert!(ch.room.is_some(), "should carry the room reverb");
    }

    #[test]
    fn with_motion_sets_gain_and_doppler_over_room() {
        let ch =
            Channel::with_motion(RoomKind::Normal, 48_000.0, 25.0, 1.0, 0.5, 1e-9, 7);
        assert_eq!(ch.motion_gain, (1.0, 0.5));
        assert_eq!(ch.doppler_rate_cps2, 1e-9);
        assert!(ch.room.is_some());
    }

    #[test]
    fn motion_changes_the_signal_over_a_room() {
        // A moving channel must produce a different output than the same static
        // room, end to end through `process`.
        let x = tone(2000.0, 48_000.0, 32_768);
        let stat = Channel::room(RoomKind::Normal, 48_000.0, 60.0, 11).process(&x);
        let moved =
            Channel::with_motion(RoomKind::Normal, 48_000.0, 60.0, 1.0, 0.4, 5e-9, 11)
                .process(&x);
        let n = stat.len().min(moved.len());
        let diff: f32 = stat[..n]
            .iter()
            .zip(&moved[..n])
            .map(|(a, b)| (a - b).abs())
            .sum::<f32>()
            / n as f32;
        assert!(diff > 1e-3, "motion did not change the room output: {diff}");
    }
}

#[cfg(test)]
mod superpose_tests {
    use super::*;

    #[test]
    fn superpose_sums_delayed_scaled_signals_exactly() {
        // D0 capability: two independent signals, each with its own delay+gain,
        // must sum into one buffer matching a hand-computed expected result.
        let a = vec![1.0f32, 2.0, 3.0];
        let b = vec![10.0f32, 20.0];
        // a: gain 0.5 at delay 0 -> [0.5, 1.0, 1.5]
        // b: gain 2.0 at delay 1 -> [_, 20.0, 40.0]
        // length = max(0+3, 1+2) = 3
        let out = superpose(&[(a, 0, 0.5), (b, 1, 2.0)]);
        assert_eq!(out, vec![0.5, 1.0 + 20.0, 1.5 + 40.0]);
    }

    #[test]
    fn superpose_spans_latest_ending_contribution() {
        let a = vec![1.0f32, 1.0];
        let b = vec![1.0f32];
        // a ends at 2, b at delay 5 ends at 6 -> length 6, gap stays zero.
        let out = superpose(&[(a, 0, 1.0), (b, 5, 1.0)]);
        assert_eq!(out, vec![1.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
    }

    #[test]
    fn superpose_of_one_is_just_scaled_signal() {
        let out = superpose(&[(vec![2.0, 4.0], 0, 0.25)]);
        assert_eq!(out, vec![0.5, 1.0]);
    }
}
