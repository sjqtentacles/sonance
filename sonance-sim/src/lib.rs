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

pub mod replay;

pub use awgn::{add_awgn, measure_snr_db};
pub use clip::hard_clip;
pub use clock::{apply_cfo, apply_clock_offset};
pub use distortion::harmonic_distortion;
pub use filter::band_limit;
pub use ir::{convolve, RoomIr, RoomKind};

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

    /// Push a clean signal through the full impairment chain. Deterministic.
    pub fn process(&self, clean: &[f32]) -> Vec<f32> {
        let mut rng = ChaCha8Rng::seed_from_u64(self.seed);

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

        // 7. AWGN
        if let Some(snr) = self.snr_db {
            add_awgn(&mut x, snr, &mut rng);
        }

        x
    }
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
}
