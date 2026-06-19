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
mod distortion;
mod filter;
mod ir;

pub mod replay;

pub use awgn::{add_awgn, measure_snr_db};
pub use clip::hard_clip;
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

    /// A realistic "normal room across the table" channel: moderate reverb,
    /// mild distortion, band-limited, at the given SNR.
    pub fn room(kind: RoomKind, sample_rate: f32, snr_db: f32, seed: u64) -> Self {
        let mut rng = ChaCha8Rng::seed_from_u64(seed ^ 0x5EED_C0DE_u64);
        Self {
            tx_gain: 0.8,
            room: Some(RoomIr::synthesize(kind, sample_rate, &mut rng)),
            distortion: 0.05,
            clip: Some(0.98),
            band: Some((300.0, 9_000.0, sample_rate)),
            snr_db: Some(snr_db),
            seed,
        }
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

        // 6. AWGN
        if let Some(snr) = self.snr_db {
            add_awgn(&mut x, snr, &mut rng);
        }

        x
    }
}
