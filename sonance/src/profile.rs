//! Modulation profiles — the configuration that selects PHY parameters.
//!
//! A profile is *config, not a fork*: it picks the OFDM geometry, QAM order,
//! sample rate, and preamble. Ordered by the robust-air north star. Rates are
//! realistic delivered goodput, not theoretical peaks.

use sonance_dsp::ofdm::OfdmPlan;
use sonance_dsp::qam::Qam;
use sonance_link::fec::CodeRate;

/// Standard sample rate. 48 kHz is what essentially all consumer audio uses.
pub const SAMPLE_RATE: f32 = 48_000.0;

/// Silent samples inserted between consecutive frames in a stream so the
/// decoder's matched filter sees a clean boundary (and never straddles two
/// frames' chirps). 1200 @ 48 kHz = 25 ms — long enough to settle, short
/// enough not to dominate airtime. Shared by every stream-encode path.
pub const INTER_FRAME_GAP_SAMPLES: usize = 1200;

/// A modulation profile. A profile is *config, not a fork*: it selects OFDM
/// geometry, QAM order, FEC rate, and preamble. `Balanced` is the hardened
/// default; the others trade robustness for rate or band. The wire ids are
/// stable so the header `profile` byte is forward-compatible.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Profile {
    /// Primary default: OFDM + conservative QAM, audible ~1-9 kHz. The profile
    /// we optimize and harden first.
    Balanced,
    /// CSS chirp spread spectrum — survives heavy noise/range/reverb.
    Robust,
    /// Full-band OFDM over a 3.5mm cable — the high-rate showcase.
    Cable,
    /// Inaudible ~17-20 kHz beacon/pairing, low-rate/short-range.
    Ultrasonic,
    /// Probe SNR + water-fill QAM x LDPC rate, then negotiate live. Wired into
    /// the stream path via [`crate::StreamSender::negotiate_rate`] /
    /// `with_rate`; the closed-loop duplex variant lives behind the
    /// `experimental` feature.
    Auto,
    /// Higher goodput on a good link: same ~1-9 kHz band as `Balanced` but a
    /// shorter cyclic prefix (256 vs 512) and a shorter chirp preamble, so each
    /// frame spends less airtime on guard/training. Less reverb-tolerant than
    /// `Balanced` — meant for close-range, low-reverb paths.
    Fast,
}

impl Profile {
    /// Stable wire identifier for the header `profile` byte.
    pub fn wire_id(self) -> u8 {
        match self {
            Profile::Balanced => 0,
            Profile::Robust => 1,
            Profile::Cable => 2,
            Profile::Ultrasonic => 3,
            Profile::Auto => 4,
            Profile::Fast => 5,
        }
    }

    pub fn from_wire_id(id: u8) -> Option<Self> {
        Some(match id {
            0 => Profile::Balanced,
            1 => Profile::Robust,
            2 => Profile::Cable,
            3 => Profile::Ultrasonic,
            4 => Profile::Auto,
            5 => Profile::Fast,
            _ => return None,
        })
    }

    /// QAM order used by this profile. (The adaptive `Auto` ladder overrides
    /// this per-link via [`Profile::qam`]'s callers using a measured rung.)
    pub fn qam(self) -> Qam {
        match self {
            // Conservative QPSK for robustness across-the-table.
            Profile::Balanced => Qam::Qpsk,
            Profile::Robust => Qam::Bpsk,
            Profile::Cable => Qam::Qam256,
            Profile::Ultrasonic => Qam::Bpsk,
            Profile::Auto => Qam::Qpsk,
            Profile::Fast => Qam::Qpsk,
        }
    }

    /// OFDM geometry for this profile.
    ///
    /// Balanced uses a large FFT (long symbol) with a generous cyclic prefix so
    /// that room delay spread is a small fraction of the symbol — the core
    /// acoustic-OFDM tension resolved in favor of reliability. Active band
    /// ~1-9 kHz sits in the robust speaker/mic range. `Fast` keeps that band
    /// and FFT but halves the CP to 256, cutting per-symbol airtime at the cost
    /// of reverb tolerance.
    pub fn ofdm_plan(self) -> OfdmPlan {
        match self {
            Profile::Balanced | Profile::Auto => {
                OfdmPlan::balanced(2048, 512, SAMPLE_RATE, 1000.0, 9000.0)
            }
            Profile::Fast => OfdmPlan::balanced(2048, 256, SAMPLE_RATE, 1000.0, 9000.0),
            Profile::Robust => OfdmPlan::balanced(2048, 512, SAMPLE_RATE, 1000.0, 5000.0),
            Profile::Cable => OfdmPlan::balanced(2048, 256, SAMPLE_RATE, 200.0, 20_000.0),
            Profile::Ultrasonic => OfdmPlan::balanced(2048, 512, SAMPLE_RATE, 17_000.0, 20_000.0),
        }
    }

    /// LDPC inner code rate for this profile. Balanced uses the most robust
    /// rate-1/2 code; Cable trades robustness for throughput at rate 4/5.
    pub fn code_rate(self) -> CodeRate {
        match self {
            Profile::Balanced
            | Profile::Auto
            | Profile::Robust
            | Profile::Ultrasonic
            | Profile::Fast => CodeRate::Half,
            Profile::Cable => CodeRate::FourFifths,
        }
    }

    /// Preamble chirp band (Hz) and duration (s). `Fast` uses a shorter chirp
    /// to trim per-frame overhead.
    pub fn preamble(self) -> (f32, f32, f32) {
        match self {
            Profile::Ultrasonic => (17_000.0, 20_000.0, 0.050),
            Profile::Fast => (1_000.0, 8_000.0, 0.025),
            _ => (1_000.0, 8_000.0, 0.040),
        }
    }

    /// Render this profile's preamble chirp at [`SAMPLE_RATE`]. This is the
    /// exact template the decoder's matched filter looks for, so encoders and
    /// the `chirp_strength` meter must build it the same way — go through here
    /// instead of re-deriving `Chirp::new(f0, f1, dur, SAMPLE_RATE)` by hand.
    pub fn chirp_template(self) -> Vec<f32> {
        let (f0, f1, dur) = self.preamble();
        sonance_dsp::chirp::Chirp::new(f0, f1, dur, SAMPLE_RATE).to_vec()
    }

    /// Parse a profile from its lowercase name (the canonical spelling used by
    /// the CLI flag, the WASM/demo dropdown, and the wire docs). Returns `None`
    /// for an unknown name so each frontend can apply its own default-vs-error
    /// policy. This is the single source of truth — frontends must not keep
    /// their own copies of the name table.
    pub fn from_name(name: &str) -> Option<Self> {
        Some(match name {
            "balanced" => Profile::Balanced,
            "robust" => Profile::Robust,
            "cable" => Profile::Cable,
            "ultrasonic" => Profile::Ultrasonic,
            "auto" => Profile::Auto,
            "fast" => Profile::Fast,
            _ => return None,
        })
    }

    /// Canonical lowercase name, the inverse of [`Profile::from_name`].
    pub fn name(self) -> &'static str {
        match self {
            Profile::Balanced => "balanced",
            Profile::Robust => "robust",
            Profile::Cable => "cable",
            Profile::Ultrasonic => "ultrasonic",
            Profile::Auto => "auto",
            Profile::Fast => "fast",
        }
    }
}

impl std::str::FromStr for Profile {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Profile::from_name(s).ok_or_else(|| format!("unknown profile '{s}'"))
    }
}

#[cfg(test)]
mod tests {
    use super::Profile;

    const ALL: [Profile; 6] = [
        Profile::Balanced,
        Profile::Robust,
        Profile::Cable,
        Profile::Ultrasonic,
        Profile::Auto,
        Profile::Fast,
    ];

    #[test]
    fn from_name_round_trips_every_variant_including_fast() {
        for p in ALL {
            assert_eq!(Profile::from_name(p.name()), Some(p), "name {}", p.name());
            assert_eq!(p.name().parse::<Profile>().unwrap(), p);
        }
        // Spot-check the new variant explicitly.
        assert_eq!(Profile::from_name("fast"), Some(Profile::Fast));
    }

    #[test]
    fn from_name_rejects_unknown() {
        assert_eq!(Profile::from_name("nope"), None);
        assert!("nope".parse::<Profile>().is_err());
    }

    #[test]
    fn wire_id_round_trips_every_variant() {
        for p in ALL {
            assert_eq!(Profile::from_wire_id(p.wire_id()), Some(p));
        }
    }
}
