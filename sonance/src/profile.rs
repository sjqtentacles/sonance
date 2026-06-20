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
/// frames' chirps). 512 @ 48 kHz = ~10.7 ms — long enough for the prior
/// frame's reverb tail to decay below the matched-filter peak (gated by
/// `sonance/tests/a4_gap.rs` against a room IR + residual SFO), short enough
/// not to dominate airtime. Shared by every stream-encode path.
pub const INTER_FRAME_GAP_SAMPLES: usize = 512;

/// Baseline RaptorQ symbol size (MTU, bytes) for narrow-band / robust profiles.
/// Sized so one transport packet (symbol + transport header + PHY framing) stays
/// a comfortably short acoustic frame. Higher-capacity profiles scale up from
/// here in [`Profile::recommended_mtu`].
pub const BASE_MTU: u16 = 180;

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
    /// shorter cyclic prefix (128 vs 512) and a shorter chirp preamble, so each
    /// frame spends less airtime on guard/training. Less reverb-tolerant than
    /// `Balanced` — meant for close-range, low-reverb paths.
    Fast,
    /// Like `Fast`, but with the active band extended upward (~1-14 kHz) for
    /// more subcarriers and thus more bits/symbol — the amodem-style "more
    /// carriers" lever. Stays inside the audible range consumer hardware
    /// reliably passes (the near-ultrasonic 17-20 kHz rolloff is
    /// [`Ultrasonic`](Profile::Ultrasonic)'s job). Close-range/low-reverb, like
    /// `Fast`.
    FastWide,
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
            Profile::FastWide => 6,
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
            6 => Profile::FastWide,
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
            Profile::FastWide => Qam::Qpsk,
        }
    }

    /// OFDM geometry for this profile.
    ///
    /// Balanced uses a large FFT (long symbol) with a generous cyclic prefix so
    /// that room delay spread is a small fraction of the symbol — the core
    /// acoustic-OFDM tension resolved in favor of reliability. Active band
    /// ~1-9 kHz sits in the robust speaker/mic range. `Fast` keeps that band
    /// and FFT but cuts the CP to 128, trimming per-symbol airtime at the cost
    /// of reverb tolerance — safe only on the close-range/low-reverb links the
    /// Fast family targets.
    pub fn ofdm_plan(self) -> OfdmPlan {
        match self {
            Profile::Balanced | Profile::Auto => {
                OfdmPlan::balanced(2048, 512, SAMPLE_RATE, 1000.0, 9000.0)
            }
            Profile::Fast => OfdmPlan::balanced(2048, 128, SAMPLE_RATE, 1000.0, 9000.0),
            // FastWide: Fast geometry (CP 128), band extended to ~14 kHz. The
            // top edge is set by the a6_fastwide.rs reliability gate — narrow it
            // if the wider band can't hold byte-exact.
            Profile::FastWide => OfdmPlan::balanced(2048, 128, SAMPLE_RATE, 1000.0, 14_000.0),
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
            | Profile::Fast
            | Profile::FastWide => CodeRate::Half,
            Profile::Cable => CodeRate::FourFifths,
        }
    }

    /// Preamble chirp band (Hz) and duration (s). `Fast` uses a shorter chirp
    /// to trim per-frame overhead.
    pub fn preamble(self) -> (f32, f32, f32) {
        match self {
            Profile::Ultrasonic => (17_000.0, 20_000.0, 0.050),
            Profile::Fast | Profile::FastWide => (1_000.0, 8_000.0, 0.025),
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
            "fastwide" => Profile::FastWide,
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
            Profile::FastWide => "fastwide",
        }
    }

    /// Recommended RaptorQ symbol size (MTU, bytes) for this profile. Larger
    /// MTUs mean fewer transport packets, hence fewer per-packet records and
    /// better fountain block efficiency; the ceiling is the PHY's `u16` frame
    /// cap and keeping a packet a sane number of OFDM symbols. Higher-capacity
    /// profiles (wider band / higher-order QAM) carry more bytes per symbol, so
    /// they get a bigger MTU to keep each packet a roughly constant *airtime*
    /// rather than a constant byte count. Callers may still override with an
    /// explicit MTU; this is just the sensible default.
    pub fn recommended_mtu(self) -> u16 {
        match self {
            // Conservative: narrow band / robust QAM -> keep the established base.
            Profile::Balanced | Profile::Auto | Profile::Robust | Profile::Ultrasonic => BASE_MTU,
            // Fast keeps the Balanced band but a shorter CP (more symbols/sec);
            // a modestly larger packet still fits a short frame.
            Profile::Fast => 220,
            // FastWide carries ~57% more subcarriers than Fast -> proportionally
            // more bytes/symbol, so a bigger MTU keeps per-packet airtime even.
            Profile::FastWide => 300,
            // Cable is full-band 256-QAM: by far the highest bytes/symbol.
            Profile::Cable => 512,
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

    const ALL: [Profile; 7] = [
        Profile::Balanced,
        Profile::Robust,
        Profile::Cable,
        Profile::Ultrasonic,
        Profile::Auto,
        Profile::Fast,
        Profile::FastWide,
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
