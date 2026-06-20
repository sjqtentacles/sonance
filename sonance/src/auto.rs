//! `Auto` profile: closed-loop rate negotiation (M4).
//!
//! The `Auto` profile doesn't guess a fixed modulation; it *measures* the
//! channel and climbs the rate ladder ([`sonance_link::rate`]). The protocol is
//! deliberately simple and one-and-a-half round trips:
//!
//! 1. The initiator emits a **sounding signal** ([`sounding_signal`]) — an
//!    ordinary `Auto`-profile frame carrying a known marker payload. It has the
//!    chirp preamble, the Schmidl-Cox training symbol, and pilot-bearing OFDM
//!    data symbols, which is everything the receiver needs to measure SNR.
//! 2. The receiver locates the frame, probes the post-equalization SNR from the
//!    first data symbol's pilots ([`OfdmDemod::probe_snr_db`]), and selects the
//!    fastest decodable rung ([`select_rung`]) — [`select_from_sounding`].
//! 3. The chosen [`RateRung`] is what both ends then build their
//!    [`Encoder`]/[`Decoder`] at (via `with_rate`). In a real deployment the
//!    receiver echoes the rung id back over the reverse link; here the API is
//!    channel-agnostic so the transport (or a test) owns that hop.
//!
//! This module is sans-IO and deterministic: it operates on sample buffers, so
//! it is exhaustively testable through the channel simulator and equally usable
//! over real audio.

use sonance_dsp::chirp::matched_filter;
use sonance_dsp::ofdm::OfdmDemod;
use sonance_dsp::Sample;
use sonance_link::rate::{select_rung, RateRung, LADDER};

use crate::codec::Encoder;
use crate::profile::Profile;

/// A fixed marker payload carried by the sounding frame. Long enough to span
/// several OFDM symbols so the receiver always has a pilot-bearing data symbol
/// to probe, short enough to keep sounding cheap.
const SOUNDING_MARKER: &[u8] = b"SONANCE-AUTO-SOUNDING-v1::probe-the-channel-please";

/// The outcome of an `Auto` negotiation.
#[derive(Clone, Copy, Debug)]
pub struct AutoSession {
    /// SNR (dB) the receiver measured from the sounding frame's pilots.
    pub probed_snr_db: f32,
    /// The rate-ladder rung selected for the link.
    pub rung: RateRung,
}

/// Emit the sounding signal the initiator plays to let the far end measure the
/// channel. It is a normal `Auto`-profile frame (chirp + training + pilot OFDM),
/// so it is acquired and probed with the standard receiver front-end.
pub fn sounding_signal(profile: Profile) -> Vec<Sample> {
    // The sounding frame is always sent at the most-robust rung so it is itself
    // decodable/locatable at any SNR the link could plausibly use.
    let base = LADDER[0];
    let enc = Encoder::with_rate(profile, base.qam, base.code);
    enc.encode(SOUNDING_MARKER)
}

/// Receiver side of negotiation: given the received sounding samples, locate the
/// frame, probe its SNR, and select the operating rung.
///
/// Returns the most-robust rung (and a best-effort SNR) if the sounding frame
/// can't be located — the safe fallback that maximises the chance of *some*
/// link coming up.
pub fn select_from_sounding(profile: Profile, received: &[Sample]) -> AutoSession {
    match probe_snr_from_sounding(profile, received) {
        Some(snr) => AutoSession {
            probed_snr_db: snr,
            rung: select_rung(snr),
        },
        None => AutoSession {
            probed_snr_db: f32::NEG_INFINITY,
            rung: LADDER[0],
        },
    }
}

/// Locate the sounding frame's first data symbol and probe its SNR.
fn probe_snr_from_sounding(profile: Profile, received: &[Sample]) -> Option<f32> {
    let plan = profile.ofdm_plan();
    let chirp_template = profile.chirp_template();
    let chirp_len = chirp_template.len();
    let sc_total = plan.cp + plan.nfft; // training symbol = CP + S&C (len nfft)
    let sym_len = plan.symbol_len();

    if received.len() < chirp_len + sc_total + sym_len {
        return None;
    }

    let det = matched_filter(received, &chirp_template);
    if !det.is_detected(0.12, 3.0) {
        return None;
    }

    // Frame layout mirrors the codec: chirp, then training, then data symbols.
    let data_start = det.lag + chirp_len + sc_total;

    // Probe the first few data symbols and average to damp estimator variance.
    let demod = OfdmDemod::new(plan.clone(), LADDER[0].qam);
    let mut acc = 0.0f32;
    let mut n = 0usize;
    for i in 0..4 {
        let s = data_start + i * sym_len;
        let e = s + sym_len;
        if e > received.len() {
            break;
        }
        if let Some(snr) = demod.probe_snr_db(&received[s..e]) {
            acc += snr;
            n += 1;
        }
    }
    if n == 0 {
        None
    } else {
        // The raw pilot-difference SNR estimator runs ~2.5 dB optimistic versus
        // the true channel SNR. The ladder thresholds already include a ~3 dB
        // per-rung margin above the measured cliff, so here we just trim the
        // estimator's optimism a little to avoid hugging a rung boundary.
        const PROBE_BIAS_DB: f32 = 2.0;
        Some(acc / n as f32 - PROBE_BIAS_DB)
    }
}
