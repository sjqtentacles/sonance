//! Rate control: the discrete spectral-efficiency ladder and SNR-driven
//! selection — the heart of the `Auto` profile (M4).
//!
//! Real adaptive modems don't pick a continuous bitrate; they climb a *discrete
//! ladder* of `(modulation, code-rate)` operating points, each with a known
//! minimum SNR. We combine the LDPC code rates ([`CodeRate::ALL`]) with the QAM
//! orders ([`Qam::ALL`]) into a curated, **strictly monotonic** ladder: every
//! step up the ladder carries strictly more bits per symbol and requires at
//! least as much SNR. Given a measured channel SNR, [`select_rung`] does the
//! water-filling decision — spend the SNR budget on the fastest rung that still
//! decodes reliably (`required_snr_db <= measured`).
//!
//! The per-rung SNR thresholds are calibrated approximations of each operating
//! point's waterfall (the Es/N0 at which soft LDPC drives BER below ~1e-4),
//! with a built-in implementation margin. They are validated end to end by the
//! goodput-vs-SNR sweep, and any rung that regresses by >0.5 dB trips CI.

use sonance_dsp::qam::Qam;

use crate::fec::CodeRate;

/// One operating point on the adaptive ladder: a QAM order paired with an LDPC
/// code rate, plus the minimum SNR at which it decodes reliably.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RateRung {
    pub qam: Qam,
    pub code: CodeRate,
    /// Calibrated minimum SNR (dB) for reliable (~1e-4 post-FEC BER) decoding.
    required_snr_db: f32,
}

impl RateRung {
    /// Spectral efficiency in information bits per OFDM data subcarrier-symbol:
    /// `qam_bits * code_ratio`. This is the quantity the ladder is monotonic in.
    pub fn spectral_efficiency(self) -> f32 {
        self.qam.bits_per_symbol() as f32 * self.code.code_ratio()
    }

    /// Minimum SNR (dB) for reliable decoding at this rung.
    pub fn required_snr_db(self) -> f32 {
        self.required_snr_db
    }

    /// Stable wire id (index into [`LADDER`]) for headers / negotiation frames.
    pub fn wire_id(self) -> u8 {
        LADDER
            .iter()
            .position(|r| r.qam == self.qam && r.code == self.code)
            .expect("rung is on the ladder") as u8
    }

    /// Recover a rung from its [`wire_id`](RateRung::wire_id).
    pub fn from_wire_id(id: u8) -> Option<RateRung> {
        LADDER.get(id as usize).copied()
    }

    /// Construct an off-ladder rung for measurement/diagnostics only (e.g. the
    /// xtask QAM probe deciding whether a constellation should join the ladder).
    /// `required_snr_db` is meaningless here; do not call [`wire_id`](RateRung::wire_id)
    /// on the result.
    pub fn probe(qam: Qam, code: CodeRate) -> RateRung {
        RateRung {
            qam,
            code,
            required_snr_db: 0.0,
        }
    }
}

/// Build a rung. (Free fn so the table below reads cleanly.)
const fn rung(qam: Qam, code: CodeRate, required_snr_db: f32) -> RateRung {
    RateRung {
        qam,
        code,
        required_snr_db,
    }
}

/// The adaptive ladder, ascending in spectral efficiency. Curated from the
/// QAM x code-rate grid so that efficiency is *strictly* increasing and the SNR
/// requirement is non-decreasing (a clean monotonic staircase to climb).
///
/// The `required_snr_db` thresholds are **measured**, not guessed: each is the
/// AWGN SNR at which that operating point's packet-error rate falls to ~0 in the
/// goodput sweep (`cargo run -p xtask --release -- sweep`). Rungs that the sweep
/// showed to be *dominated* (needing more SNR than a higher-efficiency rung —
/// e.g. high-rate QPSK and 16-QAM r2/3 fall behind 16-/64-QAM) are pruned, so
/// every rung on the ladder is the genuine throughput leader in its SNR band.
/// Re-run the sweep and update these if the PHY changes.
pub const LADDER: &[RateRung] = &[
    // SNR threshold = measured PER~0 cliff + ~3 dB margin, so a *single* packet
    // (not just the 24-trial average) decodes reliably once selected. Thresholds
    // re-measured after the M-R robustness uplift (coarse-CFO fix + per-bin LLR
    // weighting + channel-estimate smoothing) — see `xtask probe-qam`.
    rung(Qam::Bpsk, CodeRate::Half, 0.0),          // eff 0.50
    rung(Qam::Qpsk, CodeRate::Half, 4.0),          // eff 1.00
    rung(Qam::Qpsk, CodeRate::TwoThirds, 8.0),     // eff 1.33
    rung(Qam::Qam16, CodeRate::Half, 12.0),        // eff 2.00
    rung(Qam::Qam64, CodeRate::TwoThirds, 18.0),   // eff 4.00
    rung(Qam::Qam64, CodeRate::FourFifths, 21.0),  // eff 4.80
    rung(Qam::Qam256, CodeRate::TwoThirds, 27.0),  // eff 5.33  (PER~0 @ 24 dB)
    rung(Qam::Qam256, CodeRate::FourFifths, 33.0), // eff 6.40  (PER~0 @ 30 dB)
    // 1024-QAM re-enabled: the uplift raised channel-estimate/equalizer
    // precision enough that the 32x32 constellation now reaches PER~0. Measured
    // AWGN cliffs: r2/3 @ 33 dB, r4/5 @ 39 dB (`probe-qam`), + ~3 dB margin.
    rung(Qam::Qam1024, CodeRate::TwoThirds, 36.0), // eff 6.67  (PER~0 @ 33 dB)
    rung(Qam::Qam1024, CodeRate::FourFifths, 42.0), // eff 8.00 (PER~0 @ 39 dB)
];

/// Water-filling rung selection: pick the highest rung whose SNR requirement is
/// met by `snr_db`. Below the bottom rung's requirement we still return the
/// bottom (most robust) rung — there's nothing more robust to fall back to, and
/// returning *something* lets the caller attempt a decode rather than give up.
///
/// Monotonic in `snr_db`: more SNR never selects a slower rung.
pub fn select_rung(snr_db: f32) -> RateRung {
    let mut chosen = LADDER[0];
    for &rung in LADDER {
        if rung.required_snr_db <= snr_db {
            chosen = rung;
        } else {
            break; // ladder is sorted; nothing further qualifies
        }
    }
    chosen
}

/// Minimum SNR (dB) at which a *single subcarrier* carrying QAM order `q`
/// decodes reliably under the frame's inner FEC. Derived from [`LADDER`]: the
/// lowest `required_snr_db` of any rung that uses `q` (i.e. that QAM paired with
/// its most robust code rate). This is the per-bin threshold the water-fill
/// allocator ([`allocate_bits`]) compares each bin's measured SNR against, so
/// per-bin bit-loading stays consistent with the measured scalar ladder.
pub fn qam_min_snr_db(q: Qam) -> f32 {
    LADDER
        .iter()
        .filter(|r| r.qam == q)
        .map(|r| r.required_snr_db)
        .fold(f32::INFINITY, f32::min)
}

/// True per-subcarrier bit-loading: given each data bin's measured SNR (dB),
/// assign every bin the **highest QAM order it can sustain** ([`qam_min_snr_db`]
/// `<= snr`). This is the water-fill that beats a single uniform rung on a
/// frequency-selective channel — strong bins carry dense constellations while
/// faded bins drop to BPSK instead of dragging the whole frame down to the
/// weakest bin's order.
///
/// Bins below even BPSK's threshold still get BPSK (the most robust order);
/// there is nothing more robust to fall back to, mirroring [`select_rung`]'s
/// floor behaviour. The result is monotone in per-bin SNR and each bin's order
/// is decodable at that bin's SNR (the clean-failure discipline).
pub fn allocate_bits(per_bin_snr: &[f32]) -> Vec<Qam> {
    // Precompute (order, threshold) ascending in bits/symbol so the scan picks
    // the densest sustainable order per bin.
    per_bin_snr
        .iter()
        .map(|&snr| {
            let mut best = Qam::Bpsk;
            for q in Qam::ALL {
                if qam_min_snr_db(q) <= snr {
                    best = q;
                }
            }
            best
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ladder_efficiency_strictly_increases() {
        // Guards the curated table: the entries above must stay a clean
        // staircase even if someone reorders or retunes them.
        for w in LADDER.windows(2) {
            assert!(
                w[1].spectral_efficiency() > w[0].spectral_efficiency(),
                "non-increasing efficiency at {:?} -> {:?}",
                w[0],
                w[1]
            );
        }
    }

    #[test]
    fn ladder_snr_non_decreasing() {
        for w in LADDER.windows(2) {
            assert!(w[1].required_snr_db >= w[0].required_snr_db);
        }
    }
}
