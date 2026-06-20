//! Source-keyed chirp-code CDMA acquisition for concurrent senders.
//!
//! This wires [`sonance_dsp::cdma`] into the multi-sender model: each
//! `source_id` is mapped (mod the code-set size) to one quasi-orthogonal chirp
//! code, so a small fixed set of senders can transmit *overlapped* preambles and
//! a single receiver can recover the set of `(source_id_slot, lag)` arrivals
//! from one captured buffer.
//!
//! Scope (matching the documented design in `sonance-transport`): CDMA here
//! buys **per-sender preamble acquisition under overlap** — the receiver learns
//! who is talking and locks timing per code even when chirps collide. The OFDM
//! bodies still rely on time/frequency separation; full overlapped-body
//! cancellation is explicitly out of scope (it sacrifices per-sender rate and
//! degrades under reverb/near-far for only a handful of senders).

use sonance_dsp::cdma::{chirp_code_set, ChirpCode, CodeBank};
use sonance_dsp::chirp::Detection;
use sonance_dsp::Sample;

use crate::profile::{Profile, SAMPLE_RATE};

/// How many distinct chirp codes the CDMA bank carries. Four keeps cross-
/// correlation low over the ~1–8 kHz preamble band (see the dsp `cdma` tests);
/// more senders than this reuse codes and fall back to time separation.
pub const CDMA_CODES: usize = 4;

/// Correlation peak a code must clear to count as a genuine CDMA arrival.
///
/// Unlike the codec's single-code acquisition (which uses a lenient `0.12`
/// because nothing else competes), CDMA must *discriminate* one code from
/// another. Measured worst-case cross-correlation leakage between adjacent
/// codes is ~0.14 while a true code autocorrelates to ~1.0 even through 15 dB
/// AWGN, so `0.45` sits with wide margin on both sides of that gap.
pub const CDMA_DETECT_THRESHOLD: f32 = 0.45;

/// Build the canonical chirp-code set for `profile`'s preamble band.
pub fn code_set(profile: Profile) -> Vec<ChirpCode> {
    let (f0, f1, dur) = profile.preamble();
    let (lo, hi) = if f0 <= f1 { (f0, f1) } else { (f1, f0) };
    chirp_code_set(CDMA_CODES, lo, hi, dur, SAMPLE_RATE)
}

/// Map a `source_id` to its chirp-code slot.
pub fn code_index(source_id: u16) -> usize {
    (source_id as usize) % CDMA_CODES
}

/// A detected concurrent arrival.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CodeArrival {
    /// Which chirp-code slot fired.
    pub code: usize,
    /// Sample offset of the preamble within the searched buffer.
    pub lag: usize,
    /// Normalized correlation peak.
    pub peak: f32,
}

/// Detects which chirp codes (hence which sender slots) are present in a
/// captured buffer of overlapped preambles.
pub struct CdmaAcquirer {
    bank: CodeBank,
}

impl CdmaAcquirer {
    pub fn new(profile: Profile) -> Self {
        Self {
            bank: CodeBank::new(&code_set(profile)),
        }
    }

    /// Number of code slots.
    pub fn codes(&self) -> usize {
        self.bank.len()
    }

    /// Return every code that genuinely detects in `rx`, with its lag. A code
    /// must clear [`CDMA_DETECT_THRESHOLD`] (well above cross-correlation
    /// leakage) and the usual peak-over-mean ratio to count.
    pub fn arrivals(&self, rx: &[Sample]) -> Vec<CodeArrival> {
        self.bank
            .detect_all(rx)
            .into_iter()
            .enumerate()
            .filter_map(|(code, det): (usize, Detection)| {
                det.is_detected(CDMA_DETECT_THRESHOLD, 3.0)
                    .then_some(CodeArrival {
                        code,
                        lag: det.lag,
                        peak: det.peak,
                    })
            })
            .collect()
    }

    /// Whether a given `source_id`'s code is present in `rx`.
    pub fn detects_source(&self, rx: &[Sample], source_id: u16) -> bool {
        self.arrivals(rx)
            .iter()
            .any(|a| a.code == code_index(source_id))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sonance_sim::Channel;

    fn add_at(buf: &mut Vec<Sample>, signal: &[Sample], offset: usize) {
        if buf.len() < offset + signal.len() {
            buf.resize(offset + signal.len(), 0.0);
        }
        for (i, &s) in signal.iter().enumerate() {
            buf[offset + i] += s;
        }
    }

    #[test]
    fn source_id_maps_into_code_slots() {
        assert_eq!(code_index(0), 0);
        assert_eq!(code_index(1), 1);
        assert_eq!(code_index(CDMA_CODES as u16), 0);
        assert_eq!(code_index(101) % CDMA_CODES, code_index(101));
    }

    #[test]
    fn two_overlapped_senders_both_acquire_through_awgn() {
        // Two senders on different codes, preambles overlapped, pushed through a
        // realistic-SNR AWGN channel. The acquirer must report BOTH codes.
        let profile = Profile::Balanced;
        let codes = code_set(profile);
        let acq = CdmaAcquirer::new(profile);

        let id_a: u16 = 101;
        let id_b: u16 = 202;
        let a = codes[code_index(id_a)].render();
        let b = codes[code_index(id_b)].render();

        let mut clean = vec![0.0f32; 800];
        add_at(&mut clean, &a, 800);
        add_at(&mut clean, &b, 800 + 96); // overlapped, slightly offset
        clean.extend(core::iter::repeat_n(0.0, 800));

        let rx = Channel::awgn(15.0, 0xCD0A).process(&clean);

        let arrivals = acq.arrivals(&rx);
        assert!(
            arrivals.iter().any(|x| x.code == code_index(id_a)),
            "sender A code {} not acquired: {:?}",
            code_index(id_a),
            arrivals
        );
        assert!(
            arrivals.iter().any(|x| x.code == code_index(id_b)),
            "sender B code {} not acquired: {:?}",
            code_index(id_b),
            arrivals
        );
        assert!(acq.detects_source(&rx, id_a));
        assert!(acq.detects_source(&rx, id_b));
    }

    #[test]
    fn absent_sender_is_not_acquired() {
        // Only sender A transmits; a sender mapped to a different code must not
        // be reported as present.
        let profile = Profile::Balanced;
        let codes = code_set(profile);
        let acq = CdmaAcquirer::new(profile);

        let id_a: u16 = 100; // code 0
        let absent: u16 = 201; // code 1
        assert_ne!(code_index(id_a), code_index(absent));

        let a = codes[code_index(id_a)].render();
        let mut clean = vec![0.0f32; 512];
        add_at(&mut clean, &a, 512);
        clean.extend(core::iter::repeat_n(0.0, 512));
        let rx = Channel::awgn(20.0, 0x5151).process(&clean);

        assert!(acq.detects_source(&rx, id_a), "present sender A missed");
        assert!(
            !acq.detects_source(&rx, absent),
            "absent sender falsely acquired"
        );
    }
}
