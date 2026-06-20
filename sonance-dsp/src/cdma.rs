//! Per-sender chirp-code CDMA: a bank of quasi-orthogonal chirp preambles.
//!
//! The open-loop multi-sender scheme (`sonance-transport`) separates senders in
//! *time*. For the small-fixed-set, low-latency niche it does not cover, this
//! module gives each sender a distinct **chirp code** so several preambles can
//! arrive *overlapped* in one buffer and still be told apart by a bank of
//! matched filters — one per code.
//!
//! The codes are built from the same linear-chirp primitive as the ordinary
//! preamble ([`Chirp`]), but with sweep directions and sub-bands chosen so their
//! cross-correlation is low while each code's autocorrelation stays the sharp
//! spike acquisition relies on. A receiver keyed by `source_id` maps each
//! sender to a code index and runs [`CodeBank::detect_all`] to recover the set
//! of `(code, lag)` arrivals.
//!
//! This module is `no_std` (it only uses [`Chirp`] + [`matched_filter`]).

#[cfg(not(feature = "std"))]
use alloc::vec::Vec;

use crate::chirp::{matched_filter, Chirp, Detection};
use crate::Sample;

/// A single chirp code: a linear sweep with a direction and a frequency band.
/// Two codes are quasi-orthogonal when they differ in sweep direction and/or
/// occupy sufficiently separated bands.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChirpCode {
    /// Low frequency of the sweep (Hz).
    pub f_lo: f32,
    /// High frequency of the sweep (Hz).
    pub f_hi: f32,
    /// `true` = up-sweep (f_lo -> f_hi), `false` = down-sweep (f_hi -> f_lo).
    pub up: bool,
    /// Duration (seconds).
    pub dur_s: f32,
    /// Sample rate (Hz).
    pub sample_rate: f32,
}

impl ChirpCode {
    /// Render this code's template (Hann-tapered, like the ordinary preamble).
    pub fn render(&self) -> Vec<Sample> {
        let chirp = if self.up {
            Chirp::new(self.f_lo, self.f_hi, self.dur_s, self.sample_rate)
        } else {
            Chirp::new(self.f_hi, self.f_lo, self.dur_s, self.sample_rate)
        };
        chirp.to_vec()
    }

    /// Number of samples this code occupies.
    pub fn len(&self) -> usize {
        Chirp::new(self.f_lo, self.f_hi, self.dur_s, self.sample_rate).len()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

/// Build a set of `n` quasi-orthogonal chirp codes spanning `[f_lo, f_hi]`.
///
/// The strategy: alternate sweep direction and split the band into overlapping
/// halves so adjacent codes differ in *both* direction and dominant band — the
/// two cheapest ways to drive cross-correlation down for linear chirps. With
/// `n <= 4` over a ~1–8 kHz band this keeps cross-correlation well below the
/// autocorrelation peak (validated by the bank's separation tests).
pub fn chirp_code_set(
    n: usize,
    f_lo: f32,
    f_hi: f32,
    dur_s: f32,
    sample_rate: f32,
) -> Vec<ChirpCode> {
    let mut codes = Vec::with_capacity(n);
    let mid = 0.5 * (f_lo + f_hi);
    // A little band overlap keeps each code wideband (sharp autocorrelation)
    // while still biasing different codes toward different halves.
    let overlap = 0.15 * (f_hi - f_lo);
    for i in 0..n {
        let up = i % 2 == 0;
        // Even codes lean low-band, odd codes lean high-band; alternating with
        // direction so code 0 (up, low) and code 1 (down, high) are maximally
        // separated, code 2 (up, high) and code 3 (down, low) fill the corners.
        let high_band = (i / 2) % 2 == 1;
        let (lo, hi) = if high_band {
            ((mid - overlap).max(f_lo), f_hi)
        } else {
            (f_lo, (mid + overlap).min(f_hi))
        };
        codes.push(ChirpCode {
            f_lo: lo,
            f_hi: hi,
            up,
            dur_s,
            sample_rate,
        });
    }
    codes
}

/// A bank of matched filters, one per chirp code. Built once from a code set and
/// reused across received buffers.
pub struct CodeBank {
    templates: Vec<Vec<Sample>>,
}

impl CodeBank {
    /// Build a bank from a set of codes (rendering each template once).
    pub fn new(codes: &[ChirpCode]) -> Self {
        Self {
            templates: codes.iter().map(|c| c.render()).collect(),
        }
    }

    /// Number of codes in the bank.
    pub fn len(&self) -> usize {
        self.templates.len()
    }

    pub fn is_empty(&self) -> bool {
        self.templates.is_empty()
    }

    /// Correlate `rx` against every code, returning one [`Detection`] per code
    /// (indexed by code). The caller decides which are genuine via
    /// [`Detection::is_detected`].
    pub fn detect_all(&self, rx: &[Sample]) -> Vec<Detection> {
        self.templates
            .iter()
            .map(|t| matched_filter(rx, t))
            .collect()
    }

    /// Detect only code `index`.
    pub fn detect(&self, rx: &[Sample], index: usize) -> Detection {
        matched_filter(rx, &self.templates[index])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FS: f32 = 48_000.0;

    fn add_at(buf: &mut Vec<Sample>, signal: &[Sample], offset: usize) {
        if buf.len() < offset + signal.len() {
            buf.resize(offset + signal.len(), 0.0);
        }
        for (i, &s) in signal.iter().enumerate() {
            buf[offset + i] += s;
        }
    }

    #[test]
    fn each_code_autocorrelates_sharply() {
        let codes = chirp_code_set(4, 1000.0, 8000.0, 0.040, FS);
        let bank = CodeBank::new(&codes);
        for (i, code) in codes.iter().enumerate() {
            let tmpl = code.render();
            let mut rx = vec![0.0f32; 500];
            add_at(&mut rx, &tmpl, 500);
            rx.extend(core::iter::repeat_n(0.0, 500));
            let det = bank.detect(&rx, i);
            assert_eq!(det.lag, 500, "code {i} timing off");
            assert!(
                det.peak > 0.95,
                "code {i} weak autocorrelation: {}",
                det.peak
            );
        }
    }

    #[test]
    fn distinct_codes_have_low_cross_correlation() {
        // The whole point: code j's template should NOT light up code i's filter
        // as strongly as its own autocorrelation peak.
        let codes = chirp_code_set(4, 1000.0, 8000.0, 0.040, FS);
        let bank = CodeBank::new(&codes);
        for j in 0..codes.len() {
            let tmpl = codes[j].render();
            let mut rx = vec![0.0f32; 300];
            add_at(&mut rx, &tmpl, 300);
            rx.extend(core::iter::repeat_n(0.0, 300));
            let dets = bank.detect_all(&rx);
            let own = dets[j].peak;
            for (i, det) in dets.iter().enumerate() {
                if i == j {
                    continue;
                }
                assert!(
                    det.peak < own * 0.6,
                    "code {i} cross-correlates with code {j} too strongly: {} vs own {}",
                    det.peak,
                    own
                );
            }
        }
    }

    #[test]
    fn two_overlapped_codes_are_both_detected_and_separated() {
        // Two senders' chirps arrive overlapped in one buffer at different lags.
        // The bank must find BOTH codes, each at its own lag, and a single-code
        // detector must not be fooled by the foreign code.
        let codes = chirp_code_set(4, 1000.0, 8000.0, 0.040, FS);
        let bank = CodeBank::new(&codes);

        let a = codes[0].render();
        let b = codes[1].render();
        let mut rx = vec![0.0f32; 200];
        add_at(&mut rx, &a, 200); // code 0 at lag 200
        add_at(&mut rx, &b, 200 + 64); // code 1 overlaps, lag 264
        rx.extend(core::iter::repeat_n(0.0, 400));

        let dets = bank.detect_all(&rx);
        assert!(
            dets[0].is_detected(0.2, 3.0),
            "code 0 missed: {:?}",
            dets[0]
        );
        assert!(
            dets[1].is_detected(0.2, 3.0),
            "code 1 missed: {:?}",
            dets[1]
        );
        assert_eq!(dets[0].lag, 200, "code 0 lag wrong");
        assert_eq!(dets[1].lag, 264, "code 1 lag wrong");
        // Codes 2 and 3 are absent; they must not falsely fire above 0 strongly.
        assert!(dets[0].peak > dets[2].peak, "code 0 should dominate code 2");
        assert!(dets[1].peak > dets[3].peak, "code 1 should dominate code 3");
    }

    #[test]
    fn single_code_receiver_rejects_foreign_code() {
        // A receiver listening only for code 1 must NOT detect a buffer that
        // contains only code 0.
        let codes = chirp_code_set(4, 1000.0, 8000.0, 0.040, FS);
        let bank = CodeBank::new(&codes);
        let a = codes[0].render();
        let mut rx = vec![0.0f32; 256];
        add_at(&mut rx, &a, 256);
        rx.extend(core::iter::repeat_n(0.0, 256));
        let det = bank.detect(&rx, 1);
        assert!(
            !det.is_detected(0.5, 3.0),
            "code-1 filter falsely fired on code-0-only buffer: {:?}",
            det
        );
    }
}
