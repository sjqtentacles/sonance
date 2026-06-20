//! The sans-IO codec core — the deterministic, unit-tested heart of sonance.
//!
//! [`Encoder`] is a pure function: bytes + profile -> PCM samples. [`Decoder`]
//! is a sans-IO state machine you drive by pushing PCM chunks; it emits decoded
//! messages. Neither touches audio hardware, threads, or the clock, so the
//! whole thing is exhaustively testable by piping `Encoder` output through the
//! deterministic channel simulator into `Decoder`.
//!
//! Frame-on-the-air layout:
//! ```text
//!   [ chirp preamble ] [ S&C training symbol ] [ OFDM data symbols... ]
//! ```
//! The chirp gives sharp timing (Spike 0), the S&C symbol gives fractional CFO,
//! and the data symbols carry the framed payload. As of M2 the framed bytes
//! (header + payload + CRC32) are protected by a soft-decision LDPC inner code
//! and a block interleaver before modulation, so burst errors and deep fades
//! become correctable: the decoder carries LLRs all the way to `decode_ms`.

use sonance_dsp::chirp::matched_filter;
use sonance_dsp::ofdm::{OfdmDemod, OfdmMod, OfdmPlan};
use sonance_dsp::qam::Qam;
use sonance_dsp::sync::{correct_cfo, schmidl_cox_estimate, schmidl_cox_preamble};
use sonance_dsp::Sample;
use sonance_link::fec::{self, CodeRate};
use sonance_link::framing::{decode_frame, decode_header, encode_frame, framed_len, FrameError};
use sonance_link::interleave::Interleaver;

use crate::profile::Profile;

/// Default chirp matched-filter acquisition thresholds: `(absolute peak,
/// peak/mean ratio)`. The AWGN-tuned values; the single source of truth shared
/// by the decoder, the stream receiver, and the Auto sounding probe so the live
/// acquisition bar can't drift apart between paths. Real rooms (speaker rolloff,
/// multipath, mic noise floor) weaken the normalized correlation, so the live
/// receiver may lower these to keep acquiring.
pub const DEFAULT_DETECT: (f32, f32) = (0.12, 3.0);

/// Length of the Schmidl-Cox training symbol (must be even). Sized to the
/// profile FFT for convenience.
fn sc_len(plan: &OfdmPlan) -> usize {
    plan.nfft
}

/// Encodes bytes into real PCM for a given profile. Cheap to construct; reuse
/// across messages on the same profile.
pub struct Encoder {
    profile: Profile,
    plan: OfdmPlan,
    modulator: OfdmMod,
    rate: CodeRate,
    interleaver: Interleaver,
}

impl Encoder {
    pub fn new(profile: Profile) -> Self {
        Self::with_rate(profile, profile.qam(), profile.code_rate())
    }

    /// Build an encoder for `profile` but with an explicit `(qam, rate)`
    /// operating point instead of the profile's fixed defaults. This is the
    /// adaptive path: the `Auto` profile probes the channel, selects a
    /// [`RateRung`](sonance_link::rate::RateRung), and constructs both ends at
    /// that rung. The `profile` byte still travels in the header for framing.
    pub fn with_rate(profile: Profile, qam: Qam, rate: CodeRate) -> Self {
        let plan = profile.ofdm_plan();
        let modulator = OfdmMod::new(plan.clone(), qam);
        let interleaver = Interleaver::new(rate.coded_bits_per_block());
        Self {
            profile,
            plan,
            modulator,
            rate,
            interleaver,
        }
    }

    pub fn profile(&self) -> Profile {
        self.profile
    }

    /// Encode `payload` into PCM samples (preamble + training + data symbols),
    /// normalized so the peak amplitude is ~`level` (default 0.7 leaves
    /// headroom). Deterministic.
    pub fn encode(&self, payload: &[u8]) -> Vec<Sample> {
        self.encode_at_level(payload, 0.7)
    }

    pub fn encode_at_level(&self, payload: &[u8], level: f32) -> Vec<Sample> {
        let frame = encode_frame(self.profile.wire_id(), payload);

        // Inner FEC: LDPC-encode the framed bytes into coded bits, then
        // interleave each codeword block so bursts/fades scatter into isolated
        // (correctable) bit errors.
        let coded = fec::encode_bits(self.rate, &frame);
        let nblock = self.rate.coded_bits_per_block();
        let mut bits: Vec<u8> = Vec::with_capacity(coded.len());
        for block in coded.chunks(nblock) {
            debug_assert_eq!(block.len(), nblock);
            bits.extend_from_slice(&self.interleaver.interleave(block));
        }

        // Pad bits up to a whole number of OFDM symbols.
        let bps = self.modulator.bits_per_symbol();
        let rem = bits.len() % bps;
        if rem != 0 {
            bits.extend(core::iter::repeat_n(0u8, bps - rem));
        }

        // Preamble chirp (built and leveled separately from the data body —
        // see the normalization note below).
        let mut preamble: Vec<Sample> = self.profile.chirp_template();

        // Schmidl-Cox training symbol (a CP then two identical halves).
        let sc = schmidl_cox_preamble(sc_len(&self.plan), self.plan.k_lo, self.plan.k_hi);
        let cp = self.plan.cp;
        for i in 0..cp {
            preamble.push(sc[sc.len() - cp + i]);
        }
        preamble.extend_from_slice(&sc);

        // Data (OFDM) symbols, built into their own buffer.
        let mut body: Vec<Sample> = Vec::new();
        for chunk in bits.chunks(bps) {
            self.modulator.modulate_symbol(chunk, &mut body);
        }

        // Normalize the preamble and the OFDM body to the same *peak* level
        // **independently**. This matters a lot: OFDM has a high peak-to-average
        // ratio (~10-13 dB) while the chirp is near-constant-envelope, so if we
        // peak-normalized the concatenation as one block the chirp would hog the
        // amplitude budget and the data body would be transmitted ~30 dB weaker
        // in *average* power — exactly the SNR a real AGC (which tracks peaks)
        // would deliver to the payload. Leveling each section to the same peak
        // gives the data body the full headroom, matching what a transmitter
        // with per-section gain would do and keeping the payload Es/N0 high.
        let norm_to_peak = |buf: &mut [Sample]| {
            let peak = buf.iter().fold(0.0f32, |m, &v| m.max(v.abs())).max(1e-9);
            let g = level / peak;
            for s in buf.iter_mut() {
                *s *= g;
            }
        };
        norm_to_peak(&mut preamble);
        norm_to_peak(&mut body);

        let mut out = Vec::with_capacity(preamble.len() + body.len());
        out.extend_from_slice(&preamble);
        out.extend_from_slice(&body);
        out
    }

    /// Number of OFDM data symbols a payload of `n` bytes will occupy
    /// (after FEC expansion).
    pub fn n_data_symbols(&self, n: usize) -> usize {
        let total_bits = fec::coded_bits_len(self.rate, framed_len(n));
        let bps = self.modulator.bits_per_symbol();
        total_bits.div_ceil(bps)
    }
}

/// Events emitted by the decoder.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Event {
    /// A complete, CRC-validated message was decoded.
    Decoded(Vec<u8>),
    /// A frame was detected but failed to decode (reported, never silent).
    Failed(FrameError),
}

/// Sans-IO decoder. Push PCM with [`Decoder::push`]; drain [`Event`]s with
/// [`Decoder::next_event`].
///
/// M1 decoder strategy: buffer pushed samples, run the chirp matched filter to
/// find the preamble, use S&C to estimate CFO, then demodulate the fixed-length
/// data symbols and frame-decode. It is a one-shot acquire-per-buffer model;
/// the streaming/continuous state machine is hardened in M2.
pub struct Decoder {
    profile: Profile,
    plan: OfdmPlan,
    demod: OfdmDemod,
    rate: CodeRate,
    interleaver: Interleaver,
    buf: Vec<Sample>,
    events: std::collections::VecDeque<Event>,
    chirp_template: Vec<Sample>,
    /// Buffer length at the last detection scan. We only re-run the (whole-
    /// buffer) chirp matched filter once at least one OFDM symbol of *new*
    /// samples has arrived, so `push` stays amortized-linear instead of O(n²)
    /// when fed in tiny chunks.
    scanned_len: usize,
    /// When false, fall back to stateless per-symbol channel re-estimation
    /// (no fixed-reference pilot offset tracking). Used only to A/B the
    /// tracker's contribution in tests/sweeps; production decode keeps it on.
    track: bool,
    /// Chirp matched-filter acquisition thresholds: `(absolute peak, peak/mean
    /// ratio)`. Defaults to `(0.12, 3.0)` — the AWGN-tuned values. Real rooms
    /// (speaker rolloff, multipath, mic noise floor) weaken the normalized
    /// correlation, so the live receiver can lower these to keep acquiring.
    detect_abs: f32,
    detect_ratio: f32,
}

impl Decoder {
    pub fn new(profile: Profile) -> Self {
        Self::with_rate(profile, profile.qam(), profile.code_rate())
    }

    /// Build a decoder for `profile` with an explicit `(qam, rate)` operating
    /// point — the receive side of the adaptive [`Auto`](Profile::Auto) path.
    /// Must match the rung the transmitter encoded at.
    pub fn with_rate(profile: Profile, qam: Qam, rate: CodeRate) -> Self {
        let plan = profile.ofdm_plan();
        let demod = OfdmDemod::new(plan.clone(), qam);
        let chirp_template = profile.chirp_template();
        let interleaver = Interleaver::new(rate.coded_bits_per_block());
        Self {
            profile,
            plan,
            demod,
            rate,
            interleaver,
            buf: Vec::new(),
            events: std::collections::VecDeque::new(),
            chirp_template,
            scanned_len: 0,
            // The fixed-reference pilot offset tracker measurably hurts at low
            // SNR (a noisy symbol-0 reference) without beating per-symbol
            // channel re-estimation at the operating points we measured, so the
            // default decode path uses stateless re-estimation. The tracker
            // remains available via `set_tracking(true)` for experiments.
            track: false,
            detect_abs: DEFAULT_DETECT.0,
            detect_ratio: DEFAULT_DETECT.1,
        }
    }

    pub fn profile(&self) -> Profile {
        self.profile
    }

    /// **Experimental / diagnostic** test hook: toggle the per-symbol pilot
    /// offset tracker. With it off (the production default) the decoder uses
    /// stateless per-symbol channel re-estimation only. The tracker is not used
    /// on the production decode path — it measurably hurt at the operating
    /// points we measured — and is retained solely for the A/B diagnostics in
    /// `tests/r1_tracking.rs`.
    #[doc(hidden)]
    pub fn set_tracking(&mut self, on: bool) {
        self.track = on;
    }

    /// Override the chirp acquisition thresholds: `abs` is the minimum absolute
    /// normalized-correlation peak, `ratio` how far that peak must exceed the
    /// local mean. Defaults are `(0.12, 3.0)`. Lower them when decoding a weak
    /// over-the-air signal (real speaker/mic paths attenuate the correlation),
    /// at the cost of more false-positive acquisitions on noise.
    pub fn set_detect_threshold(&mut self, abs: f32, ratio: f32) {
        self.detect_abs = abs;
        self.detect_ratio = ratio;
    }

    /// Feed PCM samples (any chunking). Triggers decode attempts when enough
    /// data is buffered.
    pub fn push(&mut self, pcm: &[Sample]) {
        self.buf.extend_from_slice(pcm);
        self.try_decode();
    }

    /// Visualization tap: locate the first frame in `pcm`, align it exactly as
    /// the decode path does (chirp + Schmidl-Cox training + coarse CFO), and
    /// return the equalized data-carrier constellation of its first data symbol
    /// as `(re, im)` pairs (pilots excluded). Empty if no frame is found or the
    /// buffer is too short. Pure readout — does not touch decoder state — so a
    /// UI can call it on the same captured audio it feeds to [`Self::push`].
    pub fn constellation(&self, pcm: &[Sample]) -> Vec<(f32, f32)> {
        let chirp_len = self.chirp_template.len();
        let sc_total = self.plan.cp + sc_len(&self.plan);
        let sym_len = self.plan.symbol_len();
        if pcm.len() < chirp_len + sc_total + sym_len {
            return Vec::new();
        }
        let det = matched_filter(pcm, &self.chirp_template);
        if !det.is_detected(self.detect_abs, self.detect_ratio) {
            return Vec::new();
        }
        let sc_start = det.lag + chirp_len;
        let data_start = sc_start + sc_total;
        if data_start + sym_len > pcm.len() {
            return Vec::new();
        }
        let sc = schmidl_cox_estimate(pcm, sc_start + self.plan.cp, sc_len(&self.plan));
        let mut work: Vec<Sample> = pcm[data_start..].to_vec();
        const CFO_CORRECT_FLOOR: f32 = 5e-5;
        if sc.cfo_cycles_per_sample.abs() > CFO_CORRECT_FLOOR {
            correct_cfo(&mut work, sc.cfo_cycles_per_sample);
        }
        if work.len() < sym_len {
            return Vec::new();
        }
        self.demod.equalized_data_iq(&work[..sym_len])
    }

    /// Force a final decode attempt on whatever is buffered, bypassing the
    /// detection cadence. Call this when the input stream ends (a finite
    /// source/file) so a frame sitting in the last sub-symbol of samples isn't
    /// missed just because too few *new* samples arrived to trigger a scan.
    pub fn flush(&mut self) {
        self.scanned_len = 0;
        self.try_decode();
    }

    /// Pop the next decoder event, if any.
    pub fn next_event(&mut self) -> Option<Event> {
        self.events.pop_front()
    }

    /// Convenience: pop the next successfully decoded message.
    pub fn next_message(&mut self) -> Option<Vec<u8>> {
        while let Some(ev) = self.events.pop_front() {
            if let Event::Decoded(m) = ev {
                return Some(m);
            }
        }
        None
    }

    fn try_decode(&mut self) {
        let chirp_len = self.chirp_template.len();
        let sc_total = self.plan.cp + sc_len(&self.plan);
        // Need at least preamble + training + one data symbol to bother.
        let min_needed = chirp_len + sc_total + self.plan.symbol_len();
        if self.buf.len() < min_needed {
            return;
        }

        // Detection cadence: re-running the whole-buffer matched filter on
        // every push is O(n²) when fed tiny chunks. Once the buffer is large
        // (i.e. we've been listening a while without locking onto a frame), we
        // throttle scans to at most once per OFDM symbol of *new* samples.
        // While the buffer is still small (the common one-shot case: push a
        // single message, then read it), we always scan so the documented
        // `push(&pcm); next_message()` pattern works without an explicit flush.
        let large = self.buf.len() > 8 * min_needed;
        if large && self.buf.len() < self.scanned_len + self.plan.symbol_len() {
            return;
        }
        self.scanned_len = self.buf.len();

        // Bound the matched-filter search to a leading window rather than the
        // whole buffer. In a continuous stream the next preamble sits at (or
        // just after) the front of the buffer — we `advance_past` each decoded
        // frame, so consumed audio is dropped. Scanning a window of one frame's
        // worth keeps acquisition O(window) per scan instead of O(buffer),
        // which is what makes back-to-back fountain frames decode in real time.
        // If no chirp is found in the window, the not-detected branch below
        // slides the window forward by dropping leading samples.
        let search_window = (min_needed + self.plan.symbol_len()).min(self.buf.len());

        // Run the chirp matched filter over the leading window.
        let det = matched_filter(&self.buf[..search_window], &self.chirp_template);
        if !det.is_detected(self.detect_abs, self.detect_ratio) {
            // No preamble in the searched window. Slide the window forward by
            // dropping the part we've definitively cleared, keeping a one-chirp
            // overlap so a preamble straddling the window edge isn't skipped.
            // This bounds memory and per-scan cost without ever stepping over a
            // frame that begins just past the current window.
            if self.buf.len() > search_window {
                let drop = search_window.saturating_sub(2 * chirp_len);
                if drop > 0 {
                    self.buf.drain(..drop);
                    self.scanned_len = self.scanned_len.saturating_sub(drop);
                }
            }
            return;
        }

        // Frame starts at the chirp; data starts after chirp + training symbol.
        let chirp_start = det.lag;
        let sc_start = chirp_start + chirp_len;
        let data_start = sc_start + sc_total;

        // The detection lag can land deep in the search window, so the training
        // symbol + first data symbol may not have arrived yet (especially under
        // SFO, where resampling shifts sample positions). Wait for more samples
        // rather than slicing past the buffer end.
        if data_start + self.plan.symbol_len() > self.buf.len() {
            return;
        }

        // S&C CFO estimate on the training symbol (skip its CP). The fine
        // residual CFO/SFO is tracked per-symbol by the pilot offset tracker
        // inside `demodulate_symbol_soft_tracked`; this coarse estimate is
        // applied up front so the per-symbol tracker stays inside its ±π
        // unambiguous capture range over a long frame.
        let sc = schmidl_cox_estimate(&self.buf, sc_start + self.plan.cp, sc_len(&self.plan));

        let sym_len = self.plan.symbol_len();
        // Work on a CFO-corrected copy of the data region so `self.buf` stays
        // intact across re-entries (the decoder may return early to await more
        // samples and re-run from `data_start`). Phase is referenced to
        // `data_start`; the per-symbol tracker handles the residual.
        // Only apply the coarse correction when the estimate is clearly a real
        // offset, not noise. The analytic-signal reconstruction is mildly lossy,
        // so for the near-zero estimates typical at low SNR (|cfo| ~ 1e-6) we
        // skip it and let per-symbol channel estimation absorb the residual;
        // above the noise floor the correction's benefit dominates.
        const CFO_CORRECT_FLOOR: f32 = 5e-5;
        let mut work: Vec<Sample> = self.buf[data_start..].to_vec();
        if sc.cfo_cycles_per_sample.abs() > CFO_CORRECT_FLOOR {
            correct_cfo(&mut work, sc.cfo_cycles_per_sample);
        }
        // Derive bits/symbol from the *demodulator's* actual QAM, not the
        // profile default: under `Auto` the demod is built at a negotiated rung
        // whose QAM differs from `profile.qam()`.
        let bps = self.demod.bits_per_symbol();
        let nblock = self.rate.coded_bits_per_block();
        let kb = self.rate.data_bytes_per_block();

        // Fresh packet => clear the per-symbol tracking reference.
        self.demod.reset_tracking();

        // Collect soft LLRs symbol by symbol. Decode block 0 first to read the
        // header, which tells us the total frame length and thus block count.
        let mut llrs: Vec<f32> = Vec::new();
        let mut sym_idx = 0usize;
        let mut total_blocks: Option<usize> = None;
        let mut framed_total: Option<usize> = None;
        // Cache block 0's decoded data so we don't LDPC-decode it twice (once to
        // read the header, again in the final assembly) — a meaningful saving
        // for the short single/double-block frames the fountain transport emits.
        let mut block0_data: Option<Vec<u8>> = None;

        loop {
            let s = sym_idx * sym_len;
            let e = s + sym_len;
            if e > work.len() {
                return; // wait for more samples
            }
            let sym_llrs = if self.track {
                self.demod.demodulate_symbol_soft_tracked(&work[s..e])
            } else {
                self.demod.demodulate_symbol_soft(&work[s..e])
            };
            debug_assert_eq!(sym_llrs.len(), bps);
            llrs.extend_from_slice(&sym_llrs);
            sym_idx += 1;

            // Once we have block 0's LLRs, decode it to read the header.
            if total_blocks.is_none() && llrs.len() >= nblock {
                let block0 = self.deinterleave_block(&llrs[..nblock]);
                let data0 = fec::decode_llrs(self.rate, &block0, kb, 50);
                match decode_header(&data0) {
                    Ok(h) => {
                        let ft = framed_len(h.payload_len as usize);
                        framed_total = Some(ft);
                        total_blocks = Some(ft.div_ceil(kb).max(1));
                        block0_data = Some(data0);
                    }
                    Err(e) => {
                        // Bad header => false chirp detection or unrecoverable
                        // corruption. Report and advance past the preamble.
                        self.events.push_back(Event::Failed(e));
                        self.advance_past(chirp_start + chirp_len);
                        return;
                    }
                }
            }

            if let (Some(nb), Some(ft)) = (total_blocks, framed_total) {
                let needed_llrs = nb * nblock;
                if llrs.len() >= needed_llrs {
                    // De-interleave + LDPC-decode every block, concatenate data.
                    // Block 0 was already decoded to read the header; reuse it.
                    let mut data: Vec<u8> = Vec::with_capacity(nb * kb);
                    for b in 0..nb {
                        if b == 0 {
                            if let Some(d0) = &block0_data {
                                data.extend_from_slice(d0);
                                continue;
                            }
                        }
                        let block = self.deinterleave_block(&llrs[b * nblock..(b + 1) * nblock]);
                        let d = fec::decode_llrs(self.rate, &block, kb, 50);
                        data.extend_from_slice(&d);
                    }
                    data.truncate(ft);
                    match decode_frame(&data) {
                        Ok(payload) => self.events.push_back(Event::Decoded(payload)),
                        Err(e) => self.events.push_back(Event::Failed(e)),
                    }
                    let consumed = data_start + sym_idx * sym_len;
                    self.advance_past(consumed);
                    return;
                }
            }

            // Safety bound: don't spin forever on a giant declared length.
            if sym_idx > 1_000_000 {
                return;
            }
        }
    }

    /// De-interleave one codeword block's worth of LLRs.
    fn deinterleave_block(&self, block: &[f32]) -> Vec<f32> {
        debug_assert_eq!(block.len(), self.interleaver.len());
        self.interleaver.deinterleave(block)
    }

    /// Drop `n` samples from the front of the buffer (consumed/garbage).
    fn advance_past(&mut self, n: usize) {
        let n = n.min(self.buf.len());
        self.buf.drain(..n);
        self.scanned_len = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_detect_matches_the_legacy_literals() {
        // Value-preservation guard for the de-dup: the single source of truth
        // must equal the hand-copied (0.12, 3.0) pairs it replaces across
        // auto.rs / stream.rs / the decoder defaults. If anyone changes the
        // acquisition bar, they change it here, once.
        assert_eq!(DEFAULT_DETECT, (0.12, 3.0));
    }

    #[test]
    fn ideal_channel_byte_exact_balanced() {
        // The first end-to-end "green": Encoder -> (no channel) -> Decoder
        // recovers the exact bytes.
        let enc = Encoder::new(Profile::Balanced);
        let dec_profile = Profile::Balanced;
        let pcm = enc.encode(b"hello over sound");

        let mut dec = Decoder::new(dec_profile);
        dec.push(&pcm);
        assert_eq!(
            dec.next_message().as_deref(),
            Some(&b"hello over sound"[..])
        );
    }

    #[test]
    fn ideal_channel_various_payloads() {
        let enc = Encoder::new(Profile::Balanced);
        for payload in [
            &b""[..],
            &b"x"[..],
            &b"The quick brown fox jumps over the lazy dog."[..],
        ] {
            let pcm = enc.encode(payload);
            let mut dec = Decoder::new(Profile::Balanced);
            dec.push(&pcm);
            assert_eq!(
                dec.next_message().as_deref(),
                Some(payload),
                "failed for payload len {}",
                payload.len()
            );
        }
    }

    #[test]
    fn chunked_push_still_decodes() {
        // Pushing in arbitrary small chunks must not change the result.
        let enc = Encoder::new(Profile::Balanced);
        let pcm = enc.encode(b"chunked feed test");
        let mut dec = Decoder::new(Profile::Balanced);
        for chunk in pcm.chunks(101) {
            dec.push(chunk);
        }
        assert_eq!(
            dec.next_message().as_deref(),
            Some(&b"chunked feed test"[..])
        );
    }

    #[test]
    fn detect_threshold_gates_acquisition() {
        // The chirp matched filter is very robust (high processing gain), so in
        // practice the acquisition threshold rarely blocks a real frame — but it
        // MUST be the single, overridable gate so the live receiver can trade
        // false-positive risk for sensitivity. Contract: a clean frame whose
        // chirp peak is `p` decodes at the default threshold, is rejected when
        // the absolute threshold is raised above `p`, and decodes again once the
        // threshold is lowered back under `p`.
        let enc = Encoder::new(Profile::Balanced);
        let pcm = enc.encode(b"threshold gate test");

        // Measure the actual chirp peak for this frame so the test is robust to
        // codec tuning rather than hard-coding a magic number.
        let (f0, f1, dur) = Profile::Balanced.preamble();
        let chirp =
            sonance_dsp::chirp::Chirp::new(f0, f1, dur, crate::profile::SAMPLE_RATE).to_vec();
        let peak = sonance_dsp::chirp::matched_filter(&pcm, &chirp).peak;
        assert!(
            peak > 0.2,
            "unexpectedly weak clean-frame chirp peak {peak}"
        );

        // Default threshold: decodes.
        let mut def = Decoder::new(Profile::Balanced);
        def.push(&pcm);
        assert_eq!(
            def.next_message().as_deref(),
            Some(&b"threshold gate test"[..]),
            "default decoder failed to acquire a clean frame"
        );

        // Raised above the frame's peak: rejected (no acquisition at all).
        let mut strict = Decoder::new(Profile::Balanced);
        strict.set_detect_threshold(peak + 0.05, 3.0);
        strict.push(&pcm);
        assert_eq!(
            strict.next_message(),
            None,
            "raised-threshold decoder still acquired a sub-threshold frame"
        );

        // Lowered well under the peak: the live-receiver setting, still decodes.
        let mut lenient = Decoder::new(Profile::Balanced);
        lenient.set_detect_threshold(0.05, 2.0);
        lenient.push(&pcm);
        assert_eq!(
            lenient.next_message().as_deref(),
            Some(&b"threshold gate test"[..]),
            "lowered-threshold decoder failed to acquire a clean frame"
        );
    }

    #[test]
    fn leading_silence_and_noise_then_frame() {
        // A real receiver hears silence/garbage before the frame; the chirp
        // detector must still find it.
        let enc = Encoder::new(Profile::Balanced);
        let pcm = enc.encode(b"after the silence");
        let mut feed = vec![0.0f32; 5000];
        // a little low-level noise
        let mut rng = sonance_testutil::Lcg::new(999);
        for v in feed.iter_mut() {
            *v = rng.next_unit() * 0.0005;
        }
        feed.extend_from_slice(&pcm);

        let mut dec = Decoder::new(Profile::Balanced);
        dec.push(&feed);
        assert_eq!(
            dec.next_message().as_deref(),
            Some(&b"after the silence"[..])
        );
    }
}
