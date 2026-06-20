//! Successive-interference-cancellation (SIC) receiver for *overlapped-body*
//! multi-sender decode (Workstream D).
//!
//! [`crate::cdma`] separates colliding **preambles** (who is talking, and
//! when), and the shipping [`MultiStreamReceiver`](crate::MultiStreamReceiver)
//! demuxes senders that are time/frequency-disjoint at the OFDM body. Neither
//! decodes two *bodies that occupy the same samples*. This module does.
//!
//! The classic SIC loop, against a (near-)linear channel:
//!   1. Decode the strongest frame from the composite (the standard
//!      [`Decoder`] already locks the strongest preamble first).
//!   2. **Reconstruct** that sender's transmitted PCM by re-encoding the
//!      decoded payload, locate it in the composite (chirp matched filter), and
//!      estimate its scalar amplitude by least squares over the aligned span.
//!   3. **Subtract** the scaled, aligned reconstruction from the composite.
//!   4. Decode the residual — the next-strongest sender, now interference-free.
//!
//! This is exact only when the per-sender channel is (close to) a delayed,
//! scaled copy of the transmitted signal — i.e. AWGN / direct-path. Under heavy
//! reverb the reconstruction mismatch leaves residue, which is why the headline
//! over-the-room gate stays behind `experimental`. The clean-failure contract
//! still holds: a layer that fails to decode simply isn't returned, and a
//! payload is only emitted when the codec's own CRC accepts it, so SIC never
//! fabricates bytes.

use sonance_dsp::chirp::matched_filter;
use sonance_dsp::Sample;

use crate::codec::{Decoder, Encoder, Event};
use crate::profile::Profile;

/// One recovered layer plus where/how strong it was found.
#[derive(Clone, Debug)]
pub struct SicLayer {
    /// The decoded payload bytes.
    pub payload: Vec<u8>,
    /// Sample offset of this frame's preamble in the composite buffer.
    pub lag: usize,
    /// Estimated linear amplitude of the reconstruction at that offset.
    pub gain: f32,
}

/// Result of a SIC pass.
#[derive(Clone, Debug, Default)]
pub struct SicResult {
    /// Recovered payloads, strongest-first (decode order).
    pub payloads: Vec<Vec<u8>>,
    /// Per-layer detail (lag/gain), strongest-first.
    pub layers: Vec<SicLayer>,
}

/// A successive-interference-cancellation receiver.
pub struct SicReceiver {
    profile: Profile,
    enc: Encoder,
    chirp: Vec<Sample>,
}

impl SicReceiver {
    /// Build a SIC receiver for `profile`, caching the encoder and chirp
    /// template used to reconstruct and align each cancelled layer.
    pub fn new(profile: Profile) -> Self {
        Self {
            profile,
            enc: Encoder::new(profile),
            chirp: profile.chirp_template(),
        }
    }

    /// Decode the single strongest frame currently present in `buf`, if any.
    fn decode_one(&self, buf: &[Sample]) -> Option<Vec<u8>> {
        let mut dec = Decoder::new(self.profile);
        dec.push(buf);
        dec.flush();
        while let Some(ev) = dec.next_event() {
            if let Event::Decoded(m) = ev {
                return Some(m);
            }
        }
        None
    }

    /// Reconstruct sender PCM from a decoded `payload`, find its alignment in
    /// `buf` via the chirp preamble, estimate its amplitude by least squares,
    /// and subtract it in place. Returns the `(lag, gain)` used.
    fn cancel(&self, buf: &mut [Sample], payload: &[u8]) -> Option<(usize, f32)> {
        let recon = self.enc.encode(payload);
        if recon.is_empty() {
            return None;
        }

        // Locate the reconstruction's preamble in the composite. The chirp lag
        // is the start of the frame; that's the offset we align the whole
        // reconstruction to.
        let det = matched_filter(buf, &self.chirp);
        let lag = det.lag;
        if lag + recon.len() > buf.len() {
            // Reconstruction would run off the end — alignment is implausible.
            return None;
        }

        // Least-squares scalar gain g minimizing ||buf[lag..] - g*recon||²:
        //   g = <buf, recon> / <recon, recon>  over the overlap.
        let span = &buf[lag..lag + recon.len()];
        let mut dot = 0.0f32;
        let mut energy = 0.0f32;
        for (b, r) in span.iter().zip(&recon) {
            dot += b * r;
            energy += r * r;
        }
        if energy <= f32::EPSILON {
            return None;
        }
        let gain = dot / energy;
        // A near-zero or negative correlation means the reconstruction doesn't
        // actually sit here — don't subtract garbage.
        if gain <= 0.05 {
            return None;
        }

        for (b, r) in buf[lag..lag + recon.len()].iter_mut().zip(&recon) {
            *b -= gain * r;
        }
        Some((lag, gain))
    }

    /// Run up to `max_layers` of successive cancellation over `rx`, returning
    /// every payload the codec's CRC accepted, strongest-first.
    pub fn recover(&mut self, rx: &[Sample], max_layers: usize) -> SicResult {
        let mut buf = rx.to_vec();
        let mut result = SicResult::default();
        let mut seen: Vec<Vec<u8>> = Vec::new();

        for _ in 0..max_layers {
            let Some(payload) = self.decode_one(&buf) else {
                break;
            };
            // The residual can still re-decode an already-recovered layer if
            // cancellation was imperfect; don't double-count it.
            if seen.contains(&payload) {
                // Try to cancel it again to clean up, but stop if we can't make
                // progress.
                if self.cancel(&mut buf, &payload).is_none() {
                    break;
                }
                continue;
            }

            let layer = match self.cancel(&mut buf, &payload) {
                Some((lag, gain)) => SicLayer {
                    payload: payload.clone(),
                    lag,
                    gain,
                },
                None => SicLayer {
                    payload: payload.clone(),
                    lag: 0,
                    gain: 0.0,
                },
            };
            seen.push(payload.clone());
            result.payloads.push(payload);
            result.layers.push(layer);
        }

        result
    }
}
