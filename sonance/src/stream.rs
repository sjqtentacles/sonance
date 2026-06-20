//! Fountain-coded streaming: [`StreamSender`] / [`StreamReceiver`].
//!
//! Where [`Sender`](crate::Sender)/[`Receiver`](crate::Receiver) move a single
//! framed message, the streaming wrappers carry an *arbitrarily large* payload
//! over a lossy one-way link. The payload is fountain-coded by
//! [`sonance_transport`] into independent packets; each packet rides as one PHY
//! frame. The receiver reconstructs from any sufficient subset — losing a frame
//! to a cough or a failed CRC just costs a symbol, not the transfer.
//!
//! ```no_run
//! # #[cfg(feature = "cpal-io")] {
//! use sonance::{Profile, stream::{StreamSender, StreamReceiver}};
//! use sonance::audio::cpal_io::{CpalSink, CpalSource};
//!
//! // Send a file with 20 repair symbols per block of loss protection.
//! let mut tx = StreamSender::new(Profile::Balanced, CpalSink::open_default().unwrap(), 180);
//! tx.send(&std::fs::read("photo.jpg").unwrap(), 20).unwrap();
//!
//! let mut rx = StreamReceiver::new(Profile::Balanced, CpalSource::open_default().unwrap());
//! let bytes = rx.recv_blocking().unwrap().unwrap();
//! # }
//! ```
//!
//! # Multiple concurrent senders
//!
//! Tag each sender with a `source_id` via [`StreamSender::new_with_source`]; a
//! [`MultiStreamReceiver`] then demultiplexes interleaved frames back into
//! per-sender payloads (`(source_id, Vec<u8>)`). To share the channel politely,
//! senders call [`StreamSender::send_polite`], which carrier-senses (listening
//! for another sender's chirp preamble) and backs off a deterministic,
//! per-`(source_id, frame)` randomized interval before each frame, yielding the
//! medium between frames so no long transfer starves the rest.
//!
//! The design is **open-loop**: no ACKs, no retransmit requests. Collisions just
//! drop a few frames, which the rateless fountain transport replaces from the
//! `repair_per_block` margin. See [`sonance_transport`] for the rationale and
//! the FDMA/CDMA + feedback-channel extensions left out of scope.

use sonance_audio::{AudioError, AudioSink, AudioSource};
use sonance_dsp::chirp::matched_filter;
use sonance_dsp::qam::Qam;
use sonance_dsp::Sample;
use sonance_link::fec::CodeRate;
use sonance_transport::{
    pack_superframe, unpack_superframe, MultiTransportReceiver, TransportReceiver, TransportSender,
};

use crate::codec::{Decoder, Encoder, DEFAULT_DETECT};
use crate::profile::{Profile, INTER_FRAME_GAP_SAMPLES};

/// Choose how many transport packets to pack behind one PHY preamble (a
/// "superframe") given the measured link, sized so the batch stays *recoverable*
/// rather than merely large.
///
/// Research framing (MoFA, A-MPDU/A-MSDU): a sonance link is the **static**
/// channel case, where bigger aggregates keep amortizing the per-frame preamble
/// with no coherence-time penalty. So the binding constraint is **not** channel
/// coherence but whether RaptorQ can rebuild a whole dropped superframe: losing
/// one batched frame loses all `B` of its packets at once, so `B` must stay
/// within the per-block repair margin. The primary input is therefore
/// `repair_per_block`; `snr_db` is only a secondary dampener (a long frame on a
/// marginal link is likelier to take an uncorrectable hit, so we shrink it).
///
/// Bounds: at least 1, never more than the repair margin (so a dropped
/// superframe is always recoverable), never more than [`MAX_PACKETS_PER_FRAME`]
/// (a sane airtime/byte ceiling well under the PHY's u16 frame cap).
pub fn adaptive_packets_per_frame(snr_db: f32, repair_per_block: u32) -> usize {
    // Hard airtime/byte ceiling: even with MTU-sized packets, this many stays
    // comfortably under the PHY's 65535-byte frame cap, and keeps a single
    // dropped superframe from costing an unreasonable amount of airtime.
    const MAX: usize = MAX_PACKETS_PER_FRAME;

    // No repair margin => no loss recovery, so don't risk coupling packets:
    // fall back to one packet per frame (still correct, just unbatched).
    if repair_per_block == 0 {
        return 1;
    }

    // Loss-recovery ceiling: keep the batch within the repair budget so losing
    // one whole superframe is always recoverable by RaptorQ.
    let by_repair = repair_per_block as usize;

    // SNR dampener: marginal links shrink the batch (a long frame is likelier to
    // take an uncorrectable hit); comfortable links use the full repair budget.
    // Thresholds are coarse and deliberately conservative.
    let snr_cap = if snr_db < 8.0 {
        2
    } else if snr_db < 16.0 {
        4
    } else if snr_db < 24.0 {
        8
    } else {
        MAX
    };

    by_repair.min(snr_cap).clamp(1, MAX)
}

/// Airtime/byte ceiling for [`adaptive_packets_per_frame`]. With MTU-sized
/// transport packets (~200 bytes packed) this stays well under the PHY's
/// 65535-byte u16 frame cap, and bounds how much airtime a single dropped
/// superframe can cost.
pub const MAX_PACKETS_PER_FRAME: usize = 32;

/// Deterministic, reproducible backoff in samples for a polite sender that found
/// the channel busy. Seeded by `(source_id, salt)` — where `salt` folds in the
/// frame index and the retry attempt — via one step of the same LCG recurrence
/// `sonance` uses elsewhere, then mapped into a bounded wait window.
///
/// Determinism makes the scheduler unit-testable and avoids a production RNG
/// dependency; mixing `source_id` into the seed de-correlates different senders
/// so two that collide don't retry in lock-step forever.
pub fn deterministic_backoff(source_id: u16, salt: u64) -> u32 {
    // LCG (same multiplier/increment as `sonance-testutil::Lcg`).
    const MUL: u64 = 6364136223846793005;
    const INC: u64 = 1;
    // Fold source_id and salt together with distinct golden-ratio constants so
    // both materially affect the output (a plain high-bit shift of source_id
    // would be washed out by the final `>> 33`).
    let seed = (source_id as u64).wrapping_mul(0xD1B5_4A32_D192_ED03)
        ^ salt.wrapping_mul(0x9E37_79B9_7F4A_7C15);
    let x = seed.wrapping_mul(MUL).wrapping_add(INC);
    // Use the high bits (better distributed) and bound to ~[1500, 5595] samples
    // (~30–115 ms at 48 kHz): long enough to clear one frame's airtime, short
    // enough to stay responsive.
    let span = 4096u32;
    1500 + ((x >> 33) as u32 % span)
}

/// Fountain-encodes a payload and plays each transport packet as one PHY frame.
pub struct StreamSender<S: AudioSink> {
    encoder: Encoder,
    sink: S,
    mtu: u16,
    source_id: u16,
    #[cfg(feature = "encryption")]
    key: Option<sonance_crypt::SessionKey>,
}

impl<S: AudioSink> StreamSender<S> {
    /// Create a sender with the default source id (0). Use
    /// [`new_with_source`](Self::new_with_source) to tag frames so a
    /// [`MultiStreamReceiver`] can separate concurrent senders.
    pub fn new(profile: Profile, sink: S, mtu: u16) -> Self {
        Self::new_with_source(profile, sink, mtu, 0)
    }

    /// Create a sender that tags every transport packet with `source_id`, so a
    /// receiver can demultiplex it from other concurrent senders on the shared
    /// acoustic channel.
    pub fn new_with_source(profile: Profile, sink: S, mtu: u16, source_id: u16) -> Self {
        Self {
            encoder: Encoder::new(profile),
            sink,
            mtu,
            source_id,
            #[cfg(feature = "encryption")]
            key: None,
        }
    }

    /// Attach a [`SessionKey`](sonance_crypt::SessionKey) so every payload is
    /// sealed with XChaCha20-Poly1305 before fountain coding. The receiver must
    /// hold the same key (see [`StreamReceiver::with_key`]). Pass the key from a
    /// completed [`handshake`](crate::handshake) or a shared passphrase. With no
    /// key set, the wire is byte-identical to the unencrypted build.
    #[cfg(feature = "encryption")]
    pub fn with_key(mut self, key: sonance_crypt::SessionKey) -> Self {
        self.key = Some(key);
        self
    }

    /// Rebuild this sender's encoder at an explicit `(qam, code_rate)` operating
    /// point — the negotiated rung of an [`Auto`](Profile::Auto) link. Typically
    /// fed from [`select_from_sounding`](crate::auto::select_from_sounding) after
    /// probing the channel. The receiver must be built at the same rung
    /// ([`StreamReceiver::with_rate`]).
    pub fn with_rate(mut self, qam: Qam, code: CodeRate) -> Self {
        let profile = self.encoder.profile();
        self.encoder = Encoder::with_rate(profile, qam, code);
        self
    }

    /// End-to-end `Auto` helper: probe `sounding_capture` (the channel's render
    /// of a [`sounding_signal`](crate::auto::sounding_signal)) to measure SNR,
    /// select the fastest decodable rung, rebuild the encoder at it, and return
    /// the negotiated [`AutoSession`](crate::auto::AutoSession) so the caller can
    /// signal the same rung to the receiver. Falls back to the most-robust rung
    /// if the sounding frame can't be located.
    pub fn negotiate_rate(&mut self, sounding_capture: &[Sample]) -> crate::auto::AutoSession {
        let profile = self.encoder.profile();
        let session = crate::auto::select_from_sounding(profile, sounding_capture);
        self.encoder = Encoder::with_rate(profile, session.rung.qam, session.rung.code);
        session
    }

    pub fn profile(&self) -> Profile {
        self.encoder.profile()
    }

    /// This sender's source id, embedded in every transport packet.
    pub fn source_id(&self) -> u16 {
        self.source_id
    }

    pub fn into_sink(self) -> S {
        self.sink
    }

    pub fn sink(&self) -> &S {
        &self.sink
    }

    /// Fountain-encode `payload` and return the PCM for each transport packet
    /// as a separate frame. Useful for tests (drop/reorder frames) and for
    /// callers that want to schedule airtime themselves. `repair_per_block`
    /// extra repair symbols per source block buy loss tolerance.
    pub fn encode_frames(&self, payload: &[u8], repair_per_block: u32) -> Vec<Vec<Sample>> {
        let tx = self.transport_sender(payload);
        tx.packets(repair_per_block)
            .iter()
            .map(|pkt| self.encoder.encode(pkt))
            .collect()
    }

    /// Like [`encode_frames`](Self::encode_frames), but packs up to
    /// `packets_per_frame` transport packets into each PHY frame (a
    /// "superframe"), so the fixed per-frame preamble (~90 ms of chirp + S&C
    /// training) is amortized over many packets instead of paid once per packet.
    /// The receiver unpacks each frame with
    /// [`unpack_packets`](sonance_transport::unpack_packets) and feeds the
    /// sub-packets to the transport exactly as before — fountain decoding is
    /// unchanged, so loss tolerance is preserved (a dropped superframe just
    /// costs a few symbols, replaced by `repair_per_block` margin).
    ///
    /// `packets_per_frame` is clamped to at least 1. Each superframe payload
    /// stays well under the PHY's `u16` (65535-byte) frame cap for any sane
    /// batch of MTU-sized transport packets.
    pub fn encode_superframes(
        &self,
        payload: &[u8],
        repair_per_block: u32,
        packets_per_frame: usize,
    ) -> Vec<Vec<Sample>> {
        let tx = self.transport_sender(payload);
        let packets = tx.packets(repair_per_block);
        let batch = packets_per_frame.max(1);
        packets
            .chunks(batch)
            .map(|chunk| {
                let packed = pack_superframe(chunk);
                self.encoder.encode(&packed)
            })
            .collect()
    }

    /// Build the transport sender for `payload`, sealing it under the attached
    /// key when the `encryption` feature is on and a key is set; otherwise a
    /// plain (byte-identical) sender.
    #[cfg(feature = "encryption")]
    fn transport_sender(&self, payload: &[u8]) -> TransportSender {
        TransportSender::new_with_source_keyed(payload, self.mtu, self.source_id, self.key.as_ref())
    }

    #[cfg(not(feature = "encryption"))]
    fn transport_sender(&self, payload: &[u8]) -> TransportSender {
        TransportSender::new_with_source(payload, self.mtu, self.source_id)
    }

    /// Fountain-encode `payload` and play every packet out the sink, blocking
    /// until flushed. A short inter-frame gap separates packets so the decoder
    /// re-acquires cleanly.
    pub fn send(&mut self, payload: &[u8], repair_per_block: u32) -> Result<(), AudioError> {
        let frames = self.encode_frames(payload, repair_per_block);
        self.play_frames(&frames)
    }

    /// Like [`send`](Self::send), but batches `packets_per_frame` transport
    /// packets into each PHY frame (a superframe), amortizing the per-frame
    /// preamble. The receiver must be in superframe mode
    /// ([`StreamReceiver::with_superframes`]) to re-split the batches.
    pub fn send_superframes(
        &mut self,
        payload: &[u8],
        repair_per_block: u32,
        packets_per_frame: usize,
    ) -> Result<(), AudioError> {
        let frames = self.encode_superframes(payload, repair_per_block, packets_per_frame);
        self.play_frames(&frames)
    }

    /// Like [`send_superframes`](Self::send_superframes), but the batch size is
    /// chosen by [`adaptive_packets_per_frame`] from the measured link SNR and
    /// the repair margin (the MoFA-grounded, loss-recovery-bounded sizing).
    /// `snr_db` is typically the [`AutoSession::probed_snr_db`] from
    /// [`negotiate_rate`](Self::negotiate_rate). The receiver must be in
    /// superframe mode. Returns the batch size used so callers can log/inspect
    /// the decision.
    ///
    /// [`AutoSession::probed_snr_db`]: crate::auto::AutoSession::probed_snr_db
    pub fn send_superframes_adaptive(
        &mut self,
        payload: &[u8],
        repair_per_block: u32,
        snr_db: f32,
    ) -> Result<usize, AudioError> {
        let batch = adaptive_packets_per_frame(snr_db, repair_per_block);
        let frames = self.encode_superframes(payload, repair_per_block, batch);
        self.play_frames(&frames)?;
        Ok(batch)
    }

    fn play_frames(&mut self, frames: &[Vec<Sample>]) -> Result<(), AudioError> {
        let gap = vec![0.0f32; INTER_FRAME_GAP_SAMPLES];
        for frame in frames {
            self.write_all(frame)?;
            self.write_all(&gap)?;
        }
        self.sink.flush()
    }

    /// Like [`send`](Self::send), but **carrier-senses** before each frame and
    /// **yields the channel between frames** so many senders can share the air
    /// without one long transfer starving the rest.
    ///
    /// For every transport frame: listen on `listen` for the length of a chirp
    /// preamble and run the same matched-filter detector the receiver uses; if
    /// the channel sounds busy, wait a deterministic-but-randomized backoff
    /// (seeded by `(source_id, frame_index)`, so different senders de-correlate)
    /// and re-sense, up to a bounded number of attempts; then emit exactly one
    /// frame and move on. This is open-loop: there is no ACK, so colliding
    /// frames are simply lost and replaced by the rateless `repair_per_block`
    /// margin. Keep [`send`](Self::send) for the solo "I'm the only sender" case.
    pub fn send_polite<Src: AudioSource>(
        &mut self,
        payload: &[u8],
        repair_per_block: u32,
        listen: &mut Src,
    ) -> Result<(), AudioError> {
        let frames = self.encode_frames(payload, repair_per_block);
        let gap = vec![0.0f32; INTER_FRAME_GAP_SAMPLES];

        // Carrier-sense template + detector thresholds, matched to the decoder's
        // acquisition (see `codec.rs`: `DEFAULT_DETECT`).
        let template = self.encoder.profile().chirp_template();
        let sense_window = template.len().max(1);

        for (frame_idx, frame) in frames.iter().enumerate() {
            self.carrier_sense_and_wait(listen, &template, sense_window, frame_idx)?;
            self.write_all(frame)?;
            self.write_all(&gap)?;
        }
        self.sink.flush()
    }

    /// Listen for a clear channel before transmitting one frame. Returns once
    /// the channel sounds clear, or after `MAX_SENSE_ATTEMPTS` (so a perpetually
    /// busy medium still makes forward progress rather than deadlocking — the
    /// rateless repair absorbs the resulting collision).
    fn carrier_sense_and_wait<Src: AudioSource>(
        &self,
        listen: &mut Src,
        template: &[Sample],
        sense_window: usize,
        frame_idx: usize,
    ) -> Result<(), AudioError> {
        const MAX_SENSE_ATTEMPTS: usize = 16;
        let mut window = vec![0.0f32; sense_window];
        for attempt in 0..MAX_SENSE_ATTEMPTS {
            let n = match listen.read(&mut window) {
                Ok(n) => n,
                // A finite/closed capture means we cannot sense; assume clear and
                // transmit rather than blocking forever.
                Err(AudioError::Ended) => return Ok(()),
                Err(e) => return Err(e),
            };
            if n == 0 {
                return Ok(());
            }
            let det = matched_filter(&window[..n], template);
            if !det.is_detected(DEFAULT_DETECT.0, DEFAULT_DETECT.1) {
                return Ok(()); // channel clear
            }
            // Busy: wait a deterministic-but-randomized backoff before re-sensing
            // so colliding senders don't lock-step. Consume that many samples
            // from the capture to advance the medium's notion of time.
            let backoff =
                deterministic_backoff(self.source_id, (frame_idx as u64) << 8 | attempt as u64);
            self.drain_for_backoff(listen, backoff as usize)?;
        }
        Ok(())
    }

    /// Read and discard up to `samples` from `listen` (a no-op way to "wait"
    /// during backoff that also advances a scripted/looped capture).
    fn drain_for_backoff<Src: AudioSource>(
        &self,
        listen: &mut Src,
        samples: usize,
    ) -> Result<(), AudioError> {
        if samples == 0 {
            return Ok(());
        }
        let mut scratch = vec![0.0f32; samples.min(4096)];
        let mut remaining = samples;
        while remaining > 0 {
            let take = remaining.min(scratch.len());
            match listen.read(&mut scratch[..take]) {
                Ok(0) | Err(AudioError::Ended) => break,
                Ok(n) => remaining = remaining.saturating_sub(n),
                Err(e) => return Err(e),
            }
        }
        Ok(())
    }

    fn write_all(&mut self, pcm: &[Sample]) -> Result<(), AudioError> {
        let mut written = 0;
        while written < pcm.len() {
            written += self.sink.write(&pcm[written..])?;
        }
        Ok(())
    }
}

/// Decodes PHY frames and feeds their payloads to the fountain transport until
/// the original payload is reconstructed (and integrity-verified).
pub struct StreamReceiver<S: AudioSource> {
    decoder: Decoder,
    transport: TransportReceiver,
    source: S,
    scratch: Vec<Sample>,
    superframes: bool,
}

impl<S: AudioSource> StreamReceiver<S> {
    pub fn new(profile: Profile, source: S) -> Self {
        Self {
            decoder: Decoder::new(profile),
            transport: TransportReceiver::new(),
            source,
            scratch: vec![0.0; 4096],
            superframes: false,
        }
    }

    /// Attach a [`SessionKey`](sonance_crypt::SessionKey) so reassembled
    /// payloads are opened (XChaCha20-Poly1305) before delivery. Must match the
    /// key on the [`StreamSender`](StreamSender::with_key). A wrong key or any
    /// tampering yields no delivery rather than forged bytes.
    #[cfg(feature = "encryption")]
    pub fn with_key(mut self, key: sonance_crypt::SessionKey) -> Self {
        self.transport = TransportReceiver::new_keyed(Some(key));
        self
    }

    /// Treat each decoded PHY-frame payload as a packed batch of transport
    /// packets (a superframe) and re-split it before feeding the transport.
    /// Pair with [`StreamSender::send_superframes`].
    pub fn with_superframes(mut self, enabled: bool) -> Self {
        self.superframes = enabled;
        self
    }

    /// Rebuild the decoder at an explicit `(qam, code_rate)` operating point —
    /// the negotiated rung of an [`Auto`](Profile::Auto) link. Must match the
    /// rung the [`StreamSender`] encoded at.
    pub fn with_rate(mut self, qam: Qam, code: CodeRate) -> Self {
        let profile = self.decoder.profile();
        self.decoder = Decoder::with_rate(profile, qam, code);
        self
    }

    pub fn profile(&self) -> Profile {
        self.decoder.profile()
    }

    pub fn raw_capture(&self) -> Option<bool> {
        self.source.raw_capture()
    }

    /// Pull available samples, decode any completed PHY frames, and feed their
    /// payloads to the transport. Returns `Some(payload)` once reconstruction
    /// completes, or `Err(Ended)` when a finite source is exhausted without
    /// enough packets.
    pub fn poll(&mut self) -> Result<Option<Vec<u8>>, AudioError> {
        match self.source.read(&mut self.scratch) {
            Ok(0) => {}
            Ok(n) => {
                let chunk: Vec<Sample> = self.scratch[..n].to_vec();
                self.decoder.push(&chunk);
            }
            Err(AudioError::Ended) => {
                self.decoder.flush();
                if let Some(done) = self.drain_frames() {
                    return Ok(Some(done));
                }
                return Err(AudioError::Ended);
            }
            Err(e) => return Err(e),
        }
        Ok(self.drain_frames())
    }

    /// Drain a finite source to completion, returning the reconstructed payload
    /// if enough packets arrived. Convenient for file/mock sources in tests.
    pub fn recv_blocking(&mut self) -> Result<Option<Vec<u8>>, AudioError> {
        loop {
            match self.poll() {
                Ok(Some(done)) => return Ok(Some(done)),
                Ok(None) => continue,
                Err(AudioError::Ended) => return Ok(None),
                Err(e) => return Err(e),
            }
        }
    }

    /// Consume every decoded PHY-frame payload currently queued, feeding each to
    /// the fountain transport. Returns the reconstructed payload if one of them
    /// completed the transfer.
    fn drain_frames(&mut self) -> Option<Vec<u8>> {
        while let Some(payload) = self.decoder.next_message() {
            if self.superframes {
                for sub in unpack_superframe(&payload) {
                    if let Some(done) = self.transport.push(&sub) {
                        return Some(done);
                    }
                }
            } else if let Some(done) = self.transport.push(&payload) {
                return Some(done);
            }
        }
        None
    }
}

/// Like [`StreamReceiver`], but demultiplexes frames from many concurrent
/// senders. Each completed transfer is returned as `(source_id, payload)`, so a
/// single receiver can sort interleaved long messages from several people
/// transmitting at once. The PHY [`Decoder`] is shared (it re-acquires the
/// chirp per frame and resets tracking), so frames from different senders decode
/// independently; routing happens in the [`MultiTransportReceiver`].
pub struct MultiStreamReceiver<S: AudioSource> {
    decoder: Decoder,
    transport: MultiTransportReceiver,
    source: S,
    scratch: Vec<Sample>,
    superframes: bool,
}

impl<S: AudioSource> MultiStreamReceiver<S> {
    pub fn new(profile: Profile, source: S) -> Self {
        Self {
            decoder: Decoder::new(profile),
            transport: MultiTransportReceiver::new(),
            source,
            scratch: vec![0.0; 4096],
            superframes: false,
        }
    }

    /// Treat each decoded PHY-frame payload as a packed batch of transport
    /// packets (a superframe) and re-split it before routing to the per-source
    /// demux. Pair with [`StreamSender::send_superframes`].
    pub fn with_superframes(mut self, enabled: bool) -> Self {
        self.superframes = enabled;
        self
    }

    /// Rebuild the shared decoder at an explicit `(qam, code_rate)` rung.
    pub fn with_rate(mut self, qam: Qam, code: CodeRate) -> Self {
        let profile = self.decoder.profile();
        self.decoder = Decoder::with_rate(profile, qam, code);
        self
    }

    pub fn profile(&self) -> Profile {
        self.decoder.profile()
    }

    pub fn raw_capture(&self) -> Option<bool> {
        self.source.raw_capture()
    }

    /// Pull available samples, decode any completed PHY frames, and route their
    /// payloads to the per-source fountain demux. Returns `Some((source_id,
    /// payload))` each time a sender's transfer completes, or `Err(Ended)` when
    /// a finite source is exhausted.
    pub fn poll(&mut self) -> Result<Option<(u16, Vec<u8>)>, AudioError> {
        match self.source.read(&mut self.scratch) {
            Ok(0) => {}
            Ok(n) => {
                let chunk: Vec<Sample> = self.scratch[..n].to_vec();
                self.decoder.push(&chunk);
            }
            Err(AudioError::Ended) => {
                self.decoder.flush();
                if let Some(done) = self.drain_frames() {
                    return Ok(Some(done));
                }
                return Err(AudioError::Ended);
            }
            Err(e) => return Err(e),
        }
        Ok(self.drain_frames())
    }

    /// Drain a finite source to completion, collecting every transfer that
    /// reconstructs. Convenient for file/mock sources in tests.
    pub fn recv_all(&mut self) -> Result<Vec<(u16, Vec<u8>)>, AudioError> {
        let mut out = Vec::new();
        loop {
            match self.poll() {
                Ok(Some(done)) => out.push(done),
                Ok(None) => continue,
                Err(AudioError::Ended) => return Ok(out),
                Err(e) => return Err(e),
            }
        }
    }

    /// **Experimental** overlapped-body decode path: given a single captured
    /// buffer that may contain up to `max_senders` frames superimposed in time,
    /// run successive-interference cancellation ([`crate::sic`]) to peel apart
    /// the layers, then route each recovered payload through the normal
    /// per-source fountain demux. Returns every transfer that completes.
    ///
    /// This is a *fallback* for the genuinely-overlapped case the incremental
    /// [`poll`](Self::poll) path can't separate: the standard decoder is tried
    /// first, and SIC is only invoked when fewer than `max_senders` distinct
    /// payloads came back. Senders that are time-disjoint still decode through
    /// the ordinary path with no behavior change. The clean-failure contract is
    /// preserved — SIC only emits CRC-accepted payloads.
    #[cfg(feature = "experimental")]
    pub fn poll_overlapped(
        &mut self,
        capture: &[Sample],
        max_senders: usize,
    ) -> Vec<(u16, Vec<u8>)> {
        use crate::sic::SicReceiver;

        // Fast path first: ordinary sequential decode of the buffer.
        let mut payloads: Vec<Vec<u8>> = Vec::new();
        {
            let mut dec = Decoder::new(self.decoder.profile());
            dec.push(capture);
            dec.flush();
            while let Some(m) = dec.next_message() {
                payloads.push(m);
            }
        }

        // If the ordinary path didn't surface every expected sender, the bodies
        // likely overlap — peel them with SIC and merge in anything new.
        if payloads.len() < max_senders {
            let mut sic = SicReceiver::new(self.decoder.profile());
            for p in sic.recover(capture, max_senders).payloads {
                if !payloads.contains(&p) {
                    payloads.push(p);
                }
            }
        }

        let mut done = Vec::new();
        for payload in payloads {
            if self.superframes {
                for sub in unpack_superframe(&payload) {
                    if let Some(d) = self.transport.push(&sub) {
                        done.push(d);
                    }
                }
            } else if let Some(d) = self.transport.push(&payload) {
                done.push(d);
            }
        }
        done
    }

    /// Route every decoded PHY-frame payload currently queued to the per-source
    /// demux. Returns the first transfer that completes on this drain.
    fn drain_frames(&mut self) -> Option<(u16, Vec<u8>)> {
        while let Some(payload) = self.decoder.next_message() {
            if self.superframes {
                for sub in unpack_superframe(&payload) {
                    if let Some(done) = self.transport.push(&sub) {
                        return Some(done);
                    }
                }
            } else if let Some(done) = self.transport.push(&payload) {
                return Some(done);
            }
        }
        None
    }
}
