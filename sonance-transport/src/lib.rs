//! `sonance-transport` — RaptorQ fountain transport, chunking, integrity.
//!
//! This layer sits above the link/PHY: it takes an arbitrary payload, splits it
//! into RaptorQ ([RFC 6330]) encoding symbols, and emits a stream of
//! self-describing **transport packets**. Each packet is independent — the
//! receiver reconstructs the original payload from *any* sufficient subset, in
//! any order, which is exactly what you want over a lossy one-way acoustic link
//! (a cough, a door slam, or a few corrupted frames just cost you symbols, not
//! the whole transfer).
//!
//! Each transport packet is meant to become the payload of one `sonance` PHY
//! frame. Wire layout (all integers little-endian):
//!
//! ```text
//!   [ MAGIC(1) ][ SOURCE_ID(2) ][ OTI(12) ][ payload_len(4) ][ hash(8) ][ EncodingPacket ... ]
//! ```
//!
//! - `SOURCE_ID` identifies the sender, so a receiver can demultiplex frames
//!   from many concurrent senders into per-source reassembly contexts (see
//!   [`MultiTransportReceiver`]). `(source_id, hash)` keys a transfer.
//! - `OTI` is RaptorQ's `ObjectTransmissionInformation` — it bootstraps the
//!   decoder config from a *single* packet, so no out-of-band setup is needed.
//! - `payload_len` + `hash` (first 8 bytes of BLAKE3 over the original payload)
//!   give an end-to-end integrity check after reassembly. The PHY's per-frame
//!   CRC already rejects corrupted packets; this catches a mis-reassembly and
//!   lets [`TransportReceiver`] *refuse* to hand back wrong bytes.
//!
//! # Concurrent senders (frame-interleaved, open-loop)
//!
//! The usable acoustic band (~1–9 kHz) is shared and **scarce**, while time is
//! abundant. So `sonance` separates simultaneous senders in *time*, not in
//! frequency or code: whoever transmits gets the full, already-tuned full-band
//! PHY, and a long message is already hundreds of short, independent fountain
//! frames. Senders interleave at frame granularity; the receiver routes each
//! frame to a per-`(source_id, hash)` reassembly context via
//! [`MultiTransportReceiver`]. Because RaptorQ is *rateless*, a collision that
//! destroys a few frames costs only a little repair margin, not the transfer —
//! so the scheme is **open-loop**: there is deliberately no ACK / feedback /
//! retransmit channel. Senders use carrier-sense + randomized backoff (see the
//! `stream` module's polite scheduler) to keep collisions rare; the fountain
//! code mops up the rest.
//!
//! This scales to an unbounded number of senders at full per-sender rate.
//!
//! ## Future extensions (not built)
//!
//! - **True simultaneous overlap (FDMA / CDMA).** For a small, fixed set of
//!   senders needing low latency, one could split the band into per-sender
//!   sub-bands (FDMA) or give each sender an orthogonal chirp code (CDMA). Both
//!   spend the scarce bandwidth to buy simultaneity, dropping per-sender rate
//!   and degrading under reverb/near-far — realistically a handful of senders.
//!   Per-sender chirp codes in `sonance-dsp`'s `chirp` module would be the
//!   natural first step if this niche ever matters.
//! - **A reverse/ACK feedback channel** for closed-loop repair (request exactly
//!   the missing symbols instead of sending open-loop margin). Explicitly out of
//!   scope here: it adds a return path and latency the rateless design avoids.
//!
//! [RFC 6330]: https://datatracker.ietf.org/doc/html/rfc6330

#![forbid(unsafe_code)]

use std::collections::HashMap;

use raptorq::{Decoder, Encoder, EncodingPacket, ObjectTransmissionInformation};

/// Re-export of the symmetric session key type so callers thread a single type
/// through the transport without depending on `sonance-crypt` directly.
#[cfg(feature = "encryption")]
pub use sonance_crypt::SessionKey;

/// First byte of every transport packet; a cheap sanity gate before parsing.
const MAGIC_BYTE: u8 = 0xA7;

/// First byte of a v2 (header-deduplicated) superframe. Distinct from
/// [`MAGIC_BYTE`] so a decoder can tell a v2 superframe from a v1 packet (or a
/// v1 [`pack_packets`] batch, whose first record begins with `MAGIC_BYTE`).
const SUPERFRAME_MAGIC_V2: u8 = 0xA8;

/// Fixed header length: magic(1) + source_id(2) + OTI(12) + payload_len(4) + hash(8).
const HEADER_LEN: usize = 1 + 2 + 12 + 4 + 8;

/// Reception overhead added to the `K` source-symbol count when reporting the
/// outstanding-symbol upper bound. RaptorQ decodes with probability
/// `1 - 1/256^(h+1)` after `K + h` symbols, so a margin of 2 makes the bound a
/// safe over-estimate (>99.99% decodable) rather than an underestimate that
/// could starve the decoder in a closed loop.
const RECEPTION_OVERHEAD: u32 = 2;

/// Truncated BLAKE3 (first 8 bytes) of `data` — the end-to-end integrity tag.
fn short_hash(data: &[u8]) -> [u8; 8] {
    let full = blake3::hash(data);
    let mut out = [0u8; 8];
    out.copy_from_slice(&full.as_bytes()[..8]);
    out
}

/// Concatenate several transport packets into one buffer, each prefixed by a
/// little-endian `u16` length, so a single PHY frame can carry many packets (a
/// "superframe") and amortize the fixed per-frame preamble cost. The inverse is
/// [`unpack_packets`].
///
/// Each packet must be <= 65535 bytes (true for transport packets, whose MTU is
/// far smaller); longer packets are skipped rather than silently truncated.
pub fn pack_packets(packets: &[Vec<u8>]) -> Vec<u8> {
    let mut out = Vec::new();
    for pkt in packets {
        let Ok(len) = u16::try_from(pkt.len()) else {
            continue;
        };
        out.extend_from_slice(&len.to_le_bytes());
        out.extend_from_slice(pkt);
    }
    out
}

/// Split a buffer produced by [`pack_packets`] back into its constituent
/// packets. A truncated/dangling trailing record (a length prefix promising more
/// bytes than remain) is dropped rather than panicking, so a partially corrupt
/// superframe still yields the packets that did arrive intact.
pub fn unpack_packets(buf: &[u8]) -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    let mut i = 0;
    while i + 2 <= buf.len() {
        let len = u16::from_le_bytes([buf[i], buf[i + 1]]) as usize;
        i += 2;
        if i + len > buf.len() {
            break; // truncated trailing record
        }
        out.push(buf[i..i + len].to_vec());
        i += len;
    }
    out
}

/// Pack several fully-framed transport packets into one **header-deduplicated**
/// (v2) superframe. Every transport packet in a superframe shares the same
/// 27-byte header (`MAGIC + source_id + OTI + payload_len + hash`) — only the
/// trailing RaptorQ [`EncodingPacket`] body differs — so [`pack_packets`]'s
/// habit of repeating that header per record wastes `HEADER_LEN` bytes on every
/// packet but the first. This carries the shared header **once** and stores only
/// the bodies after it:
///
/// ```text
///   [ SUPERFRAME_MAGIC_V2(1) ][ shared header(27) ][ body_len:u16 ][ body ] ...
/// ```
///
/// The inverse is [`unpack_superframe`], which re-attaches the shared header to
/// each body so the reconstructed packets are byte-identical to the originals —
/// the [`TransportReceiver`] never sees the difference.
///
/// Falls back to [`pack_packets`] (v1) when the input has fewer than two
/// packets (nothing to amortize) or the packets don't share a well-formed
/// common header, so callers can use this unconditionally.
pub fn pack_superframe(packets: &[Vec<u8>]) -> Vec<u8> {
    // Need at least two packets sharing a valid header to bother deduplicating.
    if packets.len() < 2 {
        return pack_packets(packets);
    }
    let Some(first) = packets.first() else {
        return pack_packets(packets);
    };
    if first.len() < HEADER_LEN || first[0] != MAGIC_BYTE {
        return pack_packets(packets);
    }
    let header = &first[..HEADER_LEN];
    // All packets must carry the identical shared header, or we can't dedup.
    if !packets
        .iter()
        .all(|p| p.len() >= HEADER_LEN && &p[..HEADER_LEN] == header)
    {
        return pack_packets(packets);
    }

    let mut out = Vec::with_capacity(1 + HEADER_LEN + packets.len() * 2);
    out.push(SUPERFRAME_MAGIC_V2);
    out.extend_from_slice(header);
    for pkt in packets {
        let body = &pkt[HEADER_LEN..];
        let Ok(len) = u16::try_from(body.len()) else {
            continue;
        };
        out.extend_from_slice(&len.to_le_bytes());
        out.extend_from_slice(body);
    }
    out
}

/// Split a v2 superframe produced by [`pack_superframe`] back into full transport
/// packets (each with the shared header re-attached), so they can be fed to a
/// [`TransportReceiver`] exactly like v1 packets. A buffer that is not a v2
/// superframe (wrong magic) is treated as a v1 [`pack_packets`] batch and routed
/// to [`unpack_packets`], so a single call site can handle both formats. A
/// truncated trailing record is dropped rather than panicking.
pub fn unpack_superframe(buf: &[u8]) -> Vec<Vec<u8>> {
    // Not a v2 superframe: fall back to the v1 length-prefixed format.
    if buf.first() != Some(&SUPERFRAME_MAGIC_V2) {
        return unpack_packets(buf);
    }
    if buf.len() < 1 + HEADER_LEN {
        return Vec::new();
    }
    let header = &buf[1..1 + HEADER_LEN];
    let mut out = Vec::new();
    let mut i = 1 + HEADER_LEN;
    while i + 2 <= buf.len() {
        let len = u16::from_le_bytes([buf[i], buf[i + 1]]) as usize;
        i += 2;
        if i + len > buf.len() {
            break; // truncated trailing record
        }
        let mut pkt = Vec::with_capacity(HEADER_LEN + len);
        pkt.extend_from_slice(header);
        pkt.extend_from_slice(&buf[i..i + len]);
        out.push(pkt);
        i += len;
    }
    out
}

/// Fountain-encodes a payload into a stream of self-describing transport
/// packets. Cheap to hold; call [`packets`](TransportSender::packets) to
/// materialize source + repair symbols.
pub struct TransportSender {
    oti: ObjectTransmissionInformation,
    encoder: Option<Encoder>,
    payload_len: u32,
    hash: [u8; 8],
    source_id: u16,
    empty: bool,
}

impl TransportSender {
    /// Build a sender for `payload` using `mtu`-byte RaptorQ symbols, with the
    /// default sender id (0). Use [`new_with_source`](Self::new_with_source) to
    /// tag frames so a [`MultiTransportReceiver`] can tell senders apart.
    pub fn new(payload: &[u8], mtu: u16) -> Self {
        Self::new_with_source(payload, mtu, 0)
    }

    /// Build a sender for `payload` using `mtu`-byte RaptorQ symbols, tagging
    /// every packet with `source_id` so concurrent senders are distinguishable
    /// on a shared channel.
    pub fn new_with_source(payload: &[u8], mtu: u16, source_id: u16) -> Self {
        Self::build(payload, mtu, source_id)
    }

    /// Like [`new_with_source`](Self::new_with_source), but if `key` is
    /// `Some`, the payload is sealed once with XChaCha20-Poly1305 *before*
    /// fountain coding. Everything downstream (the integrity hash, the OTI, the
    /// RaptorQ symbols) then operates on the ciphertext, so the wire reveals
    /// only ciphertext + a per-session-random nonce. `key == None` is identical
    /// to [`new_with_source`](Self::new_with_source).
    ///
    /// The payload is sealed exactly once here (not per RaptorQ symbol): the
    /// fountain code fragments the ciphertext, and the receiver reassembles then
    /// opens it once.
    #[cfg(feature = "encryption")]
    pub fn new_with_source_keyed(
        payload: &[u8],
        mtu: u16,
        source_id: u16,
        key: Option<&SessionKey>,
    ) -> Self {
        match key {
            None => Self::build(payload, mtu, source_id),
            Some(k) => {
                // Bind the ciphertext to the source id via AAD so a relayed
                // packet can't be replayed under a different sender identity.
                let aad = source_id.to_le_bytes();
                let sealed = sonance_crypt::seal(k, payload, &aad, &mut rand_core::OsRng);
                Self::build(&sealed, mtu, source_id)
            }
        }
    }

    /// Core constructor over the (possibly already-sealed) on-wire payload.
    fn build(payload: &[u8], mtu: u16, source_id: u16) -> Self {
        let hash = short_hash(payload);
        let payload_len = payload.len() as u32;
        if payload.is_empty() {
            // RaptorQ is undefined for zero-length objects; represent the empty
            // payload purely via the header (no encoding packets needed). The
            // OTI is a valid-but-unused placeholder (transfer_length 1) so it
            // serializes cleanly; the receiver short-circuits on payload_len==0
            // and never constructs a RaptorQ decoder from it.
            return Self {
                oti: ObjectTransmissionInformation::with_defaults(1, mtu),
                encoder: None,
                payload_len,
                hash,
                source_id,
                empty: true,
            };
        }
        let encoder = Encoder::with_defaults(payload, mtu);
        Self {
            oti: encoder.get_config(),
            encoder: Some(encoder),
            payload_len,
            hash,
            source_id,
            empty: false,
        }
    }

    /// All source symbols plus `repair_per_block` repair symbols per source
    /// block, each wrapped as a ready-to-transmit transport packet. More repair
    /// symbols = more loss tolerance at the cost of more airtime.
    pub fn packets(&self, repair_per_block: u32) -> Vec<Vec<u8>> {
        if self.empty {
            // A single header-only packet conveys the empty payload.
            return vec![self.frame(&[])];
        }
        let enc = self
            .encoder
            .as_ref()
            .expect("non-empty sender has an encoder");
        enc.get_encoded_packets(repair_per_block)
            .iter()
            .map(|p| self.frame(&p.serialize()))
            .collect()
    }

    /// Prepend the transport header to a serialized RaptorQ packet.
    fn frame(&self, packet_bytes: &[u8]) -> Vec<u8> {
        let mut out = Vec::with_capacity(HEADER_LEN + packet_bytes.len());
        out.push(MAGIC_BYTE);
        out.extend_from_slice(&self.source_id.to_le_bytes());
        out.extend_from_slice(&self.oti.serialize());
        out.extend_from_slice(&self.payload_len.to_le_bytes());
        out.extend_from_slice(&self.hash);
        out.extend_from_slice(packet_bytes);
        out
    }
}

/// Reassembles a payload from incoming transport packets. Feed packets with
/// [`push`](TransportReceiver::push) in any order, with arbitrary losses; the
/// first call that completes (and passes the integrity check) returns the bytes.
#[derive(Default)]
pub struct TransportReceiver {
    decoder: Option<Decoder>,
    payload_len: Option<u32>,
    hash: Option<[u8; 8]>,
    done: Option<Vec<u8>>,
    /// Distinct encoding-symbol bodies fed so far (deduped). Drives the
    /// converging upper bound in [`symbols_needed`](Self::symbols_needed).
    seen_bodies: std::collections::HashSet<Vec<u8>>,
    /// Total source symbols `K = ceil(transfer_length / symbol_size)`, learned
    /// from the first valid OTI. `None` until bootstrapped.
    source_symbols: Option<u32>,
    /// When set, the reassembled bytes are ciphertext to be opened with this
    /// key before delivery. `None` => bytes are delivered as-is (plaintext).
    #[cfg(feature = "encryption")]
    key: Option<SessionKey>,
}

impl TransportReceiver {
    pub fn new() -> Self {
        Self::default()
    }

    /// Build a receiver that decrypts: after fountain reassembly and the
    /// integrity check on the ciphertext, the bytes are opened with `key`
    /// (XChaCha20-Poly1305) using the packet's source id as associated data.
    /// A `key` mismatch or any tampering yields no delivery (`push` keeps
    /// returning `None`). Pass `None` for a plaintext receiver, identical to
    /// [`new`](Self::new).
    #[cfg(feature = "encryption")]
    pub fn new_keyed(key: Option<SessionKey>) -> Self {
        Self {
            key,
            ..Self::default()
        }
    }

    /// Whether reassembly has completed successfully.
    pub fn is_complete(&self) -> bool {
        self.done.is_some()
    }

    /// A **converging upper bound** on the number of additional distinct symbols
    /// this receiver still needs to reconstruct the payload.
    ///
    /// RaptorQ's decoder is opaque — it cannot be queried for an exact "missing
    /// symbols" count — so this returns a safe over-estimate derived from the
    /// reception model: `(K + overhead) − distinct_received`, clamped at 0,
    /// where `K` is the source-symbol count from the OTI. The value is:
    ///
    ///   * `u32::MAX` before the first valid packet bootstraps the OTI (need is
    ///     finite but not yet known),
    ///   * monotonically **non-increasing** as distinct packets arrive, and
    ///   * exactly `0` once the transfer has completed.
    ///
    /// This is the measured feedback a closed-loop sender tops up against,
    /// replacing the synthesized guess the duplex prototype used.
    pub fn symbols_needed(&self) -> u32 {
        if self.done.is_some() {
            return 0;
        }
        let Some(k) = self.source_symbols else {
            return u32::MAX;
        };
        let target = k.saturating_add(RECEPTION_OVERHEAD);
        let have = self.seen_bodies.len() as u32;
        target.saturating_sub(have)
    }

    /// Feed one transport packet. Returns `Some(payload)` exactly once, on the
    /// packet that completes a verified reconstruction; `None` otherwise
    /// (need more packets, malformed packet, or integrity mismatch).
    pub fn push(&mut self, packet: &[u8]) -> Option<Vec<u8>> {
        if let Some(done) = &self.done {
            return Some(done.clone());
        }
        // Parse the transport header; malformed packets are ignored (the PHY's
        // per-frame CRC normally prevents these from reaching us).
        let parsed = parse_header(packet)?;

        // Empty payload: the header alone conveys it — handle before touching
        // RaptorQ, whose OTI here is just a placeholder.
        if parsed.payload_len == 0 {
            let out = Vec::new();
            if short_hash(&out) == parsed.hash {
                return self.deliver(out, parsed.source_id);
            }
            return None;
        }

        // Bootstrap the decoder from the first valid header we see.
        if self.decoder.is_none() {
            self.decoder = Some(Decoder::new(parsed.oti));
            self.payload_len = Some(parsed.payload_len);
            self.hash = Some(parsed.hash);
            // K = ceil(transfer_length / symbol_size): the source-symbol count
            // the decoder needs (plus a small reception overhead) before it can
            // reconstruct. Used as the converging upper bound in `symbols_needed`.
            let sym = parsed.oti.symbol_size() as u32;
            let k = if sym == 0 {
                0
            } else {
                parsed.payload_len.div_ceil(sym)
            };
            self.source_symbols = Some(k);
        }

        let body = parsed.body;
        if body.is_empty() {
            return None;
        }
        // Count distinct symbol bodies toward the upper bound (duplicates carry
        // no new information for the rateless decoder).
        self.seen_bodies.insert(body.to_vec());
        let pkt = EncodingPacket::deserialize(body);
        let decoder = self.decoder.as_mut()?;
        if let Some(mut data) = decoder.decode(pkt) {
            data.truncate(self.payload_len? as usize);
            // End-to-end integrity: refuse to hand back a mis-reassembly. With
            // encryption on, this hash covers the ciphertext.
            if Some(short_hash(&data)) == self.hash {
                return self.deliver(data, parsed.source_id);
            }
            return None;
        }
        None
    }

    /// Finalize a reassembled-and-integrity-checked buffer: decrypt it if a key
    /// is set, then cache and return it. Returns `None` if decryption fails
    /// (wrong key / tamper that survived the hash, which is cryptographically
    /// negligible), so a bad key never yields forged plaintext.
    #[cfg(feature = "encryption")]
    fn deliver(&mut self, data: Vec<u8>, source_id: u16) -> Option<Vec<u8>> {
        let out = match &self.key {
            None => data,
            Some(k) => {
                let aad = source_id.to_le_bytes();
                sonance_crypt::open(k, &data, &aad)?
            }
        };
        self.done = Some(out.clone());
        Some(out)
    }

    /// Plaintext-only finalize when the `encryption` feature is off.
    #[cfg(not(feature = "encryption"))]
    fn deliver(&mut self, data: Vec<u8>, _source_id: u16) -> Option<Vec<u8>> {
        self.done = Some(data.clone());
        Some(data)
    }
}

/// Demultiplexes packets from many concurrent senders into per-transfer
/// reassembly contexts. Each distinct `(source_id, hash)` gets its own
/// [`TransportReceiver`]; [`push`](MultiTransportReceiver::push) routes a packet
/// to the right one and returns `Some((source_id, payload))` exactly once per
/// transfer, when that transfer completes and passes its integrity check.
///
/// This is what lets a single receiver sort interleaved frames from several
/// people transmitting at once (each long message is hundreds of independent
/// fountain frames; collisions just drop a few, which the rateless code
/// replaces). Completed and long-idle transfers are evicted to bound memory.
#[derive(Default)]
pub struct MultiTransportReceiver {
    contexts: HashMap<(u16, [u8; 8]), Context>,
    /// Monotonic counter of pushes, used as a coarse "clock" for idle eviction.
    tick: u64,
    /// Evict a still-incomplete transfer after this many pushes with no packet
    /// routed to it. Generous: long transfers interleaved with many other
    /// senders must not be dropped mid-flight.
    idle_budget: u64,
}

struct Context {
    receiver: TransportReceiver,
    /// `tick` at which this context last received a packet.
    last_seen: u64,
    /// Set once we've returned this transfer's payload, so a late duplicate
    /// packet doesn't yield it a second time.
    delivered: bool,
}

impl MultiTransportReceiver {
    pub fn new() -> Self {
        Self {
            contexts: HashMap::new(),
            tick: 0,
            idle_budget: 100_000,
        }
    }

    /// Override the idle-eviction budget (pushes without a routed packet before
    /// an incomplete transfer is dropped). Mainly for tests.
    pub fn with_idle_budget(mut self, budget: u64) -> Self {
        self.idle_budget = budget;
        self
    }

    /// Number of in-flight transfer contexts currently held (for tests/metrics).
    pub fn active_transfers(&self) -> usize {
        self.contexts.len()
    }

    /// Converging upper bound on outstanding symbols for the most-recently-seen
    /// transfer from `source_id` (see [`TransportReceiver::symbols_needed`]).
    /// Returns `u32::MAX` if no transfer from that source has been seen yet.
    /// When several transfers share a source id, the one touched most recently
    /// (highest `last_seen`) is reported — the live transfer a closed loop cares
    /// about.
    pub fn symbols_needed(&self, source_id: u16) -> u32 {
        self.contexts
            .iter()
            .filter(|((sid, _), _)| *sid == source_id)
            .max_by_key(|(_, ctx)| ctx.last_seen)
            .map(|(_, ctx)| ctx.receiver.symbols_needed())
            .unwrap_or(u32::MAX)
    }

    /// Feed one transport packet. Routes it to the `(source_id, hash)` transfer
    /// it belongs to (creating a context on first sight) and returns
    /// `Some((source_id, payload))` on the packet that completes a verified
    /// reconstruction for that transfer; `None` otherwise.
    pub fn push(&mut self, packet: &[u8]) -> Option<(u16, Vec<u8>)> {
        self.tick = self.tick.wrapping_add(1);
        // Peek the routing key without committing to a decoder; malformed
        // packets are ignored (the PHY CRC normally prevents these).
        let parsed = parse_header(packet)?;
        let key = (parsed.source_id, parsed.hash);
        let now = self.tick;

        let ctx = self.contexts.entry(key).or_insert_with(|| Context {
            receiver: TransportReceiver::new(),
            last_seen: now,
            delivered: false,
        });
        ctx.last_seen = now;

        let result = if ctx.delivered {
            None
        } else if let Some(payload) = ctx.receiver.push(packet) {
            ctx.delivered = true;
            Some((parsed.source_id, payload))
        } else {
            None
        };

        self.evict_stale();
        result
    }

    /// Drop completed transfers and any incomplete transfer that hasn't seen a
    /// packet within `idle_budget` pushes, to keep memory bounded under an
    /// unbounded stream of senders.
    fn evict_stale(&mut self) {
        let now = self.tick;
        let budget = self.idle_budget;
        self.contexts
            .retain(|_, ctx| !ctx.delivered && now.saturating_sub(ctx.last_seen) <= budget);
    }
}

struct Parsed<'a> {
    oti: ObjectTransmissionInformation,
    payload_len: u32,
    hash: [u8; 8],
    source_id: u16,
    body: &'a [u8],
}

fn parse_header(packet: &[u8]) -> Option<Parsed<'_>> {
    if packet.len() < HEADER_LEN || packet[0] != MAGIC_BYTE {
        return None;
    }
    let source_id = u16::from_le_bytes(packet[1..3].try_into().ok()?);
    let mut oti_bytes = [0u8; 12];
    oti_bytes.copy_from_slice(&packet[3..15]);
    let oti = ObjectTransmissionInformation::deserialize(&oti_bytes);
    let payload_len = u32::from_le_bytes(packet[15..19].try_into().ok()?);
    let mut hash = [0u8; 8];
    hash.copy_from_slice(&packet[19..27]);
    Some(Parsed {
        oti,
        payload_len,
        hash,
        source_id,
        body: &packet[HEADER_LEN..],
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_round_trips() {
        let data = b"some payload bytes for the header parse test";
        let tx = TransportSender::new(data, 64);
        let packets = tx.packets(4);
        let p = parse_header(&packets[0]).expect("valid header");
        assert_eq!(p.payload_len as usize, data.len());
        assert_eq!(p.hash, short_hash(data));
        // Default sender id is 0.
        assert_eq!(p.source_id, 0);
    }

    #[test]
    fn header_round_trips_source_id() {
        let data = b"identified payload";
        let tx = TransportSender::new_with_source(data, 64, 0xBEEF);
        let packets = tx.packets(4);
        let p = parse_header(&packets[0]).expect("valid header");
        assert_eq!(p.source_id, 0xBEEF);
        assert_eq!(p.payload_len as usize, data.len());
    }

    #[test]
    fn empty_payload_round_trips_source_id() {
        let tx = TransportSender::new_with_source(&[], 64, 0x1234);
        let packets = tx.packets(0);
        assert_eq!(packets.len(), 1, "empty payload is one header-only packet");
        let p = parse_header(&packets[0]).expect("valid empty header");
        assert_eq!(p.source_id, 0x1234);
        assert_eq!(p.payload_len, 0);
        assert!(p.body.is_empty());
    }

    #[test]
    fn different_senders_are_distinguishable() {
        let data = b"same bytes, different sender";
        let a = TransportSender::new_with_source(data, 64, 1).packets(2);
        let b = TransportSender::new_with_source(data, 64, 2).packets(2);
        let pa = parse_header(&a[0]).unwrap();
        let pb = parse_header(&b[0]).unwrap();
        assert_ne!(pa.source_id, pb.source_id);
        // Same content => same transfer hash, but the source id separates them.
        assert_eq!(pa.hash, pb.hash);
    }

    #[test]
    fn rejects_garbage_header() {
        assert!(parse_header(&[]).is_none());
        assert!(parse_header(&[0x00; 4]).is_none());
        // Bad magic, sufficient length.
        assert!(parse_header(&[0xFF; 64]).is_none());
        // Correct magic but too short for the 27-byte header.
        let mut short = [0u8; HEADER_LEN - 1];
        short[0] = MAGIC_BYTE;
        assert!(parse_header(&short).is_none());
    }

    #[test]
    fn pack_unpack_round_trips() {
        let pkts = vec![
            b"first packet".to_vec(),
            b"second, a bit longer packet".to_vec(),
            Vec::new(),
            vec![0xAB; 300],
        ];
        let packed = pack_packets(&pkts);
        let unpacked = unpack_packets(&packed);
        assert_eq!(unpacked, pkts);
    }

    #[test]
    fn pack_empty_input_is_empty_batch() {
        let packed = pack_packets(&[]);
        assert!(unpack_packets(&packed).is_empty());
    }

    #[test]
    fn unpack_drops_truncated_trailing_packet() {
        let pkts = vec![b"complete".to_vec(), b"also complete".to_vec()];
        let mut packed = pack_packets(&pkts);
        // Lop off the tail so the last length prefix promises more than is present.
        packed.truncate(packed.len() - 3);
        let unpacked = unpack_packets(&packed);
        // The two complete packets survive; the partial tail is dropped, no panic.
        assert_eq!(unpacked, pkts[..2.min(unpacked.len())].to_vec());
        assert!(unpacked.len() <= 2);
    }

    #[test]
    fn unpack_drops_dangling_length_prefix() {
        // A buffer that ends mid-length-prefix must not panic.
        let packed = vec![0x05u8];
        assert!(unpack_packets(&packed).is_empty());
    }

    #[test]
    fn superframe_v2_round_trips_to_identical_packets() {
        // A real batch of fountain packets (they share one header) must survive
        // pack_superframe -> unpack_superframe byte-identical to the originals.
        let data = vec![0x5Au8; 1500];
        let tx = TransportSender::new_with_source(&data, 64, 0xBEEF);
        let packets = tx.packets(8);
        assert!(
            packets.len() >= 2,
            "need a multi-packet batch to test dedup"
        );

        let packed = pack_superframe(&packets);
        assert_eq!(packed[0], SUPERFRAME_MAGIC_V2, "must be a v2 superframe");
        let unpacked = unpack_superframe(&packed);
        assert_eq!(unpacked, packets, "v2 round-trip must be byte-identical");
    }

    #[test]
    fn superframe_v2_is_smaller_than_v1_by_the_shared_header() {
        // The whole point: dedup saves HEADER_LEN bytes for every packet past
        // the first, minus the 1-byte superframe magic.
        let data = vec![0x33u8; 2000];
        let tx = TransportSender::new_with_source(&data, 80, 7);
        let packets = tx.packets(6);
        let n = packets.len();
        assert!(n >= 3);

        let v1 = pack_packets(&packets);
        let v2 = pack_superframe(&packets);
        let expected_saving = HEADER_LEN * (n - 1) - 1; // -1 for the v2 magic byte
        assert_eq!(
            v1.len() - v2.len(),
            expected_saving,
            "v2 should save HEADER_LEN*(n-1) - 1 bytes"
        );
    }

    #[test]
    fn superframe_v2_packets_decode_through_the_transport() {
        // End-to-end: unpacked v2 packets reassemble the original payload via
        // the unchanged TransportReceiver (with some loss, as fountain handles).
        let data: Vec<u8> = (0..3000u32).map(|i| (i.wrapping_mul(31)) as u8).collect();
        let tx = TransportSender::new_with_source(&data, 100, 0x1234);
        let packets = tx.packets(16);
        let packed = pack_superframe(&packets);
        let unpacked = unpack_superframe(&packed);

        let mut rx = TransportReceiver::new();
        let mut got = None;
        // Drop every 5th packet to prove loss tolerance is preserved.
        for (i, pkt) in unpacked.iter().enumerate() {
            if i % 5 == 4 {
                continue;
            }
            if let Some(done) = rx.push(pkt) {
                got = Some(done);
                break;
            }
        }
        assert_eq!(got.as_deref(), Some(data.as_slice()));
    }

    #[test]
    fn pack_superframe_falls_back_for_single_or_unframed_input() {
        // Fewer than two packets: nothing to dedup, emit v1 so unpack_packets works.
        let one = vec![b"loneliest packet".to_vec()];
        let packed = pack_superframe(&one);
        assert_ne!(packed.first(), Some(&SUPERFRAME_MAGIC_V2));
        assert_eq!(unpack_packets(&packed), one);

        // Packets without a valid shared header (raw bytes): fall back to v1.
        let raw = vec![vec![1u8, 2, 3], vec![4u8, 5, 6, 7]];
        let packed = pack_superframe(&raw);
        assert_ne!(packed.first(), Some(&SUPERFRAME_MAGIC_V2));
        assert_eq!(unpack_packets(&packed), raw);
    }

    #[test]
    fn unpack_superframe_routes_v1_batches_to_unpack_packets() {
        // A v1 pack_packets buffer fed to unpack_superframe must still split
        // correctly (single call site can handle both formats).
        let pkts = vec![b"alpha".to_vec(), b"bravo".to_vec(), b"charlie".to_vec()];
        let v1 = pack_packets(&pkts);
        assert_eq!(unpack_superframe(&v1), pkts);
    }

    #[test]
    fn unpack_superframe_drops_truncated_trailing_record() {
        let data = vec![0x77u8; 1200];
        let tx = TransportSender::new_with_source(&data, 64, 9);
        let packets = tx.packets(4);
        let mut packed = pack_superframe(&packets);
        packed.truncate(packed.len() - 3); // lop the tail mid-record
        let unpacked = unpack_superframe(&packed);
        // No panic; the surviving prefix is a subset of the originals.
        assert!(unpacked.len() < packets.len());
        assert_eq!(unpacked[..], packets[..unpacked.len()]);
    }

    #[cfg(feature = "encryption")]
    mod encryption {
        use super::*;

        fn key(b: u8) -> SessionKey {
            SessionKey::from_bytes([b; 32])
        }

        #[test]
        fn keyed_round_trip_through_fountain() {
            let data: Vec<u8> = (0..2500u32).map(|i| (i.wrapping_mul(17)) as u8).collect();
            let k = key(0xAB);
            let tx = TransportSender::new_with_source_keyed(&data, 100, 0x42, Some(&k));
            let packets = tx.packets(16);

            let mut rx = TransportReceiver::new_keyed(Some(key(0xAB)));
            let mut got = None;
            for (i, pkt) in packets.iter().enumerate() {
                if i % 6 == 5 {
                    continue; // drop some, fountain recovers
                }
                if let Some(done) = rx.push(pkt) {
                    got = Some(done);
                    break;
                }
            }
            assert_eq!(
                got.as_deref(),
                Some(data.as_slice()),
                "decrypts after reassembly"
            );
        }

        #[test]
        fn ciphertext_is_not_plaintext_on_the_wire() {
            let data = b"top secret coordinates 41.0,-74.0".to_vec();
            let k = key(0x11);
            let tx = TransportSender::new_with_source_keyed(&data, 200, 1, Some(&k));
            let packets = tx.packets(0);
            // The plaintext substring must not appear in any transmitted packet.
            for pkt in &packets {
                assert!(
                    !pkt.windows(data.len()).any(|w| w == &data[..]),
                    "plaintext leaked onto the wire"
                );
            }
        }

        #[test]
        fn wrong_key_never_delivers() {
            let data = vec![0x5Au8; 1800];
            let tx = TransportSender::new_with_source_keyed(&data, 100, 7, Some(&key(0x01)));
            let packets = tx.packets(24);

            let mut rx = TransportReceiver::new_keyed(Some(key(0x02)));
            for pkt in &packets {
                assert_eq!(rx.push(pkt), None, "a wrong key must never yield plaintext");
            }
            assert!(!rx.is_complete());
        }

        #[test]
        fn keyed_empty_payload_round_trips() {
            // An encrypted empty payload is non-empty on the wire (nonce+tag),
            // so it flows through RaptorQ normally and opens back to empty.
            let k = key(0x09);
            let tx = TransportSender::new_with_source_keyed(&[], 64, 3, Some(&k));
            let packets = tx.packets(2);
            assert!(parse_header(&packets[0]).unwrap().payload_len > 0);

            let mut rx = TransportReceiver::new_keyed(Some(key(0x09)));
            let mut got = None;
            for pkt in &packets {
                if let Some(done) = rx.push(pkt) {
                    got = Some(done);
                    break;
                }
            }
            assert_eq!(got.as_deref(), Some(&b""[..]));
        }

        #[test]
        fn none_key_is_plaintext_passthrough() {
            // new_with_source_keyed(None) must be byte-identical to the plain
            // constructor, so the feature-on build with no key is a no-op.
            let data = b"plaintext when no key is set".to_vec();
            let keyed = TransportSender::new_with_source_keyed(&data, 80, 5, None).packets(3);
            let plain = TransportSender::new_with_source(&data, 80, 5).packets(3);
            assert_eq!(keyed, plain);
        }
    }
}
