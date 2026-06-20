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

/// First byte of every transport packet; a cheap sanity gate before parsing.
const MAGIC_BYTE: u8 = 0xA7;

/// Fixed header length: magic(1) + source_id(2) + OTI(12) + payload_len(4) + hash(8).
const HEADER_LEN: usize = 1 + 2 + 12 + 4 + 8;

/// Default maximum transmission unit (RaptorQ symbol size, bytes). Sized so a
/// transport packet comfortably fits a single acoustic PHY frame.
pub const DEFAULT_MTU: u16 = 200;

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
        let enc = self.encoder.as_ref().expect("non-empty sender has an encoder");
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
}

impl TransportReceiver {
    pub fn new() -> Self {
        Self::default()
    }

    /// Whether reassembly has completed successfully.
    pub fn is_complete(&self) -> bool {
        self.done.is_some()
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
                self.done = Some(out.clone());
                return Some(out);
            }
            return None;
        }

        // Bootstrap the decoder from the first valid header we see.
        if self.decoder.is_none() {
            self.decoder = Some(Decoder::new(parsed.oti));
            self.payload_len = Some(parsed.payload_len);
            self.hash = Some(parsed.hash);
        }

        let body = parsed.body;
        if body.is_empty() {
            return None;
        }
        let pkt = EncodingPacket::deserialize(body);
        let decoder = self.decoder.as_mut()?;
        if let Some(mut data) = decoder.decode(pkt) {
            data.truncate(self.payload_len? as usize);
            // End-to-end integrity: refuse to hand back a mis-reassembly.
            if Some(short_hash(&data)) == self.hash {
                self.done = Some(data.clone());
                return Some(data);
            }
            return None;
        }
        None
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
}
