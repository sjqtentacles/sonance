//! Wire framing: versioned header + CRC32, with bit (de)packing helpers.
//!
//! The frame is the documented, versioned wire format (a differentiator: like
//! ggwave, third parties can build compatible decoders from the spec). Layout:
//!
//! ```text
//!   +---------+---------+----------+-------------------+---------+
//!   | MAGIC   | VERSION | PROFILE  | PAYLOAD_LEN (u16) | HDR_CRC |
//!   |  1 B    |  1 B    |  1 B     |       2 B         |  1 B    |
//!   +---------+---------+----------+-------------------+---------+
//!   | PAYLOAD (PAYLOAD_LEN bytes) ...                            |
//!   +-----------------------------------------------------------+
//!   | PAYLOAD_CRC32 (4 B)                                        |
//!   +-----------------------------------------------------------+
//! ```
//!
//! The header has its own small CRC so a corrupt length can't make the decoder
//! read a wild payload size. The payload CRC32 is the integrity gate that lets
//! property tests assert "decode correctly or fail cleanly — never silent
//! corruption".

use crc::{Crc, CRC_32_ISO_HDLC};

/// Magic byte identifying a sonance frame.
pub const MAGIC: u8 = 0x53; // 'S'
/// Wire-format version. Bump on incompatible changes.
pub const VERSION: u8 = 1;
/// Bytes in the fixed header.
pub const HEADER_LEN: usize = 6;
/// Bytes in the trailing payload CRC.
pub const PAYLOAD_CRC_LEN: usize = 4;

const CRC32: Crc<u32> = Crc::<u32>::new(&CRC_32_ISO_HDLC);

/// Errors decoding a frame from bytes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FrameError {
    /// Buffer too short to contain a header.
    TooShort,
    /// Magic byte mismatch — not a sonance frame.
    BadMagic,
    /// Version not understood by this decoder.
    UnsupportedVersion(u8),
    /// Header CRC failed — the header bytes are corrupt.
    HeaderCrc,
    /// Declared payload length doesn't fit the provided buffer.
    LengthMismatch,
    /// Payload CRC32 failed — payload is corrupt (caught, not silently passed).
    PayloadCrc,
}

impl core::fmt::Display for FrameError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{self:?}")
    }
}

impl std::error::Error for FrameError {}

/// A parsed frame header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    pub version: u8,
    pub profile: u8,
    pub payload_len: u16,
}

/// Small CRC over the first 5 header bytes (everything before HDR_CRC).
fn header_crc(bytes: &[u8]) -> u8 {
    // XOR-fold the 5 header bytes with a constant — cheap and adequate for a
    // 5-byte field (its only job is to reject a corrupt length).
    let mut c = 0xA5u8;
    for &b in &bytes[..HEADER_LEN - 1] {
        c = c.rotate_left(3) ^ b;
    }
    c
}

/// Encode `payload` into a full frame `[header | payload | crc32]`.
pub fn encode_frame(profile: u8, payload: &[u8]) -> Vec<u8> {
    assert!(payload.len() <= u16::MAX as usize, "payload too large");
    let mut out = Vec::with_capacity(HEADER_LEN + payload.len() + PAYLOAD_CRC_LEN);
    out.push(MAGIC);
    out.push(VERSION);
    out.push(profile);
    let len = payload.len() as u16;
    out.push((len & 0xFF) as u8);
    out.push((len >> 8) as u8);
    let hc = header_crc(&out);
    out.push(hc);

    out.extend_from_slice(payload);

    let crc = CRC32.checksum(payload);
    out.extend_from_slice(&crc.to_le_bytes());
    out
}

/// Parse and validate the header at the start of `bytes`.
pub fn decode_header(bytes: &[u8]) -> Result<Header, FrameError> {
    if bytes.len() < HEADER_LEN {
        return Err(FrameError::TooShort);
    }
    if bytes[0] != MAGIC {
        return Err(FrameError::BadMagic);
    }
    if bytes[1] != VERSION {
        return Err(FrameError::UnsupportedVersion(bytes[1]));
    }
    if header_crc(bytes) != bytes[HEADER_LEN - 1] {
        return Err(FrameError::HeaderCrc);
    }
    let payload_len = u16::from_le_bytes([bytes[3], bytes[4]]);
    Ok(Header {
        version: bytes[1],
        profile: bytes[2],
        payload_len,
    })
}

/// Decode and validate a full frame, returning the payload bytes.
pub fn decode_frame(bytes: &[u8]) -> Result<Vec<u8>, FrameError> {
    let hdr = decode_header(bytes)?;
    let plen = hdr.payload_len as usize;
    let total = HEADER_LEN + plen + PAYLOAD_CRC_LEN;
    if bytes.len() < total {
        return Err(FrameError::LengthMismatch);
    }
    let payload = &bytes[HEADER_LEN..HEADER_LEN + plen];
    let crc_bytes = &bytes[HEADER_LEN + plen..total];
    let got = u32::from_le_bytes([crc_bytes[0], crc_bytes[1], crc_bytes[2], crc_bytes[3]]);
    let want = CRC32.checksum(payload);
    if got != want {
        return Err(FrameError::PayloadCrc);
    }
    Ok(payload.to_vec())
}

/// Total framed size for a payload of `n` bytes.
pub fn framed_len(n: usize) -> usize {
    HEADER_LEN + n + PAYLOAD_CRC_LEN
}

/// Pack bytes (LSB-first) into a bit vector of 0/1 `u8`s.
pub fn bytes_to_bits(bytes: &[u8]) -> Vec<u8> {
    let mut bits = Vec::with_capacity(bytes.len() * 8);
    for &b in bytes {
        for i in 0..8 {
            bits.push((b >> i) & 1);
        }
    }
    bits
}

/// Pack bits (LSB-first) back into bytes. Trailing partial bytes are dropped.
pub fn bits_to_bytes(bits: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(bits.len() / 8);
    for chunk in bits.chunks_exact(8) {
        let mut b = 0u8;
        for (i, &bit) in chunk.iter().enumerate() {
            if bit != 0 {
                b |= 1 << i;
            }
        }
        out.push(b);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frame_round_trips() {
        let payload = b"hello over sound";
        let frame = encode_frame(0, payload);
        let got = decode_frame(&frame).unwrap();
        assert_eq!(got, payload);
    }

    #[test]
    fn empty_payload_round_trips() {
        let frame = encode_frame(3, b"");
        assert_eq!(decode_frame(&frame).unwrap(), Vec::<u8>::new());
    }

    #[test]
    fn header_parses_fields() {
        let frame = encode_frame(7, &[1, 2, 3]);
        let h = decode_header(&frame).unwrap();
        assert_eq!(h.version, VERSION);
        assert_eq!(h.profile, 7);
        assert_eq!(h.payload_len, 3);
    }

    #[test]
    fn bad_magic_rejected() {
        let mut frame = encode_frame(0, b"x");
        frame[0] = 0;
        assert_eq!(decode_header(&frame), Err(FrameError::BadMagic));
    }

    #[test]
    fn single_bit_flip_in_payload_caught_by_crc() {
        let payload = b"the quick brown fox";
        let mut frame = encode_frame(0, payload);
        // Flip one bit in the payload region.
        frame[HEADER_LEN + 3] ^= 0x04;
        assert_eq!(decode_frame(&frame), Err(FrameError::PayloadCrc));
    }

    #[test]
    fn corrupt_length_caught_by_header_crc() {
        let mut frame = encode_frame(0, b"data");
        frame[3] = 0xFF; // corrupt low length byte
        assert_eq!(decode_header(&frame), Err(FrameError::HeaderCrc));
    }

    #[test]
    fn truncated_frame_is_length_mismatch() {
        let frame = encode_frame(0, b"abcdef");
        let truncated = &frame[..frame.len() - 3];
        assert_eq!(decode_frame(truncated), Err(FrameError::LengthMismatch));
    }

    #[test]
    fn bits_round_trip() {
        let bytes = vec![0x00, 0xFF, 0xA5, 0x5A, 0x01, 0x80];
        let bits = bytes_to_bits(&bytes);
        assert_eq!(bits.len(), bytes.len() * 8);
        assert_eq!(bits_to_bytes(&bits), bytes);
    }

    #[test]
    fn version_mismatch_rejected() {
        let mut frame = encode_frame(0, b"x");
        frame[1] = 99;
        // Header CRC covers version, so a raw bump trips HeaderCrc first; fix
        // the CRC to isolate the version check.
        let hc = {
            let mut c = 0xA5u8;
            for &b in &frame[..HEADER_LEN - 1] {
                c = c.rotate_left(3) ^ b;
            }
            c
        };
        frame[HEADER_LEN - 1] = hc;
        assert_eq!(
            decode_header(&frame),
            Err(FrameError::UnsupportedVersion(99))
        );
    }
}
