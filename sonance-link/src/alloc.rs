//! Per-subcarrier bit-allocation map — the PHY sidecar for true bit-loading.
//!
//! With per-subcarrier bit-loading (Workstream B) each OFDM data subcarrier may
//! carry a *different* QAM order, chosen by the water-fill allocator
//! ([`crate::rate::allocate_bits`]) from the measured per-bin SNR. The decoder
//! must know each bin's order before it can demap, so that order vector travels
//! as its own small, versioned, CRC-protected wire object — the **allocation
//! map**.
//!
//! Why a self-contained versioned object (and not folded into the byte frame
//! header in [`crate::framing`]): the byte frame is the *payload* wire format
//! and its `VERSION` must not churn every time we evolve the PHY. The allocation
//! map is a PHY-negotiation artifact (like a chosen [`RateRung`](crate::rate)),
//! so it carries its own [`ALLOC_MAP_VERSION`]. Bumping the PHY map format is
//! then a clean, independently-detectable event: an old decoder reading a newer
//! map rejects it with [`AllocMapError::UnsupportedVersion`] rather than
//! silently misparsing it into the wrong per-bin orders.
//!
//! Wire layout:
//! ```text
//!   +---------+-----------+----------------------+-----------+
//!   | VERSION | COUNT(u16)| ORDERS (COUNT bytes) | CRC32 (4) |
//!   |  1 B    |   2 B     |   1 wire_id per bin  |    4 B    |
//!   +---------+-----------+----------------------+-----------+
//! ```
//! Each order byte is a [`Qam::wire_id`]. The CRC covers everything before it.

use crc::{Crc, CRC_32_ISO_HDLC};
use sonance_dsp::qam::Qam;

/// Wire-format version of the allocation map. Bump on any incompatible change
/// to the layout below; an old decoder will then reject the new map cleanly.
pub const ALLOC_MAP_VERSION: u8 = 1;

const CRC32: Crc<u32> = Crc::<u32>::new(&CRC_32_ISO_HDLC);

/// Errors decoding an [`AllocMap`] from bytes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AllocMapError {
    /// Buffer too short to contain even the fixed header.
    TooShort,
    /// Map version not understood by this decoder.
    UnsupportedVersion(u8),
    /// Declared bin count doesn't fit the provided buffer.
    LengthMismatch,
    /// An order byte is not a valid [`Qam::wire_id`].
    BadOrder(u8),
    /// CRC32 over the map failed — corrupt map (caught, never silently used).
    Crc,
}

impl core::fmt::Display for AllocMapError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{self:?}")
    }
}

impl std::error::Error for AllocMapError {}

/// Fixed bytes preceding the variable order list: version(1) + count(2).
const HEADER_LEN: usize = 3;
/// Trailing CRC32 length.
const CRC_LEN: usize = 4;

/// A per-data-subcarrier QAM allocation, in `active_bins()` data order.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AllocMap {
    orders: Vec<Qam>,
}

impl AllocMap {
    /// Build a map from a per-data-bin order vector (one entry per data bin).
    pub fn new(orders: Vec<Qam>) -> Self {
        Self { orders }
    }

    /// The per-bin orders, in data-bin order.
    pub fn orders(&self) -> &[Qam] {
        &self.orders
    }

    /// Total information bits one OFDM symbol carries under this allocation.
    pub fn bits_per_symbol(&self) -> usize {
        self.orders.iter().map(|q| q.bits_per_symbol()).sum()
    }

    /// Serialize to the versioned, CRC-protected wire form.
    pub fn to_wire(&self) -> Vec<u8> {
        let count = self.orders.len();
        debug_assert!(count <= u16::MAX as usize, "allocation map too large");
        let mut out = Vec::with_capacity(HEADER_LEN + count + CRC_LEN);
        out.push(ALLOC_MAP_VERSION);
        out.push((count & 0xFF) as u8);
        out.push((count >> 8) as u8);
        for q in &self.orders {
            out.push(q.wire_id());
        }
        let crc = CRC32.checksum(&out);
        out.extend_from_slice(&crc.to_le_bytes());
        out
    }

    /// Parse and validate a map from `bytes`. Rejects unknown versions, bad
    /// lengths, invalid order bytes, and CRC failures rather than ever
    /// returning a wrong allocation.
    pub fn from_wire(bytes: &[u8]) -> Result<AllocMap, AllocMapError> {
        if bytes.len() < HEADER_LEN + CRC_LEN {
            return Err(AllocMapError::TooShort);
        }
        let version = bytes[0];
        if version != ALLOC_MAP_VERSION {
            return Err(AllocMapError::UnsupportedVersion(version));
        }
        let count = u16::from_le_bytes([bytes[1], bytes[2]]) as usize;
        let total = HEADER_LEN + count + CRC_LEN;
        if bytes.len() < total {
            return Err(AllocMapError::LengthMismatch);
        }
        // CRC covers everything before the trailing 4 bytes.
        let body = &bytes[..HEADER_LEN + count];
        let crc_bytes = &bytes[HEADER_LEN + count..total];
        let got = u32::from_le_bytes([crc_bytes[0], crc_bytes[1], crc_bytes[2], crc_bytes[3]]);
        if got != CRC32.checksum(body) {
            return Err(AllocMapError::Crc);
        }
        let mut orders = Vec::with_capacity(count);
        for &b in &bytes[HEADER_LEN..HEADER_LEN + count] {
            match Qam::from_wire_id(b) {
                Some(q) => orders.push(q),
                None => return Err(AllocMapError::BadOrder(b)),
            }
        }
        Ok(AllocMap { orders })
    }

    /// Test helper: recompute and patch the CRC of a (possibly hand-mutated)
    /// wire buffer so a test can isolate the *version* check from the CRC check.
    #[doc(hidden)]
    pub fn fix_crc_for_test(bytes: &[u8]) -> Vec<u8> {
        let mut out = bytes.to_vec();
        let body_len = out.len() - CRC_LEN;
        let crc = CRC32.checksum(&out[..body_len]);
        out[body_len..].copy_from_slice(&crc.to_le_bytes());
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bits_per_symbol_sums_orders() {
        let m = AllocMap::new(vec![Qam::Bpsk, Qam::Qam16, Qam::Qam64]);
        assert_eq!(m.bits_per_symbol(), 1 + 4 + 6);
    }

    #[test]
    fn bad_order_byte_rejected() {
        let m = AllocMap::new(vec![Qam::Qpsk]);
        let mut wire = m.to_wire();
        // Order byte sits right after the 3-byte header.
        wire[HEADER_LEN] = 200;
        let fixed = AllocMap::fix_crc_for_test(&wire);
        assert_eq!(
            AllocMap::from_wire(&fixed),
            Err(AllocMapError::BadOrder(200))
        );
    }
}
