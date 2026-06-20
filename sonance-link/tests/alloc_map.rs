//! B2 wire-compatibility gates for the per-subcarrier bit-allocation map.
//!
//! The allocation map is the PHY sidecar that tells the decoder which QAM order
//! each data subcarrier carries (true bit-loading). It is its own versioned,
//! CRC-protected wire object so that:
//!   - a decoder that doesn't understand a future map version rejects it
//!     cleanly (never silently misparses into the wrong orders), and
//!   - bumping the map version is a clean, detectable event.
//!
//! These tests are RED until `sonance_link::alloc` exists.

use sonance_dsp::qam::Qam;
use sonance_link::alloc::{AllocMap, AllocMapError, ALLOC_MAP_VERSION};

#[test]
fn alloc_map_round_trips_on_wire() {
    let orders = vec![
        Qam::Bpsk,
        Qam::Qpsk,
        Qam::Qam16,
        Qam::Qam64,
        Qam::Qam256,
        Qam::Qam1024,
        Qam::Qpsk,
    ];
    let map = AllocMap::new(orders.clone());
    let wire = map.to_wire();
    let back = AllocMap::from_wire(&wire).expect("valid map decodes");
    assert_eq!(back.orders(), &orders[..]);
}

#[test]
fn empty_map_round_trips() {
    let map = AllocMap::new(Vec::new());
    let wire = map.to_wire();
    let back = AllocMap::from_wire(&wire).unwrap();
    assert!(back.orders().is_empty());
}

#[test]
fn unknown_version_is_rejected_not_misparsed() {
    // The wire-compat contract: an allocation map written by a *newer* sonance
    // (a bumped ALLOC_MAP_VERSION) must be rejected with UnsupportedVersion, NOT
    // silently parsed into a wrong per-bin order vector. This guards every
    // existing m*/a* gate from a future map-format change.
    let map = AllocMap::new(vec![Qam::Qam16, Qam::Qam64]);
    let mut wire = map.to_wire();
    // Corrupt the version byte to a future version and fix the CRC so the
    // version check (not the CRC) is what rejects it.
    wire[0] = ALLOC_MAP_VERSION.wrapping_add(7);
    let fixed = AllocMap::fix_crc_for_test(&wire);
    match AllocMap::from_wire(&fixed) {
        Err(AllocMapError::UnsupportedVersion(v)) => {
            assert_eq!(v, ALLOC_MAP_VERSION.wrapping_add(7));
        }
        other => panic!("expected UnsupportedVersion, got {other:?}"),
    }
}

#[test]
fn version_byte_bumps_cleanly() {
    // Current writer must stamp the current version. If someone bumps the
    // format, this asserts the stamp moves with it (catches a forgotten bump).
    let map = AllocMap::new(vec![Qam::Bpsk]);
    let wire = map.to_wire();
    assert_eq!(wire[0], ALLOC_MAP_VERSION);
}

#[test]
fn corrupt_map_crc_is_caught() {
    let map = AllocMap::new(vec![Qam::Qam16, Qam::Qam64, Qam::Qpsk]);
    let mut wire = map.to_wire();
    // Flip a bit in the body (after the version byte).
    let last = wire.len() - 1;
    wire[last - 1] ^= 0x01;
    assert_eq!(AllocMap::from_wire(&wire), Err(AllocMapError::Crc));
}

#[test]
fn truncated_map_is_too_short() {
    let map = AllocMap::new(vec![Qam::Qam16, Qam::Qam64]);
    let wire = map.to_wire();
    assert_eq!(
        AllocMap::from_wire(&wire[..1]),
        Err(AllocMapError::TooShort)
    );
}
