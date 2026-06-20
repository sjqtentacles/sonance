//! Property-based M2 tests.
//!
//! These fuzz the codec with arbitrary payloads (and seeds) to flush out
//! edge cases that hand-written examples miss: empty payloads, single bytes,
//! lengths that land exactly on a block/symbol boundary, byte values that
//! stress the framing/CRC, etc. Two invariants are asserted:
//!
//!   1. **Lossless over a clean channel** — any payload survives an ideal
//!      round trip exactly.
//!   2. **Integrity contract** — over a noisy channel the decoder may drop a
//!      frame, but it must NEVER hand back bytes that differ from what was
//!      sent. Silent corruption is the one unforgivable failure.

use proptest::prelude::*;
use sonance::{Decoder, Encoder, Event, Profile};
use sonance_sim::Channel;

fn round_trip(payload: &[u8], channel: &Channel) -> Option<Vec<u8>> {
    let enc = Encoder::new(Profile::Balanced);
    let pcm = enc.encode(payload);
    let mut feed = vec![0.0f32; 1500];
    feed.extend_from_slice(&pcm);
    feed.extend(std::iter::repeat_n(0.0, 1500));

    let rx = channel.process(&feed);
    let mut dec = Decoder::new(Profile::Balanced);
    dec.push(&rx);
    while let Some(ev) = dec.next_event() {
        if let Event::Decoded(m) = ev {
            return Some(m);
        }
    }
    None
}

proptest! {
    // Keep case counts modest: each case runs a full encode + FFT-heavy decode.
    #![proptest_config(ProptestConfig::with_cases(48))]

    /// Any payload (0..=512 bytes) survives a clean channel bit-exact.
    #[test]
    fn ideal_channel_is_lossless(payload in proptest::collection::vec(any::<u8>(), 0..=512)) {
        let got = round_trip(&payload, &Channel::ideal());
        prop_assert_eq!(got.as_deref(), Some(&payload[..]));
    }

    /// Over a moderate-SNR channel, the decoder either returns the *exact*
    /// payload or nothing — never corrupted bytes.
    #[test]
    fn noisy_channel_never_silently_corrupts(
        payload in proptest::collection::vec(any::<u8>(), 0..=256),
        seed in any::<u64>(),
    ) {
        let ch = Channel::awgn(10.0, seed);
        if let Some(got) = round_trip(&payload, &ch) {
            prop_assert_eq!(got, payload);
        }
    }
}
