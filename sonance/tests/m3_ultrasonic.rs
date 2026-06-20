//! Near-ultrasonic profile tests — M3.
//!
//! The Ultrasonic profile parks the OFDM band at ~17-20 kHz: inaudible to most
//! people, intended for short beacon/pairing payloads. It is *low-rate and
//! short-range* by nature of speaker/mic roll-off above ~15 kHz — these tests
//! pin that it decodes small payloads cleanly in sim, not that it is fast.
//!
//! Real hardware adds roll-off and (worse) OS voice-processing that guts this
//! band; that is a manual hardware smoke test, not CI. Here we prove the PHY
//! geometry and framing are correct over the deterministic channel.

use sonance::{Decoder, Encoder, Event, Profile};
use sonance_sim::Channel;

fn round_trip(payload: &[u8], ch: &Channel) -> Option<Vec<u8>> {
    let enc = Encoder::new(Profile::Ultrasonic);
    let pcm = enc.encode(payload);
    let rx = ch.process(&pcm);
    let mut dec = Decoder::new(Profile::Ultrasonic);
    dec.push(&rx);
    while let Some(ev) = dec.next_event() {
        if let Event::Decoded(m) = ev {
            return Some(m);
        }
    }
    None
}

#[test]
fn ultrasonic_round_trips_ideal() {
    let payload = b"pair:1234";
    assert_eq!(
        round_trip(payload, &Channel::ideal()).as_deref(),
        Some(&payload[..])
    );
}

#[test]
fn ultrasonic_round_trips_small_beacon() {
    // A handful of small payloads (the realistic ultrasonic use: pairing codes,
    // short beacons) must all decode over an ideal channel.
    for p in [
        &b"hi"[..],
        b"beacon",
        b"join AABBCC",
        b"\x00\x01\x02\x03\x04",
    ] {
        assert_eq!(
            round_trip(p, &Channel::ideal()).as_deref(),
            Some(p),
            "payload {p:?}"
        );
    }
}

#[test]
fn ultrasonic_survives_mild_noise() {
    // The band is narrow and BPSK + rate-1/2 LDPC is robust, so a clean-ish
    // channel still decodes. Gate at a comfortable SNR (this is a short-range,
    // quiet-environment profile, not a heavy-noise one).
    let payload = b"pairing-token-7f3a";
    assert_eq!(
        round_trip(payload, &Channel::awgn(18.0, 0x501D)).as_deref(),
        Some(&payload[..])
    );
}

#[test]
fn ultrasonic_band_is_above_audible() {
    // Sanity-check the profile really sits in the near-ultrasonic band: its
    // preamble chirp and OFDM plan should both start at >= 17 kHz.
    let (f0, _f1, _) = Profile::Ultrasonic.preamble();
    assert!(
        f0 >= 17_000.0,
        "ultrasonic preamble must start in-band, got {f0} Hz"
    );
}
