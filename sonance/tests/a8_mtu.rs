//! A8: per-profile MTU. Higher-capacity profiles (wider band / higher QAM)
//! carry more bytes per OFDM symbol, so a one-size MTU (180) makes their packets
//! occupy fewer symbols than necessary - more packets, more per-packet records,
//! lower goodput. `Profile::recommended_mtu` scales the symbol size with the
//! profile's capacity. These gates lock in that each profile's recommended MTU
//! still reconstructs byte-exact (the gate that bounds how large the MTU can go)
//! and that the high-capacity profiles actually get a larger MTU.

use sonance::audio::{MockSink, MockSource};
use sonance::stream::{StreamReceiver, StreamSender};
use sonance::Profile;
use sonance_sim::Channel;

/// Stream `payload` at `profile`'s recommended MTU as superframes over `channel`
/// and return the reconstructed bytes (or None).
fn round_trip_superframes(profile: Profile, payload: &[u8], channel: &Channel) -> Option<Vec<u8>> {
    let mtu = profile.recommended_mtu();
    let tx = StreamSender::new(profile, MockSink::new(48_000), mtu);
    let frames = tx.encode_superframes(payload, 16, 8);

    let mut pcm = Vec::new();
    for frame in &frames {
        pcm.extend_from_slice(&channel.process(frame));
        pcm.extend(std::iter::repeat_n(0.0f32, 512));
    }

    let src = MockSource::new(48_000, pcm);
    let mut rx = StreamReceiver::new(profile, src).with_superframes(true);
    rx.recv_blocking().ok().flatten()
}

#[test]
fn recommended_mtu_scales_with_profile_capacity() {
    // Wider-band / higher-QAM profiles must get a strictly larger MTU than the
    // narrow-band Balanced baseline; that is the whole point of the per-profile
    // sizing.
    assert_eq!(Profile::Balanced.recommended_mtu(), 180);
    assert!(Profile::Fast.recommended_mtu() > Profile::Balanced.recommended_mtu());
    assert!(Profile::FastWide.recommended_mtu() > Profile::Fast.recommended_mtu());
    assert!(Profile::Cable.recommended_mtu() > Profile::FastWide.recommended_mtu());
}

#[test]
fn balanced_recommended_mtu_round_trips() {
    let payload: Vec<u8> = (0..4096u32).map(|i| (i.wrapping_mul(31)) as u8).collect();
    let got = round_trip_superframes(Profile::Balanced, &payload, &Channel::ideal());
    assert_eq!(got.as_deref(), Some(payload.as_slice()));
}

#[test]
fn fast_recommended_mtu_round_trips() {
    let payload: Vec<u8> = (0..4096u32).map(|i| (i.wrapping_mul(37)) as u8).collect();
    let got = round_trip_superframes(Profile::Fast, &payload, &Channel::ideal());
    assert_eq!(got.as_deref(), Some(payload.as_slice()));
}

#[test]
fn fastwide_recommended_mtu_round_trips() {
    let payload: Vec<u8> = (0..4096u32).map(|i| (i.wrapping_mul(41)) as u8).collect();
    let got = round_trip_superframes(Profile::FastWide, &payload, &Channel::ideal());
    assert_eq!(got.as_deref(), Some(payload.as_slice()));
}

#[test]
fn cable_recommended_mtu_round_trips() {
    let payload: Vec<u8> = (0..8192u32).map(|i| (i.wrapping_mul(43)) as u8).collect();
    let got = round_trip_superframes(Profile::Cable, &payload, &Channel::ideal());
    assert_eq!(got.as_deref(), Some(payload.as_slice()));
}

#[test]
fn fastwide_recommended_mtu_survives_awgn() {
    // The larger MTU must not erode reliability at the profile's working SNR.
    let payload: Vec<u8> = (0..4096u32).map(|i| (i.wrapping_mul(29)) as u8).collect();
    let got = round_trip_superframes(
        Profile::FastWide,
        &payload,
        &Channel::awgn(20.0, 0x4D54_5530),
    );
    assert_eq!(got.as_deref(), Some(payload.as_slice()));
}
