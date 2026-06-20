//! A7: short cyclic prefix for the close-range Fast / FastWide profiles.
//!
//! Literature ties the OFDM cyclic prefix to the channel's max delay spread:
//! at Fs=48 kHz with a 2048-pt symbol, CP 256 = ~5.3 ms guard, CP 128 = ~2.7 ms.
//! Cutting the CP trims per-symbol airtime (a direct goodput win) but only stays
//! safe when the delay spread is short — i.e. the close-range / low-reverb links
//! the Fast family already targets. These gates lock in that the shorter CP
//! still holds byte-exact on (a) an ideal channel, (b) an AWGN floor, and (c) a
//! small low-reverb room at high SNR. If any regresses, the CP stays at 256.

use sonance::{Decoder, Encoder, Event, Profile};
use sonance_sim::{Channel, RoomKind};

fn round_trip(profile: Profile, payload: &[u8], channel: &Channel) -> Option<Vec<u8>> {
    let enc = Encoder::new(profile);
    let pcm = enc.encode(payload);
    let mut feed = vec![0.0f32; 2000];
    feed.extend_from_slice(&pcm);
    feed.extend(std::iter::repeat_n(0.0, 2000));

    let rx = channel.process(&feed);
    let mut dec = Decoder::new(profile);
    dec.push(&rx);
    dec.flush();
    while let Some(ev) = dec.next_event() {
        if let Event::Decoded(m) = ev {
            return Some(m);
        }
    }
    None
}

fn cp_len(profile: Profile) -> usize {
    profile.ofdm_plan().cp
}

#[test]
fn fast_family_uses_the_short_cyclic_prefix() {
    // The whole point of this pass: Fast/FastWide drop to CP 128 (from the
    // Balanced family's 512 and the prior Fast 256) to cut airtime, while
    // Balanced keeps its generous guard for reverb tolerance.
    assert_eq!(cp_len(Profile::Fast), 128, "Fast CP must be 128");
    assert_eq!(cp_len(Profile::FastWide), 128, "FastWide CP must be 128");
    assert!(
        cp_len(Profile::Balanced) > 128,
        "Balanced must keep its long guard"
    );
}

#[test]
fn fast_short_cp_round_trips_on_ideal_channel() {
    let payload = b"fast short-cp profile carries bytes end to end on a clean link with no isi";
    assert_eq!(
        round_trip(Profile::Fast, payload, &Channel::ideal()).as_deref(),
        Some(&payload[..])
    );
    assert_eq!(
        round_trip(Profile::FastWide, payload, &Channel::ideal()).as_deref(),
        Some(&payload[..])
    );
}

#[test]
fn fast_short_cp_decodes_at_its_snr_floor() {
    // The shorter CP must not erode the AWGN floor (no ISI on AWGN, so this is
    // really a regression guard that the symbol geometry still demods cleanly).
    let payload = b"reliability floor for the short cyclic prefix fast profile under awgn noise";
    let trials = 12;
    let mut fast_ok = 0;
    let mut wide_ok = 0;
    for t in 0..trials {
        let ch = Channel::awgn(15.0, 0x7C0F + t);
        if round_trip(Profile::Fast, payload, &ch).as_deref() == Some(&payload[..]) {
            fast_ok += 1;
        }
        if round_trip(Profile::FastWide, payload, &ch).as_deref() == Some(&payload[..]) {
            wide_ok += 1;
        }
    }
    assert!(
        fast_ok >= 11,
        "Fast PER too high at 15 dB AWGN: {fast_ok}/{trials}"
    );
    assert!(
        wide_ok >= 11,
        "FastWide PER too high at 15 dB AWGN: {wide_ok}/{trials}"
    );
}

#[test]
fn fast_short_cp_survives_a_low_reverb_room() {
    // The load-bearing gate: a 2.7 ms guard must still cover the delay spread of
    // a small low-reverb room (the close-range regime these profiles advertise).
    // If the IR's tail exceeds the guard, ISI bleeds across symbols and this
    // fails — in which case the CP must go back to 256.
    let payload = b"fast short cp profile through a small low-reverb room at a healthy snr level";
    let fast = round_trip(
        Profile::Fast,
        payload,
        &Channel::reverb_only(RoomKind::Small, 48_000.0, 30.0, 0xF007),
    );
    assert_eq!(
        fast.as_deref(),
        Some(&payload[..]),
        "Fast failed in small room"
    );

    let wide = round_trip(
        Profile::FastWide,
        payload,
        &Channel::reverb_only(RoomKind::Small, 48_000.0, 30.0, 0xF017),
    );
    assert_eq!(
        wide.as_deref(),
        Some(&payload[..]),
        "FastWide failed in small room"
    );
}
