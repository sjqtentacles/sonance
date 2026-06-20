//! A9: the realistic close-range channel (the missing middle).
//!
//! Every other reverb gate in this suite uses `RoomKind::Small` (~20 ms tail,
//! "almost anechoic"). The library's stated target is outdoors / indoors within
//! ~10 ft, which `RoomKind::CloseRange` (~50 ms tail) models - between `Small`
//! and `Normal`. These gates turn "we think it's reliable" into a documented
//! per-profile envelope on that realistic channel.
//!
//! Channel choice: `reverb_only` (no band-limit), because `Channel::room`
//! hard-limits to 300-9000 Hz and would falsely fail FastWide's 9-14 kHz band.
//! The narrow-band profiles additionally face the fuller `room()` (distortion +
//! clip + SFO) where 300-9000 Hz is representative.

use sonance::audio::{MockSink, MockSource};
use sonance::auto::{select_from_sounding, sounding_signal};
use sonance::stream::{StreamReceiver, StreamSender};
use sonance::{Decoder, Encoder, Event, Profile};
use sonance_sim::{Channel, RoomKind};

/// Single-frame encode -> channel -> decode, byte-exact or None. Mirrors a6/a7.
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

/// Pass-rate of `round_trip` over `trials` distinct seeds at `snr` dB through a
/// CloseRange reverb-only channel. Multi-seed so the gate isn't one lucky IR.
fn close_range_pass_rate(profile: Profile, payload: &[u8], snr: f32, trials: u64) -> u64 {
    (0..trials)
        .filter(|t| {
            let ch = Channel::reverb_only(RoomKind::CloseRange, 48_000.0, snr, 0xC105E + t);
            round_trip(profile, payload, &ch).as_deref() == Some(payload)
        })
        .count() as u64
}

#[test]
fn balanced_holds_through_close_range() {
    // Balanced's CP-512 (~10.7 ms guard) should comfortably cover CloseRange's
    // ~50 ms tail's significant energy at a healthy SNR: the robust default must
    // work in the realistic room.
    let payload = b"balanced profile across the table within ten feet at a healthy operating snr";
    let ok = close_range_pass_rate(Profile::Balanced, payload, 28.0, 12);
    assert!(
        ok >= 11,
        "Balanced PER too high through CloseRange: {ok}/12"
    );
}

#[test]
fn balanced_holds_through_full_close_range_room() {
    // The fuller room() adds distortion + clip + SFO on top of reverb; its
    // 300-9000 Hz band-limit is representative for Balanced's 1-9 kHz band.
    let payload = b"balanced through the full close-range room with distortion clip and clock skew";
    let ok = (0..12u64)
        .filter(|t| {
            let ch = Channel::room(RoomKind::CloseRange, 48_000.0, 30.0, 0xB0007 + t);
            round_trip(Profile::Balanced, payload, &ch).as_deref() == Some(&payload[..])
        })
        .count();
    assert!(
        ok >= 11,
        "Balanced PER too high through full CloseRange room: {ok}/12"
    );
}

#[test]
fn fast_holds_through_close_range() {
    // Measured result (24/24 across seeds at 25-40 dB): Fast's CP-128 (~2.7 ms
    // guard) DOES hold through CloseRange. The ~50 ms T60 sounds long, but the
    // reflection cloud decays with tau = T60/6.908 (~7 ms), so the
    // significant-energy delay spread that actually causes ISI is far shorter
    // than T60 - well within reach of the equalizer at this range. So Fast is a
    // solid close-range profile, not a fragile one. Gate at the same 11/12 bar
    // as the other profiles.
    let payload = b"fast short-cp profile holding through the realistic close-range reverb regime";
    let ok = close_range_pass_rate(Profile::Fast, payload, 25.0, 12);
    assert!(ok >= 11, "Fast PER too high through CloseRange: {ok}/12");
}

#[test]
fn fastwide_holds_through_close_range() {
    // Same measured result as Fast (24/24): FastWide's wider band + CP-128 also
    // holds through CloseRange. Tested on the band-faithful reverb_only channel
    // (room() would falsely fail its 9-14 kHz content via the 300-9000 Hz
    // band-limit).
    let payload = b"fastwide short-cp wide-band profile holding through close-range reverb cleanly";
    let ok = close_range_pass_rate(Profile::FastWide, payload, 25.0, 12);
    assert!(
        ok >= 11,
        "FastWide PER too high through CloseRange: {ok}/12"
    );
}

#[test]
fn auto_negotiates_and_holds_through_close_range() {
    // Auto sounds the channel, picks a rung, and must round-trip at it through
    // CloseRange. Auto shares Balanced's CP-512 geometry, so it should hold;
    // the negotiated rung may be more conservative than on a clean AWGN link.
    let payload: Vec<u8> = (0..1500u32)
        .map(|i| (i.wrapping_mul(91).wrapping_add(13)) as u8)
        .collect();
    let mut ok = 0u64;
    let trials = 8u64;
    for t in 0..trials {
        let chan = Channel::reverb_only(RoomKind::CloseRange, 48_000.0, 30.0, 0xA070 + t);
        let sounding = sounding_signal(Profile::Auto);
        let heard = chan.process(&sounding);
        let rung = select_from_sounding(Profile::Auto, &heard).rung;

        let tx = StreamSender::new(Profile::Auto, MockSink::new(48_000), 180)
            .with_rate(rung.qam, rung.code);
        let frames = tx.encode_frames(&payload, 16);
        let mut pcm: Vec<f32> = Vec::new();
        for frame in &frames {
            pcm.extend_from_slice(&chan.process(frame));
            pcm.extend(std::iter::repeat_n(0.0f32, 512));
        }
        let src = MockSource::new(48_000, pcm);
        let mut rx = StreamReceiver::new(Profile::Auto, src).with_rate(rung.qam, rung.code);
        if rx.recv_blocking().ok().flatten().as_deref() == Some(&payload[..]) {
            ok += 1;
        }
    }
    assert!(
        ok >= trials - 1,
        "Auto PER too high through CloseRange: {ok}/{trials}"
    );
}
