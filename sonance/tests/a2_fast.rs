//! A2: the `Fast` PHY profile — smaller cyclic prefix + shorter preamble for
//! higher goodput on a good link. These gates lock in (a) byte-exact round-trip
//! on an ideal channel and (b) a reliability floor under AWGN: the smaller CP is
//! only acceptable if it still decodes cleanly at a stated SNR.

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

#[test]
fn fast_round_trips_on_ideal_channel() {
    let payload = b"fast profile carries bytes end to end on a clean link";
    let got = round_trip(Profile::Fast, payload, &Channel::ideal());
    assert_eq!(got.as_deref(), Some(&payload[..]));
}

#[test]
fn fast_decodes_at_its_snr_floor() {
    // Reliability guard for the smaller CP: Fast must still decode byte-exact at
    // a defined SNR. Gate at 12 dB broadband AWGN across several seeds.
    let payload = b"reliability floor for the fast profile under additive white gaussian noise";
    let trials = 12;
    let mut ok = 0;
    for t in 0..trials {
        let ch = Channel::awgn(12.0, 0x4A57 + t);
        if round_trip(Profile::Fast, payload, &ch).as_deref() == Some(&payload[..]) {
            ok += 1;
        }
    }
    assert!(ok >= 11, "Fast PER too high at 12 dB AWGN: {ok}/{trials}");
}

#[test]
fn fast_wire_id_round_trips() {
    let id = Profile::Fast.wire_id();
    assert_eq!(Profile::from_wire_id(id), Some(Profile::Fast));
}

#[test]
fn fast_survives_a_low_reverb_room_at_high_snr() {
    // The smaller CP is less reverb-tolerant than Balanced, so Fast is meant for
    // close-range/low-reverb paths. Confirm it still decodes through a small
    // room IR at high SNR (the regime the demo dropdown advertises it for).
    let payload = b"fast profile through a small low-reverb room at a healthy snr";
    let ch = Channel::reverb_only(RoomKind::Small, 48_000.0, 30.0, 0xF005);
    let got = round_trip(Profile::Fast, payload, &ch);
    assert_eq!(got.as_deref(), Some(&payload[..]));
}
