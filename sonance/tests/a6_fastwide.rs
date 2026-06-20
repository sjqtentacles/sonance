//! A6: the `FastWide` PHY profile — `Fast` geometry with the active band
//! extended upward (amodem-style: more subcarriers = more bits/symbol) while
//! staying inside the audible range the hardware reliably passes. These gates
//! lock in (a) byte-exact round-trip on an ideal channel, (b) a reliability
//! floor under AWGN, and (c) survival through a small low-reverb room at high
//! SNR (the close-range regime it's meant for). If the wider band can't hold
//! byte-exact, the top edge must be narrowed until it does.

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
fn fastwide_round_trips_on_ideal_channel() {
    let payload = b"fastwide profile carries bytes end to end on a clean wide-band link";
    let got = round_trip(Profile::FastWide, payload, &Channel::ideal());
    assert_eq!(got.as_deref(), Some(&payload[..]));
}

#[test]
fn fastwide_carries_more_subcarriers_than_fast() {
    // The whole point: the wider band must give strictly more data subcarriers
    // (hence more bits/symbol) than Fast, while keeping the same FFT size.
    let fast = Profile::Fast.ofdm_plan();
    let wide = Profile::FastWide.ofdm_plan();
    assert_eq!(wide.nfft, fast.nfft, "FastWide must keep Fast's FFT size");
    assert!(
        wide.n_data() > fast.n_data(),
        "FastWide ({} data carriers) must exceed Fast ({})",
        wide.n_data(),
        fast.n_data()
    );
}

#[test]
fn fastwide_decodes_at_its_snr_floor() {
    // Reliability guard for the wider band: FastWide must still decode
    // byte-exact at a defined SNR. The extra high-frequency subcarriers sit
    // where consumer hardware rolls off, so gate a touch above Fast's 12 dB.
    let payload = b"reliability floor for the fastwide profile under additive white gaussian noise";
    let trials = 12;
    let mut ok = 0;
    for t in 0..trials {
        let ch = Channel::awgn(15.0, 0x4A57 + t);
        if round_trip(Profile::FastWide, payload, &ch).as_deref() == Some(&payload[..]) {
            ok += 1;
        }
    }
    assert!(
        ok >= 11,
        "FastWide PER too high at 15 dB AWGN: {ok}/{trials}"
    );
}

#[test]
fn fastwide_wire_id_round_trips() {
    let id = Profile::FastWide.wire_id();
    assert_eq!(Profile::from_wire_id(id), Some(Profile::FastWide));
    // And it parses by name.
    assert_eq!(Profile::from_name("fastwide"), Some(Profile::FastWide));
    assert_eq!(Profile::FastWide.name(), "fastwide");
}

#[test]
fn fastwide_survives_a_low_reverb_room_at_high_snr() {
    // Like Fast, FastWide is a close-range/low-reverb profile; the wider band
    // doesn't change that. Confirm it still decodes through a small room IR at
    // high SNR (the regime the demo advertises it for).
    let payload = b"fastwide profile through a small low-reverb room at a healthy snr";
    let ch = Channel::reverb_only(RoomKind::Small, 48_000.0, 30.0, 0xF006);
    let got = round_trip(Profile::FastWide, payload, &ch);
    assert_eq!(got.as_deref(), Some(&payload[..]));
}
