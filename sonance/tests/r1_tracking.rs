//! M-R1 gate: per-symbol pilot tracking across a long frame.
//!
//! The decoder must track the residual carrier-frequency offset (CFO) and
//! sampling drift (SFO) that the one-shot Schmidl-Cox acquisition leaves
//! behind. Without per-symbol pilot derotation, a small residual CFO rotates
//! the constellation a little more each symbol until the back half of a
//! multi-symbol payload lands in the wrong quadrant and LDPC can no longer
//! recover it — the failure mode that caps ggwave at tiny messages.
//!
//! This is the TDD "red": before the tracker is wired into
//! `demodulate_symbol_soft`, a long payload through a room + residual CFO/SFO
//! fails to decode. After wiring, it must come back bit-exact.

use sonance::{Decoder, Encoder, Event, Profile};
use sonance_sim::{Channel, RoomKind};

fn round_trip(payload: &[u8], channel: &Channel) -> Option<Vec<u8>> {
    let enc = Encoder::new(Profile::Balanced);
    let pcm = enc.encode(payload);
    let mut feed = vec![0.0f32; 2000];
    feed.extend_from_slice(&pcm);
    feed.extend(std::iter::repeat_n(0.0, 2000));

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

#[test]
fn tracks_residual_cfo_sfo_over_long_frame() {
    // A payload long enough to span many OFDM symbols, so a tiny residual CFO
    // accumulates into a fatal rotation by the end. Room IR + 25 ppm SFO + a
    // small leftover carrier offset, at a comfortable SNR so the *only* thing
    // that can break decode is uncorrected drift.
    let payload: Vec<u8> = (0..220u32)
        .map(|i| (i.wrapping_mul(37).wrapping_add(11)) as u8)
        .collect();
    let ch =
        Channel::with_residual_cfo_sfo(RoomKind::Small, 48_000.0, 30.0, 40.0, 0.00025, 0x5A11_C0DE);
    let got = round_trip(&payload, &ch);
    assert_eq!(
        got.as_deref(),
        Some(&payload[..]),
        "decoder failed to track residual CFO/SFO over a long frame"
    );
}

#[test]
#[ignore]
fn diag_ab_tracker_value() {
    // A/B: for each (sfo_ppm, cfo) point, decode with the per-symbol pilot
    // tracker ON vs OFF (both keep the coarse S&C correction). Shows exactly
    // where the tracker rescues a frame that stateless re-estimation drops.
    let payload: Vec<u8> = (0..220u32)
        .map(|i| (i.wrapping_mul(37).wrapping_add(11)) as u8)
        .collect();
    let enc = Encoder::new(Profile::Balanced);
    let pcm = enc.encode(&payload);
    let mut feed = vec![0.0f32; 2000];
    feed.extend_from_slice(&pcm);
    feed.extend(std::iter::repeat_n(0.0, 2000));

    let run = |ch: &Channel, track: bool| -> bool {
        let rx = ch.process(&feed);
        let mut dec = Decoder::new(Profile::Balanced);
        dec.set_tracking(track);
        dec.push(&rx);
        dec.flush();
        while let Some(ev) = dec.next_event() {
            if let Event::Decoded(m) = ev {
                return m == payload;
            }
        }
        false
    };

    eprintln!("-- pure CFO (AWGN 25 dB) --");
    for cfo in [0.0f32, 0.0003, 0.0005, 0.0008, 0.0012, 0.0016, 0.002] {
        let mut ch = Channel::awgn(25.0, 0x7777_2222);
        ch.cfo_cycles_per_sample = cfo;
        eprintln!(
            "cfo={cfo:.5} track_on={} track_off={}",
            run(&ch, true),
            run(&ch, false)
        );
    }
    eprintln!("-- room(Small) + SFO + CFO (30 dB) --");
    for (sfo, cfo) in [
        (25.0, 0.0),
        (25.0, 0.0005),
        (40.0, 0.001),
        (60.0, 0.0015),
        (100.0, 0.002),
    ] {
        let ch =
            Channel::with_residual_cfo_sfo(RoomKind::Small, 48_000.0, 30.0, sfo, cfo, 0x5A11_C0DE);
        eprintln!(
            "sfo={sfo} cfo={cfo:.5} track_on={} track_off={}",
            run(&ch, true),
            run(&ch, false)
        );
    }
}

#[test]
#[ignore]
fn diag_pure_cfo_events() {
    let payload: Vec<u8> = (0..200u32)
        .map(|i| (i.wrapping_mul(53).wrapping_add(3)) as u8)
        .collect();
    let enc = Encoder::new(Profile::Balanced);
    let pcm = enc.encode(&payload);
    let mut feed = vec![0.0f32; 2000];
    feed.extend_from_slice(&pcm);
    feed.extend(std::iter::repeat_n(0.0, 2000));

    for cfo in [0.0f32, 0.00002, 0.00005, 0.0001, 0.00015] {
        let mut ch = Channel::awgn(25.0, 0x7777_2222);
        ch.cfo_cycles_per_sample = cfo;
        let rx = ch.process(&feed);
        let mut dec = Decoder::new(Profile::Balanced);
        dec.push(&rx);
        dec.flush();
        let mut got = None;
        let mut nfail = 0;
        while let Some(ev) = dec.next_event() {
            match ev {
                Event::Decoded(m) => got = Some(m),
                Event::Failed(_) => nfail += 1,
            }
        }
        let ok = got.as_deref() == Some(&payload[..]);
        eprintln!(
            "cfo={cfo:.5} decoded_ok={ok} fails={nfail} got_len={:?}",
            got.map(|g| g.len())
        );
    }
}

#[test]
fn pure_residual_cfo_is_tracked() {
    // Isolate the CFO knob: no reverb/distortion, just AWGN + a residual carrier
    // offset. Even a clean channel desyncs a long frame if the per-symbol common
    // phase is never removed.
    let payload: Vec<u8> = (0..200u32)
        .map(|i| (i.wrapping_mul(53).wrapping_add(3)) as u8)
        .collect();
    let mut ch = Channel::awgn(25.0, 0x7777_2222);
    ch.cfo_cycles_per_sample = 0.00025;
    let got = round_trip(&payload, &ch);
    assert_eq!(
        got.as_deref(),
        Some(&payload[..]),
        "decoder failed to track a pure residual CFO over a long frame"
    );
}
