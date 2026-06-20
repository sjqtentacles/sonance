//! M1 integration: BER/PER gates through the deterministic channel simulator.
//!
//! These pipe `Encoder` output through `sonance-sim` channels into `Decoder`
//! and assert *thresholds* (not exact PCM): the regression gates the plan calls
//! for. Seeded RNG keeps CI reproducible. M1 targets the AWGN gate and a first
//! reverb gate for the Balanced profile; M2 tightens reverb/CFO/SFO.

use sonance::{Decoder, Encoder, Event, Profile};
use sonance_sim::{Channel, RoomKind};

/// Run one payload through a channel and return the decoded message (if any).
fn round_trip(payload: &[u8], channel: &Channel) -> Option<Vec<u8>> {
    let enc = Encoder::new(Profile::Balanced);
    let pcm = enc.encode(payload);
    // Pad with lead-in silence so the matched filter has context, like real air.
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
fn ideal_channel_decodes_exactly() {
    let payload = b"sonance M1 integration over an ideal channel";
    let got = round_trip(payload, &Channel::ideal());
    assert_eq!(got.as_deref(), Some(&payload[..]));
}

#[test]
fn awgn_high_snr_decodes() {
    // M1 is *uncoded* (no FEC — LDPC lands in M2), and OFDM has high PAPR, so a
    // single bit error anywhere fails the frame CRC. Uncoded QPSK over OFDM
    // therefore needs generous SNR here; M2's soft LDPC will drop this by
    // ~8-12 dB. These are honest M1 baselines, not the final numbers.
    let payload = b"the quick brown fox jumps over the lazy dog";
    for snr in [45.0f32, 40.0] {
        let got = round_trip(payload, &Channel::awgn(snr, 0xBEEF));
        assert_eq!(
            got.as_deref(),
            Some(&payload[..]),
            "failed to decode at {snr} dB AWGN (uncoded M1)"
        );
    }
}

#[test]
fn awgn_ber_gate_success_rate() {
    // PER gate at a fixed SNR across seeds — a regression gate. Uncoded M1
    // baseline; M2 FEC will let us lower the SNR dramatically.
    let payload = b"packet error rate gate payload 0123456789";
    let trials = 20;
    let mut ok = 0;
    for t in 0..trials {
        let ch = Channel::awgn(45.0, 0x1000 + t);
        if round_trip(payload, &ch).as_deref() == Some(&payload[..]) {
            ok += 1;
        }
    }
    assert!(
        ok >= 19,
        "Balanced PER too high at 45 dB (uncoded): {ok}/{trials} decoded"
    );
}

#[test]
fn small_room_reverb_decodes_with_equalizer() {
    // First reverb gate: a light room whose delay spread fits inside the CP,
    // with the pilot equalizer engaged. This proves the equalizer corrects
    // frequency-selective multipath *within the CP* — the M1 claim. Uncoded M1
    // has no way to repair a bit lost in a deep subcarrier null, so we use a
    // short payload; M2's interleaver + soft LDPC is what makes long payloads
    // survive deep fades.
    let payload = b"small room";
    let ch = Channel::reverb_only(RoomKind::Small, 48_000.0, 45.0, 0x5A11);
    let got = round_trip(payload, &ch);
    assert_eq!(
        got.as_deref(),
        Some(&payload[..]),
        "Balanced failed over Small room reverb at 45 dB (uncoded, within-CP)"
    );
}

#[test]
fn low_snr_fails_cleanly_not_silently() {
    // The integrity contract: at brutal SNR we may not decode, but we must
    // never return wrong bytes as if correct. Either Some(correct) or None.
    let payload = b"clean failure contract";
    for t in 0..10 {
        let ch = Channel::awgn(-10.0, 0x2000 + t);
        if let Some(got) = round_trip(payload, &ch) {
            assert_eq!(got, payload, "SILENT CORRUPTION at low SNR — CRC failed us");
        }
    }
}
