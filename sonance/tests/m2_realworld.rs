//! M2 integration: survive the real world.
//!
//! These gates exercise the full M2 stack — soft LDPC inner code + block
//! interleaver + pilot equalizer + CFO/SFO tracking — through the deterministic
//! channel simulator with the impairments that actually break decoders:
//! reverb, harmonic distortion, hard clipping, band-limiting, clock offset, and
//! AWGN. Assertions are thresholds (not exact PCM), seeded for reproducible CI.
//!
//! The headline: with FEC engaged, the Balanced profile decodes at *far* lower
//! SNR than the uncoded M1 baselines, and survives the realistic room channel.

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
fn fec_decodes_at_low_snr() {
    // The whole point of M2: soft LDPC lets us decode *far* below the uncoded
    // M1 thresholds. With per-section leveling (so the OFDM body isn't crushed
    // under the chirp's peak) and soft-decision rate-1/2 LDPC, the Balanced
    // profile decodes down to ~2 dB broadband SNR (≈4 dB per-symbol Es/N0,
    // essentially the rate-1/2 QPSK waterfall). Gate at 6 dB for solid margin.
    let payload = b"the quick brown fox jumps over the lazy dog, twice over";
    for snr in [20.0f32, 12.0, 6.0] {
        let got = round_trip(payload, &Channel::awgn(snr, 0xBEEF));
        assert_eq!(
            got.as_deref(),
            Some(&payload[..]),
            "FEC failed to decode at {snr} dB AWGN"
        );
    }
}

#[test]
fn fec_per_gate_success_rate() {
    // Packet-error-rate regression gate across seeds with FEC engaged. At 8 dB
    // broadband SNR we sit comfortably above the ~2 dB waterfall, so essentially
    // every packet must land. A regression that quietly costs a few dB of coding
    // gain will trip this.
    let payload = b"packet error rate gate payload with forward error correction 0123456789";
    let trials = 20;
    let mut ok = 0;
    for t in 0..trials {
        let ch = Channel::awgn(8.0, 0x3000 + t);
        if round_trip(payload, &ch).as_deref() == Some(&payload[..]) {
            ok += 1;
        }
    }
    assert!(ok >= 19, "PER too high at 8 dB with FEC: {ok}/{trials}");
}

#[test]
fn survives_full_realistic_room() {
    // The realistic "across the table" channel: reverb + distortion + clipping
    // + band-limit + 20 ppm clock offset + noise. This is the north-star case.
    let payload = b"sonance survives a real room across the table";
    let ch = Channel::room(RoomKind::Small, 48_000.0, 30.0, 0x5A11);
    let got = round_trip(payload, &ch);
    assert_eq!(
        got.as_deref(),
        Some(&payload[..]),
        "failed over the full realistic room channel"
    );
}

#[test]
fn survives_clock_offset() {
    // A pure clock offset (CFO/SFO) at high SNR must be tracked out by the
    // pilot equalizer; uncorrected, long frames would desync.
    let payload = b"clock drift between two devices must not desync the frame over time";
    let mut ch = Channel::awgn(25.0, 0x7777);
    ch.clock_ppm = 30.0;
    let got = round_trip(payload, &ch);
    assert_eq!(got.as_deref(), Some(&payload[..]), "clock offset desynced");
}

#[test]
fn longer_payload_over_reverb() {
    // FEC + interleaver should now carry a multi-block payload over reverb that
    // uncoded M1 could not (M1 had to shorten the payload).
    let payload: Vec<u8> = (0..200u32).map(|i| (i * 31 + 7) as u8).collect();
    let ch = Channel::reverb_only(RoomKind::Small, 48_000.0, 25.0, 0x1234);
    let got = round_trip(&payload, &ch);
    assert_eq!(
        got.as_deref(),
        Some(&payload[..]),
        "long reverb payload lost"
    );
}

#[test]
fn low_snr_fails_cleanly_not_silently() {
    // Integrity contract still holds with FEC: never return wrong bytes.
    let payload = b"clean failure contract under FEC";
    for t in 0..10 {
        let ch = Channel::awgn(-15.0, 0x9000 + t);
        if let Some(got) = round_trip(payload, &ch) {
            assert_eq!(got, payload, "SILENT CORRUPTION — CRC/LDPC failed us");
        }
    }
}
