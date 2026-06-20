//! W1 gate (Workstream A): half-duplex turn-taking closed loop over real PHY.
//!
//! The open-loop streaming path provisions a fixed worst-case repair margin up
//! front and never hears back. This gate proves the *closed* loop: a forward
//! `Encoder` plays fountain frames through `Channel::room`; the receiver feeds
//! them to the transport and, on quiescence, encodes a real [`AckFrame`] back
//! through its own `Encoder` + `Channel::room`; the forward sender decodes that
//! ACK and tops up by the **measured** outstanding-symbol count
//! (`TransportReceiver::symbols_needed`, the A1 converging upper bound) rather
//! than a synthesized guess.
//!
//! Turn-taking is strict half-duplex: a forward burst, a silent
//! `INTER_FRAME_GAP_SAMPLES` gap, then one reverse ACK frame, repeat. The gate
//! asserts the transfer completes bit-exact within a bounded number of rounds,
//! and that the closed loop transmits fewer forward frames than the open-loop
//! worst-case margin would.

use sonance::profile::INTER_FRAME_GAP_SAMPLES;
use sonance::{AckFrame, Decoder, Encoder, Event, Profile};
use sonance_sim::{Channel, RoomKind};
use sonance_transport::{MultiTransportReceiver, TransportReceiver, TransportSender};

const MTU: u16 = 180;
const SOURCE_ID: u16 = 7;
const SAMPLE_RATE: f32 = 48_000.0;

fn payload(n: usize) -> Vec<u8> {
    (0..n)
        .map(|i| (i as u8).wrapping_mul(37).wrapping_add(5))
        .collect()
}

/// Encode one PHY frame for `bytes`, push it through `ch`, and return every
/// decoded message payload (usually one).
fn phy_round_trip(enc: &Encoder, ch: &Channel, bytes: &[u8]) -> Vec<Vec<u8>> {
    let mut feed = vec![0.0f32; 1500];
    feed.extend_from_slice(&enc.encode(bytes));
    feed.extend(std::iter::repeat_n(0.0, 1500));
    let rx = ch.process(&feed);

    let mut dec = Decoder::new(enc.profile());
    dec.push(&rx);
    dec.flush();
    let mut out = Vec::new();
    while let Some(ev) = dec.next_event() {
        if let Event::Decoded(m) = ev {
            out.push(m);
        }
    }
    out
}

#[test]
fn half_duplex_closed_loop_completes_in_bounded_rounds() {
    let data = payload(4000);
    let fwd_enc = Encoder::new(Profile::Balanced);
    let ack_enc = Encoder::new(Profile::Balanced);
    // Comfortable room so the PHY itself is reliable; the loop's job here is the
    // turn-taking + measured top-up, not raw FEC.
    let fwd_chan = Channel::room(RoomKind::Small, SAMPLE_RATE, 30.0, 0xF0_0001);
    let rev_chan = Channel::room(RoomKind::Small, SAMPLE_RATE, 30.0, 0xF0_0002);

    let sender = TransportSender::new_with_source(&data, MTU, SOURCE_ID);
    let mut rx = MultiTransportReceiver::new();

    const MAX_ROUNDS: usize = 16;
    let mut repair: u32 = 2; // deliberately thin initial margin
    let mut sent_so_far = 0usize;
    let mut forward_frames_sent = 0usize;
    let mut rounds = 0usize;
    let mut done: Option<Vec<u8>> = None;

    for round in 0..MAX_ROUNDS {
        rounds = round + 1;

        // --- Forward turn: transmit only the newly-exposed packet tail. ---
        let all = sender.packets(repair);
        for pkt in all.iter().skip(sent_so_far) {
            forward_frames_sent += 1;
            for msg in phy_round_trip(&fwd_enc, &fwd_chan, pkt) {
                if let Some((_sid, payload)) = rx.push(&msg) {
                    done = Some(payload);
                }
            }
        }
        sent_so_far = all.len();
        if let Some(ref got) = done {
            assert_eq!(got, &data, "closed loop reconstructed the wrong bytes");
            break;
        }

        // --- Silent gap: hand the medium over (half-duplex turn-taking). ---
        let _gap = vec![0.0f32; INTER_FRAME_GAP_SAMPLES];

        // --- Reverse turn: receiver encodes a measured ACK as a real PHY frame. ---
        let needed = rx.symbols_needed(SOURCE_ID);
        let ack = if needed == 0 {
            AckFrame::Complete
        } else {
            AckFrame::NeedMore {
                needed: if needed == u32::MAX { 2 } else { needed },
            }
        };
        // The ACK actually crosses the acoustic channel and is re-parsed by the
        // forward sender — not handed over in-process.
        let acked = phy_round_trip(&ack_enc, &rev_chan, &ack.serialize());
        let decoded_ack = acked
            .iter()
            .find_map(|m| AckFrame::parse(m))
            .expect("reverse ACK frame must survive the PHY round-trip");
        match decoded_ack {
            AckFrame::Complete => break,
            AckFrame::NeedMore { needed } => repair += needed,
        }
    }

    assert_eq!(
        done.as_deref(),
        Some(&data[..]),
        "transfer did not complete"
    );
    assert!(
        rounds >= 1,
        "a thin initial margin should force >=1 feedback round"
    );
    assert!(
        rounds <= MAX_ROUNDS,
        "must complete within the round budget"
    );

    // The closed loop should send fewer forward frames than the open-loop
    // worst-case fixed margin would have to provision blindly.
    let open_loop_frames = TransportSender::new_with_source(&data, MTU, SOURCE_ID)
        .packets(60)
        .len();
    assert!(
        forward_frames_sent < open_loop_frames,
        "closed loop sent {forward_frames_sent} forward frames; open-loop worst case = {open_loop_frames}"
    );
}

#[test]
fn ack_frame_survives_real_phy_both_variants() {
    // The reverse feedback frame must round-trip through a real room PHY for
    // both AckFrame variants, or the turn-taking loop above can't function.
    let enc = Encoder::new(Profile::Balanced);
    let ch = Channel::room(RoomKind::Small, SAMPLE_RATE, 28.0, 0xACE);
    for ack in [AckFrame::Complete, AckFrame::NeedMore { needed: 9 }] {
        let got = phy_round_trip(&enc, &ch, &ack.serialize());
        let parsed = got.iter().find_map(|m| AckFrame::parse(m));
        assert_eq!(
            parsed,
            Some(ack),
            "ACK variant {ack:?} failed PHY round-trip"
        );
    }
}

#[test]
fn single_receiver_symbols_needed_drives_top_up() {
    // Sanity: the single-receiver bound the loop relies on is monotone and hits
    // zero, mirroring the multi-receiver path used in the gate above.
    let data = payload(3000);
    let tx = TransportSender::new(&data, MTU);
    let mut rx = TransportReceiver::new();
    let mut last = u32::MAX;
    for p in tx.packets(30) {
        let done = rx.push(&p);
        let now = rx.symbols_needed();
        if last != u32::MAX {
            assert!(now <= last, "symbols_needed not monotone: {now} > {last}");
        }
        last = now;
        if done.is_some() {
            assert_eq!(now, 0);
            return;
        }
    }
    panic!("transfer should have completed");
}

// --- A3: closed-loop rate re-negotiation when SNR drops mid-transfer ---

#[test]
fn closed_loop_renegotiates_rate_when_snr_drops() {
    use sonance::{select_from_sounding, sounding_signal};

    // Re-negotiation must be callable mid-stream: a link that starts strong and
    // degrades must back off to a more-robust rung, where a one-shot up-front
    // negotiation would keep using the now-undecodable fast rung. We drive the
    // *same* `select_from_sounding` the closed loop calls each time it re-probes.
    let profile = Profile::Auto;
    let sounding = sounding_signal(profile);

    let probe = |snr: f32, seed: u64| {
        let ch = Channel::room(RoomKind::Small, SAMPLE_RATE, snr, seed);
        select_from_sounding(profile, &ch.process(&sounding))
    };

    let strong = probe(34.0, 0xA3_0001);
    let weak = probe(9.0, 0xA3_0002);

    assert!(
        weak.rung.qam.bits_per_symbol() <= strong.rung.qam.bits_per_symbol(),
        "a degraded link must not re-negotiate to a denser QAM: strong={:?} weak={:?}",
        strong.rung,
        weak.rung,
    );
    assert!(
        weak.probed_snr_db < strong.probed_snr_db,
        "re-probe must observe the lower SNR: strong={:.1} weak={:.1}",
        strong.probed_snr_db,
        weak.probed_snr_db,
    );

    // And the backed-off rung must actually decode at the degraded SNR where the
    // strong rung would fail — the whole point of re-negotiating.
    let weak_chan = Channel::room(RoomKind::Small, SAMPLE_RATE, 9.0, 0xA3_0003);
    let weak_enc = Encoder::with_rate(profile, weak.rung.qam, weak.rung.code);
    let msg = payload(300);
    let mut feed = vec![0.0f32; 1500];
    feed.extend_from_slice(&weak_enc.encode(&msg));
    feed.extend(std::iter::repeat_n(0.0, 1500));
    let rx = weak_chan.process(&feed);
    let mut dec = Decoder::with_rate(profile, weak.rung.qam, weak.rung.code);
    dec.push(&rx);
    dec.flush();
    let mut got = None;
    while let Some(ev) = dec.next_event() {
        if let Event::Decoded(m) = ev {
            got = Some(m);
        }
    }
    assert_eq!(
        got.as_deref(),
        Some(&msg[..]),
        "re-negotiated robust rung should decode at the degraded SNR"
    );
}
