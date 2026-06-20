//! W4 gate (Workstream D): true overlapped-body multi-sender via SIC.
//!
//! The shipping multi-sender path (CDMA acquisition + `source_id`/RaptorQ
//! demux) only separates senders that are time/frequency-disjoint at the OFDM
//! *body*; it acquires colliding *preambles* but cannot decode two bodies that
//! occupy the same samples. This gate proves the harder thing: two senders'
//! full frames are *superimposed in time* (via [`sonance_sim::superpose`]) and
//! a successive-interference-cancellation receiver recovers BOTH payloads —
//! decode the strongest, reconstruct and subtract it, decode the residual.
//!
//! Per the de-risk policy, this gate runs against AWGN first (the regime SIC is
//! theoretically cleanest in). If byte-exact two-payload recovery isn't
//! reachable at a reasonable SNR/level split, the headline gate is `#[ignore]`d
//! with a status note and the capability stays behind `experimental`.

use sonance::sic::{SicReceiver, SicResult};
use sonance::{Encoder, Profile};
use sonance_sim::{superpose, Channel};

fn payload(tag: u8, n: usize) -> Vec<u8> {
    (0..n)
        .map(|i| (i as u8).wrapping_mul(31).wrapping_add(tag))
        .collect()
}

#[test]
#[ignore]
fn diag_sic_regime_sweep() {
    let profile = Profile::Balanced;
    let enc = Encoder::new(profile);
    let data_a = payload(0x10, 220);
    let data_b = payload(0x90, 220);
    let sig_a = enc.encode(&data_a);
    let sig_b = enc.encode(&data_b);

    for &gain_b in &[0.1f32, 0.2, 0.3, 0.4, 0.5] {
        for &frac in &[1.0f32, 0.9, 0.75, 0.5, 0.6, 0.7] {
            // frac of A's length that B is delayed by (1.0 = fully past = no overlap)
            let delay_b = (sig_a.len() as f32 * frac) as usize;
            let composite = superpose(&[(sig_a.clone(), 0, 1.0), (sig_b.clone(), delay_b, gain_b)]);
            let rx = Channel::awgn(28.0, 0xD1_51C).process(&composite);
            let mut sic = SicReceiver::new(profile);
            let res = sic.recover(&rx, 2);
            let a = res.payloads.iter().any(|p| p == &data_a);
            let b = res.payloads.iter().any(|p| p == &data_b);

            // Control: without cancellation, can a plain decoder get B from the
            // same composite? (decode_one only ever returns the strongest.)
            let mut plain = sonance::Decoder::new(profile);
            plain.push(&rx);
            plain.flush();
            let mut plain_payloads = Vec::new();
            while let Some(ev) = plain.next_event() {
                if let sonance::Event::Decoded(m) = ev {
                    plain_payloads.push(m);
                }
            }
            let plain_b = plain_payloads.iter().any(|p| p == &data_b);
            println!(
                "gain_b={gain_b:.1} overlap_frac={:.2} -> SIC A={a} B={b} (n={}) | plain B={plain_b}",
                1.0 - frac,
                res.payloads.len()
            );
        }
    }
}

#[test]
fn sic_recovers_two_overlapped_bodies_through_awgn() {
    // Two senders, distinct payloads, frames overlapped in time with a near-far
    // power split (A stronger than B). B is delayed by half of A's length, so
    // B's first half collides with A's second half — a plain receiver locks A
    // and cannot dig B out. SIC must return BOTH payloads byte-exact.
    let profile = Profile::Balanced;
    let enc = Encoder::new(profile);

    let data_a = payload(0x10, 220);
    let data_b = payload(0x90, 220);

    let sig_a = enc.encode(&data_a);
    let sig_b = enc.encode(&data_b);
    let delay_b = sig_a.len() / 2; // ~50% body overlap
    let composite = superpose(&[(sig_a, 0, 1.0), (sig_b, delay_b, 0.5)]);

    let rx = Channel::awgn(28.0, 0xD1_51C).process(&composite);

    // Control: a plain decoder gets only the strongest sender, never B.
    {
        let mut plain = sonance::Decoder::new(profile);
        plain.push(&rx);
        plain.flush();
        let mut plain_payloads = Vec::new();
        while let Some(ev) = plain.next_event() {
            if let sonance::Event::Decoded(m) = ev {
                plain_payloads.push(m);
            }
        }
        assert!(
            !plain_payloads.iter().any(|p| p == &data_b),
            "control invalid: a plain decoder already recovered B without SIC"
        );
    }

    let mut sic = SicReceiver::new(profile);
    let SicResult { payloads, .. } = sic.recover(&rx, 2);

    assert!(
        payloads.iter().any(|p| p == &data_a),
        "SIC did not recover sender A; got {} payloads",
        payloads.len()
    );
    assert!(
        payloads.iter().any(|p| p == &data_b),
        "SIC did not recover sender B (the weaker, post-cancellation layer); got {} payloads",
        payloads.len()
    );
}

#[test]
fn multi_stream_receiver_recovers_two_overlapped_transfers() {
    // D2: two senders' *full transfers* overlap in time, frame-for-frame. The
    // MultiStreamReceiver's experimental overlapped path peels each colliding
    // PHY frame with SIC and routes both senders' fountain packets to
    // completion, tagged with the right source id. Time-disjoint senders still
    // work through the ordinary `poll`, so this is strictly additive.
    use sonance::audio::{MockSink, MockSource};
    use sonance::{MultiStreamReceiver, StreamSender};

    let payload_a = payload(0x11, 600);
    let payload_b = payload(0x77, 600);
    let channel = Channel::awgn(30.0, 0xD2_0001);

    let tx_a = StreamSender::new_with_source(Profile::Balanced, MockSink::new(48_000), 180, 7);
    let tx_b = StreamSender::new_with_source(Profile::Balanced, MockSink::new(48_000), 180, 9);
    let frames_a = tx_a.encode_frames(&payload_a, 16);
    let frames_b = tx_b.encode_frames(&payload_b, 16);

    let mut rx = MultiStreamReceiver::new(Profile::Balanced, MockSource::new(48_000, Vec::new()));
    let mut got_a = None;
    let mut got_b = None;

    let max = frames_a.len().max(frames_b.len());
    for i in 0..max {
        // Superpose the two senders' i-th frames with ~50% body overlap and a
        // near-far split — the regime a plain receiver can't separate.
        let mut parts: Vec<(Vec<f32>, usize, f32)> = Vec::new();
        if let Some(fa) = frames_a.get(i) {
            parts.push((fa.clone(), 0, 1.0));
        }
        if let Some(fb) = frames_b.get(i) {
            let delay = parts.first().map(|(s, _, _)| s.len() / 2).unwrap_or(0);
            parts.push((fb.clone(), delay, 0.5));
        }
        let composite = superpose(&parts);
        let heard = channel.process(&composite);

        for (sid, data) in rx.poll_overlapped(&heard, 2) {
            match sid {
                7 => got_a = Some(data),
                9 => got_b = Some(data),
                other => panic!("unexpected source id {other}"),
            }
        }
        if got_a.is_some() && got_b.is_some() {
            break;
        }
    }

    assert_eq!(
        got_a.as_deref(),
        Some(&payload_a[..]),
        "sender 7 (strong) payload"
    );
    assert_eq!(
        got_b.as_deref(),
        Some(&payload_b[..]),
        "sender 9 (overlapped, weaker) payload"
    );
}

#[test]
fn sic_never_returns_wrong_bytes() {
    // Clean-failure contract: with only ONE sender present, SIC must return that
    // one payload exactly and never fabricate a second.
    let profile = Profile::Balanced;
    let enc = Encoder::new(profile);
    let data = payload(0x42, 200);
    let rx = Channel::awgn(26.0, 0x5117).process(&enc.encode(&data));

    let mut sic = SicReceiver::new(profile);
    let res = sic.recover(&rx, 2);
    assert!(
        res.payloads.iter().all(|p| p == &data),
        "SIC fabricated bytes"
    );
    assert!(res.payloads.contains(&data), "SIC lost the only payload");
}
