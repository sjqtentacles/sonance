//! A5 gate: adaptive superframe sizing (loss-margin driven).
//!
//! `adaptive_packets_per_frame(snr_db, repair_per_block)` picks how many
//! transport packets ride behind one PHY preamble. Per the MoFA/A-MPDU framing,
//! a sonance link is the static-channel case, so the binding constraint is *loss
//! recovery* (can RaptorQ rebuild a whole dropped superframe?), not channel
//! coherence. These tests gate two properties:
//!
//!   1. A clean link with a healthy repair margin selects a strictly larger
//!      batch than a marginal link / thin margin — and both still round-trip.
//!   2. The real safety property: dropping one whole (larger) superframe still
//!      reconstructs via RaptorQ, so batching never fatally couples packets.

use sonance::audio::{MockSink, MockSource};
use sonance::stream::{adaptive_packets_per_frame, StreamReceiver, StreamSender};
use sonance::Profile;
use sonance_sim::Channel;

fn data(n: usize) -> Vec<u8> {
    (0..n)
        .map(|i| (i.wrapping_mul(73).wrapping_add(11)) as u8)
        .collect()
}

/// Decode a sequence of superframe PCMs through the production receiver in
/// superframe mode, optionally dropping one whole superframe.
fn decode_superframes(
    profile: Profile,
    frame_pcms: &[Vec<f32>],
    channel: &Channel,
    drop_idx: Option<usize>,
) -> Option<Vec<u8>> {
    let mut pcm: Vec<f32> = Vec::new();
    for (i, frame) in frame_pcms.iter().enumerate() {
        if Some(i) == drop_idx {
            continue;
        }
        pcm.extend_from_slice(&channel.process(frame));
        pcm.extend(std::iter::repeat_n(0.0f32, 512));
    }
    let src = MockSource::new(48_000, pcm);
    let mut rx = StreamReceiver::new(profile, src).with_superframes(true);
    rx.recv_blocking().ok().flatten()
}

#[test]
fn clean_healthy_repair_batches_larger_than_marginal() {
    // Loss-margin primary, SNR secondary: a clean link with a healthy repair
    // budget batches strictly more packets than a marginal link with a thin
    // budget.
    let clean = adaptive_packets_per_frame(30.0, 24);
    let marginal = adaptive_packets_per_frame(6.0, 4);
    assert!(
        clean > marginal,
        "clean/healthy batch ({clean}) should exceed marginal/thin batch ({marginal})"
    );
    // And it should actually batch (> 1) on the clean link.
    assert!(
        clean > 1,
        "clean link should batch more than one packet, got {clean}"
    );
}

#[test]
fn batch_never_exceeds_repair_margin() {
    // The core loss-recovery invariant: the batch must never exceed the repair
    // budget, so one dropped superframe is always recoverable.
    for &repair in &[1u32, 2, 4, 8, 16, 32, 64] {
        let batch = adaptive_packets_per_frame(40.0, repair);
        assert!(
            batch <= repair as usize,
            "batch {batch} exceeds repair margin {repair} (a dropped superframe would be unrecoverable)"
        );
        assert!(batch >= 1, "batch must be at least 1");
    }
    // Zero repair => unbatched (no margin to absorb a coupled loss).
    assert_eq!(adaptive_packets_per_frame(40.0, 0), 1);
}

#[test]
fn adaptive_batches_round_trip_clean_and_marginal() {
    // Both the clean (large batch) and marginal (small batch) selections must
    // decode end-to-end on a clean channel.
    let payload = data(3000);

    let clean_batch = adaptive_packets_per_frame(30.0, 24);
    let tx = StreamSender::new(Profile::Balanced, MockSink::new(48_000), 180);
    let clean_frames = tx.encode_superframes(&payload, 24, clean_batch);
    assert_eq!(
        decode_superframes(Profile::Balanced, &clean_frames, &Channel::ideal(), None).as_deref(),
        Some(&payload[..]),
        "clean adaptive batch failed to round-trip"
    );

    let marginal_batch = adaptive_packets_per_frame(6.0, 4);
    let tx2 = StreamSender::new(Profile::Balanced, MockSink::new(48_000), 180);
    let marginal_frames = tx2.encode_superframes(&payload, 4, marginal_batch);
    assert_eq!(
        decode_superframes(Profile::Balanced, &marginal_frames, &Channel::ideal(), None).as_deref(),
        Some(&payload[..]),
        "marginal adaptive batch failed to round-trip"
    );
}

#[test]
fn dropped_superframe_still_recovers_at_adaptive_batch() {
    // The real safety property: at the clean-link (larger) adaptive batch with a
    // matching repair margin, losing one *whole* superframe must still
    // reconstruct via RaptorQ.
    let payload = data(4000);
    let repair = 24u32;
    let batch = adaptive_packets_per_frame(30.0, repair);
    assert!(
        batch > 1,
        "precondition: adaptive batch should be > 1, got {batch}"
    );

    let tx = StreamSender::new(Profile::Balanced, MockSink::new(48_000), 180);
    let frames = tx.encode_superframes(&payload, repair, batch);
    assert!(
        frames.len() >= 2,
        "need at least two superframes to drop one"
    );

    let got = decode_superframes(Profile::Balanced, &frames, &Channel::ideal(), Some(1));
    assert_eq!(
        got.as_deref(),
        Some(&payload[..]),
        "dropping one whole superframe at the adaptive batch size should still recover"
    );
}
