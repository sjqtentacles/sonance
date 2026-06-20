//! A4 gate: inter-frame gap is long enough for clean re-acquisition.
//!
//! A multi-frame stream plays frames back-to-back separated by
//! [`INTER_FRAME_GAP_SAMPLES`] of silence. The gap exists so the decoder's
//! matched filter sees a clean boundary: the reverb tail of one frame must
//! decay inside the gap, or it smears onto the next frame's chirp and corrupts
//! re-acquisition. This test plays the *whole* concatenated stream (frames +
//! real gaps) through one room channel in a single pass, so reverb from frame N
//! genuinely bleeds into the gap before frame N+1 — the honest test of whether
//! the gap is long enough.
//!
//! Unlike `m3_stream.rs` (which splices a hard-coded literal gap between
//! independently-convolved frames), this drives the *actual*
//! `INTER_FRAME_GAP_SAMPLES` constant, so shrinking it is gated here.

use sonance::audio::{MockSink, MockSource};
use sonance::profile::INTER_FRAME_GAP_SAMPLES;
use sonance::stream::{StreamReceiver, StreamSender};
use sonance::Profile;
use sonance_sim::{Channel, RoomKind};

fn data(n: usize) -> Vec<u8> {
    (0..n)
        .map(|i| (i.wrapping_mul(73).wrapping_add(11)) as u8)
        .collect()
}

/// Assemble a multi-frame stream exactly as the live `play_frames` path does —
/// frame, then `INTER_FRAME_GAP_SAMPLES` of silence — then push the *entire*
/// concatenation through one channel pass so reverb spans the gaps. Decode with
/// the production streaming receiver.
fn stream_through_real_gap(
    payload: &[u8],
    repair_per_block: u32,
    channel: &Channel,
) -> Option<Vec<u8>> {
    let tx = StreamSender::new(Profile::Balanced, MockSink::new(48_000), 180);
    let frames = tx.encode_frames(payload, repair_per_block);

    // Mirror play_frames: each frame followed by the real inter-frame gap.
    let mut clean: Vec<f32> = Vec::new();
    for frame in &frames {
        clean.extend_from_slice(frame);
        clean.extend(std::iter::repeat_n(0.0f32, INTER_FRAME_GAP_SAMPLES));
    }

    // Single channel pass so reverb tails actually spill into the gaps.
    let rx_pcm = channel.process(&clean);

    let src = MockSource::new(48_000, rx_pcm);
    let mut rx = StreamReceiver::new(Profile::Balanced, src);
    rx.recv_blocking().ok().flatten()
}

#[test]
fn multi_frame_stream_reacquires_across_real_gap_in_a_room() {
    // A payload spanning several frames through the reverb case the Balanced
    // single-tap equalizer is designed for (RoomKind::Small, ~20 ms tail) at a
    // comfortable SNR. The one variable that should be able to break this is a
    // gap too short to let the prior frame's reverb tail decay before the next
    // chirp.
    let payload = data(1200);
    let ch = Channel::reverb_only(RoomKind::Small, 48_000.0, 26.0, 0x6A9_2D1);
    let got = stream_through_real_gap(&payload, 16, &ch);
    assert_eq!(
        got.as_deref(),
        Some(&payload[..]),
        "multi-frame stream failed to re-acquire across the inter-frame gap \
         (gap = {INTER_FRAME_GAP_SAMPLES} samples may be too short for reverb \
         to decay)"
    );
}

#[test]
fn multi_frame_stream_reacquires_with_residual_sfo() {
    // Same multi-frame stream, now with an explicit residual SFO on top of the
    // (light) reverb. SFO nudges every frame's timing; the gap must still leave
    // a clean boundary for the matched filter.
    let payload = data(1000);
    let mut ch = Channel::reverb_only(RoomKind::Small, 48_000.0, 26.0, 0x5A11_C0DE);
    ch.clock_ppm = 40.0;
    let got = stream_through_real_gap(&payload, 20, &ch);
    assert_eq!(
        got.as_deref(),
        Some(&payload[..]),
        "multi-frame stream failed to re-acquire across the gap under residual SFO"
    );
}
