//! Streaming (fountain-coded) Sender/Receiver tests — M3, test-first.
//!
//! These drive the streaming API over the in-memory mock audio loopback and
//! the deterministic channel simulator, including *simulated symbol loss*
//! (whole PHY frames dropped, mimicking a cough or a frame that failed CRC).
//! The fountain transport must reconstruct as long as enough frames survive.

use sonance::audio::{MockSink, MockSource};
use sonance::stream::{MultiStreamReceiver, StreamReceiver, StreamSender};
use sonance::Profile;
use sonance_sim::Channel;

fn data(n: usize) -> Vec<u8> {
    (0..n)
        .map(|i| (i.wrapping_mul(73).wrapping_add(11)) as u8)
        .collect()
}

/// Encode a streamed payload to PCM (via the mock sink), optionally drop whole
/// frames, push through the channel, and decode via the streaming receiver.
fn stream_round_trip(
    payload: &[u8],
    repair_per_block: u32,
    channel: &Channel,
    drop_every: Option<usize>,
) -> Option<Vec<u8>> {
    // --- Transmit: each transport packet becomes one PHY frame in the sink. ---
    let sink = MockSink::new(48_000);
    let tx = StreamSender::new(Profile::Balanced, sink, 180);
    let frame_pcms = tx.encode_frames(payload, repair_per_block);

    // --- Channel + optional frame loss. ---
    let mut pcm: Vec<f32> = Vec::new();
    for (i, frame) in frame_pcms.iter().enumerate() {
        if let Some(k) = drop_every {
            if i % k == 0 {
                continue; // simulate a lost frame
            }
        }
        let noisy = channel.process(frame);
        pcm.extend_from_slice(&noisy);
        // A little inter-frame gap (silence) so frames don't run together.
        pcm.extend(std::iter::repeat_n(0.0f32, 1200));
    }

    // --- Receive: decode PHY frames, feed payloads to the fountain receiver. ---
    let src = MockSource::new(48_000, pcm);
    let mut rx = StreamReceiver::new(Profile::Balanced, src);
    rx.recv_blocking().ok().flatten()
}

#[test]
fn streams_clean_channel() {
    let payload = data(2000);
    let got = stream_round_trip(&payload, 0, &Channel::ideal(), None);
    assert_eq!(got.as_deref(), Some(&payload[..]));
}

#[test]
fn streams_over_noise() {
    let payload = data(1500);
    // Modest repair overhead to ride out the odd frame the PHY drops at SNR.
    let got = stream_round_trip(&payload, 12, &Channel::awgn(14.0, 0x5EED), None);
    assert_eq!(got.as_deref(), Some(&payload[..]));
}

#[test]
fn streams_through_simulated_frame_loss() {
    // Drop every 4th frame outright (25% erasure) on a clean channel. With
    // enough repair symbols the fountain transport still reconstructs.
    let payload = data(2400);
    let got = stream_round_trip(&payload, 40, &Channel::ideal(), Some(4));
    assert_eq!(got.as_deref(), Some(&payload[..]));
}

#[test]
fn large_payload_streams() {
    // A payload many frames long proves chunking works end to end. Kept at 8 KB
    // so CI stays brisk; the fountain/chunking logic is identical at any size.
    let payload = data(8_000);
    let got = stream_round_trip(&payload, 16, &Channel::awgn(16.0, 0xABCD), None);
    assert_eq!(got.as_deref(), Some(&payload[..]));
}

#[test]
fn two_senders_recovered_by_multi_receiver() {
    // Two identified senders' frames are interleaved into one PCM stream (as if
    // both transmitted, taking turns frame-by-frame). A `MultiStreamReceiver`
    // must recover both payloads tagged with the right source id.
    let payload_a = data(2500);
    let payload_b: Vec<u8> = (0..2000usize)
        .map(|i| (i.wrapping_mul(29).wrapping_add(5)) as u8)
        .collect();
    let channel = Channel::awgn(16.0, 0x1234);

    let tx_a = StreamSender::new_with_source(Profile::Balanced, MockSink::new(48_000), 180, 7);
    let tx_b = StreamSender::new_with_source(Profile::Balanced, MockSink::new(48_000), 180, 9);
    let frames_a = tx_a.encode_frames(&payload_a, 24);
    let frames_b = tx_b.encode_frames(&payload_b, 24);

    // Interleave frame-by-frame, each through the channel with a silent gap.
    let mut pcm: Vec<f32> = Vec::new();
    let max = frames_a.len().max(frames_b.len());
    for i in 0..max {
        for frames in [&frames_a, &frames_b] {
            if let Some(frame) = frames.get(i) {
                pcm.extend_from_slice(&channel.process(frame));
                pcm.extend(std::iter::repeat_n(0.0f32, 1200));
            }
        }
    }

    let src = MockSource::new(48_000, pcm);
    let mut rx = MultiStreamReceiver::new(Profile::Balanced, src);
    let mut got_a = None;
    let mut got_b = None;
    while got_a.is_none() || got_b.is_none() {
        match rx.poll() {
            Ok(Some((src_id, data))) => match src_id {
                7 => got_a = Some(data),
                9 => got_b = Some(data),
                other => panic!("unexpected source id {other}"),
            },
            Ok(None) => continue,
            Err(_) => break,
        }
    }
    assert_eq!(got_a.as_deref(), Some(&payload_a[..]), "sender 7 payload");
    assert_eq!(got_b.as_deref(), Some(&payload_b[..]), "sender 9 payload");
}

// --- Superframe: many transport packets behind one preamble ----------------

/// Decode a sequence of superframe PCMs through the production
/// `StreamReceiver` in superframe mode (it re-splits each frame's packed
/// batch), optionally dropping one whole superframe.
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
        pcm.extend(std::iter::repeat_n(0.0f32, 1200));
    }
    let src = MockSource::new(48_000, pcm);
    let mut rx = StreamReceiver::new(profile, src).with_superframes(true);
    rx.recv_blocking().ok().flatten()
}

#[test]
fn superframe_uses_strictly_fewer_frames() {
    let payload = data(4000);
    let sink = MockSink::new(48_000);
    let tx = StreamSender::new(Profile::Balanced, sink, 180);

    let per_packet = tx.encode_frames(&payload, 0);
    let superframes = tx.encode_superframes(&payload, 0, 8);
    assert!(
        superframes.len() < per_packet.len(),
        "superframes ({}) should be strictly fewer than per-packet frames ({})",
        superframes.len(),
        per_packet.len()
    );
    // And it must still decode end to end on a clean channel.
    let got = decode_superframes(Profile::Balanced, &superframes, &Channel::ideal(), None);
    assert_eq!(got.as_deref(), Some(&payload[..]));
}

#[test]
fn superframe_survives_one_dropped_frame() {
    // Repair margin must let RaptorQ reconstruct even if one whole superframe
    // (8 packets) is lost — proving batching didn't fatally couple packets.
    let payload = data(3000);
    let sink = MockSink::new(48_000);
    let tx = StreamSender::new(Profile::Balanced, sink, 180);
    let superframes = tx.encode_superframes(&payload, 40, 8);
    let got = decode_superframes(Profile::Balanced, &superframes, &Channel::ideal(), Some(1));
    assert_eq!(got.as_deref(), Some(&payload[..]));
}

// --- Layer 4: polite (carrier-sense + backoff) send scheduler ---------------
use std::cell::Cell;
use std::rc::Rc;

use sonance::dsp::chirp::Chirp;
use sonance::profile::SAMPLE_RATE;
use sonance::stream::deterministic_backoff;
use sonance_audio::{AudioError, AudioSource};

/// A capture source that reports the medium *busy* (returns chirp-laden windows
/// the carrier-sense matched filter detects) for its first `busy_reads` reads,
/// then *clear* (silence) forever after. Counts how many samples were consumed
/// so a test can prove the scheduler deferred (read/backed-off) before sending.
struct ScriptedSource {
    chirp: Vec<f32>,
    busy_reads: Rc<Cell<u32>>,
    reads: Rc<Cell<u32>>,
}

impl ScriptedSource {
    fn new(busy_reads: u32) -> (Self, Rc<Cell<u32>>) {
        let (f0, f1, dur) = Profile::Balanced.preamble();
        let chirp = Chirp::new(f0, f1, dur, SAMPLE_RATE).to_vec();
        let reads = Rc::new(Cell::new(0));
        (
            Self {
                chirp,
                busy_reads: Rc::new(Cell::new(busy_reads)),
                reads: reads.clone(),
            },
            reads,
        )
    }
}

impl AudioSource for ScriptedSource {
    fn sample_rate(&self) -> u32 {
        SAMPLE_RATE as u32
    }

    fn read(&mut self, out: &mut [f32]) -> Result<usize, AudioError> {
        self.reads.set(self.reads.get() + 1);
        let remaining = self.busy_reads.get();
        if remaining > 0 {
            self.busy_reads.set(remaining - 1);
            // Fill with the chirp template (looped) so matched_filter detects it.
            for (i, s) in out.iter_mut().enumerate() {
                *s = self.chirp[i % self.chirp.len()];
            }
        } else {
            for s in out.iter_mut() {
                *s = 0.0;
            }
        }
        Ok(out.len())
    }
}

#[test]
fn polite_send_defers_until_channel_is_clear_then_delivers() {
    // The medium is busy for the first few sense windows; the polite sender must
    // back off and re-sense, only transmitting once it hears silence. The bytes
    // must still arrive intact.
    let payload = data(1500);
    let sink = MockSink::new(48_000);
    let mut tx = StreamSender::new_with_source(Profile::Balanced, sink, 180, 3);

    let (mut listen, reads) = ScriptedSource::new(4);
    tx.send_polite(&payload, 12, &mut listen).unwrap();

    // It must have sensed busy at least a few times (deferred), not blasted on
    // the very first window.
    assert!(
        reads.get() >= 4,
        "expected deferral, only {} reads",
        reads.get()
    );

    // The transmitted PCM (collected in the sink) decodes back to the payload.
    let mut sink = tx.into_sink();
    let pcm = sink.take();
    let src = MockSource::new(48_000, pcm);
    let mut rx = StreamReceiver::new(Profile::Balanced, src);
    let got = rx.recv_blocking().unwrap();
    assert_eq!(got.as_deref(), Some(&payload[..]));
}

#[test]
fn polite_send_on_clear_channel_delivers_immediately() {
    // A perpetually-silent medium: the polite sender should sense clear and
    // transmit every frame without spurious deferral.
    let payload = data(1200);
    let sink = MockSink::new(48_000);
    let mut tx = StreamSender::new_with_source(Profile::Balanced, sink, 180, 1);
    let (mut listen, _reads) = ScriptedSource::new(0);
    tx.send_polite(&payload, 10, &mut listen).unwrap();

    let mut sink = tx.into_sink();
    let pcm = sink.take();
    let src = MockSource::new(48_000, pcm);
    let mut rx = StreamReceiver::new(Profile::Balanced, src);
    let got = rx.recv_blocking().unwrap();
    assert_eq!(got.as_deref(), Some(&payload[..]));
}

#[test]
fn polite_send_makes_progress_even_on_busy_channel() {
    // Anti-starvation: even if the medium never goes quiet, a polite sender must
    // not deadlock — it backs off a bounded number of times, then transmits
    // anyway (the rateless repair absorbs the collision). All frames must be
    // emitted so the bytes still arrive when collisions don't wipe them.
    let payload = data(1000);
    let sink = MockSink::new(48_000);
    let mut tx = StreamSender::new_with_source(Profile::Balanced, sink, 180, 5);
    // 1_000_000 "busy" reads ~= effectively always busy for this short payload.
    let (mut listen, _reads) = ScriptedSource::new(1_000_000);
    tx.send_polite(&payload, 10, &mut listen).unwrap();

    // Frames were still emitted (forward progress), and on a clean replay they
    // decode back: starvation would have left the sink empty / hung the call.
    let mut sink = tx.into_sink();
    let pcm = sink.take();
    assert!(!pcm.is_empty(), "polite sender emitted nothing (starved)");
    let src = MockSource::new(48_000, pcm);
    let mut rx = StreamReceiver::new(Profile::Balanced, src);
    let got = rx.recv_blocking().unwrap();
    assert_eq!(got.as_deref(), Some(&payload[..]));
}

#[test]
fn deterministic_backoff_is_reproducible_and_decorrelated() {
    // Same (source_id, frame_idx) => identical wait (reproducible, testable).
    assert_eq!(
        deterministic_backoff(42, 7),
        deterministic_backoff(42, 7),
        "backoff must be deterministic"
    );
    // Different source ids => (almost always) different waits, so two senders
    // colliding don't lock-step retry forever.
    assert_ne!(
        deterministic_backoff(1, 5),
        deterministic_backoff(2, 5),
        "different senders should de-correlate"
    );
    // Different frames from the same sender also vary.
    assert_ne!(deterministic_backoff(3, 0), deterministic_backoff(3, 1));
}
