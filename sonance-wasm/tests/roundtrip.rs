//! Native round-trip test for the WASM binding logic (no browser needed).
//!
//! The bindings are thin wrappers over the codec/transport, so exercising them
//! natively proves the encode->decode plumbing the demo relies on. Web Audio
//! itself is out of scope here (manual browser smoke test).

use sonance_wasm::{
    adaptive_batch_size, chirp_strength, encode, encode_stream, encode_stream_from,
    encode_superstream, encode_superstream_adaptive, encode_superstream_from, WasmDecoder,
    WasmMultiStreamDecoder, WasmStreamDecoder,
};

#[test]
fn message_round_trips() {
    let pcm = encode("balanced", b"hello over sound");
    let mut dec = WasmDecoder::new("balanced");
    dec.push(&pcm);
    assert_eq!(dec.take_message().as_deref(), Some(&b"hello over sound"[..]));
}

#[test]
fn take_failure_reports_corrupt_frame() {
    // A frame whose chirp is intact but whose data is corrupted must surface a
    // clean failure (not silence): this is what lets the demo say "heard a
    // frame but couldn't decode" instead of looking dead.
    let mut pcm = encode(
        "balanced",
        b"this frame will be damaged badly enough that the payload CRC must fail to decode",
    );

    // Damage the first OFDM data symbols (right after the preamble) so the
    // chirp still acquires but the payload CRC fails. Corrupting a contiguous
    // run defeats the interleaver+LDPC rather than scattering into correctable
    // bit errors. The preamble (chirp + training) is well under 5000 samples for
    // Balanced, so start there and wreck a long span.
    let dmg_start = 5000.min(pcm.len());
    let dmg_end = (dmg_start + 8000).min(pcm.len());
    for s in pcm[dmg_start..dmg_end].iter_mut() {
        *s = 0.4; // flat DC clobbers the OFDM subcarriers in this span
    }

    let mut dec = WasmDecoder::new("balanced");
    for block in pcm.chunks(4096) {
        dec.push(block);
    }
    assert_eq!(dec.take_message(), None, "corrupt frame should not decode");
    let failure = dec.take_failure();
    assert!(
        failure.is_some(),
        "decoder swallowed the failure instead of reporting it"
    );
    assert!(
        dec.frames_detected() >= 1,
        "a chirp was present but frames_detected stayed 0"
    );
}

#[test]
fn chirp_strength_high_for_signal_zero_for_noise() {
    // The live UI uses chirp_strength as a "signal present" meter, so it must be
    // high for a real encoded frame and low for unrelated noise.
    let pcm = encode("balanced", b"signal");
    let strong = chirp_strength("balanced", &pcm);
    assert!(strong > 0.5, "chirp_strength on real PCM too low: {strong}");

    // Deterministic pseudo-noise of similar length.
    let mut x = 0x2545F491_4F6CDD1Du64;
    let noise: Vec<f32> = (0..pcm.len())
        .map(|_| {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            ((x >> 40) as f32 / (1u64 << 24) as f32) * 2.0 - 1.0
        })
        .collect();
    let weak = chirp_strength("balanced", &noise);
    assert!(weak < 0.2, "chirp_strength on noise too high: {weak}");
}

#[test]
fn set_detect_threshold_still_round_trips() {
    // Lowering the live-receiver threshold must not break a clean decode.
    let pcm = encode("balanced", b"lowered threshold still works");
    let mut dec = WasmDecoder::new("balanced");
    dec.set_detect_threshold(0.05, 2.0);
    dec.push(&pcm);
    assert_eq!(
        dec.take_message().as_deref(),
        Some(&b"lowered threshold still works"[..])
    );
}

#[test]
fn stream_round_trips() {
    let payload: Vec<u8> = (0..2048).map(|i| (i * 7 + 3) as u8).collect();
    let pcm = encode_stream("balanced", &payload, 12, 180);

    let mut dec = WasmStreamDecoder::new("balanced");
    // Feed in browser-sized blocks to mimic an AudioWorklet.
    for block in pcm.chunks(4096) {
        dec.push(block);
        if dec.is_complete() {
            break;
        }
    }
    assert!(dec.is_complete(), "stream did not reconstruct");
    assert_eq!(dec.take().as_deref(), Some(&payload[..]));
}

#[test]
fn stream_reports_failures_but_fountain_recovers() {
    // One garbled frame in a repair-rich stream: the decoder must surface the
    // failure (so the UI can show "N frames dropped") AND still reconstruct the
    // file from the surviving frames + RaptorQ repair.
    let payload: Vec<u8> = (0..2048).map(|i| (i * 7 + 3) as u8).collect();
    let mut pcm = encode_stream("balanced", &payload, 24, 180);

    // Clobber a span well inside the stream (past the first frame's preamble)
    // to wreck at least one frame's data without touching the others.
    let dmg_start = (pcm.len() / 4).min(pcm.len());
    let dmg_end = (dmg_start + 6000).min(pcm.len());
    for s in pcm[dmg_start..dmg_end].iter_mut() {
        *s = 0.4;
    }

    let mut dec = WasmStreamDecoder::new("balanced");
    for block in pcm.chunks(4096) {
        dec.push(block);
        if dec.is_complete() {
            break;
        }
    }
    assert!(dec.is_complete(), "fountain failed to recover from one bad frame");
    assert_eq!(dec.take().as_deref(), Some(&payload[..]));
    assert!(
        dec.take_failure().is_some(),
        "a frame was corrupted but no failure was reported"
    );
}

#[test]
fn two_overlapped_senders_demux_by_source_id() {
    // Two senders' frames interleaved into one capture stream; the multi
    // decoder must reconstruct both and attribute each to its source_id (this
    // is what drives the per-source progress UI in the AirDrop app).
    let pa: Vec<u8> = (0..1500).map(|i| (i * 5 + 1) as u8).collect();
    let pb: Vec<u8> = (0..1800).map(|i| (i * 9 + 7) as u8).collect();

    let a = encode_stream_from("balanced", &pa, 10, 180, 0x00A1);
    let b = encode_stream_from("balanced", &pb, 10, 180, 0x00B2);

    // Concatenate (time-interleaved at the buffer level): the shared PHY
    // decoder re-acquires per frame, the transport routes by source_id.
    let mut combined = a;
    combined.extend_from_slice(&b);

    let mut dec = WasmMultiStreamDecoder::new("balanced");
    let mut got_a: Option<Vec<u8>> = None;
    let mut got_b: Option<Vec<u8>> = None;
    for block in combined.chunks(4096) {
        dec.push(block);
        while let Some(done) = dec.take_completed() {
            match done.source_id() {
                0x00A1 => got_a = Some(done.payload()),
                0x00B2 => got_b = Some(done.payload()),
                other => panic!("unexpected source 0x{other:04X}"),
            }
        }
    }
    assert_eq!(got_a.as_deref(), Some(&pa[..]), "sender A not reconstructed");
    assert_eq!(got_b.as_deref(), Some(&pb[..]), "sender B not reconstructed");
}

#[test]
fn superstream_round_trips() {
    // The browser superframe path: pack 8 packets/frame, decode in superframe
    // mode (re-split each frame), reconstruct the file.
    let payload: Vec<u8> = (0..4096).map(|i| (i * 7 + 3) as u8).collect();
    let pcm = encode_superstream("balanced", &payload, 12, 180, 8);

    let mut dec = WasmStreamDecoder::new("balanced");
    dec.set_superframes(true);
    for block in pcm.chunks(4096) {
        dec.push(block);
        if dec.is_complete() {
            break;
        }
    }
    assert!(dec.is_complete(), "superstream did not reconstruct");
    assert_eq!(dec.take().as_deref(), Some(&payload[..]));
}

#[test]
fn superstream_uses_fewer_frames_than_per_packet() {
    // Packing should produce strictly fewer PHY frames (the airtime win). We
    // compare frame *counts* via the preamble: a quick proxy is total PCM
    // length — the superstream omits N-1 preambles per batch, so it is shorter.
    let payload: Vec<u8> = (0..4096).map(|i| (i * 7 + 3) as u8).collect();
    let per_packet = encode_stream("balanced", &payload, 0, 180);
    let packed = encode_superstream("balanced", &payload, 0, 180, 8);
    assert!(
        packed.len() < per_packet.len(),
        "superstream PCM ({}) should be shorter than per-packet PCM ({})",
        packed.len(),
        per_packet.len()
    );
}

#[test]
fn superstream_adaptive_round_trips_and_matches_batch_size() {
    // The adaptive browser path: a clean link (high SNR) with a healthy repair
    // margin batches more than one packet, and still reconstructs.
    let payload: Vec<u8> = (0..4096).map(|i| (i * 11 + 5) as u8).collect();
    let repair = 16u32;
    let snr = 30.0f32;
    let expected_batch = adaptive_batch_size(snr, repair);
    assert!(expected_batch > 1, "clean link should batch >1, got {expected_batch}");

    let pcm = encode_superstream_adaptive("balanced", &payload, repair, 180, snr);
    let mut dec = WasmStreamDecoder::new("balanced");
    dec.set_superframes(true);
    for block in pcm.chunks(4096) {
        dec.push(block);
        if dec.is_complete() {
            break;
        }
    }
    assert!(dec.is_complete(), "adaptive superstream did not reconstruct");
    assert_eq!(dec.take().as_deref(), Some(&payload[..]));
}

#[test]
fn two_overlapped_superstream_senders_demux_by_source_id() {
    // The multi-sender batched path: two source-stamped superstreams interleaved
    // into one capture, decoded by a multi decoder in superframe mode, must
    // reconstruct both and attribute each to its source_id.
    let pa: Vec<u8> = (0..3000).map(|i| (i * 5 + 1) as u8).collect();
    let pb: Vec<u8> = (0..3600).map(|i| (i * 9 + 7) as u8).collect();

    let a = encode_superstream_from("balanced", &pa, 10, 180, 0x00A1, 8);
    let b = encode_superstream_from("balanced", &pb, 10, 180, 0x00B2, 8);

    let mut combined = a;
    combined.extend_from_slice(&b);

    let mut dec = WasmMultiStreamDecoder::new("balanced");
    dec.set_superframes(true);
    let mut got_a: Option<Vec<u8>> = None;
    let mut got_b: Option<Vec<u8>> = None;
    for block in combined.chunks(4096) {
        dec.push(block);
        while let Some(done) = dec.take_completed() {
            match done.source_id() {
                0x00A1 => got_a = Some(done.payload()),
                0x00B2 => got_b = Some(done.payload()),
                other => panic!("unexpected source 0x{other:04X}"),
            }
        }
    }
    assert_eq!(got_a.as_deref(), Some(&pa[..]), "sender A not reconstructed");
    assert_eq!(got_b.as_deref(), Some(&pb[..]), "sender B not reconstructed");
}
