#![no_main]
//! Fuzz the sans-IO decoder with arbitrary "audio".
//!
//! The decoder parses untrusted PCM from a microphone — an attacker (or just a
//! noisy room) can hand it *anything*. The contract is that no input may cause
//! a panic, unbounded memory growth, or a hang. We reinterpret the raw fuzz
//! bytes as f32 samples (sanitized to finite values) and feed them in random
//! chunk sizes, then drain events. Any decoded message is fine; a crash is not.

use libfuzzer_sys::fuzz_target;
use sonance::{Decoder, Profile};

fuzz_target!(|data: &[u8]| {
    if data.is_empty() {
        return;
    }

    // First byte picks a chunk size (1..=256) so we also exercise the
    // straddling-push-boundary paths in the buffering state machine.
    let chunk = (data[0] as usize).max(1);
    let body = &data[1..];

    // Reinterpret bytes as f32 samples; clamp to a sane finite range so we are
    // fuzzing the *logic*, not the FPU on NaN/inf (the AFE/AGC layer is
    // responsible for sanitizing real hardware input).
    let samples: Vec<f32> = body
        .chunks(4)
        .map(|c| {
            let mut buf = [0u8; 4];
            buf[..c.len()].copy_from_slice(c);
            let v = f32::from_le_bytes(buf);
            if v.is_finite() {
                v.clamp(-4.0, 4.0)
            } else {
                0.0
            }
        })
        .collect();

    let mut dec = Decoder::new(Profile::Balanced);
    for piece in samples.chunks(chunk) {
        dec.push(piece);
        // Drain so the event queue can't grow without bound.
        while dec.next_event().is_some() {}
    }
});
