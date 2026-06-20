#![no_main]
//! Fuzz the wire-frame parser directly.
//!
//! `decode_header` / `decode_frame` parse attacker-controlled bytes (a declared
//! length field, CRCs, version). They must reject garbage with a `FrameError`
//! and never panic, over-read, or allocate based on an unchecked length. We
//! throw arbitrary byte strings at both entry points.

use libfuzzer_sys::fuzz_target;
use sonance_link::framing::{decode_frame, decode_header};

fuzz_target!(|data: &[u8]| {
    // Both must return cleanly (Ok or Err) without panicking on any input.
    let _ = decode_header(data);
    let _ = decode_frame(data);
});
