//! `sonance-audio` — audio I/O behind `AudioSink`/`AudioSource` traits.
//!
//! The hardware is mocked behind traits so `Sender`/`Receiver` are testable
//! without a sound card. Implemented in M2 (cpal + in-memory mock + WAV).
//! Makes "rawest possible capture" (disable OS AEC/NS/AGC) a first-class
//! per-platform contract.

#![forbid(unsafe_code)]
