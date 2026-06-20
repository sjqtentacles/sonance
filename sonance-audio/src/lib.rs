//! `sonance-audio` — audio I/O behind `AudioSink`/`AudioSource` traits.
//!
//! The hardware is mocked behind traits so the `Sender`/`Receiver` wrappers in
//! the top-level `sonance` crate are testable without a sound card. This crate
//! provides:
//!
//!   - [`AudioSink`] / [`AudioSource`]: the thin trait boundary between the
//!     sans-IO codec and the outside world (one real channel of `f32` PCM at a
//!     known sample rate).
//!   - [`MockSink`] / [`MockSource`]: in-memory implementations for loopback
//!     tests — what you wire an `Encoder`/`Decoder` to in CI.
//!   - [`WavSink`] / [`WavSource`]: file I/O via `hound`, for the CLI and for
//!     capturing/replaying real recordings.
//!   - `cpal`-backed live I/O behind the `cpal-io` feature (see [`cpal_io`]).
//!
//! Raw-capture contract: real microphone input must have OS voice processing
//! (AEC / noise suppression / auto-gain) disabled — those are tuned to destroy
//! exactly our signal. The [`AudioSource`] trait surfaces this via
//! [`AudioSource::raw_capture`]; the `cpal` backend requests the rawest input
//! the platform grants and reports when it can't.

#![forbid(unsafe_code)]

mod mock;
mod resample;
mod ring;
mod wav;

pub use mock::{MockSink, MockSource};
pub use resample::{resample_linear, Resampler, ResamplingSink, ResamplingSource};
pub use ring::{spsc, Consumer, Producer};
pub use wav::{WavSink, WavSource};

#[cfg(feature = "cpal-io")]
pub mod cpal_io;

/// One PCM sample. Matches the codec's `f32` convention, range roughly [-1, 1].
pub type Sample = f32;

/// Errors from the audio I/O layer.
#[derive(Debug, thiserror::Error)]
pub enum AudioError {
    /// An underlying I/O error (file, device).
    #[error("audio I/O error: {0}")]
    Io(String),
    /// The sink/source is closed or exhausted.
    #[error("audio stream ended")]
    Ended,
    /// No audio device / backend available.
    #[error("no audio device available: {0}")]
    NoDevice(String),
}

/// A place to *play* PCM out (speaker, file, loopback buffer).
///
/// Implementations consume mono `f32` samples at [`AudioSink::sample_rate`].
/// `write` may buffer; `flush` must guarantee everything is committed.
pub trait AudioSink {
    /// Sample rate (Hz) this sink expects.
    fn sample_rate(&self) -> u32;

    /// Append `samples` to the output. Returns the number accepted.
    fn write(&mut self, samples: &[Sample]) -> Result<usize, AudioError>;

    /// Block/commit until all written samples have been handed to the device
    /// (or written to the file). A no-op for purely in-memory sinks.
    fn flush(&mut self) -> Result<(), AudioError> {
        Ok(())
    }
}

/// A source of *captured* PCM (microphone, file, loopback buffer).
///
/// `read` fills `out` with up to `out.len()` samples and returns how many were
/// produced; `0` means "no samples available right now" (non-fatal) — callers
/// poll. An exhausted finite source returns [`AudioError::Ended`].
pub trait AudioSource {
    /// Sample rate (Hz) this source produces.
    fn sample_rate(&self) -> u32;

    /// Read up to `out.len()` samples into `out`. Returns the count produced.
    fn read(&mut self, out: &mut [Sample]) -> Result<usize, AudioError>;

    /// Whether OS voice processing (AEC/NS/AGC) is disabled, i.e. this is a
    /// raw capture. `None` = unknown (e.g. file/mock). A live backend that
    /// could not secure raw capture returns `Some(false)` so the caller can
    /// warn — it is the #1 silent killer of data-over-sound.
    fn raw_capture(&self) -> Option<bool> {
        None
    }
}
