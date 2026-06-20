//! `sonance` — the top-level ergonomic API for the adaptive acoustic modem.
//!
//! A way-better ggwave: adaptive OFDM with per-subcarrier bit-loading, coherent
//! channel estimation/equalization, soft-decision LDPC, and a fountain-coded
//! transport — wrapped in a real-time-safe, embeddable library.
//!
//! The deterministic heart is the sans-IO codec ([`Encoder`]/[`Decoder`]); the
//! [`Modem`]/`Sender`/`Receiver` wrappers add audio behind traits. This crate
//! re-exports the pieces users depend on.

#![forbid(unsafe_code)]

pub mod auto;
/// Source-keyed chirp-code CDMA preamble acquisition for overlapped senders.
///
/// **Experimental / simulation-only** (behind the default `experimental`
/// feature). Reached only by `xtask cdma-*` demos and its own unit tests; it is
/// not wired into the production sender/receiver/stream path. Disable with
/// `default-features = false`.
#[cfg(feature = "experimental")]
pub mod cdma;
pub mod codec;
/// Closed-loop adaptive duplex: rate negotiation + ACK-driven targeted repair.
///
/// **Experimental / simulation-only** (behind the default `experimental`
/// feature). Reached only by `xtask duplex-*` demos and its own unit tests; the
/// production streaming path is open-loop. Disable with
/// `default-features = false`.
#[cfg(feature = "experimental")]
pub mod duplex;
pub mod io;
pub mod profile;
pub mod stream;

pub use auto::{select_from_sounding, sounding_signal, AutoSession};
#[cfg(feature = "experimental")]
pub use cdma::{CdmaAcquirer, CodeArrival};
pub use codec::{Decoder, Encoder, Event};
#[cfg(feature = "experimental")]
pub use duplex::{run_closed_loop, AckFrame, DuplexOutcome};
pub use io::{Receiver, Sender};
pub use profile::Profile;
pub use stream::{MultiStreamReceiver, StreamReceiver, StreamSender};

pub use sonance_audio as audio;
pub use sonance_dsp as dsp;
pub use sonance_transport as transport;
