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
/// Optional end-to-end encryption: acoustic X25519 handshake, session keys,
/// and short authentication strings. Behind the off-by-default `encryption`
/// feature. See [`crypt`] for the primitives and the `handshake` module for the
/// two-way acoustic key exchange.
#[cfg(feature = "encryption")]
pub mod handshake;
/// Closed-loop adaptive duplex: rate negotiation + ACK-driven targeted repair.
///
/// The forward repair loop ([`AckFrame`], [`DuplexOutcome`],
/// [`run_closed_loop`]) is part of the supported half-duplex surface: the
/// receiver returns a *measured* outstanding-symbol count
/// ([`TransportReceiver::symbols_needed`](sonance_transport::TransportReceiver::symbols_needed))
/// and the sender tops up exactly that much. The `sonance/tests/w1_duplex.rs`
/// gate exercises it over a real PHY round-trip through `Channel::room`.
pub mod duplex;
pub mod io;
pub mod profile;
/// Successive-interference-cancellation receiver for overlapped-body
/// multi-sender decode.
///
/// **Experimental / simulation-only** (behind the default `experimental`
/// feature). Decodes two senders whose OFDM bodies overlap in time by decoding
/// the strongest, reconstructing and subtracting it, then decoding the
/// residual. Exact only on a near-linear (AWGN/direct-path) channel; under
/// heavy reverb the reconstruction mismatch limits cancellation. Not wired into
/// the production receiver path. See [`sic`] and `tests/w4_multisender_overlap.rs`.
#[cfg(feature = "experimental")]
pub mod sic;
pub mod stream;

pub use auto::{select_from_sounding, sounding_signal, AutoSession};
#[cfg(feature = "experimental")]
pub use cdma::{CdmaAcquirer, CodeArrival};
pub use codec::{Decoder, Encoder, Event};
pub use duplex::{run_closed_loop, AckFrame, DuplexOutcome};
pub use io::{Receiver, Sender};
pub use profile::Profile;
#[cfg(feature = "experimental")]
pub use sic::{SicLayer, SicResult, SicReceiver};
pub use stream::{MultiStreamReceiver, StreamReceiver, StreamSender};

pub use sonance_audio as audio;
pub use sonance_dsp as dsp;
pub use sonance_transport as transport;

/// Optional encryption primitives (X25519, XChaCha20-Poly1305, BLAKE3 KDF,
/// SAS). Re-exported behind the `encryption` feature.
#[cfg(feature = "encryption")]
pub use sonance_crypt as crypt;
