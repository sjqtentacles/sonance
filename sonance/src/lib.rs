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

pub use sonance_dsp as dsp;
