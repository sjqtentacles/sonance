//! `sonance-dsp` — the `no_std` PHY DSP core.
//!
//! Houses the deterministic, allocation-light signal-processing primitives:
//! modulators (OFDM/QAM, MFSK, CSS), an FFT front-end, frame synchronization
//! (chirp matched filter + Schmidl-Cox), and per-subcarrier equalization.
//!
//! Everything here is a pure function of its inputs (plus an explicit seed
//! where randomness is needed) so it can be exhaustively unit-tested without
//! audio hardware. `std` is on by default for ergonomics; disable it for
//! MCU/`no_std` targets.
#![cfg_attr(not(feature = "std"), no_std)]
#![forbid(unsafe_code)]

#[cfg(not(feature = "std"))]
extern crate alloc;

pub mod afe;
pub mod cdma;
pub mod chirp;
pub mod fft;
pub mod math;
pub mod ofdm;
pub mod qam;
pub mod sync;

/// Audio sample type used throughout the PHY. `f32` is plenty for acoustic SNRs
/// and maps directly onto what audio hardware delivers.
pub type Sample = f32;
