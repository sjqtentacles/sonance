//! `sonance-link` — framing, CRC, FEC (LDPC), interleaving, and rate control.
//!
//! Sits between the PHY (`sonance-dsp`) and the transport (`sonance-transport`).
//! Implemented across M1 (framing + CRC) and M2 (LDPC soft decode + interleave).

#![forbid(unsafe_code)]

pub mod alloc;
pub mod fec;
pub mod framing;
pub mod interleave;
pub mod rate;
