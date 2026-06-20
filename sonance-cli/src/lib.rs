//! Library surface for the `sonance` CLI binary.
//!
//! The binary (`main.rs`) keeps the hardware-coupled command drivers, but the
//! pure, hardware-free core of the `fieldtest` harness lives here so it can be
//! unit- and property-tested directly (a binary crate's `tests/` can only see
//! the library target, not `main.rs` internals).

pub mod fieldtest;
