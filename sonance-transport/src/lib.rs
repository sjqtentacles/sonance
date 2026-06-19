//! `sonance-transport` — RaptorQ fountain transport, chunking, integrity.
//!
//! Implemented in M3. Wraps the `raptorq` crate (RFC 6330) so a stream can be
//! reconstructed from any sufficient subset of received symbols — the basis of
//! reliable streaming over a lossy acoustic link.

#![forbid(unsafe_code)]
