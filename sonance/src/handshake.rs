//! Two-way acoustic key exchange (X25519) for the optional encryption layer.
//!
//! Behind the off-by-default `encryption` feature. The goal: two devices in the
//! same room derive an identical [`SessionKey`](sonance_crypt::SessionKey) and a
//! matching 6-digit [`Sas`](sonance_crypt::Sas) **over sound alone**, with no
//! pre-shared secret and forward secrecy (ephemeral keys). A human compares the
//! SAS on both screens to rule out an active man-in-the-middle.
//!
//! # Protocol
//!
//! Each side has an ephemeral X25519 keypair. The exchange is a single round
//! trip of one fixed-format **handshake frame** in each direction:
//!
//! ```text
//!   [ HS_MAGIC(4) = "SNHS" ][ version(1) ][ role(1) ][ public_key(32) ]
//! ```
//!
//! - `role` (initiator=0, responder=1) lets each side reject a frame from a
//!   peer that picked the same role (both can't initiate), turning a duplex
//!   collision into a clean retry rather than a silent mis-derivation.
//! - The 32-byte public key is fed, together with the peer's, into the BLAKE3
//!   KDF (order-independent transcript), so both ends derive the same key and
//!   SAS regardless of who spoke first.
//!
//! The frame is carried as the payload of one ordinary PHY frame via the
//! sans-IO [`Encoder`](crate::Encoder)/[`Decoder`](crate::Decoder), so it rides
//! the same acoustic channel as data and needs no separate modulation.
//!
//! # Turn-taking and the passphrase fallback
//!
//! [`run`] drives the exchange over real [`AudioSink`]/[`AudioSource`]: the
//! initiator transmits then listens; the responder listens then transmits.
//! Either side gives up after `max_attempts` listen rounds and the caller can
//! fall back to [`SessionKey::from_passphrase`](sonance_crypt::SessionKey::from_passphrase)
//! with a shared passphrase — the no-reverse-channel escape hatch.

use sonance_audio::{AudioError, AudioSink, AudioSource};
use sonance_crypt::{Handshake as DhHandshake, Sas, SessionKey, PUBLIC_KEY_LEN};

use crate::codec::{Decoder, Encoder, Event};
use crate::profile::Profile;

/// Magic prefix of a handshake frame, distinct from any data payload prefix.
const HS_MAGIC: [u8; 4] = *b"SNHS";
/// Handshake wire-format version.
const HS_VERSION: u8 = 1;
/// Total handshake frame length: magic(4) + version(1) + role(1) + pubkey(32).
const HS_FRAME_LEN: usize = 4 + 1 + 1 + PUBLIC_KEY_LEN;

/// Which side of the exchange this peer plays. The initiator transmits first;
/// the responder listens first. Both derive the same key/SAS.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Role {
    Initiator,
    Responder,
}

impl Role {
    fn wire(self) -> u8 {
        match self {
            Role::Initiator => 0,
            Role::Responder => 1,
        }
    }
}

/// The outcome of a successful exchange: the shared symmetric key plus the SAS
/// to confirm with the peer out-of-band (read it aloud / compare on screen).
pub struct Handshake {
    /// The derived session key — feed it to
    /// [`StreamSender::with_key`](crate::StreamSender::with_key) /
    /// [`StreamReceiver::with_key`](crate::StreamReceiver::with_key).
    pub key: SessionKey,
    /// The 6-digit short authentication string. Identical on both ends iff no
    /// MITM substituted keys.
    pub sas: Sas,
}

/// Errors a handshake can fail with.
#[derive(Debug, thiserror::Error)]
pub enum HandshakeError {
    #[error("audio I/O error: {0}")]
    Audio(#[from] AudioError),
    /// No valid handshake frame heard within the allotted listen rounds. The
    /// caller should retry or fall back to a shared passphrase.
    #[error("timed out waiting for the peer's handshake frame")]
    Timeout,
    /// The peer's public key was unusable (e.g. a low-order point), so no safe
    /// session key could be derived.
    #[error("peer sent an invalid public key")]
    BadPeerKey,
}

/// Serialize this side's handshake frame (the bytes to put on the wire).
fn encode_hs_frame(role: Role, public_key: &[u8; PUBLIC_KEY_LEN]) -> Vec<u8> {
    let mut out = Vec::with_capacity(HS_FRAME_LEN);
    out.extend_from_slice(&HS_MAGIC);
    out.push(HS_VERSION);
    out.push(role.wire());
    out.extend_from_slice(public_key);
    out
}

/// Parse a peer handshake frame, returning its `(role, public_key)` if it is a
/// well-formed frame of a compatible version. `None` for anything else (a data
/// frame, a truncated/garbled capture, or an unknown version).
fn parse_hs_frame(bytes: &[u8]) -> Option<(u8, [u8; PUBLIC_KEY_LEN])> {
    if bytes.len() != HS_FRAME_LEN || bytes[..4] != HS_MAGIC || bytes[4] != HS_VERSION {
        return None;
    }
    let role = bytes[5];
    let mut pk = [0u8; PUBLIC_KEY_LEN];
    pk.copy_from_slice(&bytes[6..]);
    Some((role, pk))
}

/// Drive a two-way acoustic X25519 handshake to completion over `sink`/`source`.
///
/// `profile` selects the PHY used to carry the handshake frames (both ends must
/// agree). `role` decides turn order. `rng` supplies the ephemeral secret.
/// `max_attempts` bounds how many listen rounds (each draining the source once)
/// to wait for the peer before returning [`HandshakeError::Timeout`].
///
/// On success returns the shared [`Handshake`] (key + SAS). Both ends, run with
/// opposite roles over a working channel, return the same key and the same SAS.
pub fn run<Snk, Src>(
    profile: Profile,
    sink: &mut Snk,
    source: &mut Src,
    role: Role,
    rng: impl sonance_crypt::rand_core::RngCore + sonance_crypt::rand_core::CryptoRng,
    max_attempts: usize,
) -> Result<Handshake, HandshakeError>
where
    Snk: AudioSink,
    Src: AudioSource,
{
    let dh = DhHandshake::new(rng);
    let my_pub = dh.public_key();
    let my_frame = encode_hs_frame(role, &my_pub);

    let encoder = Encoder::new(profile);
    let pcm = encoder.encode(&my_frame);

    // Initiator transmits first then listens; responder listens first then
    // transmits. Either way both a send and a receive happen.
    let their_pub = match role {
        Role::Initiator => {
            transmit(sink, &pcm)?;
            listen_for_peer(profile, source, role, max_attempts)?
        }
        Role::Responder => {
            // Listen first, but if we time out we still announce ourselves so a
            // late initiator can complete; here we transmit before erroring so
            // a retry by the peer can succeed.
            let heard = listen_for_peer(profile, source, role, max_attempts);
            transmit(sink, &pcm)?;
            heard?
        }
    };

    let (key, sas) = dh
        .into_session(&their_pub)
        .ok_or(HandshakeError::BadPeerKey)?;
    Ok(Handshake { key, sas })
}

fn transmit<Snk: AudioSink>(sink: &mut Snk, pcm: &[f32]) -> Result<(), AudioError> {
    let mut written = 0;
    while written < pcm.len() {
        written += sink.write(&pcm[written..])?;
    }
    sink.flush()
}

/// Read from `source`, decode frames, and return the first valid peer handshake
/// public key (a frame whose role differs from ours — we ignore an echo of our
/// own role). Bounded by `max_attempts` read rounds.
fn listen_for_peer<Src: AudioSource>(
    profile: Profile,
    source: &mut Src,
    my_role: Role,
    max_attempts: usize,
) -> Result<[u8; PUBLIC_KEY_LEN], HandshakeError> {
    let mut decoder = Decoder::new(profile);
    let mut scratch = vec![0.0f32; 4096];
    for _ in 0..max_attempts {
        match source.read(&mut scratch) {
            Ok(0) => {}
            Ok(n) => decoder.push(&scratch[..n]),
            Err(AudioError::Ended) => {
                decoder.flush();
                if let Some(pk) = drain_for_peer(&mut decoder, my_role) {
                    return Ok(pk);
                }
                return Err(HandshakeError::Timeout);
            }
            Err(e) => return Err(HandshakeError::Audio(e)),
        }
        if let Some(pk) = drain_for_peer(&mut decoder, my_role) {
            return Ok(pk);
        }
    }
    Err(HandshakeError::Timeout)
}

/// Pull decoded messages and return the first valid peer handshake key.
fn drain_for_peer(decoder: &mut Decoder, my_role: Role) -> Option<[u8; PUBLIC_KEY_LEN]> {
    while let Some(ev) = decoder.next_event() {
        if let Event::Decoded(msg) = ev {
            if let Some((peer_role, pk)) = parse_hs_frame(&msg) {
                // Ignore an echo of our own role; accept the opposite role.
                if peer_role != my_role.wire() {
                    return Some(pk);
                }
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand::SeedableRng;
    use rand_chacha::ChaCha20Rng;

    #[test]
    fn hs_frame_round_trips() {
        let pk = [0x42u8; PUBLIC_KEY_LEN];
        let frame = encode_hs_frame(Role::Initiator, &pk);
        assert_eq!(frame.len(), HS_FRAME_LEN);
        let (role, parsed) = parse_hs_frame(&frame).expect("valid frame");
        assert_eq!(role, Role::Initiator.wire());
        assert_eq!(parsed, pk);
    }

    #[test]
    fn parse_rejects_non_handshake_frames() {
        assert!(parse_hs_frame(b"").is_none());
        assert!(parse_hs_frame(b"hello there, this is data").is_none());
        let mut bad_ver = encode_hs_frame(Role::Responder, &[1u8; PUBLIC_KEY_LEN]);
        bad_ver[4] = 0xFF; // unknown version
        assert!(parse_hs_frame(&bad_ver).is_none());
    }

    #[test]
    fn drain_ignores_own_role_echo() {
        // A frame from our own role (an echo) must be ignored.
        let pk = [7u8; PUBLIC_KEY_LEN];
        let frame = encode_hs_frame(Role::Initiator, &pk);
        let enc = Encoder::new(Profile::Balanced);
        let pcm = enc.encode(&frame);
        let mut dec = Decoder::new(Profile::Balanced);
        dec.push(&pcm);
        dec.flush();
        // Same role as the frame => ignored.
        assert!(drain_for_peer(&mut dec, Role::Initiator).is_none());
    }

    fn rng(seed: u64) -> ChaCha20Rng {
        ChaCha20Rng::seed_from_u64(seed)
    }

    #[test]
    fn derivation_matches_crypt_layer() {
        // Sanity: the module's derivation is just the crypt layer's; same key
        // and SAS on both ends from a clean pubkey exchange.
        let a = DhHandshake::new(rng(1));
        let b = DhHandshake::new(rng(2));
        let ap = a.public_key();
        let bp = b.public_key();
        let (ak, asas) = a.into_session(&bp).unwrap();
        let (bk, bsas) = b.into_session(&ap).unwrap();
        assert_eq!(ak.as_bytes(), bk.as_bytes());
        assert_eq!(asas, bsas);
    }
}
