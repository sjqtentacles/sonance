//! Optional end-to-end encryption primitives for sonance.
//!
//! This crate is **pure, sans-IO crypto** — no audio, no transport, no clock.
//! It provides exactly four things, each a thin, conservative wrapper over an
//! audited RustCrypto primitive:
//!
//! 1. [`seal`] / [`open`] — authenticated encryption (XChaCha20-Poly1305, the
//!    AEAD class used by WireGuard/libsodium). Confidentiality + tamper
//!    detection in one. A fresh random 24-byte nonce is generated per call and
//!    prepended to the ciphertext, so callers never manage nonces.
//! 2. [`Handshake`] — an ephemeral X25519 Diffie-Hellman half. Each side makes
//!    one, exchanges [`Handshake::public_key`] bytes over *some* channel (the
//!    acoustic link, a QR code, BLE…), and calls [`Handshake::into_session`] to
//!    derive an identical 32-byte [`SessionKey`]. Ephemeral ⇒ forward secrecy:
//!    the secret is consumed and zeroized, so a later device seizure can't
//!    decrypt past recordings.
//! 3. [`Sas`] — a 6-digit short authentication string derived from the
//!    handshake transcript. Both ends display it; if a human confirms they
//!    match, a man-in-the-middle (who must use *different* ephemeral keys with
//!    each side) is detected. This is the ZRTP/Signal "safety number" pattern.
//! 4. [`SessionKey::from_passphrase`] — the no-reverse-channel fallback: derive
//!    the same key on both ends from a shared passphrase + salt via BLAKE3.
//!
//! The KDF is BLAKE3 in `derive_key` (keyed) mode, binding the session key to
//! the DH output *and* a transcript of both public keys so the key can only be
//! reproduced by the two parties that ran this exact exchange.
//!
//! Nothing here is on by default anywhere in sonance; the top-level crates pull
//! this in only behind their `encryption` Cargo feature.

use chacha20poly1305::aead::{Aead, KeyInit, Payload};
use chacha20poly1305::{XChaCha20Poly1305, XNonce};
use rand_core::{CryptoRng, RngCore};
use zeroize::Zeroize;

/// Re-export of the RNG trait crate so downstream callers can name a
/// `CryptoRng + RngCore` (e.g. `rand_core::OsRng`) without adding their own
/// pinned `rand_core` dependency.
pub use rand_core;

/// Size of a symmetric session key (XChaCha20-Poly1305 key, bytes).
pub const KEY_LEN: usize = 32;
/// Size of an X25519 public key (bytes).
pub const PUBLIC_KEY_LEN: usize = 32;
/// Size of the XChaCha20-Poly1305 extended nonce (bytes).
pub const NONCE_LEN: usize = 24;
/// Size of the Poly1305 authentication tag (bytes).
pub const TAG_LEN: usize = 16;
/// Bytes of overhead [`seal`] adds to the plaintext (nonce + tag).
pub const SEAL_OVERHEAD: usize = NONCE_LEN + TAG_LEN;

/// Domain-separation context for the BLAKE3 KDF — versioned so a future
/// protocol revision derives provably different keys from the same inputs.
const KDF_CONTEXT: &str = "sonance-crypt v1 x25519 session key";
/// Domain-separation context for the short authentication string.
const SAS_CONTEXT: &str = "sonance-crypt v1 short auth string";

/// A 32-byte symmetric key for [`seal`]/[`open`]. Zeroized on drop so it does
/// not linger in memory after the session ends.
#[derive(Clone)]
pub struct SessionKey([u8; KEY_LEN]);

impl SessionKey {
    /// Wrap raw key bytes (e.g. one delivered out-of-band).
    pub fn from_bytes(bytes: [u8; KEY_LEN]) -> Self {
        Self(bytes)
    }

    /// Borrow the raw key bytes.
    pub fn as_bytes(&self) -> &[u8; KEY_LEN] {
        &self.0
    }

    /// Fallback key agreement for when there is no reverse channel to run a
    /// handshake: derive the session key from a shared `passphrase` and a
    /// `salt` both ends already agree on. Uses BLAKE3 `derive_key`. The salt
    /// should be unique per session where possible (it need not be secret); the
    /// passphrase is the secret and must be shared out-of-band.
    pub fn from_passphrase(passphrase: &[u8], salt: &[u8]) -> Self {
        // Mix salt into the context string so distinct salts derive distinct
        // keys even from the same passphrase.
        let mut hasher = blake3::Hasher::new_derive_key(KDF_CONTEXT);
        hasher.update(b"passphrase-fallback");
        hasher.update(&(salt.len() as u64).to_le_bytes());
        hasher.update(salt);
        hasher.update(passphrase);
        let mut out = [0u8; KEY_LEN];
        hasher.finalize_xof().fill(&mut out);
        Self(out)
    }
}

impl Drop for SessionKey {
    fn drop(&mut self) {
        self.0.zeroize();
    }
}

impl core::fmt::Debug for SessionKey {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        // Never print key material.
        f.write_str("SessionKey(<redacted>)")
    }
}

/// Seal `plaintext` under `key` with optional associated data `aad` (which is
/// authenticated but not encrypted — bind it to context like a source id).
/// Returns `nonce(24) || ciphertext || tag(16)`. A fresh random nonce is drawn
/// from `rng` each call, so the same plaintext seals differently every time.
pub fn seal(
    key: &SessionKey,
    plaintext: &[u8],
    aad: &[u8],
    rng: &mut (impl RngCore + CryptoRng),
) -> Vec<u8> {
    let cipher = XChaCha20Poly1305::new(key.0.as_ref().into());
    let mut nonce_bytes = [0u8; NONCE_LEN];
    rng.fill_bytes(&mut nonce_bytes);
    let nonce = XNonce::from_slice(&nonce_bytes);

    let ct = cipher
        .encrypt(
            nonce,
            Payload {
                msg: plaintext,
                aad,
            },
        )
        .expect("XChaCha20-Poly1305 encryption is infallible for valid inputs");

    let mut out = Vec::with_capacity(NONCE_LEN + ct.len());
    out.extend_from_slice(&nonce_bytes);
    out.extend_from_slice(&ct);
    out
}

/// Open a blob produced by [`seal`] under `key` with the same `aad`. Returns
/// `None` if the key, nonce, AAD, ciphertext, or tag is wrong — i.e. any
/// tampering or mismatch yields `None`, never partial/forged plaintext.
pub fn open(key: &SessionKey, sealed: &[u8], aad: &[u8]) -> Option<Vec<u8>> {
    if sealed.len() < SEAL_OVERHEAD {
        return None;
    }
    let (nonce_bytes, ct) = sealed.split_at(NONCE_LEN);
    let cipher = XChaCha20Poly1305::new(key.0.as_ref().into());
    let nonce = XNonce::from_slice(nonce_bytes);
    cipher.decrypt(nonce, Payload { msg: ct, aad }).ok()
}

/// One side's ephemeral X25519 half of a session handshake. Hold it only long
/// enough to send [`public_key`](Self::public_key) and receive the peer's, then
/// consume it with [`into_session`](Self::into_session) (which zeroizes the
/// secret). Single-use by construction: forward secrecy.
pub struct Handshake {
    secret: x25519_dalek::EphemeralSecret,
    public: x25519_dalek::PublicKey,
}

impl Handshake {
    /// Generate a fresh ephemeral keypair from a cryptographic `rng`.
    pub fn new(rng: impl RngCore + CryptoRng) -> Self {
        let secret = x25519_dalek::EphemeralSecret::random_from_rng(rng);
        let public = x25519_dalek::PublicKey::from(&secret);
        Self { secret, public }
    }

    /// This side's public key bytes — send these to the peer.
    pub fn public_key(&self) -> [u8; PUBLIC_KEY_LEN] {
        *self.public.as_bytes()
    }

    /// Consume the handshake with the peer's public key bytes to derive the
    /// shared [`SessionKey`] and the [`Sas`]. Returns `None` if `their_public`
    /// is not a valid X25519 point's encoding (wrong length is impossible due to
    /// the array type, but an all-zero/low-order key yields an unusable secret).
    ///
    /// Both sides feed the *same sorted transcript* of the two public keys into
    /// the KDF, so initiator and responder derive an identical key and SAS
    /// without needing to agree on who is "first".
    pub fn into_session(self, their_public: &[u8; PUBLIC_KEY_LEN]) -> Option<(SessionKey, Sas)> {
        let theirs = x25519_dalek::PublicKey::from(*their_public);
        let mine = *self.public.as_bytes();
        let shared = self.secret.diffie_hellman(&theirs);

        // Reject the all-zero shared secret (peer sent a low-order point).
        if !shared.was_contributory() {
            return None;
        }

        // Order-independent transcript: sort the two public keys so both ends
        // hash them in the same order regardless of role.
        let (lo, hi) = order_pair(&mine, their_public);

        let mut kdf = blake3::Hasher::new_derive_key(KDF_CONTEXT);
        kdf.update(shared.as_bytes());
        kdf.update(&lo);
        kdf.update(&hi);
        let mut key = [0u8; KEY_LEN];
        kdf.finalize_xof().fill(&mut key);

        // SAS binds to the transcript (public keys), not the secret — it must be
        // derivable by anyone who saw the exchange, but only *matches* on both
        // ends if no MITM substituted keys.
        let mut sas_h = blake3::Hasher::new_derive_key(SAS_CONTEXT);
        sas_h.update(&lo);
        sas_h.update(&hi);
        let sas = Sas::from_hash(sas_h.finalize().as_bytes());

        // `shared` (EphemeralSecret-derived) drops here; dalek zeroizes it.
        let session = SessionKey(key);
        Some((session, sas))
    }
}

/// Sort two public keys into a deterministic (low, high) order so the KDF
/// transcript is identical on both ends regardless of who initiated.
fn order_pair(
    a: &[u8; PUBLIC_KEY_LEN],
    b: &[u8; PUBLIC_KEY_LEN],
) -> ([u8; PUBLIC_KEY_LEN], [u8; PUBLIC_KEY_LEN]) {
    if a <= b {
        (*a, *b)
    } else {
        (*b, *a)
    }
}

/// A short authentication string: 6 decimal digits both ends display so a human
/// can confirm they match (defeating an active man-in-the-middle, who would
/// produce different SAS values on each side).
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Sas([u8; 3]);

impl Sas {
    fn from_hash(hash: &[u8; 32]) -> Self {
        Self([hash[0], hash[1], hash[2]])
    }

    /// The 6-digit code as a zero-padded string, e.g. `"043915"`.
    pub fn digits(&self) -> String {
        let n = ((self.0[0] as u32) << 16) | ((self.0[1] as u32) << 8) | (self.0[2] as u32);
        format!("{:06}", n % 1_000_000)
    }
}

impl core::fmt::Debug for Sas {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "Sas({})", self.digits())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand::SeedableRng;
    use rand_chacha::ChaCha20Rng;

    fn rng(seed: u64) -> ChaCha20Rng {
        ChaCha20Rng::seed_from_u64(seed)
    }

    #[test]
    fn seal_open_round_trips() {
        let key = SessionKey::from_bytes([7u8; KEY_LEN]);
        let mut r = rng(1);
        let msg = b"the launch codes are hunter2, do not tell the FSB";
        let sealed = seal(&key, msg, b"aad-context", &mut r);
        assert_ne!(
            &sealed[NONCE_LEN..],
            &msg[..],
            "ciphertext must not equal plaintext"
        );
        let opened = open(&key, &sealed, b"aad-context");
        assert_eq!(opened.as_deref(), Some(&msg[..]));
    }

    #[test]
    fn seal_is_nondeterministic() {
        let key = SessionKey::from_bytes([9u8; KEY_LEN]);
        let mut r = rng(2);
        let a = seal(&key, b"same plaintext", b"", &mut r);
        let b = seal(&key, b"same plaintext", b"", &mut r);
        assert_ne!(a, b, "fresh nonce per call must randomize the ciphertext");
    }

    #[test]
    fn wrong_key_fails_to_open() {
        let mut r = rng(3);
        let sealed = seal(
            &SessionKey::from_bytes([1u8; KEY_LEN]),
            b"secret",
            b"",
            &mut r,
        );
        assert_eq!(
            open(&SessionKey::from_bytes([2u8; KEY_LEN]), &sealed, b""),
            None
        );
    }

    #[test]
    fn tampered_ciphertext_fails_to_open() {
        let key = SessionKey::from_bytes([4u8; KEY_LEN]);
        let mut r = rng(4);
        let mut sealed = seal(&key, b"do not flip my bits", b"", &mut r);
        let last = sealed.len() - 1;
        sealed[last] ^= 0x01;
        assert_eq!(
            open(&key, &sealed, b""),
            None,
            "a flipped tag bit must be rejected"
        );
    }

    #[test]
    fn wrong_aad_fails_to_open() {
        let key = SessionKey::from_bytes([5u8; KEY_LEN]);
        let mut r = rng(5);
        let sealed = seal(&key, b"bound to source 7", b"source=7", &mut r);
        assert_eq!(open(&key, &sealed, b"source=8"), None);
        assert!(open(&key, &sealed, b"source=7").is_some());
    }

    #[test]
    fn truncated_blob_fails_to_open() {
        let key = SessionKey::from_bytes([6u8; KEY_LEN]);
        assert_eq!(open(&key, b"too short", b""), None);
        assert_eq!(open(&key, &[], b""), None);
    }

    #[test]
    fn empty_plaintext_round_trips() {
        let key = SessionKey::from_bytes([8u8; KEY_LEN]);
        let mut r = rng(6);
        let sealed = seal(&key, b"", b"", &mut r);
        assert_eq!(
            sealed.len(),
            SEAL_OVERHEAD,
            "empty plaintext seals to exactly nonce+tag"
        );
        assert_eq!(open(&key, &sealed, b"").as_deref(), Some(&b""[..]));
    }

    #[test]
    fn handshake_derives_identical_key_and_sas_both_ends() {
        let alice = Handshake::new(rng(10));
        let bob = Handshake::new(rng(11));
        let a_pub = alice.public_key();
        let b_pub = bob.public_key();

        let (a_key, a_sas) = alice.into_session(&b_pub).expect("alice derives");
        let (b_key, b_sas) = bob.into_session(&a_pub).expect("bob derives");

        assert_eq!(
            a_key.as_bytes(),
            b_key.as_bytes(),
            "both ends must derive the same key"
        );
        assert_eq!(a_sas, b_sas, "both ends must see the same SAS");

        // And the derived key actually works for traffic in both directions.
        let mut r = rng(12);
        let sealed = seal(&a_key, b"hello bob", b"", &mut r);
        assert_eq!(
            open(&b_key, &sealed, b"").as_deref(),
            Some(&b"hello bob"[..])
        );
    }

    #[test]
    fn mitm_produces_divergent_sas() {
        // Eve sits in the middle: she runs a separate handshake with each side,
        // so Alice and Bob never see each other's real public key. The keys
        // still "work" pairwise, but the SAS each side computes differs — the
        // human check catches it.
        let alice = Handshake::new(rng(20));
        let bob = Handshake::new(rng(21));
        let eve_to_alice = Handshake::new(rng(22));
        let eve_to_bob = Handshake::new(rng(23));

        let a_pub = alice.public_key();
        let b_pub = bob.public_key();
        let eve_a_pub = eve_to_alice.public_key();
        let eve_b_pub = eve_to_bob.public_key();

        // Alice thinks she's talking to Bob but gets Eve's key, and vice versa.
        let (_a_key, a_sas) = alice.into_session(&eve_a_pub).unwrap();
        let (_b_key, b_sas) = bob.into_session(&eve_b_pub).unwrap();
        // Eve completes both legs (not asserted) — the point is the SAS mismatch.
        let _ = eve_to_alice.into_session(&a_pub);
        let _ = eve_to_bob.into_session(&b_pub);

        assert_ne!(
            a_sas, b_sas,
            "a relayed handshake must show different SAS on each side"
        );
    }

    #[test]
    fn passphrase_fallback_agrees_on_both_ends() {
        let a = SessionKey::from_passphrase(b"correct horse battery staple", b"session-salt-42");
        let b = SessionKey::from_passphrase(b"correct horse battery staple", b"session-salt-42");
        assert_eq!(a.as_bytes(), b.as_bytes());

        let wrong = SessionKey::from_passphrase(b"wrong passphrase", b"session-salt-42");
        assert_ne!(a.as_bytes(), wrong.as_bytes());

        let diff_salt = SessionKey::from_passphrase(b"correct horse battery staple", b"other-salt");
        assert_ne!(
            a.as_bytes(),
            diff_salt.as_bytes(),
            "salt must affect the derived key"
        );
    }

    #[test]
    fn sas_digits_are_six_chars() {
        let h = Handshake::new(rng(30));
        let h2 = Handshake::new(rng(31));
        let p1 = h.public_key();
        let p2 = h2.public_key();
        let (_k, sas) = h.into_session(&p2).unwrap();
        let d = sas.digits();
        assert_eq!(d.len(), 6);
        assert!(d.chars().all(|c| c.is_ascii_digit()));
        let _ = p1;
    }
}
