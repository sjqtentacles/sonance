//! E2: the two-way acoustic X25519 handshake through the simulated channel.
//!
//! Behind the `encryption` feature. Proves that two ends exchanging X25519
//! public keys over the (lossy, noisy) acoustic channel derive an identical
//! session key and the same 6-digit SAS, that the derived key then carries
//! traffic, and that a man-in-the-middle who substitutes keys is exposed by a
//! divergent SAS.
//!
//! Run with: `cargo test -p sonance --features encryption --test e2_handshake`

#![cfg(feature = "encryption")]

use rand::SeedableRng;
use rand_chacha::ChaCha20Rng;

use sonance::audio::{MockSink, MockSource};
use sonance::crypt::{open, rand_core::OsRng, seal, Handshake as DhHandshake};
use sonance::handshake::{run, Role};
use sonance::{Profile, Receiver, Sender};
use sonance_sim::Channel;

const SR: u32 = 48_000;
const PROFILE: Profile = Profile::Balanced;

/// Encode `frame_bytes` as one PHY frame, pass through an AWGN channel, and
/// return the PCM a listener would capture (with lead-in/out silence).
fn over_air(frame_bytes_pcm: &[f32], seed: u64) -> Vec<f32> {
    let chan = Channel::awgn(36.0, seed);
    let mut out = vec![0.0f32; 1500];
    out.extend_from_slice(&chan.process(frame_bytes_pcm));
    out.extend(std::iter::repeat_n(0.0f32, 1500));
    out
}

/// Render one side's handshake frame to PCM by running `run` against a sink that
/// captures it, with an empty source so it "times out" after announcing — we
/// only want the transmitted PCM. Returns the captured PCM.
///
/// Because both `Initiator` and `Responder` transmit their own frame, we can
/// capture each side's outgoing frame independently this way, then cross-feed
/// the captures to complete a real `run` on the other side.
fn capture_frame(role: Role, rng_seed: u64) -> Vec<f32> {
    let mut sink = MockSink::new(SR);
    // Empty source => the listen phase times out, but the frame is still sent.
    let mut src = MockSource::new(SR, Vec::new());
    let rng = ChaCha20Rng::seed_from_u64(rng_seed);
    let _ = run(PROFILE, &mut sink, &mut src, role, rng, 1);
    sink.samples().to_vec()
}

#[test]
fn both_ends_derive_same_key_and_sas_over_air() {
    // Capture each side's outgoing handshake frame (deterministic RNG seeds).
    let alice_pcm = capture_frame(Role::Initiator, 1001);
    let bob_pcm = capture_frame(Role::Responder, 2002);

    // Alice runs for real: she transmits, then listens and hears Bob's frame.
    let mut a_sink = MockSink::new(SR);
    let mut a_src = MockSource::new(SR, over_air(&bob_pcm, 0xB0B));
    let alice = run(
        PROFILE,
        &mut a_sink,
        &mut a_src,
        Role::Initiator,
        ChaCha20Rng::seed_from_u64(1001),
        64,
    )
    .expect("alice completes the handshake");

    // Bob runs for real: he listens (hears Alice), then transmits.
    let mut b_sink = MockSink::new(SR);
    let mut b_src = MockSource::new(SR, over_air(&alice_pcm, 0xA1CE));
    let bob = run(
        PROFILE,
        &mut b_sink,
        &mut b_src,
        Role::Responder,
        ChaCha20Rng::seed_from_u64(2002),
        64,
    )
    .expect("bob completes the handshake");

    assert_eq!(
        alice.key.as_bytes(),
        bob.key.as_bytes(),
        "both ends must derive an identical session key over the air"
    );
    assert_eq!(
        alice.sas.digits(),
        bob.sas.digits(),
        "both ends must display the same SAS"
    );

    // The derived key actually carries traffic end to end.
    let sealed = seal(&alice.key, b"handshake-derived traffic", b"", &mut OsRng);
    assert_eq!(
        open(&bob.key, &sealed, b"").as_deref(),
        Some(&b"handshake-derived traffic"[..])
    );
}

#[test]
fn derived_key_drives_the_one_shot_api() {
    // End-to-end: handshake over air -> use the key on Sender/Receiver.
    let alice_pcm = capture_frame(Role::Initiator, 3003);
    let bob_pcm = capture_frame(Role::Responder, 4004);

    let mut a_sink = MockSink::new(SR);
    let mut a_src = MockSource::new(SR, over_air(&bob_pcm, 0x1234));
    let alice = run(
        PROFILE,
        &mut a_sink,
        &mut a_src,
        Role::Initiator,
        ChaCha20Rng::seed_from_u64(3003),
        64,
    )
    .unwrap();

    let mut b_sink = MockSink::new(SR);
    let mut b_src = MockSource::new(SR, over_air(&alice_pcm, 0x5678));
    let bob = run(
        PROFILE,
        &mut b_sink,
        &mut b_src,
        Role::Responder,
        ChaCha20Rng::seed_from_u64(4004),
        64,
    )
    .unwrap();

    let msg = b"sent under a freshly negotiated acoustic key";
    let mut tx = Sender::new(PROFILE, MockSink::new(SR)).with_key(alice.key);
    tx.send(msg).unwrap();
    let pcm = tx.sink().samples().to_vec();
    let heard = Channel::awgn(36.0, 0x9999).process(&pcm);
    let mut rx = Receiver::new(PROFILE, MockSource::new(SR, heard)).with_key(bob.key);
    assert_eq!(rx.recv_blocking().unwrap().as_deref(), Some(&msg[..]));
}

#[test]
fn mitm_substitution_diverges_the_sas() {
    // Eve relays: Alice and Bob each complete a handshake, but with Eve's keys
    // instead of each other's. The keys "work" pairwise, but the SAS each side
    // computes differs, so the human SAS comparison catches the attack.
    let alice = DhHandshake::new(ChaCha20Rng::seed_from_u64(10));
    let bob = DhHandshake::new(ChaCha20Rng::seed_from_u64(11));
    let eve_a = DhHandshake::new(ChaCha20Rng::seed_from_u64(12));
    let eve_b = DhHandshake::new(ChaCha20Rng::seed_from_u64(13));

    let eve_a_pub = eve_a.public_key();
    let eve_b_pub = eve_b.public_key();

    let (_ak, a_sas) = alice.into_session(&eve_a_pub).unwrap();
    let (_bk, b_sas) = bob.into_session(&eve_b_pub).unwrap();

    assert_ne!(
        a_sas.digits(),
        b_sas.digits(),
        "a key-substituting MITM must produce divergent SAS on the two ends"
    );
}
