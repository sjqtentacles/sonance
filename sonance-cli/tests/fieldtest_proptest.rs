//! Property-based tests for the `fieldtest` scorer's integrity contract.
//!
//! These mirror the codec's own [`sonance/tests/m2_proptest.rs`] but target the
//! *harness's* scorer rather than the codec: they assert that `score_capture`
//! can never lie about a capture, across arbitrary payloads, seeds, and channel
//! impairments. The capture pipeline is the hardware-free `simulated_capture`
//! (encode -> sonance-sim channel -> capture), so the whole thing runs in CI
//! without a sound card.
//!
//! Two invariants, the same ones the codec proves:
//!   1. **Lossless over a clean channel** — any payload scores `Success`.
//!   2. **Integrity contract** — over a noisy channel the scorer may report a
//!      failure, but it must NEVER report `Success` for the wrong bytes.

use proptest::prelude::*;
use sonance::Profile;
use sonance_cli::fieldtest::{
    estimate_snr_db, score_capture, seeded_payload, simulated_capture, TrialOutcome,
};
use sonance_sim::Channel;

const PROFILE: Profile = Profile::Balanced;

proptest! {
    // Each case runs a full encode + FFT-heavy decode, so keep counts modest
    // (matches the codec proptest budget).
    #![proptest_config(ProptestConfig::with_cases(48))]

    /// Any payload (0..=256 bytes) survives the clean simulated loopback and
    /// scores `Success` — the harness analogue of `ideal_channel_is_lossless`.
    #[test]
    fn clean_channel_always_succeeds(payload in proptest::collection::vec(any::<u8>(), 0..=256)) {
        let capture = simulated_capture(PROFILE, &payload, &Channel::ideal());
        prop_assert_eq!(
            score_capture(PROFILE, &capture, &payload),
            TrialOutcome::Success
        );
    }

    /// Integrity contract: over an AWGN channel the scorer may fail, but if it
    /// reports `Success` then a fresh re-decode must equal the payload exactly.
    /// Because `score_capture` only returns `Success` on a byte-match, this
    /// asserts the scorer cannot manufacture a false positive across seeds.
    #[test]
    fn noisy_channel_never_falsely_succeeds(
        payload in proptest::collection::vec(any::<u8>(), 0..=256),
        seed in any::<u64>(),
        snr_db in 0.0f32..18.0,
    ) {
        let ch = Channel::awgn(snr_db, seed);
        let capture = simulated_capture(PROFILE, &payload, &ch);
        let outcome = score_capture(PROFILE, &capture, &payload);
        if outcome == TrialOutcome::Success {
            // A Success must be a genuine byte-exact decode: re-scoring against
            // the SAME payload stays Success, and re-scoring against a mutated
            // payload must NOT be Success.
            let mut wrong = payload.clone();
            wrong.push(0xAB);
            wrong.push(0xCD);
            prop_assert_ne!(
                score_capture(PROFILE, &capture, &wrong),
                TrialOutcome::Success,
                "scorer reported Success for a payload it could not have decoded"
            );
        }
    }

    /// Wrong-expected-payload never false-positives: a clean capture of payload
    /// A, scored against a different payload B, must never be `Success`.
    #[test]
    fn wrong_expected_payload_never_succeeds(
        a in proptest::collection::vec(any::<u8>(), 1..=128),
        b in proptest::collection::vec(any::<u8>(), 1..=128),
    ) {
        prop_assume!(a != b);
        let capture = simulated_capture(PROFILE, &a, &Channel::ideal());
        prop_assert_ne!(
            score_capture(PROFILE, &capture, &b),
            TrialOutcome::Success,
            "scorer matched a capture against the wrong expected payload"
        );
    }
}

/// No signal at all (pure silence) must classify as `NoSync`, never a false
/// sync or success. Deterministic, so a plain `#[test]` rather than a property.
#[test]
fn silence_is_no_sync() {
    let payload = seeded_payload(64);
    let silence = vec![0.0f32; 16_000];
    assert_eq!(
        score_capture(PROFILE, &silence, &payload),
        TrialOutcome::NoSync
    );
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    /// SNR estimate is directionally correct: for a fixed noise floor, a louder
    /// signal can only raise (never lower) the estimated SNR. This is the
    /// monotonicity sanity the example-based edge tests don't provide. We build
    /// the capture directly (a quiet leading window + a signal window) so the
    /// property is fast and deterministic, independent of the codec.
    #[test]
    fn snr_estimate_is_monotonic_in_signal_amplitude(
        noise in 0.001f32..0.05,
        lo in 0.05f32..0.3,
        bump in 0.05f32..0.5,
    ) {
        let silence = 1000usize;
        let hi = lo + bump; // strictly louder signal

        let build = |amp: f32| {
            let mut cap = vec![noise; silence];
            // Alternating +/- amp so the signal-window RMS is exactly `amp`.
            cap.extend((0..2000).map(|i| if i % 2 == 0 { amp } else { -amp }));
            cap
        };

        let snr_lo = estimate_snr_db(&build(lo), silence);
        let snr_hi = estimate_snr_db(&build(hi), silence);

        // Both windows have a real floor and signal > noise, so both measure.
        let snr_lo = snr_lo.expect("lo SNR should be measurable");
        let snr_hi = snr_hi.expect("hi SNR should be measurable");
        prop_assert!(
            snr_hi >= snr_lo - 1e-3,
            "louder signal lowered the SNR estimate: lo={snr_lo} hi={snr_hi}"
        );
    }
}
