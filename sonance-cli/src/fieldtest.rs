//! Hardware-free core of the `fieldtest` harness.
//!
//! Everything here is pure (no audio devices, no timing), so it can be unit-
//! and property-tested without a sound card. The hardware-coupled driver
//! (`cmd_fieldtest`, `play_and_record`, device setup, table printing) lives in
//! the binary's `main.rs`; this module is the single source of truth for the
//! encode / channel / capture / score / report pipeline that both the binary
//! and the tests exercise.

use sonance::audio::MockSink;
use sonance::{Decoder, Event, Profile, Sender};
use sonance_sim::Channel;

/// The codec sample rate (Hz). Mirrors the binary's `FS`.
pub const FS: u32 = 48_000;

/// Silence padding (samples) placed before and after the signal in
/// [`simulated_capture`]. The leading window doubles as the noise-floor
/// reference for [`estimate_snr_db`] and gives the matched filter context,
/// matching the framing used by the codec's `m2_proptest` round-trip.
pub const SIM_PAD_SAMPLES: usize = 1500;

/// Deterministic, position-keyed payload of `len` bytes. Mirrors the in-tree
/// idiom used by the `xtask` sweeps (`measure_rung_payload`), so the bytes are
/// known at decode time for exact scoring and reproducible across runs.
pub fn seeded_payload(len: usize) -> Vec<u8> {
    (0..len)
        .map(|i| (i as u8).wrapping_mul(31).wrapping_add(7))
        .collect()
}

/// How a single captured trial decoded, separating the three real-world
/// outcomes the integrity contract cares about.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrialOutcome {
    /// A frame decoded and the bytes matched the known payload.
    Success,
    /// A frame was detected but failed CRC/LDPC (clean failure — never silent),
    /// or decoded to the wrong bytes (which the CRC should make impossible, but
    /// we still classify defensively rather than call it a success).
    SyncedButFailed,
    /// No frame was even detected in the capture (the chirp matched filter never
    /// fired) — a sync failure, distinct from a FEC failure.
    NoSync,
}

/// Encode a payload to PCM via a `MockSink` (no hardware), so the field test and
/// the unit tests share one deterministic encode path.
pub fn encode_payload(profile: Profile, payload: &[u8]) -> Vec<f32> {
    let mut tx = Sender::new(profile, MockSink::new(FS));
    // `send` to an in-memory sink can't fail; unwrap-free via expect on the
    // infallible MockSink write path.
    tx.send(payload).expect("MockSink write is infallible");
    tx.into_sink().take()
}

/// Encode `payload`, run it through `channel`, and return the captured PCM.
/// This is the hardware-free analogue of the binary's `play_and_record`: it
/// produces a capture buffer with the same lead/tail framing a real loopback
/// would, so the scorer and SNR estimator see realistic input in CI. Used by
/// both the property tests and the `--simulate` CLI mode.
///
/// The leading [`SIM_PAD_SAMPLES`] of silence is the noise-floor reference for
/// [`estimate_snr_db`] (so pass `SIM_PAD_SAMPLES` as `silence_samples`).
pub fn simulated_capture(profile: Profile, payload: &[u8], channel: &Channel) -> Vec<f32> {
    let pcm = encode_payload(profile, payload);
    let mut feed = vec![0.0f32; SIM_PAD_SAMPLES];
    feed.extend_from_slice(&pcm);
    feed.extend(std::iter::repeat_n(0.0, SIM_PAD_SAMPLES));
    channel.process(&feed)
}

/// Decode a captured PCM buffer against the known `expected` payload and
/// classify the outcome. Pushes the whole buffer into a fresh `Decoder`,
/// flushes, and drains events: a matching `Decoded` is a success, any other
/// event means we synced but failed, and no event at all means no sync.
pub fn score_capture(profile: Profile, capture: &[f32], expected: &[u8]) -> TrialOutcome {
    let mut dec = Decoder::new(profile);
    dec.push(capture);
    dec.flush();
    let mut synced = false;
    while let Some(ev) = dec.next_event() {
        synced = true;
        if let Event::Decoded(msg) = ev {
            if msg == expected {
                return TrialOutcome::Success;
            }
        }
    }
    if synced {
        TrialOutcome::SyncedButFailed
    } else {
        TrialOutcome::NoSync
    }
}

/// Root-mean-square of a slice (0.0 for an empty slice).
pub fn rms(x: &[f32]) -> f32 {
    if x.is_empty() {
        return 0.0;
    }
    (x.iter().map(|v| v * v).sum::<f32>() / x.len() as f32).sqrt()
}

/// Estimate an *observed* SNR (dB) from a capture by comparing the RMS during a
/// leading silence window to the RMS over the rest of the capture. This is a
/// crude signal+noise-to-noise ratio (the mic never hears pure signal), not a
/// true Es/N0, so it is reported as an estimate only and is not directly
/// comparable to the simulator's dialed `snr_db`. Returns `None` when the
/// silence window is too short or the noise floor is effectively zero.
pub fn estimate_snr_db(capture: &[f32], silence_samples: usize) -> Option<f32> {
    if capture.len() <= silence_samples || silence_samples == 0 {
        return None;
    }
    let noise = rms(&capture[..silence_samples]);
    let signal = rms(&capture[silence_samples..]);
    if noise <= f32::EPSILON || signal <= noise {
        return None;
    }
    Some(20.0 * (signal / noise).log10())
}

/// Aggregated result for one payload size across all trials.
#[derive(Debug, Clone)]
pub struct SizeResult {
    pub size: usize,
    pub trials: u32,
    /// Trials that decoded byte-exact.
    pub decoded: u32,
    /// Trials where the chirp synced (decoded successfully *or* failed cleanly).
    pub synced: u32,
    /// Mean delivered goodput (bits/sec) over the trials, including failures
    /// (failed trials contribute 0), using the per-frame time-on-air.
    pub goodput_bps: f32,
    /// Mean of the per-trial estimated SNRs that could be measured.
    pub est_snr_db: Option<f32>,
}

impl SizeResult {
    pub fn per(&self) -> f32 {
        if self.trials == 0 {
            return 1.0;
        }
        1.0 - (self.decoded as f32 / self.trials as f32)
    }

    pub fn sync_rate(&self) -> f32 {
        if self.trials == 0 {
            return 0.0;
        }
        self.synced as f32 / self.trials as f32
    }
}

/// Build the JSON report by hand (no serde — matches the `xtask` `build_json`
/// convention so the output drops into the same results tooling).
pub fn build_fieldtest_json(profile: Profile, results: &[SizeResult]) -> String {
    let mut s = String::from("{\n");
    s.push_str(&format!("  \"profile\": \"{}\",\n", profile.name()));
    s.push_str("  \"points\": [\n");
    for (i, r) in results.iter().enumerate() {
        let snr = match r.est_snr_db {
            Some(v) => format!("{v:.1}"),
            None => "null".to_string(),
        };
        s.push_str(&format!(
            "    {{ \"size_bytes\": {}, \"trials\": {}, \"decoded\": {}, \"per\": {:.4}, \
             \"sync_rate\": {:.4}, \"goodput_bps\": {:.1}, \"est_snr_db\": {} }}{}\n",
            r.size,
            r.trials,
            r.decoded,
            r.per(),
            r.sync_rate(),
            r.goodput_bps,
            snr,
            if i + 1 < results.len() { "," } else { "" }
        ));
    }
    s.push_str("  ]\n}\n");
    s
}

/// Parse a comma-separated list of payload sizes (e.g. `64,256,1024`).
pub fn parse_sizes(spec: &str) -> Result<Vec<usize>, String> {
    spec.split(',')
        .map(|s| {
            s.trim()
                .parse::<usize>()
                .map_err(|_| format!("invalid size '{s}' in --sizes"))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn seeded_payload_is_deterministic_and_sized() {
        assert_eq!(seeded_payload(0), Vec::<u8>::new());
        let a = seeded_payload(100);
        let b = seeded_payload(100);
        assert_eq!(a, b, "seeded payload must be deterministic");
        assert_eq!(a.len(), 100);
        // Matches the xtask idiom: byte i = i*31 + 7 (wrapping).
        assert_eq!(a[0], 7);
        assert_eq!(a[1], 38);
    }

    #[test]
    fn parse_sizes_parses_and_rejects() {
        assert_eq!(parse_sizes("64,256,1024").unwrap(), vec![64, 256, 1024]);
        assert_eq!(parse_sizes(" 32 , 48 ").unwrap(), vec![32, 48]);
        assert!(parse_sizes("64,nope").is_err());
    }

    #[test]
    fn rms_basics() {
        assert_eq!(rms(&[]), 0.0);
        assert!((rms(&[1.0, -1.0, 1.0, -1.0]) - 1.0).abs() < 1e-6);
    }

    #[test]
    fn estimate_snr_handles_edges() {
        // Too-short / zero silence window => None.
        assert_eq!(estimate_snr_db(&[0.1; 10], 0), None);
        assert_eq!(estimate_snr_db(&[0.1; 4], 8), None);
        // Silent noise floor => None (avoids div-by-zero / +inf dB).
        let mut cap = vec![0.0f32; 100];
        for v in cap.iter_mut().skip(50) {
            *v = 0.5;
        }
        assert_eq!(estimate_snr_db(&cap, 50), None);
        // Real noise floor + louder signal => positive dB.
        let mut cap = vec![0.01f32; 100];
        for v in cap.iter_mut().skip(50) {
            *v = 0.1;
        }
        let snr = estimate_snr_db(&cap, 50).expect("measurable SNR");
        assert!(snr > 15.0 && snr < 25.0, "expected ~20 dB, got {snr}");
    }

    /// The headline hardware-free check: a real encode through the mock loopback
    /// (no channel impairment) must decode byte-exact and score Success — the
    /// same self-test pattern `cmd_probe` uses, but exercising the scorer.
    #[test]
    fn score_capture_clean_loopback_is_success() {
        let profile = Profile::Balanced;
        let payload = seeded_payload(64);
        let pcm = encode_payload(profile, &payload);
        // Pad with lead-in/out silence like real air so the matched filter has
        // context (mirrors the BER-gate harness).
        let mut cap = vec![0.0f32; 2000];
        cap.extend_from_slice(&pcm);
        cap.extend(std::iter::repeat_n(0.0, 2000));
        assert_eq!(
            score_capture(profile, &cap, &payload),
            TrialOutcome::Success
        );
    }

    /// Integrity contract: pure noise / silence must never score Success and
    /// (with no chirp present) must classify as NoSync, not a false decode.
    #[test]
    fn score_capture_noise_does_not_falsely_succeed() {
        let profile = Profile::Balanced;
        let payload = seeded_payload(64);
        let silence = vec![0.0f32; 8000];
        assert_eq!(
            score_capture(profile, &silence, &payload),
            TrialOutcome::NoSync
        );
    }

    #[test]
    fn json_builder_shape() {
        let results = vec![
            SizeResult {
                size: 64,
                trials: 10,
                decoded: 9,
                synced: 10,
                goodput_bps: 1234.5,
                est_snr_db: Some(18.2),
            },
            SizeResult {
                size: 256,
                trials: 10,
                decoded: 0,
                synced: 3,
                goodput_bps: 0.0,
                est_snr_db: None,
            },
        ];
        let json = build_fieldtest_json(Profile::Balanced, &results);
        assert!(json.contains("\"profile\": \"balanced\""));
        assert!(json.contains("\"size_bytes\": 64"));
        assert!(json.contains("\"per\": 0.1000"));
        assert!(json.contains("\"est_snr_db\": 18.2"));
        assert!(json.contains("\"est_snr_db\": null"));
        // Valid-ish JSON: balanced braces and a points array.
        assert!(json.trim_start().starts_with('{'));
        assert!(json.trim_end().ends_with('}'));
        assert_eq!(
            json.matches('{').count(),
            json.matches('}').count(),
            "unbalanced braces in JSON"
        );
    }

    #[test]
    fn size_result_metrics() {
        let r = SizeResult {
            size: 64,
            trials: 10,
            decoded: 7,
            synced: 9,
            goodput_bps: 0.0,
            est_snr_db: None,
        };
        assert!((r.per() - 0.3).abs() < 1e-6);
        assert!((r.sync_rate() - 0.9).abs() < 1e-6);
    }

    /// Boundary: a zero-trial result reports total loss / no sync rather than
    /// dividing by zero (the early-return branches in `per`/`sync_rate`).
    #[test]
    fn size_result_zero_trials_is_total_loss() {
        let r = SizeResult {
            size: 64,
            trials: 0,
            decoded: 0,
            synced: 0,
            goodput_bps: 0.0,
            est_snr_db: None,
        };
        assert_eq!(r.per(), 1.0);
        assert_eq!(r.sync_rate(), 0.0);
    }
}
