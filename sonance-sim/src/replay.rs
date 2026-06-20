//! Real-capture replay corpus.
//!
//! OS voice-processing chains (AEC/NS/AGC) cannot be faithfully simulated, so
//! the plan calls for replaying a corpus of *real* recorded captures — our
//! waveform pushed through real phone/laptop chains — as integration fixtures.
//!
//! This module defines the on-disk format and a loader. The corpus itself is
//! populated by the `xtask record-corpus` tool and by Spike-0-style captures.
//! Until captures are recorded, `load_corpus` returns an empty set so CI stays
//! green; integration tests that require the corpus are skipped when empty.

use std::path::{Path, PathBuf};

/// One recorded capture: the bytes we transmitted, plus the WAV we recorded
/// back, plus metadata about the device/conditions.
#[derive(Clone, Debug)]
pub struct Capture {
    /// Human-readable name (derived from the WAV file stem).
    pub label: String,
    /// Path to the recorded WAV on disk.
    pub wav_path: PathBuf,
    /// The ground-truth payload bytes that were transmitted, if known.
    pub expected_payload: Option<Vec<u8>>,
    /// Sample rate of the recording in Hz.
    pub sample_rate: f32,
}

/// Load all captures under `dir`. Returns empty if the directory is missing or
/// has no entries (so CI without a corpus still passes).
pub fn load_corpus(dir: impl AsRef<Path>) -> Vec<Capture> {
    let dir = dir.as_ref();
    let mut out = Vec::new();
    let Ok(entries) = std::fs::read_dir(dir) else {
        return out;
    };
    for entry in entries.flatten() {
        let path = entry.path();
        if path.extension().and_then(|e| e.to_str()) == Some("wav") {
            out.push(Capture {
                label: path
                    .file_stem()
                    .and_then(|s| s.to_str())
                    .unwrap_or("capture")
                    .to_string(),
                wav_path: path,
                expected_payload: None,
                sample_rate: 48_000.0,
            });
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn missing_corpus_dir_is_empty_not_error() {
        let c = load_corpus("/nonexistent/path/to/corpus");
        assert!(c.is_empty());
    }
}
