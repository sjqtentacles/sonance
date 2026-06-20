//! End-to-end smoke test for the `sonance` CLI binary: render a message to a
//! WAV with `send --wav`, decode it back with `recv --wav`, and assert the
//! bytes round-trip. No audio hardware involved — the WAV file is the channel.
//!
//! Cargo sets `CARGO_BIN_EXE_<name>` to the built binary path for integration
//! tests, so this exercises the real argument parsing + Sender/Receiver glue,
//! not just the library.

use std::path::PathBuf;
use std::process::Command;

fn bin() -> &'static str {
    env!("CARGO_BIN_EXE_sonance")
}

/// A unique temp WAV path for this test process (cleaned up at the end).
fn tmp_wav() -> PathBuf {
    let mut p = std::env::temp_dir();
    p.push(format!("sonance-cli-smoke-{}.wav", std::process::id()));
    p
}

#[test]
fn send_to_wav_then_recv_round_trips() {
    let wav = tmp_wav();
    let _ = std::fs::remove_file(&wav);
    let message = "sonance cli smoke test 123";

    let send = Command::new(bin())
        .args(["send", "--wav"])
        .arg(&wav)
        .arg(message)
        .output()
        .expect("run `sonance send`");
    assert!(
        send.status.success(),
        "send failed: {}",
        String::from_utf8_lossy(&send.stderr)
    );
    assert!(wav.exists(), "send did not produce the WAV file");

    let recv = Command::new(bin())
        .args(["recv", "--wav"])
        .arg(&wav)
        .output()
        .expect("run `sonance recv`");
    assert!(
        recv.status.success(),
        "recv failed: {}",
        String::from_utf8_lossy(&recv.stderr)
    );

    // recv writes the decoded bytes to stdout (the stderr is just a preview).
    let decoded = String::from_utf8_lossy(&recv.stdout);
    assert_eq!(
        decoded, message,
        "decoded payload did not match what was sent"
    );

    let _ = std::fs::remove_file(&wav);
}

#[test]
fn unknown_command_exits_nonzero() {
    // The CLI contract: an unrecognized command prints usage and fails, rather
    // than hanging or panicking.
    let out = Command::new(bin())
        .arg("frobnicate")
        .output()
        .expect("run `sonance` with a bad command");
    assert!(
        !out.status.success(),
        "unknown command should exit non-zero"
    );
}
