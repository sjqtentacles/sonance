//! Compiles and runs the C smoke harness (`ctest/smoke.c`) against the built
//! staticlib, proving the C ABI round-trips a payload encode -> decode from a
//! real C consumer. Skips gracefully (passes) if no C compiler is found, so it
//! never blocks CI on a missing toolchain — but runs the real check wherever
//! `cc`/`clang`/`gcc` is available.

use std::path::PathBuf;
use std::process::{Command, Stdio};

fn find_cc() -> Option<String> {
    if let Ok(cc) = std::env::var("CC") {
        if which(&cc) {
            return Some(cc);
        }
    }
    for cand in ["cc", "clang", "gcc"] {
        if which(cand) {
            return Some(cand.to_string());
        }
    }
    None
}

fn which(prog: &str) -> bool {
    Command::new(prog)
        .arg("--version")
        .output()
        .map(|o| o.status.success())
        .unwrap_or(false)
}

/// Builds the staticlib and returns the path Cargo reports for it. Asking Cargo
/// avoids assuming where it puts its output: the test binary and the library
/// are not always under the same directory.
fn build_staticlib() -> PathBuf {
    let mut cmd = Command::new(env!("CARGO"));
    cmd.args([
        "build",
        "-p",
        "sonance-ffi",
        "--message-format=json-render-diagnostics",
    ]);
    // Match this test's profile so an existing build is reused.
    if !cfg!(debug_assertions) {
        cmd.arg("--release");
    }
    let out = cmd
        .stderr(Stdio::inherit())
        .output()
        .expect("run cargo build");
    assert!(
        out.status.success(),
        "building the FFI staticlib failed ({:?})",
        out.status.code()
    );
    let messages = String::from_utf8_lossy(&out.stdout);
    find_staticlib(&messages).expect("cargo should report the staticlib it built")
}

/// Finds the staticlib among the quoted strings of Cargo's JSON messages.
fn find_staticlib(messages: &str) -> Option<PathBuf> {
    messages
        .split('"')
        .filter(|s| s.ends_with("libsonance_ffi.a") || s.ends_with("sonance_ffi.lib"))
        .map(|s| PathBuf::from(s.replace("\\\\", "\\"))) // undo JSON escaping
        .find(|p| p.is_file())
}

#[test]
fn c_abi_round_trips_from_a_c_harness() {
    let Some(cc) = find_cc() else {
        eprintln!("no C compiler found; skipping C smoke test");
        return;
    };

    let lib = build_staticlib();

    let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let header_dir = &manifest; // sonance.h lives at the crate root
    let src = manifest.join("ctest").join("smoke.c");
    let out = std::env::temp_dir().join("sonance_c_smoke");

    let mut cmd = Command::new(&cc);
    cmd.arg(&src)
        .arg("-I")
        .arg(header_dir)
        .arg(&lib)
        .arg("-o")
        .arg(&out);
    // System libraries the Rust staticlib depends on (BLAKE3/raptorq pull in the
    // usual suspects on each platform).
    if cfg!(target_os = "macos") {
        // The staticlib transitively pulls in sonance-audio's CoreAudio backend
        // (cpal), so the C harness must link the audio frameworks too — not just
        // the BLAKE3/raptorq suspects (Security/CoreFoundation).
        cmd.args([
            "-framework",
            "Security",
            "-framework",
            "CoreFoundation",
            "-framework",
            "CoreAudio",
            "-framework",
            "AudioUnit",
            "-framework",
            "AudioToolbox",
        ]);
    } else {
        cmd.args(["-lm", "-lpthread", "-ldl"]);
    }

    let compile = cmd.output().expect("invoke C compiler");
    assert!(
        compile.status.success(),
        "C harness failed to compile/link:\nstdout: {}\nstderr: {}",
        String::from_utf8_lossy(&compile.stdout),
        String::from_utf8_lossy(&compile.stderr),
    );

    let run = Command::new(&out).output().expect("run C harness");
    assert!(
        run.status.success(),
        "C smoke harness failed (exit {:?}):\nstdout: {}\nstderr: {}",
        run.status.code(),
        String::from_utf8_lossy(&run.stdout),
        String::from_utf8_lossy(&run.stderr),
    );
    eprintln!("{}", String::from_utf8_lossy(&run.stdout));
}
