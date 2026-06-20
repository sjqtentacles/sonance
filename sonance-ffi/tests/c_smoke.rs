//! Compiles and runs the C smoke harness (`ctest/smoke.c`) against the built
//! staticlib, proving the C ABI round-trips a payload encode -> decode from a
//! real C consumer. Skips gracefully (passes) if no C compiler is found, so it
//! never blocks CI on a missing toolchain — but runs the real check wherever
//! `cc`/`clang`/`gcc` is available.

use std::path::{Path, PathBuf};
use std::process::Command;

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

/// `.../target/<profile>/` — the test binary lives in `<profile>/deps/`.
fn target_dir() -> PathBuf {
    let exe = std::env::current_exe().expect("test exe path");
    // exe = target/<profile>/deps/<name>
    exe.parent() // deps
        .and_then(Path::parent) // <profile>
        .expect("target/<profile>")
        .to_path_buf()
}

fn staticlib_path() -> Option<PathBuf> {
    let dir = target_dir();
    for name in ["libsonance_ffi.a", "sonance_ffi.lib"] {
        let p = dir.join(name);
        if p.exists() {
            return Some(p);
        }
    }
    None
}

#[test]
fn c_abi_round_trips_from_a_c_harness() {
    let Some(cc) = find_cc() else {
        eprintln!("no C compiler found; skipping C smoke test");
        return;
    };

    // Ensure the staticlib is built (the `cdylib`/`staticlib` crate-type means a
    // normal build produces it). If it isn't present yet, build it — matching
    // *this* test's profile, so the lib lands in the same `target/<profile>/`
    // dir `target_dir()` looks in (otherwise a `--release` test run builds the
    // dev-profile lib into `target/debug/` and can't find it).
    let lib = match staticlib_path() {
        Some(p) => p,
        None => {
            let mut args = vec!["build", "-p", "sonance-ffi"];
            // `current_exe` is `target/<profile>/deps/<name>`; if `<profile>` is
            // `release`, build release too.
            let is_release = target_dir().file_name().is_some_and(|n| n == "release");
            if is_release {
                args.push("--release");
            }
            let status = Command::new(env!("CARGO"))
                .args(&args)
                .status()
                .expect("cargo build");
            assert!(status.success(), "building the FFI staticlib failed");
            staticlib_path().expect("staticlib should exist after build")
        }
    };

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
