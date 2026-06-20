//! Generate the C header `sonance.h` from the `extern "C"` surface at build
//! time, and also refresh the checked-in copy at the crate root so consumers
//! without a Rust toolchain still have an up-to-date header.

use std::env;
use std::path::PathBuf;

fn main() {
    let crate_dir = env::var("CARGO_MANIFEST_DIR").unwrap();

    let config = cbindgen::Config {
        language: cbindgen::Language::C,
        pragma_once: true,
        cpp_compat: true,
        documentation: true,
        ..Default::default()
    };

    let Ok(builder) = cbindgen::Builder::new()
        .with_crate(&crate_dir)
        .with_config(config)
        .generate()
        .map_err(|e| eprintln!("cbindgen: {e}"))
    else {
        // Don't fail the build if header generation hiccups; the lib still
        // compiles and the checked-in header remains valid.
        return;
    };

    // Build-output copy (handy for downstream build scripts).
    if let Ok(out_dir) = env::var("OUT_DIR") {
        builder.write_to_file(PathBuf::from(out_dir).join("sonance.h"));
    }
    // Checked-in copy at the crate root.
    builder.write_to_file(PathBuf::from(&crate_dir).join("sonance.h"));

    println!("cargo:rerun-if-changed=src/lib.rs");
}
