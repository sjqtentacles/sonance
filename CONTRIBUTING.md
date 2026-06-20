# Contributing to sonance

Thanks for your interest in `sonance`, a high-performance adaptive acoustic
modem (data over sound) written in Rust. This guide covers how to build, test,
and extend the project.

## Prerequisites

- Rust stable (MSRV 1.85; see `rust-version` in `Cargo.toml`).
- On Linux, the `cpal` audio backend needs ALSA headers:
  `sudo apt-get install -y libasound2-dev`.
- For the browser demo: [`wasm-pack`](https://rustwasm.github.io/wasm-pack/)
  and a recent Node (for the demo's `node:test` and lint tooling).

## Build and test

```bash
cargo test --workspace          # unit + integration + BER gates
cargo bench --workspace         # criterion micro/macro benches
cargo build -p sonance-dsp --no-default-features --target wasm32-unknown-unknown  # no_std core
```

Before opening a PR, make sure the same checks CI runs are green locally:

```bash
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
```

The browser demo has its own (zero-dependency) test + lint pass:

```bash
cd sonance-wasm/demo
npm test          # node:test regression coverage for the decode loop
npm run lint      # eslint + prettier check
```

## Design philosophy: sans-IO + a deterministic channel

The DSP is genuinely test-driven because the codec core is **sans-IO**: the
`Encoder`/`Decoder` types convert bytes to/from PCM with no audio devices,
threads, or clocks involved. Audio sits behind the `AudioSink`/`AudioSource`
traits in `sonance-audio`.

This lets ~90% of the test suite — including every BER/round-trip gate — run by
piping `Encoder` output through a **deterministic, seeded channel simulator**
(`sonance-sim`: AWGN, reverb IRs, distortion, clipping, CFO/SFO, motion) into a
`Decoder`, with no hardware. When you add a PHY/link/transport feature, add a
gate test that exercises it through the simulator at the relevant SNR/room.

The same seam powers the `sonance fieldtest` harness: `--simulate` runs the full
encode -> channel -> capture -> score -> report pipeline hardware-free (and its
scorer integrity contract is property-tested in CI), while the default
`sonance fieldtest` validates the same code on a real speaker -> air -> mic loop
(see [`docs/field-results.md`](docs/field-results.md)).

## Performance sweeps and benchmarks

The `xtask` crate drives the measurement suite (it writes JSON under `target/`):

```bash
cargo run -p xtask --release -- sweep            # goodput + PER vs SNR (rate ladder)
cargo run -p xtask --release -- sweep-room       # reverb + clock-drift reliability floor
cargo run -p xtask --release -- goodput          # delivered-goodput strategy comparison
cargo run -p xtask --release -- bench-vs-quiet   # head-to-head vs Quiet's documented behavior
```

Run `cargo run -p xtask --release` with no argument to list every subcommand.

## Repository layout

- Workspace crates (PHY -> link -> transport -> API -> bindings) are listed in
  the root `README.md` crate table.
- `sonance-wasm/` (browser bindings + demo), `fuzz/` (cargo-fuzz targets), and
  `spikes/` (frozen de-risk prototypes) are intentionally excluded from the
  default workspace build.

## Fuzzing

```bash
cargo +nightly fuzz run frame_decode
cargo +nightly fuzz run decoder_push
```

## Pull requests

- Keep commits focused and green (fmt, clippy `-D warnings`, tests).
- Add or update tests for behavior changes; prefer a channel-sim gate test for
  anything touching the PHY/link/transport.
- Update `CHANGELOG.md` under `Unreleased` for user-visible changes.
