# sonance

**A way-better ggwave: a high-performance, adaptive acoustic modem (data over sound) in Rust.**

`sonance` sends data through the air (or a cable) as sound. Where [ggwave](https://github.com/ggerganov/ggwave) is a multi-FSK toy (~64-128 bps, ~183-byte cap, fixed Reed-Solomon), `sonance` implements the DSP that research uses and ggwave skips:

- **Adaptive OFDM** with per-subcarrier bit-loading (BPSK..1024-QAM, water-filled from measured SNR).
- **Coherent channel estimation + per-subcarrier equalization** — the technique that lifts the rate over real rooms.
- **Soft-decision LDPC** (via `labrador-ldpc`) with frequency/time interleaving for burst-noise resilience.
- **Fountain-coded transport** (RaptorQ, RFC 6330) for reliable streaming over a lossy link.
- **Chirp matched-filter synchronization** + Schmidl-Cox CFO + pilot-based CFO/SFO tracking.
- One embeddable codebase: native (`cpal`), **WASM** (Web Audio), and a `no_std` core for MCUs + a C ABI.

## North star

Robust over-the-air, device-to-device, **in real rooms**. Reliability and sync robustness beat the peak kbps number. Measured delivered goodput is **~2-4 kbps robust** and **up to ~16 kbps on a clean/close-range link** with the `Auto` rate-ladder (see [Performance](#performance)) — already **50-300x ggwave**. The big numbers (30-64 kbps) are cable-only; near-ultrasonic is low-rate/short-range by hardware physics.

## Architecture

A **sans-IO codec core** (`Encoder`/`Decoder`: bytes ⇄ PCM, deterministic, no audio/threads/clock) with audio behind `AudioSink`/`AudioSource` traits. This is what makes the DSP genuinely test-driven: ~90% of tests and all BER gates run by piping `Encoder` output through a deterministic, seeded channel simulator (`sonance-sim`) into `Decoder` — no hardware required.

### Crates

| Crate | Role |
|-------|------|
| `sonance-dsp` | `no_std` PHY: modulators, FFT front-end, sync, equalizer |
| `sonance-link` | framing, CRC, LDPC FEC, interleaving, rate control |
| `sonance-transport` | RaptorQ fountain coding, chunking, BLAKE3 integrity |
| `sonance-audio` | `cpal`/Web Audio I/O, resampling, lock-free ring buffer, raw-capture contract |
| `sonance` | top-level ergonomic API |
| `sonance-ffi` | C ABI (`cbindgen` + `sonance.h`) |
| `sonance-wasm` | `wasm-bindgen` bindings + browser demo |
| `sonance-cli` | `send`/`recv`/`probe` demo binary |
| `sonance-sim` | deterministic channel simulator (AWGN, reverb IRs, distortion, clipping) |
| `sonance-testutil` | shared test fixtures + helpers used across the BER/round-trip suites |
| `xtask` | BER/SNR sweeps, goodput benchmarks, report + header generation |

## Status

Built test-first, milestone by milestone — **all milestones are implemented**:

- **Spike 0 / M0** — de-risked sync (chirp detects + times a frame at 0-sample error down to -5 dB SNR over a reverb IR, and a real laptop speaker/mic round-trip at matched-filter peak 0.86), workspace skeleton, deterministic channel simulator, criterion baselines, CI.
- **M1** — Balanced OFDM PHY (sans-IO `Encoder`/`Decoder`), chirp + Schmidl-Cox sync, CRC framing.
- **M2** — pilot CFO/SFO tracking, equalizer, interleaver + soft LDPC, AGC/AFE, `cpal` I/O, CLI.
- **M3** — RaptorQ transport + streaming, near-ultrasonic profile, WASM browser demo.
- **M4** — `Auto` adaptive bit-loading, CSS Robust + Cable profiles, C ABI, `no_std`, bindings, docs.

On top of the milestones, a **speed + cleanup pass** added superframe batching (many transport packets behind one preamble), a `Fast` PHY profile (shorter CP + chirp), and a wired end-to-end `Auto` rate-ladder path.

## Performance

Delivered goodput (info bits/sec, including inter-frame gaps) measured by `cargo run -p xtask --release -- goodput` on a clean link (AWGN 32 dB, 180-byte MTU). "b/s" is real payload throughput, not channel symbol rate.

| Payload | Balanced (1 pkt/frame) | Balanced superframe x8 | Fast superframe x8 | Auto superframe x8 |
|--------:|-----------------------:|-----------------------:|-------------------:|-------------------:|
| 256 B   | 1,879 b/s | 2,108 | 2,365 | **7,358** |
| 1 KB    | 2,505 b/s | 3,638 | 4,059 | **15,031** |
| 4 KB    | 2,505 b/s | 3,518 | 3,921 | **15,493** |
| 16 KB   | 2,559 b/s | 3,600 | 4,013 | **15,792** |

Two levers do the work:

- **Superframe batching** packs N transport packets behind a single ~93 ms preamble (40 ms chirp + Schmidl-Cox training symbol) instead of paying it per packet — a 16 KB transfer drops from 94 preambles to 12.
- **The `Auto` rate-ladder** measures channel SNR and climbs from the conservative QPSK r1/2 default up toward 1024-QAM r4/5 (8 bits/symbol) when the link allows, the ~4x multiplier on top of superframe.

These are clean-link numbers. Real over-the-air between two laptops lands lower and SNR-dependent — `Auto` backs off automatically — and the reverb + 25 ppm clock-drift reliability floor is validated separately by `xtask sweep-room`.

## Building

```bash
cargo test --workspace          # unit + integration + BER gates
cargo bench --workspace         # criterion micro/macro benches
cargo build -p sonance-dsp --no-default-features --target wasm32-unknown-unknown  # no_std core
```

## Demo

A browser send/receive demo (Web Audio) lives in [sonance-wasm/demo](sonance-wasm/demo). Build the wasm bindings, then serve the directory:

```bash
cd sonance-wasm
wasm-pack build --target web --out-dir demo/pkg
python3 -m http.server 8092
# open http://localhost:8092/demo/
```

Pick a profile, type or drop in a file, and play it out the speakers; a second tab (or device) listening on the mic decodes it back byte-exact. The `Auto` profile measures the link and picks the fastest rung it can decode.

## Security

Sound is a broadcast medium — anyone in earshot can decode. Payloads are opaque bytes and are **not encrypted**: `sonance` is a modem, not a secure channel. If you need confidentiality, encrypt the bytes before handing them to the encoder (e.g. an AEAD such as ChaCha20-Poly1305). **Transmission is not confidential by default.**

## License

MIT. See [LICENSE](LICENSE).
