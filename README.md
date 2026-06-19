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

Robust over-the-air, device-to-device, **in real rooms**. Reliability and sync robustness beat the peak kbps number. Realistic delivered goodput is **~1-5 kbps robust** and **up to ~10-20 kbps in a quiet room at close range** — already **50-300x ggwave**. The big numbers (30-64 kbps) are cable-only; near-ultrasonic is low-rate/short-range by hardware physics.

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
| `sonance-cli` | `send`/`recv`/`probe`/`spectrogram` demo binary |
| `sonance-sim` | deterministic channel simulator (AWGN, reverb IRs, distortion, clipping) |
| `xtask` | BER/SNR sweeps, report + header generation |

## Status

Built test-first, milestone by milestone:

- **Spike 0** ✅ — de-risked: chirp sync detects + times a frame at 0-sample error down to -5 dB SNR over a reverb IR in sim, and a real round-trip over laptop speakers/mic (matched-filter peak 0.86).
- **M0** ✅ — workspace skeleton, deterministic channel simulator (unit-tested: known SNR in → measured SNR out), criterion baselines, CI.
- **M1** — Balanced OFDM PHY (sans-IO `Encoder`/`Decoder`), chirp + Schmidl-Cox sync, CRC framing.
- **M2** — pilot CFO/SFO tracking, equalizer, interleaver + soft LDPC, AGC/AFE, `cpal` I/O, CLI.
- **M3** — RaptorQ transport + streaming, near-ultrasonic profile, WASM browser demo.
- **M4** — `Auto` adaptive bit-loading, CSS Robust + Cable profiles, C ABI, `no_std`, bindings, docs.

## Building

```bash
cargo test --workspace          # unit + integration + BER gates
cargo bench --workspace         # criterion micro/macro benches
cargo build -p sonance-dsp --no-default-features --target wasm32-unknown-unknown  # no_std core
```

## Security

Sound is a broadcast medium — anyone in earshot can decode. Payloads are opaque bytes; an optional AEAD wrapper (ChaCha20-Poly1305) is provided. **Transmission is not confidential by default.**

## License

MIT OR Apache-2.0.
