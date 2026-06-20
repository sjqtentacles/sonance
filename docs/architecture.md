# Architecture

This is a deeper companion to the **Architecture** section of the top-level
[`README.md`](../README.md). It explains *why* the codebase is shaped the way it
is — the design decisions that make a data-over-sound modem exhaustively
testable and embeddable everywhere.

## The sans-IO core

The heart of `sonance` is a **sans-IO codec**: the `Encoder` and `Decoder` in
the `sonance` crate convert bytes to/from PCM samples and touch **no audio
hardware, threads, or clock**.

- `Encoder::encode(bytes) -> Vec<Sample>` is a pure function.
- `Decoder` is a state machine you drive by pushing PCM chunks
  (`push(&[Sample])`), draining decoded messages (`next_message()`), and
  `flush()`-ing at end-of-stream.

Everything stateful and side-effecting — sound cards, microphones, the network
of OS audio callbacks — lives *outside* the core, behind the `AudioSink` /
`AudioSource` traits in `sonance-audio`. The `Sender`/`Receiver` wrappers in
`sonance::io` simply move samples between the codec and an audio backend.

### Why this matters

Because the codec is pure, ~90% of the test suite — including **every BER /
round-trip gate** — runs with no hardware by piping `Encoder` output through a
**deterministic, seeded channel simulator** (`sonance-sim`) into a `Decoder`:

```text
  bytes ─▶ Encoder ─▶ PCM ─▶ [ sonance-sim: AWGN, reverb IR, CFO/SFO,
                               distortion, clipping, motion ] ─▶ PCM ─▶ Decoder ─▶ bytes
```

The simulator is seeded, so a failing SNR/room/drift scenario is a reproducible
unit test, not a flaky field report. This is what lets the DSP be genuinely
test-driven.

## Layered stack

Data flows down through the layers on transmit and back up on receive. Each
layer is its own crate with its own tests:

```text
        ┌───────────────────────────────────────────────┐
        │  sonance (API): Encoder/Decoder, Sender/Receiver│
        │            Modem, streaming, Auto rate          │
        └───────────────────────────────────────────────┘
                 │                            ▲
                 ▼                            │
  ┌───────────────────────┐   ┌──────────────────────────────┐
  │ sonance-transport      │   │ sonance-crypt (optional E2E)  │
  │ RaptorQ fountain code, │   │ X25519 + XChaCha20-Poly1305,  │
  │ chunking, BLAKE3       │   │ BLAKE3 KDF, 6-digit SAS       │
  └───────────────────────┘   └──────────────────────────────┘
                 │
                 ▼
        ┌───────────────────────────────────────────────┐
        │ sonance-link: framing, CRC, soft-decision LDPC, │
        │ frequency/time interleaving, rate ladder        │
        └───────────────────────────────────────────────┘
                 │
                 ▼
        ┌───────────────────────────────────────────────┐
        │ sonance-dsp (no_std PHY): adaptive OFDM/QAM,     │
        │ FFT front-end, chirp + Schmidl-Cox sync,        │
        │ coherent equalization, pilot CFO/SFO tracking   │
        └───────────────────────────────────────────────┘
                 │  PCM samples
                 ▼
        ┌───────────────────────────────────────────────┐
        │ sonance-audio: AudioSink/AudioSource traits     │
        │ (cpal native, Web Audio, mock, WAV), resampling,│
        │ lock-free ring buffer, raw-capture contract     │
        └───────────────────────────────────────────────┘
```

Bindings sit beside the API crate: `sonance-ffi` exposes a C ABI
(`cbindgen` + `sonance.h`), and `sonance-wasm` exposes `wasm-bindgen` bindings
plus the browser demo. The PHY core (`sonance-dsp`) is `no_std`, so it can also
target microcontrollers.

## Encryption is optional and wire-compatible

`sonance-crypt` is pulled in only behind the off-by-default `encryption`
feature. When disabled, the crate is not compiled and the on-the-air bytes are
**byte-identical** to an unencrypted build. When enabled, callers attach a
`SessionKey` (from the acoustic X25519 handshake or a passphrase) and payloads
are sealed with XChaCha20-Poly1305 before fountain coding.

## Determinism and reproducibility

- The channel simulator and all randomized tests are seeded.
- Performance claims are reproducible via the `xtask` sweeps (see
  [`CONTRIBUTING.md`](../CONTRIBUTING.md)); they emit JSON under `target/`.
- The frozen `spikes/` prototypes (see [`spikes/README.md`](../spikes/README.md))
  record how the sync front-end and real-air round-trip were de-risked before
  the production architecture was committed.
- Real-hardware validation: `sonance fieldtest` measures the speaker -> air ->
  mic path on real devices (single-machine acoustic loopback), recorded in
  [`docs/field-results.md`](field-results.md). Its hardware-free `--simulate`
  mode runs the same encode -> channel -> capture -> score pipeline through
  `sonance-sim`, and the scorer's integrity contract (never reports wrong bytes
  as a success) is property-tested in CI — the empirical complement to the
  seeded `sonance-sim` sweeps.
