# Spikes — frozen de-risk prototypes

These are **throwaway prototypes** kept for the record, not part of the shipping
library. They are excluded from the workspace (see `exclude` in the root
[`Cargo.toml`](../Cargo.toml)) and are not built or tested by CI. Each was a
focused experiment to retire a specific technical risk *before* committing to
the M1 PHY architecture; the validated ideas now live, properly tested, inside
the workspace crates.

Build one explicitly with, e.g.:

```bash
cd spikes/spike0 && cargo run --release
```

## `spike0` — synchronization under reverb + noise (simulated)

Proves the chirp matched-filter can **detect** a frame and **time** its start to
within a small sample tolerance when the signal is mangled by a room impulse
response and AWGN. This validated the timing front-end now productionized in
`sonance-dsp` (`chirp`/`sync`).

## `spike0b` — real over-the-air round-trip (hardware)

The same detect-and-time check, but over **actual laptop speakers and a mic**
via `cpal` (the audio backend the library uses), capturing with the rawest
settings the OS exposes. `spike0b_capture.wav` is a recorded capture from that
run. This confirmed real-air viability and informed the raw-capture contract in
`sonance-audio`.

See the **Status** section of the top-level [`README.md`](../README.md) for how
these map to the milestone plan (Spike 0 / M0).
