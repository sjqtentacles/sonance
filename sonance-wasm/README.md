# sonance-wasm — browser bindings + two-tab demo

WebAssembly bindings for [`sonance`](../sonance), plus a self-contained
browser demo that transfers a file (or a text message) **over the air between
two browser tabs** using the microphone and speaker.

The DSP runs in Rust/WASM; JavaScript owns Web Audio (plays the encoded PCM
through an `AudioBuffer`, captures the mic and feeds samples back to the
decoder). Files are fountain-coded (RaptorQ) so a lost or garbled frame just
costs a symbol, not the whole transfer.

## Build

Requires the `wasm32-unknown-unknown` target and
[`wasm-pack`](https://rustwasm.github.io/wasm-pack/):

```bash
rustup target add wasm32-unknown-unknown
cargo install wasm-pack            # one-time

# From this directory (sonance-wasm/):
wasm-pack build --target web --out-dir demo/pkg --release -- --features encryption
```

> The `--features encryption` flag is **required**: `demo/app.js` imports the
> encryption/SAS exports (`encode_stream_encrypted`,
> `session_key_from_passphrase`) unconditionally, so a build without it leaves
> those imports unresolved and the whole module fails to load.

That emits `demo/pkg/sonance_wasm.js` + `sonance_wasm_bg.wasm`, which
`demo/app.js` imports directly.

> Compile-checking without `wasm-pack` (no JS glue, just verifies it builds):
> `cargo build --target wasm32-unknown-unknown`.

## Run the demo

Serve the directory over http (ES modules and `getUserMedia` need a
secure/localhost origin):

```bash
python3 -m http.server 8080
# open http://localhost:8080/demo/  in TWO tabs (or on two devices)
```

- **Tab A → Send:** pick a profile, type a message *or* choose a file (or drag
  &amp; drop one onto the Send card), hit **Transmit**. The page plays the
  encoded sound out the speaker. File transfers are stamped with a random
  per-tab device id so several senders can be told apart.
- **Tab B → Receive:** pick the same profile, choose *File/stream*,
  *Multi-device*, or *Single message*, hit **Listen**, and allow microphone
  access. When enough frames arrive, the decoded text appears or a download link
  for the file is offered.

### Multi-device (acoustic AirDrop)

In **Multi-device** receive mode the page keeps listening and reconstructs
**several senders at once** — each transmitting tab/device shows up as its own
download row keyed by device id, with a live "N senders in flight" indicator.
This rides on `sonance`'s RaptorQ `MultiTransportReceiver`: every sender's frames
are independent fountain symbols routed by `source_id`, so overlapping
transmissions just cost a few collided symbols rather than failing. No incumbent
data-over-sound tool does simultaneous multi-sender transfer.

## The #1 gotcha: raw capture

Browsers run echo-cancellation / noise-suppression / auto-gain on mic input by
default — they are tuned to destroy exactly this signal. The demo requests raw
capture:

```js
getUserMedia({ audio: { echoCancellation: false, noiseSuppression: false, autoGainControl: false } })
```

…but some platforms ignore the hint. The Receive panel warns when processing is
still on. Keep the devices close, volume up, and the room quiet — especially for
the Ultrasonic profile, whose ~17–20 kHz band is the first thing roll-off and OS
DSP eat.

## API surface (exported to JS)

| Export | Purpose |
| --- | --- |
| `sample_rate()` | Codec rate (48000) — open the `AudioContext` to match. |
| `encode(profile, bytes) -> Float32Array` | One-shot message → PCM. |
| `WasmDecoder` | `push(pcm)`, `take_message()` for short messages. |
| `encode_stream(profile, bytes, repair, mtu) -> Float32Array` | Fountain-coded file → concatenated frame PCM. |
| `encode_stream_from(profile, bytes, repair, mtu, source_id) -> Float32Array` | As above, stamped with a 16-bit sender id for multi-device demux. |
| `stream_packet_count(bytes, repair, mtu)` | Frame count, for progress UI. |
| `WasmStreamDecoder` | `push(pcm)`, `is_complete()`, `take()` for files. |
| `WasmMultiStreamDecoder` | `push(pcm)`, `active_sources()`, `take_completed()` → `WasmCompletedTransfer { source_id(), payload() }` for simultaneous multi-sender receive. |
| `spectrogram(pcm, fft_size, cols) -> Float32Array` | Row-major `cols × (fft_size/2)` Hann-windowed STFT magnitudes in `[0,1]` — drives the live waterfall. Pair with `spectrogram_bins(fft_size)`. |
| `constellation(profile, pcm) -> Float32Array` | Equalized data-carrier I/Q of the first decodable symbol, flat `[re0,im0,re1,im1,…]` (pilots excluded) — drives the constellation scatter. |
| `probe_link(profile, pcm) -> WasmLinkProbe?` | Measured `snr_db()` + the rate-ladder rung (`rung_label()`, `qam_order()`, `code_rate_pct()`) the link would climb to — drives the rate-ladder widget. |
| `encode_stream_encrypted(profile, bytes, repair, mtu, source_id, key)` / `session_key_from_passphrase(pass, salt)` | E2E-sealed stream + passphrase KDF (only with `--features encryption`). |

Profiles: `"balanced"` (default), `"cable"`, `"ultrasonic"`, `"robust"`, `"fast"`, `"fastwide"`.

## Staged demo script

A reliable run order for a live audience. Each stage degrades gracefully to a
no-mic fallback so a flaky room never kills the demo.

1. **Loopback warm-up (zero risk).** Type a message, hit **🔁 Loopback
   self-test**. It encodes → decodes with no audio and lights the whole **Live
   DSP scope** (spectrogram waterfall, constellation, rate ladder). Use this to
   prove the pipeline and to pre-warm the WASM module before going live.
   *Fallback for every later stage: if the air is hostile, fall back to
   Loopback or to "Receive on this device" (two tabs, same machine) — both
   exercise the full encode/decode path without the mic.*
2. **Airplane-mode AirDrop.** Two devices, both offline. Sender: pick a profile
   (start with **Robust**), drag a small file onto the Send card, **Transmit**.
   Receiver: same profile, **Mic → File / stream**, **Listen**. The download row
   appears when the fountain completes.
3. **Multi-sender (acoustic AirDrop).** Two senders transmit *at once* into one
   **Mic → Multi-device** receiver; each shows up as its own download row and a
   live per-source bar in the scope's **Senders** list. This is the
   simultaneous-multi-sender capability no incumbent DOS tool has.
4. **Talk-over-it recovery.** During a file transfer, talk/clap over the
   speaker. The fountain coding rides through the lost symbols; the transfer
   still completes (just a few more frames). Watch the spectrogram show the
   interference and the transfer finish anyway.
5. **SAS handshake.** Tick **🔒 Encrypt** on both ends, type the same
   passphrase, and confirm the 6-digit **safety number** matches before
   trusting the channel. A mismatched passphrase shows different digits at a
   glance and never completes the AEAD `open()`.
6. **Ultrasonic finale.** Switch both ends to the **Ultrasonic** profile
   (~17–20 kHz) and repeat stage 2 — data moving inaudibly. Keep devices close;
   this band is the first thing OS DSP and speaker roll-off eat, so keep
   Loopback ready as the fallback.

> **Recorded fallback.** For the riskiest live stages (4 and 6), capture a
> screen recording of a known-good run beforehand. If the room fights you,
> show the recording, then fall back to Loopback / "Receive on this device" to
> prove the same path runs live on the presenting machine.
