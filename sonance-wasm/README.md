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
wasm-pack build --target web --out-dir demo/pkg --release
```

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

Profiles: `"balanced"` (default), `"cable"`, `"ultrasonic"`, `"robust"`.
