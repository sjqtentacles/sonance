//! WebAssembly bindings for `sonance` — encode/decode data over sound in the
//! browser. The DSP runs in Rust/WASM; JavaScript owns Web Audio (play the
//! returned PCM through an `AudioBuffer`, capture mic samples via an
//! `AudioWorklet`/`ScriptProcessor` and feed them back in).
//!
//! The bindings expose the sans-IO codec and the fountain transport so the demo
//! can do a real file transfer over sound between two browser tabs:
//!
//!   - one-shot: [`encode`] / [`WasmDecoder`] for short messages,
//!   - streaming: [`encode_stream`] / [`WasmStreamDecoder`] for files, robust
//!     to lost frames thanks to RaptorQ.
//!
//! Profiles are selected by name: `"balanced"`, `"robust"`, `"cable"`,
//! `"ultrasonic"`. The sample rate is fixed at 48 kHz — configure the
//! `AudioContext` to match (`new AudioContext({ sampleRate: 48000 })`).

use sonance::transport::{MultiTransportReceiver, TransportReceiver, TransportSender};
use sonance::{Decoder, Encoder, Event, Profile};
use std::collections::VecDeque;
use wasm_bindgen::prelude::*;

/// Shared per-decoder diagnostics: a queue of decode-failure descriptions and a
/// running count of every frame the PHY acquired (decoded *or* failed). Factored
/// out of the three decoder wrappers, which all surfaced the same `take_failure`
/// / `frames_detected` API over copy-pasted fields.
#[derive(Default)]
struct FrameStats {
    failures: VecDeque<String>,
    frames_detected: u32,
}

impl FrameStats {
    /// Account for one decoder event: every event is an acquired frame, and a
    /// `Failed` event also queues its description for the UI.
    fn record(&mut self, ev: &Event) {
        self.frames_detected += 1;
        if let Event::Failed(e) = ev {
            self.failures.push_back(e.to_string());
        }
    }

    fn take_failure(&mut self) -> Option<String> {
        self.failures.pop_front()
    }

    fn count(&self) -> u32 {
        self.frames_detected
    }
}

/// Drain every queued decoder event, updating `stats` and invoking `on_payload`
/// for each successfully decoded frame. Returns early (still recording the
/// triggering event) once `on_payload` signals it's done, so callers that
/// complete a transfer mid-drain can stop. The shared core of all three WASM
/// decoders' push loops.
fn drain_events(
    decoder: &mut Decoder,
    stats: &mut FrameStats,
    mut on_payload: impl FnMut(Vec<u8>) -> bool,
) {
    while let Some(ev) = decoder.next_event() {
        stats.record(&ev);
        if let Event::Decoded(payload) = ev {
            if on_payload(payload) {
                break;
            }
        }
    }
}

/// Codec/playback sample rate. Browsers must open the `AudioContext` at this
/// rate so encoded PCM plays back at the pitch the decoder expects.
#[wasm_bindgen]
pub fn sample_rate() -> u32 {
    48_000
}

fn profile_from_name(name: &str) -> Profile {
    // Single source of truth lives in core; WASM/demo policy is "unknown ->
    // Balanced default" (the dropdown only ever passes known names).
    Profile::from_name(name).unwrap_or(Profile::Balanced)
}

/// Normalized chirp matched-filter peak of `pcm` against `profile`'s preamble,
/// in `[0, 1]`. High (> ~0.5) when a real frame's chirp is present, low
/// (< ~0.2) on unrelated noise. The demo polls this per audio block to drive a
/// live "signal present" meter, so the user can see the transmission arriving
/// even before (or instead of) a full frame decodes.
#[wasm_bindgen]
pub fn chirp_strength(profile: &str, pcm: &[f32]) -> f32 {
    use sonance::dsp::chirp::matched_filter;
    let template = profile_from_name(profile).chirp_template();
    if pcm.len() < template.len() {
        return 0.0;
    }
    matched_filter(pcm, &template).peak.max(0.0)
}

/// Encode a short message into PCM samples to play out the speaker.
#[wasm_bindgen]
pub fn encode(profile: &str, bytes: &[u8]) -> Vec<f32> {
    Encoder::new(profile_from_name(profile)).encode(bytes)
}

/// Shared stream-encode core: fountain-encode `tx`'s packets into a flat PCM
/// buffer of concatenated frames, each followed by the standard inter-frame
/// gap. Both [`encode_stream`] and [`encode_stream_from`] route through here so
/// the encode loop + gap live in exactly one place.
fn encode_stream_inner(profile: &str, tx: TransportSender, repair_per_block: u32) -> Vec<f32> {
    let enc = Encoder::new(profile_from_name(profile));
    let gap = vec![0.0f32; sonance::profile::INTER_FRAME_GAP_SAMPLES];
    let mut out = Vec::new();
    for pkt in tx.packets(repair_per_block) {
        out.extend_from_slice(&enc.encode(&pkt));
        out.extend_from_slice(&gap);
    }
    out
}

/// Like [`encode_stream`], but stamps every transport packet with `source_id`
/// so multiple devices can transmit at once and a [`WasmMultiStreamDecoder`]
/// can attribute each reconstructed payload to its sender. Pick a distinct id
/// per device (e.g. a random `u16` chosen on page load).
#[wasm_bindgen]
pub fn encode_stream_from(
    profile: &str,
    bytes: &[u8],
    repair_per_block: u32,
    mtu: u16,
    source_id: u16,
) -> Vec<f32> {
    encode_stream_inner(
        profile,
        TransportSender::new_with_source(bytes, mtu, source_id),
        repair_per_block,
    )
}

/// Streaming decoder for short one-shot messages. Push captured mic PCM; poll
/// [`WasmDecoder::take_message`] for completed messages.
#[wasm_bindgen]
pub struct WasmDecoder {
    inner: Decoder,
    decoded: VecDeque<Vec<u8>>,
    stats: FrameStats,
}

#[wasm_bindgen]
impl WasmDecoder {
    #[wasm_bindgen(constructor)]
    pub fn new(profile: &str) -> WasmDecoder {
        WasmDecoder {
            inner: Decoder::new(profile_from_name(profile)),
            decoded: VecDeque::new(),
            stats: FrameStats::default(),
        }
    }

    /// Lower (or raise) the chirp acquisition thresholds for a weak/strong
    /// signal. `abs` is the minimum normalized-correlation peak, `ratio` how far
    /// it must exceed the local mean. Defaults are `(0.12, 3.0)`; the live mic
    /// path lowers them since real speaker/mic capture attenuates the signal.
    pub fn set_detect_threshold(&mut self, abs: f32, ratio: f32) {
        self.inner.set_detect_threshold(abs, ratio);
    }

    /// Feed captured PCM (any chunking, e.g. one AudioWorklet block). Drains the
    /// decoder's events, queuing any decode *failures* (chirp found, frame bad)
    /// so the UI can distinguish "heard nothing" from "heard but couldn't
    /// decode," and counting every detected frame for a diagnostic readout.
    pub fn push(&mut self, pcm: &[f32]) {
        self.inner.push(pcm);
        let decoded = &mut self.decoded;
        drain_events(&mut self.inner, &mut self.stats, |payload| {
            decoded.push_back(payload);
            false
        });
    }

    /// Return the next fully decoded message, or `None` (`undefined` in JS) if
    /// none is ready yet.
    pub fn take_message(&mut self) -> Option<Vec<u8>> {
        self.decoded.pop_front()
    }

    /// Pop the next decode *failure* description (e.g. `"PayloadCrc"`), or `None`
    /// if none occurred. A failure means a chirp was acquired but the frame
    /// didn't decode — surfacing it is what makes the demo say "heard a frame
    /// but couldn't decode" instead of looking dead.
    pub fn take_failure(&mut self) -> Option<String> {
        self.stats.take_failure()
    }

    /// Total frames the decoder has acquired (decoded + failed) since
    /// construction — a "did I hear anything at all" counter for the UI.
    pub fn frames_detected(&self) -> u32 {
        self.stats.count()
    }
}

/// Fountain-encode `bytes` into a flat PCM buffer of concatenated frames (each
/// transport packet, separated by a short silent gap) ready to play in one go.
/// `repair_per_block` extra repair symbols buy tolerance to lost/garbled frames
/// — the receiver reconstructs from any sufficient subset.
#[wasm_bindgen]
pub fn encode_stream(profile: &str, bytes: &[u8], repair_per_block: u32, mtu: u16) -> Vec<f32> {
    encode_stream_inner(profile, TransportSender::new(bytes, mtu), repair_per_block)
}

/// Number of transport packets [`encode_stream`] would emit — useful for a
/// progress/ETA display in the UI.
#[wasm_bindgen]
pub fn stream_packet_count(bytes: &[u8], repair_per_block: u32, mtu: u16) -> usize {
    TransportSender::new(bytes, mtu).packets(repair_per_block).len()
}

/// Streaming file receiver: decodes PHY frames and feeds their payloads to the
/// RaptorQ transport until the whole file is reconstructed.
#[wasm_bindgen]
pub struct WasmStreamDecoder {
    decoder: Decoder,
    transport: TransportReceiver,
    done: Option<Vec<u8>>,
    stats: FrameStats,
}

#[wasm_bindgen]
impl WasmStreamDecoder {
    #[wasm_bindgen(constructor)]
    pub fn new(profile: &str) -> WasmStreamDecoder {
        WasmStreamDecoder {
            decoder: Decoder::new(profile_from_name(profile)),
            transport: TransportReceiver::new(),
            done: None,
            stats: FrameStats::default(),
        }
    }

    /// Lower/raise the chirp acquisition thresholds (see
    /// [`WasmDecoder::set_detect_threshold`]).
    pub fn set_detect_threshold(&mut self, abs: f32, ratio: f32) {
        self.decoder.set_detect_threshold(abs, ratio);
    }

    /// Feed captured PCM. Internally decodes any completed frames and advances
    /// the fountain reconstruction. Frame-level decode failures are counted and
    /// queued (the fountain's repair frames make the transfer robust to them),
    /// so the UI can report "N frames dropped" without aborting.
    pub fn push(&mut self, pcm: &[f32]) {
        if self.done.is_some() {
            return;
        }
        self.decoder.push(pcm);
        let transport = &mut self.transport;
        let done = &mut self.done;
        drain_events(&mut self.decoder, &mut self.stats, |payload| {
            if let Some(reconstructed) = transport.push(&payload) {
                *done = Some(reconstructed);
                return true; // stop draining; transfer complete
            }
            false
        });
    }

    /// Whether the full payload has been reconstructed.
    pub fn is_complete(&self) -> bool {
        self.done.is_some()
    }

    /// Take the reconstructed payload once complete (consumes it).
    pub fn take(&mut self) -> Option<Vec<u8>> {
        self.done.take()
    }

    /// Pop the next frame decode failure description, or `None`. Useful for a
    /// "dropped frames" diagnostic; the fountain repair usually recovers anyway.
    pub fn take_failure(&mut self) -> Option<String> {
        self.stats.take_failure()
    }

    /// Total frames acquired (decoded + failed) since construction.
    pub fn frames_detected(&self) -> u32 {
        self.stats.count()
    }
}

/// A completed transfer from a single sender, returned by
/// [`WasmMultiStreamDecoder::take_completed`]. wasm-bindgen can't return a
/// `(u16, Vec<u8>)` tuple, so we wrap it.
#[wasm_bindgen]
pub struct WasmCompletedTransfer {
    source_id: u16,
    payload: Vec<u8>,
}

#[wasm_bindgen]
impl WasmCompletedTransfer {
    /// The sender's 16-bit id (matches the `source_id` it encoded with).
    pub fn source_id(&self) -> u16 {
        self.source_id
    }

    /// The fully reconstructed payload (clones out of the wrapper).
    pub fn payload(&self) -> Vec<u8> {
        self.payload.clone()
    }
}

/// Multi-sender streaming receiver: decodes PHY frames from a shared capture
/// stream and routes each frame's payload to a per-`source_id` fountain
/// reassembly context, so several devices transmitting into the same room are
/// reconstructed independently. This is the receive side of the "acoustic
/// AirDrop" product — it drives the per-source progress UI.
#[wasm_bindgen]
pub struct WasmMultiStreamDecoder {
    decoder: Decoder,
    transport: MultiTransportReceiver,
    completed: VecDeque<WasmCompletedTransfer>,
    stats: FrameStats,
}

#[wasm_bindgen]
impl WasmMultiStreamDecoder {
    #[wasm_bindgen(constructor)]
    pub fn new(profile: &str) -> WasmMultiStreamDecoder {
        WasmMultiStreamDecoder {
            decoder: Decoder::new(profile_from_name(profile)),
            transport: MultiTransportReceiver::new(),
            completed: VecDeque::new(),
            stats: FrameStats::default(),
        }
    }

    /// Lower/raise the chirp acquisition thresholds (see
    /// [`WasmDecoder::set_detect_threshold`]).
    pub fn set_detect_threshold(&mut self, abs: f32, ratio: f32) {
        self.decoder.set_detect_threshold(abs, ratio);
    }

    /// Feed captured PCM. Decodes completed frames and advances every active
    /// sender's fountain reconstruction; finished transfers queue up for
    /// [`Self::take_completed`]. Per-frame failures are counted and queued.
    pub fn push(&mut self, pcm: &[f32]) {
        self.decoder.push(pcm);
        let transport = &mut self.transport;
        let completed = &mut self.completed;
        drain_events(&mut self.decoder, &mut self.stats, |payload| {
            if let Some((source_id, payload)) = transport.push(&payload) {
                completed.push_back(WasmCompletedTransfer { source_id, payload });
            }
            false
        });
    }

    /// Number of distinct senders currently mid-transfer (for a live
    /// "N devices sending" indicator).
    pub fn active_sources(&self) -> usize {
        self.transport.active_transfers()
    }

    /// Pop the next completed transfer, or `None` (`undefined` in JS) if none is
    /// ready. Call in a loop after each `push`.
    pub fn take_completed(&mut self) -> Option<WasmCompletedTransfer> {
        self.completed.pop_front()
    }

    /// Pop the next frame decode failure description, or `None`.
    pub fn take_failure(&mut self) -> Option<String> {
        self.stats.take_failure()
    }

    /// Total frames acquired (decoded + failed) since construction.
    pub fn frames_detected(&self) -> u32 {
        self.stats.count()
    }
}
