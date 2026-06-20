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

use sonance::transport::{
    pack_superframe, unpack_superframe, MultiTransportReceiver, TransportReceiver, TransportSender,
};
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

// --- E1: live DSP visualization exports (spectrogram / constellation / ladder) ---

/// A short-time-Fourier spectrogram of `pcm`: `cols` time slices, each the
/// magnitude (in dB, floored at -80) of an `fft_size`-point FFT over a Hann-
/// windowed, 50%-overlapped frame. Returned flat, row-major as
/// `cols * (fft_size/2)` values in `[0, 1]` (already normalized for a heatmap),
/// so JS can paint it straight into a `<canvas>` ImageData without re-scaling.
/// `bins_per_col = fft_size / 2`. The demo drives a live waterfall from the same
/// captured audio the decoder consumes — the "see the data in the air" view.
#[wasm_bindgen]
pub fn spectrogram(pcm: &[f32], fft_size: usize, cols: usize) -> Vec<f32> {
    use sonance::dsp::fft::Fft;
    use num_complex::Complex32;

    let n = fft_size.max(2).next_power_of_two();
    let half = n / 2;
    let cols = cols.max(1);
    if pcm.len() < n {
        return vec![0.0; cols * half];
    }

    // Hann window (precomputed once).
    let window: Vec<f32> = (0..n)
        .map(|i| {
            let x = core::f32::consts::PI * i as f32 / (n - 1) as f32;
            let s = x.sin();
            s * s
        })
        .collect();

    let fft = Fft::new(n);
    // Choose hop so `cols` frames span the whole buffer (>= 50% overlap when the
    // buffer is long; clamped so frames stay in-bounds).
    let span = pcm.len().saturating_sub(n);
    let hop = if cols > 1 { span / (cols - 1) } else { 0 };

    let mut out = vec![0.0f32; cols * half];
    for c in 0..cols {
        let start = (c * hop).min(span);
        let mut buf: Vec<Complex32> = (0..n)
            .map(|i| Complex32::new(pcm[start + i] * window[i], 0.0))
            .collect();
        fft.forward(&mut buf);
        for (b, slot) in buf.iter().take(half).zip(&mut out[c * half..(c + 1) * half]) {
            let mag = b.norm() / n as f32;
            // dB, floored at -80, mapped to [0, 1].
            let db = 20.0 * (mag + 1e-9).log10();
            *slot = ((db + 80.0) / 80.0).clamp(0.0, 1.0);
        }
    }
    out
}

/// Number of frequency bins per spectrogram column for a given `fft_size`
/// (`= fft_size.next_power_of_two() / 2`). The JS waterfall needs this to lay
/// out the flat buffer [`spectrogram`] returns.
#[wasm_bindgen]
pub fn spectrogram_bins(fft_size: usize) -> usize {
    fft_size.max(2).next_power_of_two() / 2
}

/// Equalized data-carrier constellation for the *first* decodable OFDM symbol
/// found in `pcm`: a flat `[re0, im0, re1, im1, ...]` buffer of post-
/// equalization I/Q points (pilots excluded). Empty if no frame is located.
/// Drives the live constellation scatter — the points tighten into clean QAM
/// clusters as SNR climbs, the most visceral "is the link healthy" view.
#[wasm_bindgen]
pub fn constellation(profile: &str, pcm: &[f32]) -> Vec<f32> {
    let dec = Decoder::new(profile_from_name(profile));
    let mut out = Vec::new();
    for (re, im) in dec.constellation(pcm) {
        out.push(re);
        out.push(im);
    }
    out
}

/// The result of probing the channel from a sounding frame: the SNR the
/// receiver measured and the rate-ladder rung it would select (its human label,
/// QAM order, and code rate as a percentage). Drives the "climbing rate ladder"
/// widget.
#[wasm_bindgen]
pub struct WasmLinkProbe {
    snr_db: f32,
    rung_label: String,
    qam_order: u32,
    code_rate_pct: u32,
}

#[wasm_bindgen]
impl WasmLinkProbe {
    /// Post-equalization SNR (dB) measured from the sounding frame's pilots.
    pub fn snr_db(&self) -> f32 {
        self.snr_db
    }
    /// Human-readable rung name (e.g. `"16-QAM r1/2"`).
    pub fn rung_label(&self) -> String {
        self.rung_label.clone()
    }
    /// QAM constellation order (4, 16, 64, ...) of the selected rung.
    pub fn qam_order(&self) -> u32 {
        self.qam_order
    }
    /// FEC code rate of the selected rung, in percent (e.g. 50 for r1/2).
    pub fn code_rate_pct(&self) -> u32 {
        self.code_rate_pct
    }
}

/// Probe a captured sounding frame (see the native `Auto` path): locate it,
/// measure SNR, and report the rate-ladder rung the link would climb to. The
/// demo plays a sounding tone, captures it, and shows the ladder lighting up to
/// the chosen rung. Returns `None` if no sounding frame is found.
#[wasm_bindgen]
pub fn probe_link(profile: &str, pcm: &[f32]) -> Option<WasmLinkProbe> {
    let prof = profile_from_name(profile);
    let session = sonance::select_from_sounding(prof, pcm);
    let rung = session.rung;
    let order = 1u32 << rung.qam.bits_per_symbol();
    let code_pct = (rung.code.code_ratio() * 100.0).round() as u32;
    let qam_label = match order {
        2 => "BPSK".to_string(),
        4 => "QPSK".to_string(),
        n => format!("{n}-QAM"),
    };
    Some(WasmLinkProbe {
        snr_db: session.probed_snr_db,
        rung_label: format!("{qam_label} r{code_pct}%"),
        qam_order: order,
        code_rate_pct: code_pct,
    })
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

/// Like [`encode_stream_from`], but seals the payload with XChaCha20-Poly1305
/// under a 32-byte `key` (e.g. from [`WasmHandshake`] or a shared passphrase)
/// before fountain coding. The receiving [`WasmStreamDecoder`] must be given the
/// same key via [`WasmStreamDecoder::set_key`]. `key` must be exactly 32 bytes;
/// any other length encodes unencrypted (so a misuse degrades safely rather than
/// panicking the WASM module). Only present with `--features encryption`.
#[cfg(feature = "encryption")]
#[wasm_bindgen]
pub fn encode_stream_encrypted(
    profile: &str,
    bytes: &[u8],
    repair_per_block: u32,
    mtu: u16,
    source_id: u16,
    key: &[u8],
) -> Vec<f32> {
    let session = session_key_from_slice(key);
    let tx = TransportSender::new_with_source_keyed(bytes, mtu, source_id, session.as_ref());
    encode_stream_inner(profile, tx, repair_per_block)
}

/// Derive a 32-byte session key from a shared `passphrase` and `salt` via the
/// same BLAKE3 `derive_key` KDF as [`sonance::crypt::SessionKey::from_passphrase`].
/// This is the no-reverse-channel fallback: both ends type the same passphrase
/// (and agree on the salt) and get identical keys, with no handshake. Feed the
/// result to [`encode_stream_encrypted`] and [`WasmStreamDecoder::set_key`].
/// Only present with `--features encryption`.
#[cfg(feature = "encryption")]
#[wasm_bindgen]
pub fn session_key_from_passphrase(passphrase: &str, salt: &str) -> Vec<u8> {
    sonance::crypt::SessionKey::from_passphrase(passphrase.as_bytes(), salt.as_bytes())
        .as_bytes()
        .to_vec()
}

/// Build a `SessionKey` from a JS byte slice iff it is exactly 32 bytes.
#[cfg(feature = "encryption")]
fn session_key_from_slice(key: &[u8]) -> Option<sonance::crypt::SessionKey> {
    if key.len() != 32 {
        return None;
    }
    let mut k = [0u8; 32];
    k.copy_from_slice(key);
    Some(sonance::crypt::SessionKey::from_bytes(k))
}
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

/// Shared superframe-encode core: pack up to `packets_per_frame` transport
/// packets behind each PHY preamble (a "superframe"), so the fixed per-frame
/// preamble is amortized across many packets. The receiver must re-split each
/// frame with [`unpack_superframe`] — set [`WasmStreamDecoder::set_superframes`].
/// Loss tolerance is unchanged: a dropped superframe just costs a few symbols,
/// replaced by the `repair_per_block` margin.
fn encode_superstream_inner(
    profile: &str,
    tx: TransportSender,
    repair_per_block: u32,
    packets_per_frame: usize,
) -> Vec<f32> {
    let enc = Encoder::new(profile_from_name(profile));
    let gap = vec![0.0f32; sonance::profile::INTER_FRAME_GAP_SAMPLES];
    let batch = packets_per_frame.max(1);
    let packets = tx.packets(repair_per_block);
    let mut out = Vec::new();
    for chunk in packets.chunks(batch) {
        let packed = pack_superframe(chunk);
        out.extend_from_slice(&enc.encode(&packed));
        out.extend_from_slice(&gap);
    }
    out
}

/// Superframe variant of [`encode_stream`]: packs `packets_per_frame` transport
/// packets behind each preamble to amortize it. Pair with a
/// [`WasmStreamDecoder`] in superframe mode ([`WasmStreamDecoder::set_superframes`]).
#[wasm_bindgen]
pub fn encode_superstream(
    profile: &str,
    bytes: &[u8],
    repair_per_block: u32,
    mtu: u16,
    packets_per_frame: usize,
) -> Vec<f32> {
    encode_superstream_inner(
        profile,
        TransportSender::new(bytes, mtu),
        repair_per_block,
        packets_per_frame,
    )
}

/// Like [`encode_superstream`], but the batch size is chosen by the
/// loss-margin-driven [`adaptive_packets_per_frame`](sonance::stream::adaptive_packets_per_frame)
/// from the measured link `snr_db` and the repair margin — the browser
/// equivalent of the native `Auto` adaptive path. Returns the PCM; query
/// [`adaptive_batch_size`] for the batch it picked if you want to show it.
#[wasm_bindgen]
pub fn encode_superstream_adaptive(
    profile: &str,
    bytes: &[u8],
    repair_per_block: u32,
    mtu: u16,
    snr_db: f32,
) -> Vec<f32> {
    let batch = sonance::stream::adaptive_packets_per_frame(snr_db, repair_per_block);
    encode_superstream_inner(
        profile,
        TransportSender::new(bytes, mtu),
        repair_per_block,
        batch,
    )
}

/// Source-stamped superframe encode: like [`encode_superstream`], but stamps
/// every packet with `source_id` so a [`WasmMultiStreamDecoder`] (in superframe
/// mode) can attribute the transfer. The multi-sender, batched path.
#[wasm_bindgen]
pub fn encode_superstream_from(
    profile: &str,
    bytes: &[u8],
    repair_per_block: u32,
    mtu: u16,
    source_id: u16,
    packets_per_frame: usize,
) -> Vec<f32> {
    encode_superstream_inner(
        profile,
        TransportSender::new_with_source(bytes, mtu, source_id),
        repair_per_block,
        packets_per_frame,
    )
}

/// The batch size [`encode_superstream_adaptive`] would choose for this link, so
/// the UI can display "packing N packets/frame" without re-deriving the policy.
#[wasm_bindgen]
pub fn adaptive_batch_size(snr_db: f32, repair_per_block: u32) -> usize {
    sonance::stream::adaptive_packets_per_frame(snr_db, repair_per_block)
}

/// Streaming file receiver: decodes PHY frames and feeds their payloads to the
/// RaptorQ transport until the whole file is reconstructed.
#[wasm_bindgen]
pub struct WasmStreamDecoder {
    decoder: Decoder,
    transport: TransportReceiver,
    done: Option<Vec<u8>>,
    stats: FrameStats,
    superframes: bool,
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
            superframes: false,
        }
    }

    /// Treat each decoded PHY-frame payload as a packed batch of transport
    /// packets (a superframe) and re-split it before feeding the transport.
    /// Pair with [`encode_superstream`] / [`encode_superstream_adaptive`].
    pub fn set_superframes(&mut self, enabled: bool) {
        self.superframes = enabled;
    }

    /// Set the 32-byte session key used to open (decrypt) the reassembled
    /// payload, matching [`encode_stream_encrypted`]. Call before pushing PCM;
    /// it resets reassembly state. A non-32-byte slice clears the key (plaintext).
    /// Only present with `--features encryption`.
    #[cfg(feature = "encryption")]
    pub fn set_key(&mut self, key: &[u8]) {
        self.transport = TransportReceiver::new_keyed(session_key_from_slice(key));
        self.done = None;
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
        let superframes = self.superframes;
        drain_events(&mut self.decoder, &mut self.stats, |payload| {
            if superframes {
                for sub in unpack_superframe(&payload) {
                    if let Some(reconstructed) = transport.push(&sub) {
                        *done = Some(reconstructed);
                        return true; // stop draining; transfer complete
                    }
                }
                false
            } else if let Some(reconstructed) = transport.push(&payload) {
                *done = Some(reconstructed);
                true // stop draining; transfer complete
            } else {
                false
            }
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

/// Browser-side half of the two-way acoustic X25519 handshake. Construct one,
/// send [`WasmHandshake::public_key`] over the acoustic channel (encode it with
/// [`encode`]/[`encode_stream`] and decode the peer's the usual way), then call
/// [`WasmHandshake::finish`] with the peer's 32-byte public key to derive the
/// shared session key and the 6-digit SAS to confirm out-of-band.
///
/// Ephemeral by construction (forward secrecy): `finish` consumes the handshake.
/// Only present with `--features encryption`.
#[cfg(feature = "encryption")]
#[wasm_bindgen]
pub struct WasmHandshake {
    inner: Option<sonance::crypt::Handshake>,
    public: [u8; 32],
}

#[cfg(feature = "encryption")]
#[wasm_bindgen]
impl WasmHandshake {
    /// Generate a fresh ephemeral X25519 keypair from the browser CSPRNG.
    #[wasm_bindgen(constructor)]
    pub fn new() -> WasmHandshake {
        let inner = sonance::crypt::Handshake::new(sonance::crypt::rand_core::OsRng);
        let public = inner.public_key();
        WasmHandshake {
            inner: Some(inner),
            public,
        }
    }

    /// This side's 32-byte public key — transmit it to the peer.
    pub fn public_key(&self) -> Vec<u8> {
        self.public.to_vec()
    }

    /// Consume the handshake with the peer's 32-byte public key. On success
    /// returns the derived [`WasmSession`] (key + SAS); returns `None`
    /// (`undefined` in JS) if `their_public` is not 32 bytes or is an invalid
    /// key, or if the handshake was already finished.
    pub fn finish(&mut self, their_public: &[u8]) -> Option<WasmSession> {
        if their_public.len() != 32 {
            return None;
        }
        let mut pk = [0u8; 32];
        pk.copy_from_slice(their_public);
        let inner = self.inner.take()?;
        let (key, sas) = inner.into_session(&pk)?;
        Some(WasmSession {
            key: key.as_bytes().to_vec(),
            sas: sas.digits(),
        })
    }
}

#[cfg(feature = "encryption")]
impl Default for WasmHandshake {
    fn default() -> Self {
        Self::new()
    }
}

/// The result of a completed [`WasmHandshake`]: the 32-byte session key (feed it
/// to [`encode_stream_encrypted`] / [`WasmStreamDecoder::set_key`]) and the
/// 6-digit SAS string to compare with the peer.
#[cfg(feature = "encryption")]
#[wasm_bindgen]
pub struct WasmSession {
    key: Vec<u8>,
    sas: String,
}

#[cfg(feature = "encryption")]
#[wasm_bindgen]
impl WasmSession {
    /// The 32-byte symmetric session key.
    pub fn key(&self) -> Vec<u8> {
        self.key.clone()
    }

    /// The 6-digit short authentication string (e.g. `"043915"`) to confirm
    /// matches the peer's, defeating a man-in-the-middle.
    pub fn sas(&self) -> String {
        self.sas.clone()
    }
}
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
    superframes: bool,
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
            superframes: false,
        }
    }

    /// Treat each decoded PHY-frame payload as a packed batch of transport
    /// packets (a superframe) and re-split it before routing to the per-source
    /// demux. Pair with [`encode_superstream_from`].
    pub fn set_superframes(&mut self, enabled: bool) {
        self.superframes = enabled;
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
        let superframes = self.superframes;
        drain_events(&mut self.decoder, &mut self.stats, |payload| {
            if superframes {
                for sub in unpack_superframe(&payload) {
                    if let Some((source_id, payload)) = transport.push(&sub) {
                        completed.push_back(WasmCompletedTransfer { source_id, payload });
                    }
                }
            } else if let Some((source_id, payload)) = transport.push(&payload) {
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
