// sonance browser demo — glue between Web Audio and the WASM codec.
//
// Build the wasm package first (see demo/README.md):
//   wasm-pack build --target web --out-dir demo/pkg
// then serve this directory over http (modules + mic need a secure/localhost
// origin):
//   python3 -m http.server 8080   # then open http://localhost:8080/demo/

import init, {
  sample_rate,
  encode,
  encode_superstream_from,
  encode_stream_encrypted,
  session_key_from_passphrase,
  adaptive_batch_size,
  stream_packet_count,
  chirp_strength,
  spectrogram,
  spectrogram_bins,
  constellation,
  probe_link,
  WasmDecoder,
  WasmStreamDecoder,
  WasmMultiStreamDecoder,
} from "./pkg/sonance_wasm.js";

import { feedStreamBuffer } from "./decode-loop.js";

const SR = 48000;

// Salt for the passphrase-derived key. Both ends must agree on it; the demo
// pins a constant so two tabs/devices typing the same passphrase derive the
// same SessionKey (matches sonance::crypt::SessionKey::from_passphrase).
const ENC_SALT = "sonance-demo-v1";

// Superframe batching: pack several transport packets behind one PHY preamble
// to amortize it (the measured speed win). The same-browser bus / clean room is
// effectively a high-SNR link, so size the batch from the loss-recovery margin
// via the same policy the native Auto path uses.
const BATCH_SNR_DB = 30.0;

// Live-mic acquisition is weaker than the simulator, so loosen the chirp
// detection threshold on the capture path (more sensitive, slightly more
// false positives — the frame CRC still gates real decodes).
const MIC_DETECT_ABS = 0.05;
const MIC_DETECT_RATIO = 2.0;

// A random per-tab device id so concurrent senders are distinguishable at the
// multi-source receiver (drives per-source progress in the AirDrop view).
const DEVICE_ID = (Math.floor(Math.random() * 0xfffe) + 1) & 0xffff;

// Same-machine PCM bus: the Send tab posts its encoded PCM here so a Receive
// tab on the SAME browser can decode it directly, bypassing the speaker/mic
// (and thus the OS echo canceller that erases the signal on one laptop).
const bus = new BroadcastChannel("sonance");

const $ = (id) => document.getElementById(id);
const logTo = (el, msg) => {
  el.textContent += (el.textContent ? "\n" : "") + msg;
  el.scrollTop = el.scrollHeight;
};
const setStatus = (el, msg, kind = "") => {
  el.className = "status" + (kind ? " " + kind : "");
  el.textContent = msg;
};
const showBanner = (msg, kind = "warn") => {
  const b = $("banner");
  b.className = "banner show " + kind;
  b.innerHTML = msg;
};
const hideBanner = () => {
  $("banner").className = "banner";
};

// Reveal a card's safety-number readout with the 6 digits, or hide it.
const showSas = (box, digits, value) => {
  if (value) {
    digits.textContent = value;
    box.style.display = "block";
  } else {
    box.style.display = "none";
  }
};

// ----------------------------------------------------------- LIVE DSP SCOPE --
//
// Draws the three "see the signal" widgets from the WASM DSP taps: a rolling
// spectrogram waterfall, the equalized QAM constellation, and the rate ladder
// the link probes to. Everything here is pure visualization — it runs on a
// COPY of the captured audio the decoder already consumed, so it never affects
// decode state and degrades gracefully (a panel that has no data just stays
// dark). Throttled to a modest cadence so it stays cheap on the audio thread.

const SCOPE_FFT = 256; // spectrogram FFT size (-> 128 freq bins per column)
const SCOPE_COLS = 96; // waterfall width in time slices
const SCOPE_MIN_REDRAW_MS = 90; // throttle: don't repaint faster than this

// The rate-ladder rungs we light up, coarsest -> densest. Labels are matched
// against probe_link()'s qam_order so the lit rung tracks the measured link.
const LADDER_RUNGS = [
  { order: 2, label: "BPSK" },
  { order: 4, label: "QPSK" },
  { order: 16, label: "16-QAM" },
  { order: 64, label: "64-QAM" },
  { order: 256, label: "256-QAM" },
];

const scope = {
  lastDraw: 0,
  profile: "robust",
  ladderBuilt: false,
  // Rolling window of recent audio so the frame-aligned taps (constellation,
  // rate ladder) have a whole preamble+symbols to lock onto — a single 4096-
  // sample block rarely contains a full frame. ~1.4 s at 48 kHz.
  ring: null,

  reset(profile) {
    this.profile = profile;
    this.lastDraw = 0;
    this.ring = new Float32Array(0);
    this.buildLadder();
    this.clear();
    $("vizProbe").textContent = "—";
    $("vizSources").innerHTML = "";
  },

  buildLadder() {
    const host = $("vizLadder");
    host.innerHTML = "";
    for (const r of LADDER_RUNGS) {
      const row = document.createElement("div");
      row.className = "rung";
      row.dataset.order = String(r.order);
      row.innerHTML = `<span class="pip"></span><span>${r.label}</span>`;
      host.appendChild(row);
    }
    this.ladderBuilt = true;
  },

  clear() {
    for (const id of ["vizSpectrogram", "vizConstellation"]) {
      const c = $(id);
      const ctx = c.getContext("2d");
      ctx.fillStyle = "#06090f";
      ctx.fillRect(0, 0, c.width, c.height);
    }
  },

  // Feed a fresh PCM block. `pcm` is a Float32Array copy. Cheap-throttled.
  update(pcm) {
    if (!wasmReady || !pcm || pcm.length < SCOPE_FFT) return;
    // Append to the rolling window, capped so the frame-aligned taps see a
    // recent few seconds without growing unbounded.
    const RING_MAX = SR * 2; // ~2 s
    if (this.ring === null) this.ring = new Float32Array(0);
    {
      const merged = new Float32Array(Math.min(RING_MAX, this.ring.length + pcm.length));
      const keepOld = merged.length - pcm.length;
      if (keepOld > 0) merged.set(this.ring.subarray(this.ring.length - keepOld), 0);
      merged.set(pcm.subarray(Math.max(0, pcm.length - merged.length)), Math.max(0, keepOld));
      this.ring = merged;
    }
    const now = performance.now();
    if (now - this.lastDraw < SCOPE_MIN_REDRAW_MS) return;
    this.lastDraw = now;
    try {
      // Spectrogram on the recent window (shows the waterfall scrolling);
      // frame-aligned taps on the same window so they can find a full frame.
      this.drawSpectrogram(this.ring);
      this.drawConstellation(this.ring);
      this.drawLadder(this.ring);
    } catch (_) {
      // Visualization must never break the decode path.
    }
  },

  // Bypass the throttle and repaint now from the current rolling window.
  drawNow() {
    if (!wasmReady || !this.ring || this.ring.length < SCOPE_FFT) return;
    this.lastDraw = performance.now();
    try {
      this.drawSpectrogram(this.ring);
      this.drawConstellation(this.ring);
      this.drawLadder(this.ring);
    } catch (_) {}
  },

  drawSpectrogram(pcm) {
    const c = $("vizSpectrogram");
    const ctx = c.getContext("2d");
    const bins = spectrogram_bins(SCOPE_FFT);
    const data = spectrogram(pcm, SCOPE_FFT, SCOPE_COLS); // cols*bins in [0,1]
    if (!data || data.length < SCOPE_COLS * bins) return;
    const img = ctx.createImageData(SCOPE_COLS, bins);
    for (let col = 0; col < SCOPE_COLS; col++) {
      for (let b = 0; b < bins; b++) {
        const v = data[col * bins + b];
        // Flip so low frequencies sit at the bottom of the canvas.
        const y = bins - 1 - b;
        const px = (y * SCOPE_COLS + col) * 4;
        const [r, g, bl] = heat(v);
        img.data[px] = r;
        img.data[px + 1] = g;
        img.data[px + 2] = bl;
        img.data[px + 3] = 255;
      }
    }
    // Draw the small image then scale it up to fill the canvas.
    const off = document.createElement("canvas");
    off.width = SCOPE_COLS;
    off.height = bins;
    off.getContext("2d").putImageData(img, 0, 0);
    ctx.imageSmoothingEnabled = false;
    ctx.clearRect(0, 0, c.width, c.height);
    ctx.drawImage(off, 0, 0, c.width, c.height);
  },

  drawConstellation(pcm) {
    const c = $("vizConstellation");
    const ctx = c.getContext("2d");
    const w = c.width;
    const h = c.height;
    ctx.fillStyle = "#06090f";
    ctx.fillRect(0, 0, w, h);
    // Axes.
    ctx.strokeStyle = "#1c2533";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(w / 2, 0);
    ctx.lineTo(w / 2, h);
    ctx.moveTo(0, h / 2);
    ctx.lineTo(w, h / 2);
    ctx.stroke();

    const pts = constellation(this.profile, pcm); // [re0, im0, re1, im1, ...]
    if (!pts || pts.length < 2) return;
    // Normalize to the 99th-percentile magnitude so a few outliers don't shrink
    // the cloud; reference QAM points sit near unity after equalization.
    let max = 0;
    for (let i = 0; i < pts.length; i += 2) {
      const m = Math.hypot(pts[i], pts[i + 1]);
      if (m > max) max = m;
    }
    const scale = max > 1e-6 ? (Math.min(w, h) * 0.42) / max : 1;
    ctx.fillStyle = "#5ad1ff";
    for (let i = 0; i < pts.length; i += 2) {
      const x = w / 2 + pts[i] * scale;
      const y = h / 2 - pts[i + 1] * scale;
      ctx.fillRect(x - 1, y - 1, 2.5, 2.5);
    }
  },

  drawLadder(pcm) {
    const probe = probe_link(this.profile, pcm);
    if (!probe) return;
    const order = probe.qam_order();
    const snr = probe.snr_db();
    $("vizProbe").textContent = `SNR ${snr.toFixed(1)} dB → ${probe.rung_label()}`;
    const rows = $("vizLadder").querySelectorAll(".rung");
    rows.forEach((row) => {
      const ro = Number(row.dataset.order);
      row.classList.toggle("lit", ro <= order);
    });
  },

  // Per-sender progress bars for multi-source receive.
  setSource(id, pct) {
    let row = document.getElementById("src-" + id);
    if (!row) {
      row = document.createElement("div");
      row.id = "src-" + id;
      row.className = "src";
      row.innerHTML = `<span class="name">${id}</span><div class="track"><i></i></div>`;
      $("vizSources").appendChild(row);
    }
    row.querySelector("i").style.width = Math.min(100, pct).toFixed(0) + "%";
  },
};

// Map a normalized [0,1] magnitude to an "inferno-ish" heat color (r,g,b).
function heat(v) {
  const t = Math.max(0, Math.min(1, v));
  // Dark navy -> magenta -> orange -> yellow.
  const r = Math.round(255 * Math.min(1, t * 1.6));
  const g = Math.round(255 * Math.max(0, t * 1.4 - 0.4));
  const b = Math.round(255 * Math.max(0, 0.5 - Math.abs(t - 0.25) * 1.6));
  return [r, g, b];
}

let wasmReady = false;
async function ensureWasm() {
  if (!wasmReady) {
    await init();
    wasmReady = true;
    if (sample_rate() !== SR) {
      console.warn("codec sample rate", sample_rate(), "!= context", SR);
    }
  }
}

// ------------------------------------------------------------ ENCRYPTION -----
//
// Optional E2E layer. The 32-byte session key is derived from a shared
// passphrase (BLAKE3 derive_key, in WASM) so both ends produce identical keys
// without a reverse channel. The 6-digit "safety number" shown to the user is
// derived deterministically from the key bytes; it matches on both sides iff
// the keys match, so a mismatched passphrase is visible at a glance.

// Derive the demo session key from a passphrase, or null if the box is empty.
function deriveKey(pass) {
  const p = (pass || "").trim();
  if (!p) return null;
  return session_key_from_passphrase(p, ENC_SALT); // Uint8Array(32)
}

// 6-digit safety number from the key bytes (display-only). Folds the 32 bytes
// into a number the same way on both ends, so equal keys -> equal digits.
function safetyNumber(key) {
  if (!key) return null;
  let acc = 0;
  for (let i = 0; i < key.length; i++) acc = (acc * 31 + key[i]) % 1000000;
  return acc.toString().padStart(6, "0");
}

// Read the Send card's encryption choice: { key, sas } or null when off/empty.
function sendKey() {
  if (!$("sendEncrypt").checked) return null;
  const key = deriveKey($("sendPass").value);
  return key ? { key, sas: safetyNumber(key) } : null;
}

function recvKey() {
  if (!$("recvEncrypt").checked) return null;
  const key = deriveKey($("recvPass").value);
  return key ? { key, sas: safetyNumber(key) } : null;
}

// ---------------------------------------------------------------- SEND -------

let sendCtx = null;
let sendNode = null;

async function transmit() {
  await ensureWasm();
  const profile = $("sendProfile").value;
  const text = $("sendText").value;
  const file = $("sendFile").files[0];
  const repair = parseInt($("sendRepair").value || "16", 10);
  const enc = sendKey();

  let pcm;
  let label;
  let kind;
  let encrypted = false;

  if (enc) {
    // Encrypted: route BOTH text and file through the keyed stream path (the
    // path with session-key support). The payload is sealed before fountain
    // coding, so the wire carries only ciphertext.
    const bytes = file
      ? new Uint8Array(await file.arrayBuffer())
      : new TextEncoder().encode(text || "hello over sound");
    const what = file ? `${file.name} (${bytes.length} B)` : `"${text || "hello over sound"}"`;
    // Single source/packet stream (no superframe batching) keeps the keyed
    // decode path simple and matches WasmStreamDecoder.set_key + push.
    pcm = encode_stream_encrypted(profile, bytes, repair, 180, DEVICE_ID, enc.key);
    label = `🔒 ${what}`;
    kind = "stream";
    encrypted = true;
    showSas($("sendSas"), $("sendSasDigits"), enc.sas);
    logTo($("sendLog"), `encrypting ${what} — safety number ${enc.sas}`);
  } else if (file) {
    const bytes = new Uint8Array(await file.arrayBuffer());
    const nPackets = stream_packet_count(bytes, repair, 180);
    const batch = adaptive_batch_size(BATCH_SNR_DB, repair);
    const nFrames = Math.ceil(nPackets / Math.max(1, batch));
    logTo(
      $("sendLog"),
      `file "${file.name}" (${bytes.length} B) -> ${nPackets} packets, ${nFrames} superframes (x${batch}), device 0x${DEVICE_ID.toString(16).padStart(4, "0")}`,
    );
    // Stamp packets with this tab's device id so a multi-source receiver can
    // attribute the transfer to us even if another device sends at the same
    // time. Batch them into superframes (one preamble per `batch` packets) to
    // amortize the per-frame preamble — the receiver re-splits each frame.
    pcm = encode_superstream_from(profile, bytes, repair, 180, DEVICE_ID, batch);
    label = `${file.name} (${bytes.length} B, ${nFrames} superframes x${batch})`;
    kind = "stream";
  } else {
    const bytes = new TextEncoder().encode(text || "hello over sound");
    pcm = encode(profile, bytes);
    label = `"${text || "hello over sound"}" (${bytes.length} B)`;
    kind = "message";
  }

  // Post to the same-browser bus so a "Receive on this device" tab can decode
  // directly (no echo-cancellation in the way). Copy the buffer for transfer.
  // `superframe` distinguishes the batched plaintext stream from the keyed
  // single-packet stream so the receiver configures its decoder correctly.
  bus.postMessage({
    profile,
    kind,
    deviceId: DEVICE_ID,
    encrypted,
    superframe: kind === "stream" && !encrypted,
    pcm: pcm.slice(),
  });

  sendCtx = new AudioContext({ sampleRate: SR });
  await sendCtx.resume();
  const buf = sendCtx.createBuffer(1, pcm.length, SR);
  buf.copyToChannel(pcm, 0);
  sendNode = sendCtx.createBufferSource();
  sendNode.buffer = buf;
  sendNode.connect(sendCtx.destination);

  const seconds = (pcm.length / SR).toFixed(1);
  setStatus($("sendStatus"), `transmitting ${label} — ${seconds}s of audio…`);
  $("sendBtn").disabled = true;
  $("sendStop").disabled = false;
  $("sendBar").style.width = "0%";

  const start = sendCtx.currentTime;
  sendNode.start();
  const tick = setInterval(() => {
    if (!sendCtx) return clearInterval(tick);
    const pct = Math.min(100, ((sendCtx.currentTime - start) / (pcm.length / SR)) * 100);
    $("sendBar").style.width = pct.toFixed(0) + "%";
  }, 100);

  sendNode.onended = () => {
    clearInterval(tick);
    $("sendBar").style.width = "100%";
    setStatus($("sendStatus"), "done — sound played.", "ok");
    stopSend();
  };
}

function stopSend() {
  try { sendNode && sendNode.stop(); } catch (_) {}
  if (sendCtx) sendCtx.close();
  sendCtx = null;
  sendNode = null;
  $("sendBtn").disabled = false;
  $("sendStop").disabled = true;
}

// -------------------------------------------------------------- RECEIVE ------

let recvCtx = null;
let recvStream = null;
let recvProc = null;
let recvDecoder = null;
let recvMode = "device";
let recvProfile = "robust";
let recvDone = false;
let recvActive = false;
let recvSources = {};
let busHandler = null;
let recvEnc = null;

// Drain decode failures into the log so "heard a frame but couldn't decode"
// is visible instead of looking dead.
function drainFailures() {
  let f;
  while (recvDecoder && (f = recvDecoder.take_failure())) {
    logTo($("recvLog"), `heard a frame but couldn't decode (${f})`);
  }
}

// Route a freshly-decoded-into decoder's outputs to the UI for the active mode.
function pumpDecoder() {
  drainFailures();
  // When decrypting, the decoder is always a single-source WasmStreamDecoder
  // (regardless of mode), so completion is a single reconstructed payload.
  if (recvEnc) {
    if (recvDecoder.is_complete()) finishEncrypted();
    return;
  }
  if (recvMode === "stream") {
    if (recvDecoder.is_complete()) finishStream();
  } else if (recvMode === "multi" || recvMode === "device") {
    const active = recvDecoder.active_sources();
    if (!recvDone) {
      setStatus($("recvStatus"), `${active} sender(s) in flight — ${recvDecoder.frames_detected()} frames heard…`);
    }
    let done;
    while ((done = recvDecoder.take_completed())) {
      finishMultiSource(done.source_id(), done.payload());
    }
  } else {
    const msg = recvDecoder.take_message();
    if (msg) finishMessage(msg);
  }
}

async function listen() {
  await ensureWasm();
  recvProfile = $("recvProfile").value;
  recvMode = $("recvMode").value;
  recvDone = false;
  recvActive = true;
  recvSources = {};
  recvEnc = recvKey();
  $("recvSources").innerHTML = "";
  $("recvResult").innerHTML = "";
  hideBanner();
  showSas($("recvSas"), $("recvSasDigits"), recvEnc && recvEnc.sas);
  scope.reset(recvProfile);

  // Device mode and multi mode both fan multiple senders into one decoder.
  // Encryption is per-source-keyed and only wired through the single-source
  // stream decoder (which has set_key), so when decrypting we always use a
  // keyed WasmStreamDecoder regardless of the chosen mode's plaintext decoder.
  const useMulti = recvMode === "multi" || recvMode === "device";
  if (recvEnc) {
    recvDecoder = new WasmStreamDecoder(recvProfile);
    recvDecoder.set_key(recvEnc.key);
  } else {
    recvDecoder =
      recvMode === "stream"
        ? new WasmStreamDecoder(recvProfile)
        : useMulti
          ? new WasmMultiStreamDecoder(recvProfile)
          : new WasmDecoder(recvProfile);
  }

  // File/stream transfers are sent as superframes (batched packets behind one
  // preamble) ONLY in the plaintext path; the keyed stream is single-packet, so
  // superframe re-splitting must stay off when decrypting. The one-shot
  // WasmDecoder (plain messages) has no batching and no such setter.
  if (!recvEnc && (recvMode === "stream" || useMulti)) {
    recvDecoder.set_superframes(true);
  }

  if (recvMode === "device") {
    return listenOnDevice();
  }
  return listenOnMic();
}

// Same-laptop path: decode PCM posted by Send tabs over the BroadcastChannel.
// No speaker/mic, so the OS echo canceller can't erase the signal — this is the
// reliable way to see the full encode/decode pipeline on a single machine.
// Senders may post either fountain streams/files (decoded by the multi decoder,
// keyed by device id) or plain text messages (decoded by a one-shot decoder),
// so we keep one of each and dispatch on the posted `kind`.
function listenOnDevice() {
  $("levelMeter").style.display = "none";
  $("chirpMeter").style.display = "none";
  setStatus($("recvStatus"), "ready — transmit from another tab to receive here (no mic).");
  logTo($("recvLog"), `receiving on this device, profile=${recvProfile} (BroadcastChannel)`);

  const msgDecoder = new WasmDecoder(recvProfile);

  busHandler = (ev) => {
    if (!recvActive || recvDone || !recvDecoder) return;
    const { pcm, profile, kind, deviceId, encrypted } = ev.data || {};
    if (!pcm) return;
    if (profile !== recvProfile) {
      logTo($("recvLog"), `ignoring frame from 0x${(deviceId || 0).toString(16)}: profile ${profile} != ${recvProfile}`);
      showBanner(`A sender used the <b>${profile}</b> profile but you're receiving <b>${recvProfile}</b>. Match them.`, "warn");
      return;
    }
    // Encryption mismatch: a sealed stream needs Decrypt on (and vice versa).
    // Without it the decode just silently fails, so say so plainly.
    if (encrypted && !recvEnc) {
      showBanner("This transmission is <b>encrypted</b> — tick <b>Decrypt</b> and enter the sender's passphrase.", "warn");
      return;
    }
    if (!encrypted && recvEnc) {
      showBanner("Decrypt is on but this transmission is <b>not encrypted</b> — untick Decrypt to receive it.", "warn");
      return;
    }
    hideBanner();
    const buf = pcm instanceof Float32Array ? pcm : new Float32Array(pcm);
    if (kind === "message") {
      // Feed in browser-sized blocks to mimic the audio cadence.
      for (let i = 0; i < buf.length; i += 4096) {
        const block = buf.subarray(i, Math.min(i + 4096, buf.length));
        scope.update(block);
        msgDecoder.push(block);
        let f;
        while ((f = msgDecoder.take_failure())) logTo($("recvLog"), `couldn't decode a frame (${f})`);
        const m = msgDecoder.take_message();
        if (m) {
          const text = new TextDecoder().decode(m);
          setStatus($("recvStatus"), `decoded: "${text}"`, "ok");
          $("recvResult").textContent = text;
          logTo($("recvLog"), `message from 0x${(deviceId || 0).toString(16)}: "${text}"`);
        }
      }
    } else {
      // Stream/file (incl. encrypted): a completing transfer runs finish* ->
      // stopRecv(), which frees+nulls recvDecoder mid-buffer. feedStreamBuffer's
      // isLive() check stops feeding the instant that happens, so we never push
      // into a freed decoder (the bug that broke encrypted file transfers and
      // left Stop looking frozen).
      feedStreamBuffer(buf, {
        onBlock: (block) => scope.update(block),
        push: (block) => recvDecoder.push(block),
        pump: pumpDecoder,
        isLive: () => recvActive && !recvDone && !!recvDecoder,
      });
    }
    scope.drawNow();
  };
  bus.addEventListener("message", busHandler);

  $("recvBtn").disabled = true;
  $("recvStop").disabled = false;
}

async function listenOnMic() {
  $("levelMeter").style.display = "block";
  $("chirpMeter").style.display = recvProfile === "ultrasonic" ? "none" : "block";

  let stream;
  try {
    stream = await navigator.mediaDevices.getUserMedia({
      audio: {
        echoCancellation: false,
        noiseSuppression: false,
        autoGainControl: false,
        channelCount: 1,
        sampleRate: SR,
      },
    });
  } catch (e) {
    setStatus($("recvStatus"), "mic permission denied: " + e.message, "err");
    return;
  }
  recvStream = stream;

  // The truth about voice processing: if the browser kept any of it on, the
  // signal is being scrubbed. On one laptop this is fatal — say so loudly.
  const settings = stream.getAudioTracks()[0].getSettings();
  if (settings.echoCancellation || settings.noiseSuppression || settings.autoGainControl) {
    showBanner(
      "Chrome is filtering the mic (" +
        ["echoCancellation", "noiseSuppression", "autoGainControl"]
          .filter((k) => settings[k])
          .join(", ") +
        ") — it erases this signal. On <b>one machine this won't work</b>: use “Receive on this device”, " +
        "or two separate devices with voice processing off.",
      "err",
    );
    setStatus($("recvStatus"), "mic voice-processing is ON — decoding will likely fail", "err");
  } else {
    setStatus($("recvStatus"), "listening (raw capture)…");
  }

  recvCtx = new AudioContext({ sampleRate: SR });
  await recvCtx.resume();
  // Browsers MAY ignore the sampleRate hint and open at the hardware rate
  // (often 44.1 kHz). The codec expects exactly 48 kHz — at any other rate the
  // chirp preamble never matches and nothing decodes (silently). Catch it loud.
  if (recvCtx.sampleRate !== SR) {
    showBanner(
      `Mic AudioContext opened at <b>${recvCtx.sampleRate} Hz</b>, not ${SR} Hz — this device can't capture ` +
        `at the codec rate, so decoding won't work here. Try “Receive on this device”.`,
      "err",
    );
    setStatus($("recvStatus"), `wrong capture rate (${recvCtx.sampleRate} Hz)`, "err");
    await recvCtx.close();
    recvStream.getTracks().forEach((t) => t.stop());
    recvCtx = null;
    recvStream = null;
    return;
  }

  // Loosen acquisition for the weaker over-the-air signal.
  recvDecoder.set_detect_threshold(MIC_DETECT_ABS, MIC_DETECT_RATIO);

  const srcNode = recvCtx.createMediaStreamSource(stream);
  // ScriptProcessor is deprecated but universally available and fine for a demo;
  // a production build would use an AudioWorklet + SharedArrayBuffer.
  recvProc = recvCtx.createScriptProcessor(4096, 1, 1);
  srcNode.connect(recvProc);
  recvProc.connect(recvCtx.destination);

  let silentBlocks = 0;
  recvProc.onaudioprocess = (ev) => {
    // Bail if we've stopped or finished: a queued audio callback can still fire
    // after stopRecv() has torn down the context/decoder, and touching the
    // freed WASM decoder or a closed AudioContext from here crashes the module.
    if (!recvActive || recvDone || !recvDecoder) return;
    // Copy out of the Web Audio buffer: the view is backed by memory Web Audio
    // owns and reuses, and passing it straight into WASM risks a detached
    // buffer if the WASM heap grows mid-copy.
    const input = ev.inputBuffer.getChannelData(0).slice();

    // Input-level meter: instantly shows whether ANY audio is arriving.
    let sum = 0;
    for (let i = 0; i < input.length; i++) sum += input[i] * input[i];
    const rms = Math.sqrt(sum / input.length);
    const levelPct = Math.min(100, rms * 300).toFixed(0);
    $("levelBar").style.width = levelPct + "%";
    $("levelVal").textContent = rms.toFixed(4);
    if (rms < 1e-4) {
      silentBlocks++;
      if (silentBlocks === 12) {
        showBanner(
          "Mic input is silent. Check the OS input device/permission — or, on one laptop, " +
            "the echo canceller is erasing the signal. Use “Receive on this device”.",
          "warn",
        );
      }
    } else {
      silentBlocks = 0;
    }

    // Chirp meter: shows the preamble correlation even before a full decode.
    if (recvProfile !== "ultrasonic") {
      const peak = chirp_strength(recvProfile, input);
      $("chirpBar").style.width = Math.min(100, peak * 100).toFixed(0) + "%";
      $("chirpVal").textContent = peak.toFixed(3);
    }

    recvDecoder.push(input);
    pumpDecoder();
    scope.update(input);
  };

  $("recvBtn").disabled = true;
  $("recvStop").disabled = false;
  logTo($("recvLog"), `listening on mic, profile=${recvProfile}, mode=${recvMode}`);
}

function finishStream() {
  const bytes = recvDecoder.take();
  if (!bytes) return;
  recvDone = true;
  $("recvBar").style.width = "100%";
  setStatus($("recvStatus"), `received ${bytes.length} bytes!`, "ok");
  offerDownload(bytes);
  stopRecv();
}

// Encrypted transfers come back as one reconstructed (decrypted) payload. We
// don't know if it was text or a file, so show printable UTF-8 inline and offer
// a download otherwise. A wrong passphrase makes the AEAD open() fail, so the
// transport never completes — surfaced via the decode-failure log, not here.
function finishEncrypted() {
  const bytes = recvDecoder.take();
  if (!bytes) return;
  recvDone = true;
  $("recvBar").style.width = "100%";
  const text = tryDecodeText(bytes);
  if (text !== null) {
    setStatus($("recvStatus"), `decrypted: "${text}"`, "ok");
    $("recvResult").textContent = text;
  } else {
    setStatus($("recvStatus"), `decrypted ${bytes.length} bytes!`, "ok");
    offerDownload(bytes);
  }
  logTo($("recvLog"), `decrypted ${bytes.length} B (safety number ${recvEnc.sas})`);
  stopRecv();
}

// Decode bytes as UTF-8 iff they're valid and printable (no control chars other
// than tab/newline), else return null so the caller treats them as a file.
function tryDecodeText(bytes) {
  try {
    const s = new TextDecoder("utf-8", { fatal: true }).decode(bytes);
    // eslint-disable-next-line no-control-regex
    if (/[\u0000-\u0008\u000e-\u001f]/.test(s)) return null;
    return s;
  } catch (_) {
    return null;
  }
}

function finishMessage(msg) {
  recvDone = true;
  const text = new TextDecoder().decode(msg);
  setStatus($("recvStatus"), `decoded: "${text}"`, "ok");
  $("recvResult").textContent = text;
  stopRecv();
}

// Loopback self-test: encode the current Send inputs and feed the PCM straight
// into the decoder (no speaker/mic), proving the codec path end-to-end in any
// browser — including sandboxes with no microphone. This is NOT over-the-air;
// it isolates the DSP/transport from the Web Audio capture leg.
async function loopback() {
  await ensureWasm();
  const profile = $("sendProfile").value;
  const file = $("sendFile").files[0];
  const enc = sendKey();
  setStatus($("recvStatus"), "running loopback (no mic)…");
  $("recvResult").textContent = "";
  scope.reset(profile);

  // Encrypted loopback: seal -> fountain -> decode -> open, proving the keyed
  // path end-to-end. Uses the same passphrase-derived key on both ends.
  if (enc) {
    showSas($("sendSas"), $("sendSasDigits"), enc.sas);
    const bytes = file
      ? new Uint8Array(await file.arrayBuffer())
      : new TextEncoder().encode($("sendText").value || "hello over sound");
    const repair = parseInt($("sendRepair").value || "16", 10);
    const pcm = encode_stream_encrypted(profile, bytes, repair, 180, DEVICE_ID, enc.key);
    const dec = new WasmStreamDecoder(profile);
    dec.set_key(enc.key);
    for (let i = 0; i < pcm.length; i += 4096) {
      const block = pcm.subarray(i, Math.min(i + 4096, pcm.length));
      scope.update(block);
      dec.push(block);
      if (dec.is_complete()) break;
    }
    scope.drawNow();
    const got = dec.take();
    if (got && got.length === bytes.length) {
      const text = tryDecodeText(got);
      if (text !== null) {
        setStatus($("recvStatus"), `encrypted loopback OK — decrypted "${text}" (safety ${enc.sas})`, "ok");
        $("recvResult").textContent = text;
      } else {
        setStatus($("recvStatus"), `encrypted loopback OK — ${got.length} B (safety ${enc.sas})`, "ok");
        offerDownload(got);
      }
    } else {
      setStatus($("recvStatus"), "encrypted loopback FAILED — payload not recovered", "err");
    }
    return;
  }

  if (file) {
    const bytes = new Uint8Array(await file.arrayBuffer());
    const repair = parseInt($("sendRepair").value || "16", 10);
    const batch = adaptive_batch_size(BATCH_SNR_DB, repair);
    const pcm = encode_superstream_from(profile, bytes, repair, 180, DEVICE_ID, batch);
    const dec = new WasmStreamDecoder(profile);
    dec.set_superframes(true);
    for (let i = 0; i < pcm.length; i += 4096) {
      const block = pcm.subarray(i, Math.min(i + 4096, pcm.length));
      scope.update(block);
      dec.push(block);
      if (dec.is_complete()) break;
    }
    scope.drawNow();
    const got = dec.take();
    if (got && got.length === bytes.length) {
      setStatus($("recvStatus"), `loopback OK — reconstructed ${got.length} B file`, "ok");
      offerDownload(got);
    } else {
      setStatus($("recvStatus"), "loopback FAILED — file not reconstructed", "err");
    }
    return;
  }

  const text = $("sendText").value || "hello over sound";
  const bytes = new TextEncoder().encode(text);
  const pcm = encode(profile, bytes);
  const dec = new WasmDecoder(profile);
  for (let i = 0; i < pcm.length; i += 4096) {
    const block = pcm.subarray(i, Math.min(i + 4096, pcm.length));
    scope.update(block);
    dec.push(block);
  }
  scope.drawNow();
  const msg = dec.take_message();
  if (msg) {
    const decoded = new TextDecoder().decode(msg);
    setStatus($("recvStatus"), `loopback OK — decoded "${decoded}"`, "ok");
    $("recvResult").textContent = decoded;
  } else {
    setStatus($("recvStatus"), "loopback FAILED — no message decoded", "err");
  }
}

// Multi-source mode keeps listening: each completed sender adds a download row
// keyed by its device id, so several devices can AirDrop into the same room.
function finishMultiSource(sourceId, bytes) {
  const id = "0x" + sourceId.toString(16).padStart(4, "0");
  scope.setSource(id, 100);
  if (recvSources[id]) return; // already delivered
  recvSources[id] = bytes;
  const blob = new Blob([bytes], { type: "application/octet-stream" });
  const url = URL.createObjectURL(blob);
  const row = document.createElement("div");
  row.style.marginTop = "8px";
  row.innerHTML = `device ${id}: <a class="dl" href="${url}" download="received-${id}.bin">⬇ ${bytes.length} B</a>`;
  $("recvSources").appendChild(row);
  logTo($("recvLog"), `device ${id} complete (${bytes.length} B)`);
}

function offerDownload(bytes) {
  const blob = new Blob([bytes], { type: "application/octet-stream" });
  const url = URL.createObjectURL(blob);
  $("recvResult").innerHTML =
    `<a class="dl" href="${url}" download="received.bin">⬇ download received file (${bytes.length} B)</a>`;
}

function stopRecv() {
  // Mark inactive first so any queued audio/bus callback bails before it can
  // touch a torn-down context or a freed decoder.
  recvActive = false;
  if (recvProc) {
    recvProc.onaudioprocess = null;
    recvProc.disconnect();
  }
  if (recvStream) recvStream.getTracks().forEach((t) => t.stop());
  if (recvCtx) {
    // close() returns a promise; ignore late errors if it's already closing.
    try { recvCtx.close(); } catch (_) {}
  }
  if (busHandler) {
    bus.removeEventListener("message", busHandler);
    busHandler = null;
  }
  // Free the WASM decoder so a fresh Listen starts clean and a stray callback
  // can't push into a half-freed object. free() is idempotent-safe to guard.
  if (recvDecoder) {
    try { recvDecoder.free(); } catch (_) {}
    recvDecoder = null;
  }
  recvProc = null;
  recvStream = null;
  recvCtx = null;
  $("levelMeter").style.display = "none";
  $("chirpMeter").style.display = "none";
  $("recvBtn").disabled = false;
  $("recvStop").disabled = true;
}

$("sendBtn").addEventListener("click", () => transmit().catch((e) => setStatus($("sendStatus"), e.message, "err")));
$("sendStop").addEventListener("click", stopSend);
$("recvBtn").addEventListener("click", () => listen().catch((e) => setStatus($("recvStatus"), e.message, "err")));
$("recvStop").addEventListener("click", stopRecv);
$("loopbackBtn").addEventListener("click", () => loopback().catch((e) => setStatus($("recvStatus"), e.message, "err")));

// Encryption toggles: reveal the passphrase box and live-preview the safety
// number as the user types, so two people can compare digits before sending.
function wireEncToggle(checkId, bodyId, passId, sasBox, sasDigits) {
  const refresh = async () => {
    const on = $(checkId).checked;
    $(bodyId).hidden = !on;
    if (!on) return showSas($(sasBox), $(sasDigits), null);
    try {
      await ensureWasm();
      const key = deriveKey($(passId).value);
      showSas($(sasBox), $(sasDigits), safetyNumber(key));
    } catch (_) {
      showSas($(sasBox), $(sasDigits), null);
    }
  };
  $(checkId).addEventListener("change", refresh);
  $(passId).addEventListener("input", refresh);
}
wireEncToggle("sendEncrypt", "sendEncBody", "sendPass", "sendSas", "sendSasDigits");
wireEncToggle("recvEncrypt", "recvEncBody", "recvPass", "recvSas", "recvSasDigits");

// Drag-and-drop a file anywhere on the Send card to queue it for transmission.
const sendCard = document.getElementById("sendCard");
["dragenter", "dragover"].forEach((ev) =>
  sendCard.addEventListener(ev, (e) => {
    e.preventDefault();
    sendCard.classList.add("dragging");
  }),
);
["dragleave", "drop"].forEach((ev) =>
  sendCard.addEventListener(ev, (e) => {
    e.preventDefault();
    sendCard.classList.remove("dragging");
  }),
);
sendCard.addEventListener("drop", (e) => {
  const file = e.dataTransfer.files[0];
  if (!file) return;
  const dt = new DataTransfer();
  dt.items.add(file);
  $("sendFile").files = dt.files;
  logTo($("sendLog"), `dropped "${file.name}" (${file.size} B) — press Transmit`);
  setStatus($("sendStatus"), `ready: ${file.name}`, "ok");
});
