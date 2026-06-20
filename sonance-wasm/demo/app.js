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
  encode_stream,
  encode_stream_from,
  stream_packet_count,
  chirp_strength,
  WasmDecoder,
  WasmStreamDecoder,
  WasmMultiStreamDecoder,
} from "./pkg/sonance_wasm.js";

const SR = 48000;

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

// ---------------------------------------------------------------- SEND -------

let sendCtx = null;
let sendNode = null;

async function transmit() {
  await ensureWasm();
  const profile = $("sendProfile").value;
  const text = $("sendText").value;
  const file = $("sendFile").files[0];
  const repair = parseInt($("sendRepair").value || "16", 10);

  let pcm;
  let label;
  let kind;
  if (file) {
    const bytes = new Uint8Array(await file.arrayBuffer());
    const nPackets = stream_packet_count(bytes, repair, 180);
    logTo(
      $("sendLog"),
      `file "${file.name}" (${bytes.length} B) -> ${nPackets} frames, device 0x${DEVICE_ID.toString(16).padStart(4, "0")}`,
    );
    // Stamp packets with this tab's device id so a multi-source receiver can
    // attribute the transfer to us even if another device sends at the same time.
    pcm = encode_stream_from(profile, bytes, repair, 180, DEVICE_ID);
    label = `${file.name} (${bytes.length} B, ${nPackets} frames)`;
    kind = "stream";
  } else {
    const bytes = new TextEncoder().encode(text || "hello over sound");
    pcm = encode(profile, bytes);
    label = `"${text || "hello over sound"}" (${bytes.length} B)`;
    kind = "message";
  }

  // Post to the same-browser bus so a "Receive on this device" tab can decode
  // directly (no echo-cancellation in the way). Copy the buffer for transfer.
  bus.postMessage({ profile, kind, deviceId: DEVICE_ID, pcm: pcm.slice() });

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
let recvSources = {};
let busHandler = null;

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
  recvSources = {};
  $("recvSources").innerHTML = "";
  $("recvResult").innerHTML = "";
  hideBanner();

  // Device mode and multi mode both fan multiple senders into one decoder.
  const useMulti = recvMode === "multi" || recvMode === "device";
  recvDecoder =
    recvMode === "stream"
      ? new WasmStreamDecoder(recvProfile)
      : useMulti
        ? new WasmMultiStreamDecoder(recvProfile)
        : new WasmDecoder(recvProfile);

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
    if (recvDone) return;
    const { pcm, profile, kind, deviceId } = ev.data || {};
    if (!pcm) return;
    if (profile !== recvProfile) {
      logTo($("recvLog"), `ignoring frame from 0x${(deviceId || 0).toString(16)}: profile ${profile} != ${recvProfile}`);
      showBanner(`A sender used the <b>${profile}</b> profile but you're receiving <b>${recvProfile}</b>. Match them.`, "warn");
      return;
    }
    hideBanner();
    const buf = pcm instanceof Float32Array ? pcm : new Float32Array(pcm);
    // Feed in browser-sized blocks to mimic the audio cadence.
    for (let i = 0; i < buf.length; i += 4096) {
      const block = buf.subarray(i, Math.min(i + 4096, buf.length));
      if (kind === "message") {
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
      } else {
        recvDecoder.push(block);
        pumpDecoder();
      }
    }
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
    if (recvDone) return;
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
  setStatus($("recvStatus"), "running loopback (no mic)…");
  $("recvResult").textContent = "";

  if (file) {
    const bytes = new Uint8Array(await file.arrayBuffer());
    const repair = parseInt($("sendRepair").value || "16", 10);
    const pcm = encode_stream_from(profile, bytes, repair, 180, DEVICE_ID);
    const dec = new WasmStreamDecoder(profile);
    for (let i = 0; i < pcm.length; i += 4096) {
      dec.push(pcm.subarray(i, Math.min(i + 4096, pcm.length)));
      if (dec.is_complete()) break;
    }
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
    dec.push(pcm.subarray(i, Math.min(i + 4096, pcm.length)));
  }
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
  if (recvProc) recvProc.disconnect();
  if (recvStream) recvStream.getTracks().forEach((t) => t.stop());
  if (recvCtx) recvCtx.close();
  if (busHandler) {
    bus.removeEventListener("message", busHandler);
    busHandler = null;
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
