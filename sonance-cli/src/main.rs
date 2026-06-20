//! sonance CLI — `send` / `recv` / `probe` / `fieldtest`.
//!
//! A thin demo binary over the `Sender`/`Receiver` wrappers. Audio goes to/from
//! either a WAV file (`--wav PATH`, always available, great for piping through
//! the channel simulator or sharing repros) or the default sound device (live,
//! the real over-the-air demo).
//!
//! Examples:
//!   sonance send "hello over sound"            # play over the speaker
//!   sonance send --wav out.wav "hello"          # render to a WAV file
//!   sonance send --file payload.bin             # send raw bytes from a file
//!   sonance recv                                # listen on the mic until decoded
//!   sonance recv --wav out.wav                  # decode a WAV file
//!   sonance recv --out got.bin --wav out.wav    # write decoded bytes to a file
//!   sonance probe                               # report audio devices + config
//!   sonance fieldtest                           # over-the-air loopback measurement
//!
//! Profiles: --profile balanced|robust|cable|ultrasonic|auto (default balanced).

use std::process::ExitCode;

use sonance::audio::cpal_io::{CpalSink, CpalSource};
use sonance::audio::{
    AudioSink, AudioSource, MockSink, MockSource, ResamplingSink, ResamplingSource, WavSink,
    WavSource,
};
use sonance::{Decoder, Event, Profile, Receiver, Sender};

const FS: u32 = 48_000;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() {
        usage();
        return ExitCode::FAILURE;
    }

    let cmd = args[0].as_str();
    let rest = &args[1..];
    let result = match cmd {
        "send" => cmd_send(rest),
        "recv" => cmd_recv(rest),
        "probe" => cmd_probe(rest),
        "fieldtest" => cmd_fieldtest(rest),
        "-h" | "--help" | "help" => {
            usage();
            Ok(())
        }
        other => Err(format!("unknown command '{other}'")),
    };

    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}

fn usage() {
    eprintln!(
        "sonance — data over sound\n\n\
         USAGE:\n\
         \x20 sonance send [--profile P] [--wav FILE] [--file FILE | TEXT...]\n\
         \x20 sonance recv [--profile P] [--wav FILE] [--out FILE]\n\
         \x20 sonance probe\n\
         \x20 sonance fieldtest [--profile P] [--trials N] [--sizes a,b,c]\n\
         \x20\x20\x20\x20\x20\x20\x20\x20\x20\x20\x20\x20\x20\x20[--gap-ms MS] [--capture-dir DIR] [--json]\n\n\
         PROFILES: balanced (default), robust, cable, ultrasonic, auto, fast, fastwide\n\n\
         If --wav is omitted, send plays over the speaker and recv listens on the mic.\n\
         fieldtest plays a seeded corpus out the speaker and records it back on the\n\
         mic (single-machine loopback), then reports PER / goodput / estimated SNR.\n\
         Disable OS voice processing (AEC/NS/AGC) for reliable live capture."
    );
}

/// Pull `--flag VALUE` out of args, returning the value if present.
fn take_opt(args: &mut Vec<String>, flag: &str) -> Option<String> {
    if let Some(i) = args.iter().position(|a| a == flag) {
        if i + 1 < args.len() {
            let val = args.remove(i + 1);
            args.remove(i);
            return Some(val);
        }
    }
    None
}

fn parse_profile(args: &mut Vec<String>) -> Result<Profile, String> {
    // Default to Balanced when --profile is omitted; otherwise defer to the
    // single core name parser (which errors on unknown names).
    match take_opt(args, "--profile") {
        None => Ok(Profile::Balanced),
        Some(name) => name.parse(),
    }
}

/// `send`: encode TEXT (or `--file FILE`) to PCM and either render it to a WAV
/// (`--wav PATH`) or play it over the default output device. Resamples the
/// 48 kHz codec output to the device rate when they differ.
fn cmd_send(args: &[String]) -> Result<(), String> {
    let mut args = args.to_vec();
    let profile = parse_profile(&mut args)?;
    let wav = take_opt(&mut args, "--wav");
    let file = take_opt(&mut args, "--file");

    let payload: Vec<u8> = if let Some(path) = file {
        std::fs::read(&path).map_err(|e| format!("reading {path}: {e}"))?
    } else if !args.is_empty() {
        args.join(" ").into_bytes()
    } else {
        return Err("nothing to send: provide TEXT or --file FILE".into());
    };

    eprintln!(
        "sending {} bytes with {:?} profile{}",
        payload.len(),
        profile,
        wav.as_ref().map(|w| format!(" -> {w}")).unwrap_or_default()
    );

    if let Some(path) = wav {
        let sink = WavSink::create(&path, FS).map_err(|e| e.to_string())?;
        let mut tx = Sender::new(profile, sink);
        tx.send(&payload).map_err(|e| e.to_string())?;
        tx.into_sink().finalize().map_err(|e| e.to_string())?;
        eprintln!("wrote {path}");
    } else {
        let sink = CpalSink::open_default().map_err(|e| e.to_string())?;
        if sink.sample_rate() != FS {
            eprintln!(
                "output device runs at {} Hz; resampling the {FS} Hz codec output to match",
                sink.sample_rate()
            );
            let mut tx = Sender::new(profile, ResamplingSink::new(sink, FS));
            tx.send(&payload).map_err(|e| e.to_string())?;
        } else {
            let mut tx = Sender::new(profile, sink);
            tx.send(&payload).map_err(|e| e.to_string())?;
        }
        eprintln!("done playing");
    }
    Ok(())
}

/// `recv`: decode a message from a WAV file (`--wav PATH`, one-shot) or by
/// listening on the default input device until a frame decodes. Writes the
/// bytes to `--out FILE` if given, otherwise to stdout with a stderr preview.
fn cmd_recv(args: &[String]) -> Result<(), String> {
    let mut args = args.to_vec();
    let profile = parse_profile(&mut args)?;
    let wav = take_opt(&mut args, "--wav");
    let out = take_opt(&mut args, "--out");

    let decoded: Option<Vec<u8>> = if let Some(path) = wav {
        let src = WavSource::open(&path).map_err(|e| e.to_string())?;
        let mut rx = Receiver::new(profile, src);
        rx.recv_blocking().map_err(|e| e.to_string())?
    } else {
        let src = CpalSource::open_default().map_err(|e| e.to_string())?;
        if rx_warn_raw(&src) {
            eprintln!(
                "warning: capture is NOT raw — disable OS echo-cancel / noise-suppression / \
                 auto-gain for reliable decoding"
            );
        }
        eprintln!("listening on the default input device (Ctrl-C to stop)...");
        if src.sample_rate() != FS {
            eprintln!(
                "input device runs at {} Hz; resampling capture to the {FS} Hz codec rate",
                src.sample_rate()
            );
            recv_loop(Receiver::new(profile, ResamplingSource::new(src, FS)))?
        } else {
            recv_loop(Receiver::new(profile, src))?
        }
    };

    match decoded {
        Some(bytes) => {
            eprintln!("decoded {} bytes", bytes.len());
            if let Some(path) = out {
                std::fs::write(&path, &bytes).map_err(|e| format!("writing {path}: {e}"))?;
                eprintln!("wrote {path}");
            } else {
                // Bytes to stdout; lossy-print a preview to stderr.
                use std::io::Write;
                std::io::stdout()
                    .write_all(&bytes)
                    .map_err(|e| e.to_string())?;
                eprintln!("(preview: {:?})", String::from_utf8_lossy(&bytes));
            }
            Ok(())
        }
        None => Err("no message decoded".into()),
    }
}

/// True when the input device reports non-raw capture (OS AEC/NS/AGC on), which
/// mangles the modem signal — worth warning the user about before listening.
fn rx_warn_raw(src: &CpalSource) -> bool {
    matches!(src.raw_capture(), Some(false))
}

/// Block on a live `Receiver`, polling at 50 Hz until a message decodes.
fn recv_loop<S: AudioSource>(mut rx: Receiver<S>) -> Result<Option<Vec<u8>>, String> {
    loop {
        match rx.poll() {
            Ok(Some(msg)) => break Ok(Some(msg)),
            Ok(None) => std::thread::sleep(std::time::Duration::from_millis(20)),
            Err(e) => return Err(e.to_string()),
        }
    }
}

/// `probe`: report the codec rate and available audio devices, sample ~0.5 s of
/// mic input for an RMS level check, and run a hardware-free codec self-test
/// through the mock loopback so the build is verified even with no audio I/O.
fn cmd_probe(args: &[String]) -> Result<(), String> {
    let _ = args;
    // Report the codec's expected rate and the available audio devices, and a
    // rough live input level so the user can sanity-check their mic.
    eprintln!("sonance probe");
    eprintln!("codec sample rate: {FS} Hz");

    match CpalSink::open_default() {
        Ok(s) => eprintln!("output device: ok ({} Hz)", s.sample_rate()),
        Err(e) => eprintln!("output device: unavailable ({e})"),
    }

    match CpalSource::open_default() {
        Ok(mut src) => {
            eprintln!(
                "input device: ok ({} Hz, raw_capture={:?})",
                src.sample_rate(),
                src.raw_capture()
            );
            // Sample ~0.5 s and report RMS so the user can confirm the mic works.
            std::thread::sleep(std::time::Duration::from_millis(500));
            let mut buf = vec![0.0f32; FS as usize];
            let n = src.read(&mut buf).map_err(|e| e.to_string())?;
            let rms = if n > 0 {
                (buf[..n].iter().map(|v| v * v).sum::<f32>() / n as f32).sqrt()
            } else {
                0.0
            };
            eprintln!("input level (0.5s RMS over {n} samples): {rms:.4}");
            if src.raw_capture() == Some(false) {
                eprintln!(
                    "note: OS voice processing is likely ON — disable AEC/NS/AGC for best results"
                );
            }
        }
        Err(e) => eprintln!("input device: unavailable ({e})"),
    }

    // A tiny self-check that the codec round-trips through the mock loopback,
    // so `probe` confirms the build is wired correctly even with no hardware.
    let mut tx = Sender::new(Profile::Balanced, MockSink::new(FS));
    tx.send(b"probe-selftest").map_err(|e| e.to_string())?;
    let pcm = tx.into_sink().take();
    let mut rx = Receiver::new(Profile::Balanced, MockSource::new(FS, pcm));
    let ok = rx.recv_blocking().map_err(|e| e.to_string())? == Some(b"probe-selftest".to_vec());
    eprintln!(
        "codec self-test (mock loopback): {}",
        if ok { "PASS" } else { "FAIL" }
    );
    Ok(())
}

// ---------------------------------------------------------------------------
// fieldtest: single-machine over-the-air loopback measurement.
//
// Plays a seeded corpus out the real speaker, records it back on the mic, then
// decodes and scores it — the real-hardware counterpart to the `sonance-sim`
// sweeps in `xtask`. Everything below the `cmd_fieldtest` driver is pure
// (hardware-free) so it can be unit-tested without a sound card.
// ---------------------------------------------------------------------------

/// Deterministic, position-keyed payload of `len` bytes. Mirrors the in-tree
/// idiom used by the `xtask` sweeps (`measure_rung_payload`), so the bytes are
/// known at decode time for exact scoring and reproducible across runs.
fn seeded_payload(len: usize) -> Vec<u8> {
    (0..len)
        .map(|i| (i as u8).wrapping_mul(31).wrapping_add(7))
        .collect()
}

/// How a single captured trial decoded, separating the three real-world
/// outcomes the integrity contract cares about.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TrialOutcome {
    /// A frame decoded and the bytes matched the known payload.
    Success,
    /// A frame was detected but failed CRC/LDPC (clean failure — never silent),
    /// or decoded to the wrong bytes (which the CRC should make impossible, but
    /// we still classify defensively rather than call it a success).
    SyncedButFailed,
    /// No frame was even detected in the capture (the chirp matched filter never
    /// fired) — a sync failure, distinct from a FEC failure.
    NoSync,
}

/// Decode a captured PCM buffer against the known `expected` payload and
/// classify the outcome. Pushes the whole buffer into a fresh `Decoder`,
/// flushes, and drains events: a matching `Decoded` is a success, any other
/// event means we synced but failed, and no event at all means no sync.
fn score_capture(profile: Profile, capture: &[f32], expected: &[u8]) -> TrialOutcome {
    let mut dec = Decoder::new(profile);
    dec.push(capture);
    dec.flush();
    let mut synced = false;
    while let Some(ev) = dec.next_event() {
        synced = true;
        if let Event::Decoded(msg) = ev {
            if msg == expected {
                return TrialOutcome::Success;
            }
        }
    }
    if synced {
        TrialOutcome::SyncedButFailed
    } else {
        TrialOutcome::NoSync
    }
}

/// Root-mean-square of a slice (0.0 for an empty slice).
fn rms(x: &[f32]) -> f32 {
    if x.is_empty() {
        return 0.0;
    }
    (x.iter().map(|v| v * v).sum::<f32>() / x.len() as f32).sqrt()
}

/// Estimate an *observed* SNR (dB) from a capture by comparing the RMS during a
/// leading silence window to the RMS over the rest of the capture. This is a
/// crude signal+noise-to-noise ratio (the mic never hears pure signal), not a
/// true Es/N0, so it is reported as an estimate only and is not directly
/// comparable to the simulator's dialed `snr_db`. Returns `None` when the
/// silence window is too short or the noise floor is effectively zero.
fn estimate_snr_db(capture: &[f32], silence_samples: usize) -> Option<f32> {
    if capture.len() <= silence_samples || silence_samples == 0 {
        return None;
    }
    let noise = rms(&capture[..silence_samples]);
    let signal = rms(&capture[silence_samples..]);
    if noise <= f32::EPSILON || signal <= noise {
        return None;
    }
    Some(20.0 * (signal / noise).log10())
}

/// Aggregated result for one payload size across all trials.
#[derive(Debug, Clone)]
struct SizeResult {
    size: usize,
    trials: u32,
    /// Trials that decoded byte-exact.
    decoded: u32,
    /// Trials where the chirp synced (decoded successfully *or* failed cleanly).
    synced: u32,
    /// Mean delivered goodput (bits/sec) over the trials, including failures
    /// (failed trials contribute 0), using the per-frame time-on-air.
    goodput_bps: f32,
    /// Mean of the per-trial estimated SNRs that could be measured.
    est_snr_db: Option<f32>,
}

impl SizeResult {
    fn per(&self) -> f32 {
        if self.trials == 0 {
            return 1.0;
        }
        1.0 - (self.decoded as f32 / self.trials as f32)
    }

    fn sync_rate(&self) -> f32 {
        if self.trials == 0 {
            return 0.0;
        }
        self.synced as f32 / self.trials as f32
    }
}

/// Build the JSON report by hand (no serde — matches the `xtask` `build_json`
/// convention so the output drops into the same results tooling).
fn build_fieldtest_json(profile: Profile, results: &[SizeResult]) -> String {
    let mut s = String::from("{\n");
    s.push_str(&format!("  \"profile\": \"{}\",\n", profile.name()));
    s.push_str("  \"points\": [\n");
    for (i, r) in results.iter().enumerate() {
        let snr = match r.est_snr_db {
            Some(v) => format!("{v:.1}"),
            None => "null".to_string(),
        };
        s.push_str(&format!(
            "    {{ \"size_bytes\": {}, \"trials\": {}, \"decoded\": {}, \"per\": {:.4}, \
             \"sync_rate\": {:.4}, \"goodput_bps\": {:.1}, \"est_snr_db\": {} }}{}\n",
            r.size,
            r.trials,
            r.decoded,
            r.per(),
            r.sync_rate(),
            r.goodput_bps,
            snr,
            if i + 1 < results.len() { "," } else { "" }
        ));
    }
    s.push_str("  ]\n}\n");
    s
}

/// Drain whatever the mic source currently has into `capture`, growing it.
fn drain_mic(src: &mut dyn AudioSource, scratch: &mut [f32], capture: &mut Vec<f32>) {
    // Pull until the device ring is momentarily empty (read returns 0). A live
    // cpal source never returns `Ended`, so we stop on 0 / error.
    loop {
        match src.read(scratch) {
            Ok(0) => break,
            Ok(n) => capture.extend_from_slice(&scratch[..n]),
            Err(_) => break,
        }
    }
}

/// Play `pcm` out `sink` while concurrently draining `src` into the returned
/// capture buffer, then keep recording for `tail` samples so the room's reverb
/// tail (and the device output buffer) is captured. Single-threaded: cpal
/// streams are `!Send` on some platforms, so we interleave writes and reads on
/// one thread, relying on `CpalSink`'s internal back-pressure to pace playback.
///
/// Returns `(capture, lead_samples)` where `lead_samples` is the count of
/// leading mic samples recorded before playback began — the noise-floor
/// reference for [`estimate_snr_db`].
fn play_and_record(
    sink: &mut dyn AudioSink,
    src: &mut dyn AudioSource,
    pcm: &[f32],
    tail: usize,
) -> Result<(Vec<f32>, usize), String> {
    let mut capture: Vec<f32> = Vec::with_capacity(pcm.len() + tail);
    let mut scratch = vec![0.0f32; 8192];

    // Record a short leading window of pure room noise first, so SNR estimation
    // has a noise-floor reference before any signal plays.
    let lead_deadline = std::time::Instant::now() + std::time::Duration::from_millis(50);
    while std::time::Instant::now() < lead_deadline {
        drain_mic(src, &mut scratch, &mut capture);
        std::thread::sleep(std::time::Duration::from_millis(2));
    }
    let lead_samples = capture.len();

    // Write playback in chunks, draining the mic between chunks so capture and
    // playback proceed together.
    let chunk = (sink.sample_rate() as usize / 50).max(256); // ~20 ms per chunk
    let mut off = 0;
    while off < pcm.len() {
        let end = (off + chunk).min(pcm.len());
        let mut written = 0;
        while written < end - off {
            written += sink
                .write(&pcm[off + written..end])
                .map_err(|e| e.to_string())?;
        }
        off = end;
        drain_mic(src, &mut scratch, &mut capture);
    }
    // Ensure everything has actually left the device, then record the tail.
    sink.flush().map_err(|e| e.to_string())?;

    let tail_ms = (tail as u64 * 1000) / src.sample_rate().max(1) as u64;
    let tail_deadline = std::time::Instant::now() + std::time::Duration::from_millis(tail_ms);
    while std::time::Instant::now() < tail_deadline {
        drain_mic(src, &mut scratch, &mut capture);
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
    drain_mic(src, &mut scratch, &mut capture);

    Ok((capture, lead_samples))
}

/// Parse a comma-separated list of payload sizes (e.g. `64,256,1024`).
fn parse_sizes(spec: &str) -> Result<Vec<usize>, String> {
    spec.split(',')
        .map(|s| {
            s.trim()
                .parse::<usize>()
                .map_err(|_| format!("invalid size '{s}' in --sizes"))
        })
        .collect()
}

/// `fieldtest`: single-machine over-the-air loopback measurement. Plays a
/// seeded corpus out the speaker, records it on the mic, decodes, and reports
/// PER / goodput / estimated SNR per payload size. The honest, real-hardware
/// counterpart to the `sonance-sim` sweeps.
fn cmd_fieldtest(args: &[String]) -> Result<(), String> {
    let mut args = args.to_vec();
    let profile = parse_profile(&mut args)?;
    let trials: u32 = match take_opt(&mut args, "--trials") {
        Some(v) => v.parse().map_err(|_| "invalid --trials".to_string())?,
        None => 10,
    };
    let sizes = match take_opt(&mut args, "--sizes") {
        Some(v) => parse_sizes(&v)?,
        None => vec![64, 256, 1024],
    };
    let gap_ms: u64 = match take_opt(&mut args, "--gap-ms") {
        Some(v) => v.parse().map_err(|_| "invalid --gap-ms".to_string())?,
        None => 400,
    };
    let capture_dir = take_opt(&mut args, "--capture-dir");
    let json = args.iter().any(|a| a == "--json");

    // Open both real devices. We wrap each in the resampler when the device rate
    // differs from the 48 kHz codec rate, exactly as send/recv do.
    let mut sink = open_loopback_sink()?;
    let mut src = open_loopback_source()?;

    if !json {
        eprintln!(
            "fieldtest: profile={:?} trials={} sizes={:?} gap={}ms",
            profile, trials, sizes, gap_ms
        );
        eprintln!("playing the seeded corpus out the speaker and recording the mic...");
        eprintln!("(single machine: keep the speaker audible to the mic; quiet room helps)");
    }

    let tail = (gap_ms * FS as u64 / 1000) as usize;
    let mut results = Vec::with_capacity(sizes.len());

    for &size in &sizes {
        let payload = seeded_payload(size);
        // Encode once (deterministic); the same PCM is replayed each trial.
        let pcm = encode_payload(profile, &payload);
        let toa = pcm.len() as f32 / FS as f32;

        let mut decoded = 0u32;
        let mut synced = 0u32;
        let mut snr_acc = 0.0f32;
        let mut snr_n = 0u32;

        for t in 0..trials {
            let (capture, lead) = play_and_record(&mut *sink, &mut *src, &pcm, tail)?;

            if let Some(dir) = &capture_dir {
                let path = format!("{dir}/fieldtest-{}-{size}b-{t}.wav", profile.name());
                if let Ok(mut w) = WavSink::create(&path, FS) {
                    let _ = w.write(&capture);
                    let _ = w.finalize();
                }
            }

            if let Some(snr) = estimate_snr_db(&capture, lead) {
                snr_acc += snr;
                snr_n += 1;
            }

            match score_capture(profile, &capture, &payload) {
                TrialOutcome::Success => {
                    decoded += 1;
                    synced += 1;
                }
                TrialOutcome::SyncedButFailed => synced += 1,
                TrialOutcome::NoSync => {}
            }

            if !json {
                eprint!("\r  {size}B: trial {}/{trials}   ", t + 1);
            }
        }
        if !json {
            eprintln!();
        }

        let success_rate = decoded as f32 / trials.max(1) as f32;
        let goodput_bps = if toa > 0.0 {
            success_rate * (size * 8) as f32 / toa
        } else {
            0.0
        };
        results.push(SizeResult {
            size,
            trials,
            decoded,
            synced,
            goodput_bps,
            est_snr_db: if snr_n > 0 {
                Some(snr_acc / snr_n as f32)
            } else {
                None
            },
        });
    }

    if json {
        println!("{}", build_fieldtest_json(profile, &results));
    } else {
        print_fieldtest_table(profile, &results);
        let path = "target/fieldtest.json";
        if std::fs::write(path, build_fieldtest_json(profile, &results)).is_ok() {
            eprintln!("wrote {path}");
        }
    }
    Ok(())
}

/// Encode a payload to PCM via a `MockSink` (no hardware), so the field test and
/// the unit tests share one deterministic encode path.
fn encode_payload(profile: Profile, payload: &[u8]) -> Vec<f32> {
    let mut tx = Sender::new(profile, MockSink::new(FS));
    // `send` to an in-memory sink can't fail; unwrap-free via expect on the
    // infallible MockSink write path.
    tx.send(payload).expect("MockSink write is infallible");
    tx.into_sink().take()
}

/// Open the default output device for loopback, wrapping in a resampler when the
/// device rate differs from the codec rate.
fn open_loopback_sink() -> Result<Box<dyn AudioSink>, String> {
    let sink = CpalSink::open_default().map_err(|e| e.to_string())?;
    if sink.sample_rate() != FS {
        eprintln!(
            "output device runs at {} Hz; resampling the {FS} Hz codec output to match",
            sink.sample_rate()
        );
        Ok(Box::new(ResamplingSink::new(sink, FS)))
    } else {
        Ok(Box::new(sink))
    }
}

/// Open the default input device for loopback, warning on non-raw capture and
/// wrapping in a resampler when the device rate differs from the codec rate.
fn open_loopback_source() -> Result<Box<dyn AudioSource>, String> {
    let src = CpalSource::open_default().map_err(|e| e.to_string())?;
    if rx_warn_raw(&src) {
        eprintln!(
            "warning: capture is NOT raw — disable OS echo-cancel / noise-suppression / \
             auto-gain or the loopback will not decode"
        );
    }
    if src.sample_rate() != FS {
        eprintln!(
            "input device runs at {} Hz; resampling capture to the {FS} Hz codec rate",
            src.sample_rate()
        );
        Ok(Box::new(ResamplingSource::new(src, FS)))
    } else {
        Ok(Box::new(src))
    }
}

/// Print the human-readable results table.
fn print_fieldtest_table(profile: Profile, results: &[SizeResult]) {
    println!("\nfieldtest results — profile {}", profile.name());
    println!(
        "{:>8} | {:>7} | {:>7} | {:>8} | {:>12} | {:>11}",
        "size B", "sync %", "ok %", "PER", "goodput b/s", "est SNR dB"
    );
    println!("{}", "-".repeat(68));
    for r in results {
        let snr = match r.est_snr_db {
            Some(v) => format!("{v:>11.1}"),
            None => format!("{:>11}", "n/a"),
        };
        println!(
            "{:>8} | {:>6.0}% | {:>6.0}% | {:>8.4} | {:>12.0} | {snr}",
            r.size,
            r.sync_rate() * 100.0,
            (1.0 - r.per()) * 100.0,
            r.per(),
            r.goodput_bps,
        );
    }
    println!(
        "\nnote: est SNR is a recorded signal-vs-silence estimate, not a dialed Es/N0;\n\
         it is not directly comparable to the simulator's snr_db."
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn seeded_payload_is_deterministic_and_sized() {
        assert_eq!(seeded_payload(0), Vec::<u8>::new());
        let a = seeded_payload(100);
        let b = seeded_payload(100);
        assert_eq!(a, b, "seeded payload must be deterministic");
        assert_eq!(a.len(), 100);
        // Matches the xtask idiom: byte i = i*31 + 7 (wrapping).
        assert_eq!(a[0], 7);
        assert_eq!(a[1], 38);
    }

    #[test]
    fn parse_sizes_parses_and_rejects() {
        assert_eq!(parse_sizes("64,256,1024").unwrap(), vec![64, 256, 1024]);
        assert_eq!(parse_sizes(" 32 , 48 ").unwrap(), vec![32, 48]);
        assert!(parse_sizes("64,nope").is_err());
    }

    #[test]
    fn rms_basics() {
        assert_eq!(rms(&[]), 0.0);
        assert!((rms(&[1.0, -1.0, 1.0, -1.0]) - 1.0).abs() < 1e-6);
    }

    #[test]
    fn estimate_snr_handles_edges() {
        // Too-short / zero silence window => None.
        assert_eq!(estimate_snr_db(&[0.1; 10], 0), None);
        assert_eq!(estimate_snr_db(&[0.1; 4], 8), None);
        // Silent noise floor => None (avoids div-by-zero / +inf dB).
        let mut cap = vec![0.0f32; 100];
        for v in cap.iter_mut().skip(50) {
            *v = 0.5;
        }
        assert_eq!(estimate_snr_db(&cap, 50), None);
        // Real noise floor + louder signal => positive dB.
        let mut cap = vec![0.01f32; 100];
        for v in cap.iter_mut().skip(50) {
            *v = 0.1;
        }
        let snr = estimate_snr_db(&cap, 50).expect("measurable SNR");
        assert!(snr > 15.0 && snr < 25.0, "expected ~20 dB, got {snr}");
    }

    /// The headline hardware-free check: a real encode through the mock loopback
    /// (no channel impairment) must decode byte-exact and score Success — the
    /// same self-test pattern `cmd_probe` uses, but exercising the scorer.
    #[test]
    fn score_capture_clean_loopback_is_success() {
        let profile = Profile::Balanced;
        let payload = seeded_payload(64);
        let pcm = encode_payload(profile, &payload);
        // Pad with lead-in/out silence like real air so the matched filter has
        // context (mirrors the BER-gate harness).
        let mut cap = vec![0.0f32; 2000];
        cap.extend_from_slice(&pcm);
        cap.extend(std::iter::repeat_n(0.0, 2000));
        assert_eq!(
            score_capture(profile, &cap, &payload),
            TrialOutcome::Success
        );
    }

    /// Integrity contract: pure noise / silence must never score Success and
    /// (with no chirp present) must classify as NoSync, not a false decode.
    #[test]
    fn score_capture_noise_does_not_falsely_succeed() {
        let profile = Profile::Balanced;
        let payload = seeded_payload(64);
        let silence = vec![0.0f32; 8000];
        assert_eq!(
            score_capture(profile, &silence, &payload),
            TrialOutcome::NoSync
        );
    }

    #[test]
    fn json_builder_shape() {
        let results = vec![
            SizeResult {
                size: 64,
                trials: 10,
                decoded: 9,
                synced: 10,
                goodput_bps: 1234.5,
                est_snr_db: Some(18.2),
            },
            SizeResult {
                size: 256,
                trials: 10,
                decoded: 0,
                synced: 3,
                goodput_bps: 0.0,
                est_snr_db: None,
            },
        ];
        let json = build_fieldtest_json(Profile::Balanced, &results);
        assert!(json.contains("\"profile\": \"balanced\""));
        assert!(json.contains("\"size_bytes\": 64"));
        assert!(json.contains("\"per\": 0.1000"));
        assert!(json.contains("\"est_snr_db\": 18.2"));
        assert!(json.contains("\"est_snr_db\": null"));
        // Valid-ish JSON: balanced braces and a points array.
        assert!(json.trim_start().starts_with('{'));
        assert!(json.trim_end().ends_with('}'));
        assert_eq!(
            json.matches('{').count(),
            json.matches('}').count(),
            "unbalanced braces in JSON"
        );
    }

    #[test]
    fn size_result_metrics() {
        let r = SizeResult {
            size: 64,
            trials: 10,
            decoded: 7,
            synced: 9,
            goodput_bps: 0.0,
            est_snr_db: None,
        };
        assert!((r.per() - 0.3).abs() < 1e-6);
        assert!((r.sync_rate() - 0.9).abs() < 1e-6);
    }
}
