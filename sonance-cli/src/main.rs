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
use sonance::{Profile, Receiver, Sender};
use sonance_sim::Channel;

use sonance_cli::fieldtest::{
    build_fieldtest_json, encode_payload, estimate_snr_db, parse_sizes, score_capture,
    seeded_payload, simulated_capture, SizeResult, TrialOutcome, SIM_PAD_SAMPLES,
};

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
         \x20\x20\x20\x20\x20\x20\x20\x20\x20\x20\x20\x20\x20\x20[--gap-ms MS] [--capture-dir DIR] [--simulate[=SPEC]] [--json]\n\n\
         PROFILES: balanced (default), robust, cable, ultrasonic, auto, fast, fastwide\n\n\
         If --wav is omitted, send plays over the speaker and recv listens on the mic.\n\
         fieldtest plays a seeded corpus out the speaker and records it back on the\n\
         mic (single-machine loopback), then reports PER / goodput / estimated SNR.\n\
         Disable OS voice processing (AEC/NS/AGC) for reliable live capture.\n\
         --simulate replaces the speaker/mic with an in-process channel\n\
         (SPEC: ideal | awgn:SNR[,SEED]) for a hardware-free run — NOT a real OTA result."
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
// sweeps in `xtask`. The pure scoring / reporting core lives in the
// `sonance_cli::fieldtest` library module so it can be unit- and property-
// tested without a sound card; the hardware-coupled driver stays here.
// ---------------------------------------------------------------------------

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

/// `fieldtest`: single-machine over-the-air loopback measurement. Plays a
/// seeded corpus out the speaker, records it on the mic, decodes, and reports
/// PER / goodput / estimated SNR per payload size. The honest, real-hardware
/// counterpart to the `sonance-sim` sweeps.
///
/// With `--simulate[=SPEC]` the real speaker/mic are replaced by an in-process
/// `sonance-sim` channel, so the full encode -> channel -> capture -> score ->
/// report pipeline runs hardware-free (for CI and quick iteration). A simulated
/// run is clearly labeled and must never be pasted into the real-OTA results.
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
    // `--simulate` (no value) defaults to ideal; `--simulate=SPEC` parses a
    // channel. Accept both `--simulate=SPEC` and a bare `--simulate` flag.
    let simulate = parse_simulate(&mut args)?;
    let json = args.iter().any(|a| a == "--json");

    if let Some(spec) = &simulate {
        cmd_fieldtest_simulated(profile, trials, &sizes, spec, json)
    } else {
        cmd_fieldtest_live(profile, trials, &sizes, gap_ms, capture_dir, json)
    }
}

/// A parsed `--simulate` channel spec.
#[derive(Debug, Clone)]
enum SimSpec {
    Ideal,
    Awgn { snr_db: f32, seed: u64 },
}

impl SimSpec {
    /// Build the channel for trial `t` (varying the seed so trials differ).
    fn channel(&self, t: u32) -> Channel {
        match *self {
            SimSpec::Ideal => Channel::ideal(),
            SimSpec::Awgn { snr_db, seed } => Channel::awgn(snr_db, seed ^ t as u64),
        }
    }

    fn label(&self) -> String {
        match self {
            SimSpec::Ideal => "ideal".to_string(),
            SimSpec::Awgn { snr_db, seed } => format!("awgn snr={snr_db} seed={seed}"),
        }
    }
}

/// Parse `--simulate` / `--simulate=SPEC`. Returns `None` when absent, or
/// `Some(spec)` otherwise. SPEC is `ideal` (default) or `awgn:SNR[,SEED]`.
fn parse_simulate(args: &mut Vec<String>) -> Result<Option<SimSpec>, String> {
    // `--simulate=SPEC` form.
    if let Some(i) = args.iter().position(|a| a.starts_with("--simulate=")) {
        let raw = args.remove(i);
        let spec = raw.trim_start_matches("--simulate=");
        return parse_sim_spec(spec).map(Some);
    }
    // Bare `--simulate` (optionally followed by a non-flag SPEC token).
    if let Some(i) = args.iter().position(|a| a == "--simulate") {
        args.remove(i);
        if i < args.len() && !args[i].starts_with("--") {
            let spec = args.remove(i);
            return parse_sim_spec(&spec).map(Some);
        }
        return Ok(Some(SimSpec::Ideal));
    }
    Ok(None)
}

/// Parse a simulate SPEC string: `ideal` or `awgn:SNR[,SEED]`.
fn parse_sim_spec(spec: &str) -> Result<SimSpec, String> {
    let spec = spec.trim();
    if spec.is_empty() || spec == "ideal" {
        return Ok(SimSpec::Ideal);
    }
    if let Some(rest) = spec.strip_prefix("awgn:") {
        let mut parts = rest.split(',');
        let snr_db = parts
            .next()
            .and_then(|s| s.trim().parse::<f32>().ok())
            .ok_or_else(|| format!("invalid --simulate awgn SNR in '{spec}'"))?;
        let seed = match parts.next() {
            Some(s) => s
                .trim()
                .parse::<u64>()
                .map_err(|_| format!("invalid --simulate awgn seed in '{spec}'"))?,
            None => 0,
        };
        return Ok(SimSpec::Awgn { snr_db, seed });
    }
    Err(format!(
        "unknown --simulate spec '{spec}' (use 'ideal' or 'awgn:SNR[,SEED]')"
    ))
}

/// Hardware-free fieldtest over a `sonance-sim` channel. Shares all scoring /
/// reporting with the live path; only the capture source differs.
fn cmd_fieldtest_simulated(
    profile: Profile,
    trials: u32,
    sizes: &[usize],
    spec: &SimSpec,
    json: bool,
) -> Result<(), String> {
    if !json {
        eprintln!(
            "fieldtest [SIMULATED — not a real OTA run]: profile={:?} trials={} sizes={:?} channel={}",
            profile,
            trials,
            sizes,
            spec.label()
        );
    }

    let mut results = Vec::with_capacity(sizes.len());
    for &size in sizes {
        let payload = seeded_payload(size);
        let pcm = encode_payload(profile, &payload);
        let toa = pcm.len() as f32 / FS as f32;

        let mut decoded = 0u32;
        let mut synced = 0u32;
        let mut snr_acc = 0.0f32;
        let mut snr_n = 0u32;

        for t in 0..trials {
            let channel = spec.channel(t);
            let capture = simulated_capture(profile, &payload, &channel);

            if let Some(snr) = estimate_snr_db(&capture, SIM_PAD_SAMPLES) {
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
        eprintln!(
            "(simulated channel: {} — not a real over-the-air run)",
            spec.label()
        );
    }
    Ok(())
}

/// Live (real speaker + mic) fieldtest. Unchanged behavior from before the
/// `--simulate` split.
fn cmd_fieldtest_live(
    profile: Profile,
    trials: u32,
    sizes: &[usize],
    gap_ms: u64,
    capture_dir: Option<String>,
    json: bool,
) -> Result<(), String> {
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

    for &size in sizes {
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
