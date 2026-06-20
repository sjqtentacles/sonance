//! sonance CLI — `send` / `recv` / `probe`.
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
//!
//! Profiles: --profile balanced|robust|cable|ultrasonic|auto (default balanced).

use std::process::ExitCode;

use sonance::audio::cpal_io::{CpalSink, CpalSource};
use sonance::audio::{
    AudioSink, AudioSource, MockSink, MockSource, ResamplingSink, ResamplingSource, WavSink,
    WavSource,
};
use sonance::{Profile, Receiver, Sender};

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
         \x20 sonance probe\n\n\
         PROFILES: balanced (default), robust, cable, ultrasonic, auto, fast, fastwide\n\n\
         If --wav is omitted, send plays over the speaker and recv listens on the mic.\n\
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
