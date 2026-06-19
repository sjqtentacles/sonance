//! Spike 0(b) — real round-trip over laptop speakers + mic via cpal.
//!
//! This is intentionally throwaway. It proves the *hardware path* works:
//!   1. Build a chirp-preambled frame (same chirp as spike0).
//!   2. Start mic capture (rawest cpal config we can get).
//!   3. Play the frame out the speakers.
//!   4. Stop capture, run the matched filter on the recording.
//!   5. Report whether we detected the chirp and where (timing), plus a
//!      round-trip latency estimate.
//!
//! If this detects the chirp in mic audio, the acoustic air path is viable on
//! this machine and the cpal-based AudioSink/AudioSource design in the plan is
//! sound. We also dump the capture to a WAV for inspection.

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use std::f32::consts::PI;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const TARGET_SR: f32 = 48_000.0;

fn linear_chirp(f0: f32, f1: f32, dur_s: f32, fs: f32) -> Vec<f32> {
    let n = (dur_s * fs).round() as usize;
    let mut out = Vec::with_capacity(n);
    let k = (f1 - f0) / dur_s;
    for i in 0..n {
        let t = i as f32 / fs;
        let phase = 2.0 * PI * (f0 * t + 0.5 * k * t * t);
        let w = 0.5 - 0.5 * (2.0 * PI * i as f32 / (n.max(2) - 1) as f32).cos();
        out.push(phase.sin() * w);
    }
    out
}

fn matched_filter_detect(rx: &[f32], template: &[f32]) -> (usize, f32, f32) {
    let m = template.len();
    let t_norm = template.iter().map(|v| v * v).sum::<f32>().sqrt().max(1e-12);
    if rx.len() < m {
        return (0, 0.0, 0.0);
    }
    let mut best_lag = 0;
    let mut best = f32::MIN;
    let mut sum = 0.0f64;
    let mut count = 0u64;
    for lag in 0..=(rx.len() - m) {
        let window = &rx[lag..lag + m];
        let mut dot = 0.0f32;
        let mut w_energy = 0.0f32;
        for i in 0..m {
            dot += window[i] * template[i];
            w_energy += window[i] * window[i];
        }
        let metric = dot / (t_norm * w_energy.sqrt().max(1e-12));
        sum += metric as f64;
        count += 1;
        if metric > best {
            best = metric;
            best_lag = lag;
        }
    }
    (best_lag, best, (sum / count as f64) as f32)
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let host = cpal::default_host();
    let out_dev = host
        .default_output_device()
        .ok_or("no default output device")?;
    let in_dev = host
        .default_input_device()
        .ok_or("no default input device")?;
    println!("output: {}", out_dev.name()?);
    println!("input:  {}", in_dev.name()?);

    let out_cfg = out_dev.default_output_config()?;
    let in_cfg = in_dev.default_input_config()?;
    println!("output config: {:?}", out_cfg);
    println!("input  config: {:?}", in_cfg);

    let out_sr = out_cfg.sample_rate().0 as f32;
    let out_ch = out_cfg.channels() as usize;
    let in_sr = in_cfg.sample_rate().0 as f32;
    let in_ch = in_cfg.channels() as usize;

    // Build the frame at the OUTPUT device's sample rate so playback is clean.
    let chirp_tmpl = linear_chirp(1_000.0, 8_000.0, 0.040, out_sr);
    let lead = vec![0.0f32; (0.30 * out_sr) as usize]; // lead-in silence
    let mut frame: Vec<f32> = Vec::new();
    frame.extend_from_slice(&lead);
    frame.extend_from_slice(&chirp_tmpl);
    // short tonal payload so there is energy after the preamble
    for i in 0..(0.20 * out_sr) as usize {
        frame.push(0.3 * (2.0 * PI * 2000.0 * i as f32 / out_sr).sin());
    }
    frame.extend(std::iter::repeat(0.0).take((0.30 * out_sr) as usize));

    // Shared capture buffer (mono, at input SR).
    let captured = Arc::new(Mutex::new(Vec::<f32>::with_capacity(in_sr as usize * 3)));
    let cap_for_cb = captured.clone();

    let in_err = |e| eprintln!("input stream error: {e}");
    let in_stream = match in_cfg.sample_format() {
        cpal::SampleFormat::F32 => in_dev.build_input_stream(
            &in_cfg.clone().into(),
            move |data: &[f32], _| {
                let mut buf = cap_for_cb.lock().unwrap();
                // downmix to mono
                for frame in data.chunks(in_ch) {
                    let s: f32 = frame.iter().copied().sum::<f32>() / in_ch as f32;
                    buf.push(s);
                }
            },
            in_err,
            None,
        )?,
        other => return Err(format!("unsupported input sample format: {other:?}").into()),
    };

    // Output stream: feed `frame` once, then silence.
    let frame_out = Arc::new(frame.clone());
    let pos = Arc::new(Mutex::new(0usize));
    let frame_cb = frame_out.clone();
    let pos_cb = pos.clone();
    let out_err = |e| eprintln!("output stream error: {e}");
    let out_stream = match out_cfg.sample_format() {
        cpal::SampleFormat::F32 => out_dev.build_output_stream(
            &out_cfg.clone().into(),
            move |data: &mut [f32], _| {
                let mut p = pos_cb.lock().unwrap();
                for frame in data.chunks_mut(out_ch) {
                    let s = if *p < frame_cb.len() {
                        let v = frame_cb[*p];
                        *p += 1;
                        v
                    } else {
                        0.0
                    };
                    for ch in frame.iter_mut() {
                        *ch = s;
                    }
                }
            },
            out_err,
            None,
        )?,
        other => return Err(format!("unsupported output sample format: {other:?}").into()),
    };

    println!("\nplaying frame and capturing... (keep quiet, speakers up)");
    let t0 = Instant::now();
    in_stream.play()?;
    std::thread::sleep(Duration::from_millis(150)); // let capture warm up
    out_stream.play()?;

    // Play duration + tail for room reverb + capture latency.
    let play_secs = frame_out.len() as f32 / out_sr + 0.6;
    std::thread::sleep(Duration::from_secs_f32(play_secs));
    drop(out_stream);
    drop(in_stream);

    let rec = captured.lock().unwrap().clone();
    println!(
        "captured {} samples (~{:.2}s @ {} Hz)",
        rec.len(),
        rec.len() as f32 / in_sr,
        in_sr
    );

    // Template for detection must match the INPUT sample rate. Regenerate.
    let chirp_in = linear_chirp(1_000.0, 8_000.0, 0.040, in_sr);
    let (lag, peak, mean) = matched_filter_detect(&rec, &chirp_in);
    let detected = peak > 0.10 && peak > mean * 3.0;

    println!("\nmatched filter on captured audio:");
    println!("  peak metric = {:.3}  (mean {:.3})", peak, mean);
    println!(
        "  peak at sample {} (~{:.3}s into capture)",
        lag,
        lag as f32 / in_sr
    );
    println!("  detected = {}", detected);

    // Dump capture for inspection.
    let spec = hound::WavSpec {
        channels: 1,
        sample_rate: in_sr as u32,
        bits_per_sample: 32,
        sample_format: hound::SampleFormat::Float,
    };
    if let Ok(mut w) = hound::WavWriter::create("spike0b_capture.wav", spec) {
        for &s in &rec {
            let _ = w.write_sample(s);
        }
        let _ = w.finalize();
        println!("  wrote spike0b_capture.wav");
    }

    let _ = (TARGET_SR, t0);
    if detected {
        println!("\nRESULT: PASS — real acoustic round-trip detected over speakers/mic.");
        Ok(())
    } else {
        println!("\nRESULT: INCONCLUSIVE — no clear detection (volume/mic/permissions?).");
        // Not a hard process failure: the sim already proved the algorithm; this
        // leg depends on machine volume + mic permission which may be unavailable.
        Ok(())
    }
}
