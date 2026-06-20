//! xtask — repo automation: goodput/PER-vs-SNR sweeps, report generation.
//!
//! Run via `cargo run -p xtask --release -- <task>`:
//!   * `sweep` — goodput + PER vs SNR for each rate-ladder rung AND the
//!     adaptive `Auto` profile; prints a table and writes JSON.
//!   * `sweep-json` — same, but prints only the JSON (for the results canvas).
//!   * `bench` — times encode/decode and verifies bit-exact round-trips.
//!
//! The sweep is the source of truth for the rate ladder's SNR thresholds: it
//! measures, end to end through the channel simulator, where each operating
//! point's packet-error rate falls off, and what the adaptive profile actually
//! delivers.

use std::time::Instant;

use sonance::audio::{MockSink, MockSource};
use sonance::auto::{select_from_sounding, sounding_signal};
use sonance::codec::{Decoder, Encoder, Event};
use sonance::profile::Profile;
use sonance::stream::{MultiStreamReceiver, StreamSender};
use sonance_link::rate::{RateRung, LADDER};
use sonance_sim::{Channel, RoomKind};

const SAMPLE_RATE: f32 = 48_000.0;
/// Payload size per packet for the sweep (bytes).
const PAYLOAD: usize = 96;
/// Trials per (rung, SNR) cell.
const TRIALS: u32 = 24;

fn main() {
    let task = std::env::args().nth(1).unwrap_or_else(|| "help".into());
    match task.as_str() {
        "sweep" => sweep(false),
        "sweep-json" => sweep(true),
        "sweep-room" => sweep_room(false),
        "sweep-room-json" => sweep_room(true),
        "probe-qam" => probe_qam(),
        "bench" => bench(),
        "goodput" => goodput(),
        "multi-sender" => multi_sender(),
        "cdma-demo" => cdma_demo(),
        "cdma-sweep" => cdma_sweep(),
        "duplex-demo" => duplex_demo(),
        "duplex-sweep" => duplex_sweep(),
        _ => {
            eprintln!("xtask tasks: sweep | sweep-json | sweep-room | sweep-room-json | probe-qam | bench | goodput | multi-sender | cdma-demo | cdma-sweep | duplex-demo | duplex-sweep");
        }
    }
}

/// Two-sender frame-interleave scenario: two identified `StreamSender`s encode
/// different payloads; their frames are interleaved frame-by-frame, each pushed
/// through the channel simulator (AWGN), and demultiplexed by one
/// `MultiStreamReceiver`. Reports per-source frame loss and whether each payload
/// reconstructs — the end-to-end check for the multi-source design.
fn multi_sender() {
    const SNR_DB: f32 = 16.0;
    let chan = Channel::awgn(SNR_DB, 0x5151);

    let payload_a: Vec<u8> = (0..6000).map(|i| (i as u8).wrapping_mul(31).wrapping_add(7)).collect();
    let payload_b: Vec<u8> = (0..4000).map(|i| (i as u8).wrapping_mul(53).wrapping_add(3)).collect();

    let tx_a = StreamSender::new_with_source(Profile::Balanced, MockSink::new(48_000), 180, 101);
    let tx_b = StreamSender::new_with_source(Profile::Balanced, MockSink::new(48_000), 180, 202);
    let frames_a = tx_a.encode_frames(&payload_a, 24);
    let frames_b = tx_b.encode_frames(&payload_b, 24);

    println!(
        "multi-sender scenario — AWGN {SNR_DB:.0} dB, frame-interleaved\n  \
         source 101: {} bytes in {} frames\n  \
         source 202: {} bytes in {} frames\n",
        payload_a.len(),
        frames_a.len(),
        payload_b.len(),
        frames_b.len()
    );

    let mut pcm: Vec<f32> = Vec::new();
    let max = frames_a.len().max(frames_b.len());
    for i in 0..max {
        for frames in [&frames_a, &frames_b] {
            if let Some(frame) = frames.get(i) {
                pcm.extend_from_slice(&chan.process(frame));
                pcm.extend(std::iter::repeat_n(0.0f32, 1200));
            }
        }
    }

    let src = MockSource::new(48_000, pcm);
    let mut rx = MultiStreamReceiver::new(Profile::Balanced, src);
    let got = rx.recv_all().unwrap_or_default();

    let mut got_a = None;
    let mut got_b = None;
    for (src_id, data) in got {
        match src_id {
            101 => got_a = Some(data),
            202 => got_b = Some(data),
            other => println!("  unexpected source id {other}"),
        }
    }

    let ok_a = got_a.as_deref() == Some(payload_a.as_slice());
    let ok_b = got_b.as_deref() == Some(payload_b.as_slice());
    println!("  source 101 reconstructed: {}", if ok_a { "yes" } else { "NO" });
    println!("  source 202 reconstructed: {}", if ok_b { "yes" } else { "NO" });
    if ok_a && ok_b {
        println!("\nboth sources recovered from the interleaved, noisy mix.");
    } else {
        println!("\nat least one source failed — increase repair margin or SNR.");
    }
}

/// Phase 3a CDMA scenario: several senders' chirp-code preambles arrive
/// *overlapped* in one buffer through AWGN; the code bank reports which senders
/// (codes) are present. Demonstrates per-sender acquisition under overlap.
fn cdma_demo() {
    use sonance::cdma::{code_index, code_set, CdmaAcquirer};

    const SNR_DB: f32 = 15.0;
    let profile = Profile::Balanced;
    let codes = code_set(profile);
    let acq = CdmaAcquirer::new(profile);
    let chan = Channel::awgn(SNR_DB, 0xCD0A);

    // Three senders mapped to distinct codes, preambles overlapped at small
    // offsets (a near-simultaneous burst).
    let ids: [u16; 3] = [101, 202, 303];
    let mut clean: Vec<f32> = vec![0.0; 1024];
    for (n, &id) in ids.iter().enumerate() {
        let tmpl = codes[code_index(id)].render();
        let off = 1024 + n * 64;
        if clean.len() < off + tmpl.len() {
            clean.resize(off + tmpl.len(), 0.0);
        }
        for (i, &s) in tmpl.iter().enumerate() {
            clean[off + i] += s;
        }
    }
    clean.extend(std::iter::repeat_n(0.0f32, 1024));

    let rx = chan.process(&clean);
    let arrivals = acq.arrivals(&rx);

    println!(
        "cdma-demo — {} codes, AWGN {SNR_DB:.0} dB, {} senders overlapped",
        acq.codes(),
        ids.len()
    );
    for &id in &ids {
        let present = acq.detects_source(&rx, id);
        println!(
            "  source {id} (code {}): {}",
            code_index(id),
            if present { "acquired" } else { "MISSED" }
        );
    }
    println!("  raw arrivals: {arrivals:?}");
}

/// CDMA acquisition sweep across AWGN SNRs: for each SNR, overlap three
/// code-keyed senders and report how many are correctly acquired and whether a
/// single-code receiver rejects the foreign codes. Mirrors `sweep`'s table
/// style so the concurrency claims are measured across the channel, not a
/// single point.
fn cdma_sweep() {
    use sonance::cdma::{code_index, code_set, CdmaAcquirer};

    let profile = Profile::Balanced;
    let codes = code_set(profile);
    let acq = CdmaAcquirer::new(profile);
    let ids: [u16; 3] = [101, 202, 303];
    let snrs: Vec<f32> = (0..=24).step_by(3).map(|x| x as f32).collect();
    const TRIALS_PER_CELL: usize = 24;

    println!(
        "cdma-sweep — {} codes, {} senders overlapped, {TRIALS_PER_CELL} trials/SNR",
        acq.codes(),
        ids.len()
    );
    println!("{:>5} | {:>14} | {:>14}", "SNR", "acquired/total", "false-positive");

    for &snr in &snrs {
        let mut acquired = 0usize;
        let mut false_pos = 0usize;
        let total = ids.len() * TRIALS_PER_CELL;
        for trial in 0..TRIALS_PER_CELL {
            let chan = Channel::awgn(snr, 0xCD00 + trial as u64);
            // Overlap the three senders at small offsets.
            let mut clean: Vec<f32> = vec![0.0; 1024];
            for (n, &id) in ids.iter().enumerate() {
                let tmpl = codes[code_index(id)].render();
                let off = 1024 + n * 64;
                if clean.len() < off + tmpl.len() {
                    clean.resize(off + tmpl.len(), 0.0);
                }
                for (i, &s) in tmpl.iter().enumerate() {
                    clean[off + i] += s;
                }
            }
            clean.extend(std::iter::repeat_n(0.0f32, 1024));
            let rx = chan.process(&clean);

            for &id in &ids {
                if acq.detects_source(&rx, id) {
                    acquired += 1;
                }
            }
            // Absent sender: a code not transmitted must not be acquired.
            let absent = ids.iter().copied().max().unwrap_or(0) + 100;
            if acq.detects_source(&rx, absent) {
                false_pos += 1;
            }
        }
        println!(
            "{snr:>5.0} | {:>6}/{:<7} | {:>5}/{:<8}",
            acquired,
            total,
            false_pos,
            TRIALS_PER_CELL
        );
    }
    println!(
        "  (false-positive = an un-transmitted code wrongly acquired; expect ~0 \
         above ~3 dB. At 0 dB noise alone clears the matched-filter threshold, \
         so the detector is unreliable there — an honest floor, not a regression.)"
    );
}

/// Phase 3c closed-loop duplex scenario: transfer a payload over a lossy forward
/// link with ACK-driven targeted repair, and compare total packets transmitted
/// against the open-loop worst-case fixed margin.
fn duplex_demo() {
    use sonance::duplex::{run_closed_loop, EveryNth};
    use sonance::transport::TransportSender;

    let data: Vec<u8> = (0..5000)
        .map(|i| (i as u8).wrapping_mul(37).wrapping_add(5))
        .collect();
    let loss = EveryNth { period: 8 }; // 12.5% forward-link loss

    let open_worst_case_repair = 60u32;
    let open_loop_packets = TransportSender::new_with_source(&data, 180, 1)
        .packets(open_worst_case_repair)
        .len();

    match run_closed_loop(&data, 180, 1, 4, 16, &loss) {
        Some(out) => {
            println!(
                "duplex-demo — {} bytes, 12.5% forward loss\n  \
                 closed-loop: {} packets in {} feedback round(s)\n  \
                 open-loop worst case: {} packets\n  \
                 reconstructed: {}",
                data.len(),
                out.packets_sent,
                out.rounds,
                open_loop_packets,
                if out.payload == data { "yes" } else { "NO" }
            );
            if out.packets_sent < open_loop_packets {
                println!(
                    "  closed loop saved {} packets of airtime.",
                    open_loop_packets - out.packets_sent
                );
            }
        }
        None => println!("duplex-demo — transfer did not converge"),
    }
}

/// Closed-loop duplex sweep across forward-link loss rates: for each loss
/// period, run the ACK-driven targeted-repair transfer and compare packets
/// transmitted against the open-loop worst-case fixed margin. Shows the airtime
/// the closed loop saves as loss varies.
fn duplex_sweep() {
    use sonance::duplex::{run_closed_loop, EveryNth};
    use sonance::transport::TransportSender;

    let data: Vec<u8> = (0..5000)
        .map(|i| (i as u8).wrapping_mul(37).wrapping_add(5))
        .collect();
    // Loss periods: smaller period = harsher loss (drop every Nth packet).
    let periods: [usize; 5] = [4, 6, 8, 12, 20];
    let open_worst_case_repair = 60u32;
    let open_loop_packets = TransportSender::new_with_source(&data, 180, 1)
        .packets(open_worst_case_repair)
        .len();

    println!(
        "duplex-sweep — {} bytes, open-loop worst case = {} packets",
        data.len(),
        open_loop_packets
    );
    println!(
        "{:>9} | {:>7} | {:>6} | {:>9} | {:>7}",
        "loss%", "packets", "rounds", "saved", "ok"
    );

    for &period in &periods {
        let loss = EveryNth { period };
        let loss_pct = 100.0 / period as f32;
        match run_closed_loop(&data, 180, 1, 4, 16, &loss) {
            Some(out) => {
                let saved = open_loop_packets as i64 - out.packets_sent as i64;
                println!(
                    "{:>8.1}% | {:>7} | {:>6} | {:>9} | {:>7}",
                    loss_pct,
                    out.packets_sent,
                    out.rounds,
                    saved,
                    if out.payload == data { "yes" } else { "NO" }
                );
            }
            None => println!("{:>8.1}% | {:>7} | {:>6} | {:>9} | {:>7}", loss_pct, "-", "-", "-", "diverged"),
        }
    }
}

/// Diagnostic: measure high-order QAM rungs (256/1024) across high AWGN SNRs to
/// decide whether the dense constellations clear after the PHY uplift. Prints a
/// success-count table; not wired into the canvas. Used by M-R4 to (re-)decide
/// the top of the rate ladder.
fn probe_qam() {
    use sonance_dsp::qam::Qam;
    use sonance_link::fec::CodeRate;
    let big: usize = std::env::var("PROBE_PAYLOAD")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(PAYLOAD);
    let snrs: Vec<f32> = (24..=45).step_by(3).map(|x| x as f32).collect();
    let rungs = [
        (Qam::Qam64, CodeRate::FourFifths),
        (Qam::Qam256, CodeRate::TwoThirds),
        (Qam::Qam256, CodeRate::FourFifths),
        (Qam::Qam1024, CodeRate::TwoThirds),
        (Qam::Qam1024, CodeRate::FourFifths),
    ];
    println!("AWGN high-order QAM probe — {big}-byte packets, {TRIALS} trials/cell");
    print!("{:>5}", "SNR");
    for (q, c) in &rungs {
        print!(" | {:>16}", format!("{q:?} r{}", c.wire_id()));
    }
    println!();
    for &snr in &snrs {
        let make_chan = move |seed: u64| Channel::awgn(snr, seed);
        print!("{snr:>5.0}");
        for (q, c) in &rungs {
            let cell = measure_rung_payload(rung(*q, *c), big, &make_chan);
            print!(" | {:>7}/{} gp{:>5.0}", cell.success, TRIALS, cell.goodput_bps);
        }
        println!();
    }
}

/// Local rung builder mirroring the link crate's (which is private).
fn rung(qam: sonance_dsp::qam::Qam, code: sonance_link::fec::CodeRate) -> RateRung {
    // Build via from_wire_id when on the ladder; otherwise synthesize a probe
    // rung. We only need qam+code for `measure_rung`, so construct through the
    // public ladder if present, else fall back to a 0-dB placeholder.
    LADDER
        .iter()
        .find(|r| r.qam == qam && r.code == code)
        .copied()
        .unwrap_or_else(|| RateRung::probe(qam, code))
}

/// Time encode + decode separately over a clean (noiseless) channel for a
/// range of payload sizes, verifying every byte round-trips bit-exactly.
/// Reports per-stage latency and codec throughput.
fn bench() {
    // Reasonably high SNR so decoding always succeeds; we are measuring the
    // codec, not channel robustness. A clean channel keeps the focus on the
    // DSP/FEC cost rather than retransmits.
    const SNR_DB: f32 = 40.0;
    let sizes = [16usize, 64, 256, 1024, 4096];
    // Iterations per size — bigger payloads run fewer times to keep it snappy.
    let iters = |n: usize| -> u32 {
        if n <= 64 {
            400
        } else if n <= 1024 {
            120
        } else {
            40
        }
    };

    println!("sonance codec bench — Balanced profile, clean channel (SNR {SNR_DB:.0} dB)\n");
    println!(
        "{:>7} | {:>8} | {:>11} | {:>11} | {:>12} | {:>9} | exact",
        "bytes", "samples", "encode", "decode", "throughput", "pkts/s"
    );
    println!("{}", "-".repeat(78));

    for &n in &sizes {
        let payload: Vec<u8> = (0..n)
            .map(|i| (i as u8).wrapping_mul(37).wrapping_add(11))
            .collect();
        let enc = Encoder::new(Profile::Balanced);

        // Warm up (allocate FFT scratch, etc.) then time encode.
        let frame = enc.encode(&payload);
        let runs = iters(n);

        let t0 = Instant::now();
        let mut sink = 0usize;
        for _ in 0..runs {
            let f = enc.encode(&payload);
            sink = sink.wrapping_add(f.len());
        }
        let enc_ns = t0.elapsed().as_nanos() as f64 / runs as f64;
        std::hint::black_box(sink);

        // Pre-run the channel once; decode timing should not include channel.
        let chan = Channel::awgn(SNR_DB, 0x5EED);
        let rx = chan.process(&frame);

        let mut all_exact = true;
        let t1 = Instant::now();
        for _ in 0..runs {
            let mut dec = Decoder::new(Profile::Balanced);
            dec.push(&rx);
            dec.flush();
            let mut got = None;
            while let Some(ev) = dec.next_event() {
                if let Event::Decoded(msg) = ev {
                    got = Some(msg);
                }
            }
            if got.as_deref() != Some(payload.as_slice()) {
                all_exact = false;
            }
        }
        let dec_ns = t1.elapsed().as_nanos() as f64 / runs as f64;

        // Throughput: payload bytes per second of decode time (the bottleneck).
        let bytes_per_s = n as f64 / (dec_ns / 1e9);
        let pkts_per_s = 1e9 / dec_ns;
        let samples = frame.len();

        println!(
            "{:>7} | {:>8} | {:>9.1}µs | {:>9.1}µs | {:>9.2} MB/s | {:>9.0} | {}",
            n,
            samples,
            enc_ns / 1e3,
            dec_ns / 1e3,
            bytes_per_s / 1e6,
            pkts_per_s,
            if all_exact { "yes" } else { "NO — MISMATCH" }
        );
    }

    println!(
        "\nencode/decode are per-call means; throughput is payload bytes / decode time.\n\
         every payload verified byte-for-byte against the original."
    );
}

/// Delivered-goodput comparison of the speed strategies introduced in the
/// "speed and cleanup" pass: Balanced one-packet-per-frame (the old default),
/// Balanced superframe (A1, 8 packets/frame), the Fast profile (A2), and the
/// negotiated Auto rung (A3). For each payload size we encode the whole transfer
/// the way the stream path would, push it through a high-SNR channel, decode it,
/// and report total time-on-air, frame count, and delivered bits/sec.
///
/// This is the before/after number for the preamble-amortization work: on
/// multi-KB payloads the superframe and Fast rows should show markedly higher
/// b/s than the Balanced baseline.
fn goodput() {
    use sonance::stream::{StreamReceiver, StreamSender};

    const SNR_DB: f32 = 32.0;
    const REPAIR: u32 = 0; // clean channel: measure raw goodput, no repair tax
    const GAP: usize = 1200;
    let sizes = [256usize, 1024, 4096, 16384];

    println!(
        "sonance delivered-goodput comparison — AWGN {SNR_DB:.0} dB, MTU 180, gap {GAP} samples\n"
    );
    println!(
        "{:>7} | {:>22} | {:>7} | {:>10} | {:>11}",
        "bytes", "strategy", "frames", "t-o-a (s)", "goodput b/s"
    );
    println!("{}", "-".repeat(70));

    // Negotiate the Auto rung once at this SNR (the link doesn't change per size).
    let chan0 = Channel::awgn(SNR_DB, 0xA070);
    let heard = chan0.process(&sounding_signal(Profile::Auto));
    let auto_rung = select_from_sounding(Profile::Auto, &heard).rung;

    for &n in &sizes {
        let payload: Vec<u8> = (0..n).map(|i| (i as u8).wrapping_mul(37).wrapping_add(11)).collect();

        // (label, profile, superframe?, frames)
        let mut variants: Vec<(&str, Profile, bool, Vec<Vec<f32>>)> = Vec::new();

        let bal = StreamSender::new(Profile::Balanced, MockSink::new(48_000), 180);
        variants.push((
            "balanced (1 pkt/frame)",
            Profile::Balanced,
            false,
            bal.encode_frames(&payload, REPAIR),
        ));

        let bal_sf = StreamSender::new(Profile::Balanced, MockSink::new(48_000), 180);
        variants.push((
            "balanced superframe x8",
            Profile::Balanced,
            true,
            bal_sf.encode_superframes(&payload, REPAIR, 8),
        ));

        let fast = StreamSender::new(Profile::Fast, MockSink::new(48_000), 180);
        variants.push((
            "fast superframe x8",
            Profile::Fast,
            true,
            fast.encode_superframes(&payload, REPAIR, 8),
        ));

        let auto_tx = StreamSender::new(Profile::Auto, MockSink::new(48_000), 180)
            .with_rate(auto_rung.qam, auto_rung.code);
        variants.push((
            "auto superframe x8",
            Profile::Auto,
            true,
            auto_tx.encode_superframes(&payload, REPAIR, 8),
        ));

        for (label, profile, superframe, frames) in variants {
            let chan = Channel::awgn(SNR_DB, 0x6000);
            let mut pcm: Vec<f32> = Vec::new();
            let mut toa_samples = 0usize;
            for frame in &frames {
                pcm.extend_from_slice(&chan.process(frame));
                pcm.extend(std::iter::repeat_n(0.0f32, GAP));
                toa_samples += frame.len() + GAP;
            }

            let src = MockSource::new(48_000, pcm);
            let mut rx = StreamReceiver::new(profile, src).with_superframes(superframe);
            if profile == Profile::Auto {
                rx = rx.with_rate(auto_rung.qam, auto_rung.code);
            }
            let ok = rx.recv_blocking().ok().flatten().as_deref() == Some(payload.as_slice());

            let toa = toa_samples as f32 / SAMPLE_RATE;
            let gp = if ok { (n * 8) as f32 / toa } else { 0.0 };
            println!(
                "{:>7} | {:>22} | {:>7} | {:>10.3} | {:>11.0}{}",
                n,
                label,
                frames.len(),
                toa,
                gp,
                if ok { "" } else { "  (decode FAILED)" }
            );
        }
        println!();
    }

    println!(
        "goodput = payload_bits / total time-on-air (incl. inter-frame gaps), on a clean link.\n\
         superframe rows amortize the per-frame preamble across 8 packets — the speed win."
    );
}

/// One measured cell.
struct Cell {
    success: u32,
    goodput_bps: f32,
}

/// Run `TRIALS` packets of a fixed rung over a channel built by `make_chan`
/// (seeded per-trial) and return success count + mean goodput (info bits/sec
/// across all trials, crediting only successful decodes).
fn measure_rung(rung: RateRung, make_chan: &dyn Fn(u64) -> Channel) -> Cell {
    measure_rung_payload(rung, PAYLOAD, make_chan)
}

/// Like [`measure_rung`] but with an explicit payload size (for the QAM probe,
/// which checks whether dense constellations pay off at larger payloads where
/// the frame is data-bound rather than preamble-bound).
fn measure_rung_payload(rung: RateRung, payload_len: usize, make_chan: &dyn Fn(u64) -> Channel) -> Cell {
    let enc = Encoder::with_rate(Profile::Auto, rung.qam, rung.code);
    let payload: Vec<u8> = (0..payload_len).map(|i| (i as u8).wrapping_mul(31).wrapping_add(7)).collect();
    let frame = enc.encode(&payload);
    let toa = frame.len() as f32 / SAMPLE_RATE; // seconds on air

    let mut success = 0u32;
    for t in 0..TRIALS {
        let chan = make_chan(0xC0DE_0000 + t as u64);
        let rx = chan.process(&frame);
        let mut dec = Decoder::with_rate(Profile::Auto, rung.qam, rung.code);
        dec.push(&rx);
        dec.flush();
        let mut ok = false;
        while let Some(ev) = dec.next_event() {
            if let Event::Decoded(msg) = ev {
                if msg == payload {
                    ok = true;
                }
            }
        }
        if ok {
            success += 1;
        }
    }
    let success_rate = success as f32 / TRIALS as f32;
    let goodput_bps = success_rate * (payload_len * 8) as f32 / toa;
    Cell {
        success,
        goodput_bps,
    }
}

/// For each SNR, run the Auto negotiation through `make_chan` and measure the
/// delivered goodput at the negotiated rung. Returns (negotiated rung, goodput).
fn measure_auto(snr_db: f32, make_chan: &dyn Fn(u64) -> Channel) -> (RateRung, f32) {
    let sounding = sounding_signal(Profile::Auto);
    let chan = make_chan(0xA0_0000 + snr_db as u64);
    let heard = chan.process(&sounding);
    let session = select_from_sounding(Profile::Auto, &heard);
    let cell = measure_rung(session.rung, make_chan);
    (session.rung, cell.goodput_bps)
}

fn sweep(json_only: bool) {
    let snrs: Vec<f32> = (0..=36).step_by(3).map(|x| x as f32).collect();

    if !json_only {
        println!("sonance goodput / PER sweep — AWGN, {PAYLOAD}-byte packets, {TRIALS} trials/cell\n");
        // Per-rung best-goodput envelope + the Auto profile.
        println!(
            "{:>5} | {:>28} | {:>12} | {:>10}",
            "SNR", "best fixed rung", "best gp(b/s)", "auto gp(b/s)"
        );
        println!("{}", "-".repeat(66));
    }

    let mut rows = Vec::new();
    for &snr in &snrs {
        let make_chan = move |seed: u64| Channel::awgn(snr, seed);
        // Best fixed rung at this SNR (the achievable envelope).
        let mut best_gp = 0.0f32;
        let mut best_rung = LADDER[0];
        let mut per_rung = Vec::new();
        for &rung in LADDER {
            let cell = measure_rung(rung, &make_chan);
            per_rung.push((rung, cell.success, cell.goodput_bps));
            if cell.goodput_bps > best_gp {
                best_gp = cell.goodput_bps;
                best_rung = rung;
            }
        }
        let (auto_rung, auto_gp) = measure_auto(snr, &make_chan);

        if !json_only {
            println!(
                "{:>5.0} | {:>20?} r{} | {:>12.0} | {:>10.0}",
                snr,
                best_rung.qam,
                best_rung.code.wire_id(),
                best_gp,
                auto_gp,
            );
        }
        rows.push((snr, best_rung, best_gp, auto_rung, auto_gp, per_rung));
    }

    // Emit JSON for the results canvas.
    let json = build_json(&rows);
    if json_only {
        println!("{json}");
    } else {
        let path = "target/sweep.json";
        if std::fs::write(path, &json).is_ok() {
            println!("\nwrote {path}");
        }
    }
}

/// Reverb + SFO + residual-CFO sweep — the real-room regression metric. Mirrors
/// `sweep` but pushes every trial through `Channel::with_residual_cfo_sfo`
/// (the proven `Small`-room IR, 25 ppm SFO, and a small leftover carrier offset
/// the one-shot S&C acquisition does not remove). Writes `target/sweep-room.json`.
fn sweep_room(json_only: bool) {
    // Room channels lose ~6–8 dB to reverb/band-limiting vs clean AWGN, so the
    // useful SNR window sits higher than the AWGN sweep's.
    let snrs: Vec<f32> = (6..=39).step_by(3).map(|x| x as f32).collect();
    const SFO_PPM: f32 = 25.0;
    const CFO_CPS: f32 = 0.0002;

    if !json_only {
        println!(
            "sonance goodput / PER sweep — ROOM + {SFO_PPM} ppm SFO + residual CFO, \
             {PAYLOAD}-byte packets, {TRIALS} trials/cell\n"
        );
        println!(
            "{:>5} | {:>28} | {:>12} | {:>10}",
            "SNR", "best fixed rung", "best gp(b/s)", "auto gp(b/s)"
        );
        println!("{}", "-".repeat(66));
    }

    let mut rows = Vec::new();
    for &snr in &snrs {
        let make_chan = move |seed: u64| {
            Channel::with_residual_cfo_sfo(
                RoomKind::Small,
                SAMPLE_RATE,
                snr,
                SFO_PPM,
                CFO_CPS,
                seed,
            )
        };
        let mut best_gp = 0.0f32;
        let mut best_rung = LADDER[0];
        let mut per_rung = Vec::new();
        for &rung in LADDER {
            let cell = measure_rung(rung, &make_chan);
            per_rung.push((rung, cell.success, cell.goodput_bps));
            if cell.goodput_bps > best_gp {
                best_gp = cell.goodput_bps;
                best_rung = rung;
            }
        }
        let (auto_rung, auto_gp) = measure_auto(snr, &make_chan);

        if !json_only {
            println!(
                "{:>5.0} | {:>20?} r{} | {:>12.0} | {:>10.0}",
                snr,
                best_rung.qam,
                best_rung.code.wire_id(),
                best_gp,
                auto_gp,
            );
        }
        rows.push((snr, best_rung, best_gp, auto_rung, auto_gp, per_rung));
    }

    let json = build_json(&rows);
    if json_only {
        println!("{json}");
    } else {
        let path = "target/sweep-room.json";
        if std::fs::write(path, &json).is_ok() {
            println!("\nwrote {path}");
        }
    }
}

#[allow(clippy::type_complexity)]
fn build_json(
    rows: &[(
        f32,
        RateRung,
        f32,
        RateRung,
        f32,
        Vec<(RateRung, u32, f32)>,
    )],
) -> String {
    let mut s = String::from("{\n");
    s.push_str(&format!("  \"trials\": {TRIALS},\n  \"payload_bytes\": {PAYLOAD},\n"));
    // Ladder definition.
    s.push_str("  \"ladder\": [\n");
    for (i, r) in LADDER.iter().enumerate() {
        s.push_str(&format!(
            "    {{ \"id\": {i}, \"qam\": \"{:?}\", \"code\": \"{:?}\", \"eff\": {:.3}, \"req_snr_db\": {:.1} }}{}\n",
            r.qam,
            r.code,
            r.spectral_efficiency(),
            r.required_snr_db(),
            if i + 1 < LADDER.len() { "," } else { "" }
        ));
    }
    s.push_str("  ],\n");
    // Points.
    s.push_str("  \"points\": [\n");
    for (i, (snr, _best, best_gp, auto_rung, auto_gp, per_rung)) in rows.iter().enumerate() {
        s.push_str(&format!(
            "    {{ \"snr_db\": {:.0}, \"best_goodput_bps\": {:.1}, \"auto_goodput_bps\": {:.1}, \"auto_eff\": {:.3}, \"per_rung\": [",
            snr,
            best_gp,
            auto_gp,
            auto_rung.spectral_efficiency()
        ));
        for (j, (rung, succ, gp)) in per_rung.iter().enumerate() {
            s.push_str(&format!(
                "{{\"id\":{},\"per\":{:.4},\"gp\":{:.1}}}{}",
                rung.wire_id(),
                1.0 - (*succ as f32 / TRIALS as f32),
                gp,
                if j + 1 < per_rung.len() { "," } else { "" }
            ));
        }
        s.push_str(&format!("] }}{}\n", if i + 1 < rows.len() { "," } else { "" }));
    }
    s.push_str("  ]\n}\n");
    s
}
