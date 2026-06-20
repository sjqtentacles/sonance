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
        "bitload-sweep" => bitload_sweep(),
        "sweep-room-motion" => sweep_room_motion(),
        "probe-qam" => probe_qam(),
        "bench" => bench(),
        "goodput" => goodput(),
        "multi-sender" => multi_sender(),
        "multi-sender-overlap" => multi_sender_overlap(),
        "cdma-demo" => cdma_demo(),
        "cdma-sweep" => cdma_sweep(),
        "duplex-demo" => duplex_demo(),
        "duplex-sweep" => duplex_sweep(),
        "duplex-sweep-phy" => duplex_sweep_phy(),
        "bench-vs-quiet" => bench_vs_quiet(),
        _ => {
            eprintln!("xtask tasks: sweep | sweep-json | sweep-room | sweep-room-json | bitload-sweep | sweep-room-motion | probe-qam | bench | goodput | multi-sender | multi-sender-overlap | cdma-demo | cdma-sweep | duplex-demo | duplex-sweep | duplex-sweep-phy | bench-vs-quiet");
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

    let payload_a: Vec<u8> = (0..6000)
        .map(|i| (i as u8).wrapping_mul(31).wrapping_add(7))
        .collect();
    let payload_b: Vec<u8> = (0..4000)
        .map(|i| (i as u8).wrapping_mul(53).wrapping_add(3))
        .collect();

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
    println!(
        "  source 101 reconstructed: {}",
        if ok_a { "yes" } else { "NO" }
    );
    println!(
        "  source 202 reconstructed: {}",
        if ok_b { "yes" } else { "NO" }
    );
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

/// D3: true overlapped-body multi-sender sweep. Two senders' full frames are
/// superimposed in time (via [`sonance_sim::superpose`]) at a range of overlap
/// fractions and near-far gain splits, decoded with successive-interference
/// cancellation ([`sonance::sic`]). Reports per-sender PER (recovered or not)
/// vs overlap fraction, and the plain-decoder baseline (which can only ever get
/// the strongest), so the SIC win is measured, not asserted. Writes
/// `target/multi-sender-overlap.json`.
fn multi_sender_overlap() {
    use sonance::sic::SicReceiver;
    use sonance::{Decoder, Encoder, Event, Profile};
    use sonance_sim::superpose;

    let profile = Profile::Balanced;
    let enc = Encoder::new(profile);
    let mk = |tag: u8| -> Vec<u8> {
        (0..220u32)
            .map(|i| (i as u8).wrapping_mul(31).wrapping_add(tag))
            .collect()
    };
    let data_a = mk(0x10);
    let data_b = mk(0x90);
    let sig_a = enc.encode(&data_a);
    let sig_b = enc.encode(&data_b);

    let overlaps: [f32; 5] = [0.0, 0.25, 0.5, 0.6, 0.75];
    let gains: [f32; 4] = [0.3, 0.5, 0.7, 1.0];
    let snr = 28.0f32;
    let seeds = [0xD3_0001u64, 0xD3_0002, 0xD3_0003, 0xD3_0004];

    println!(
        "multi-sender-overlap — two 220B senders, AWGN {snr:.0} dB, {} trials/cell",
        seeds.len()
    );
    println!(
        "{:>8} | {:>5} | {:>10} | {:>10} | {:>12}",
        "overlap", "gainB", "SIC A ok", "SIC B ok", "plain B ok"
    );
    println!("{}", "-".repeat(60));

    let mut rows: Vec<(f32, f32, f32, f32, f32)> = Vec::new();
    for &ov in &overlaps {
        for &gb in &gains {
            let delay_b = (sig_a.len() as f32 * (1.0 - ov)) as usize;
            let (mut a_ok, mut b_ok, mut plain_b) = (0u32, 0u32, 0u32);
            for &seed in &seeds {
                let composite = superpose(&[(sig_a.clone(), 0, 1.0), (sig_b.clone(), delay_b, gb)]);
                let rx = Channel::awgn(snr, seed).process(&composite);

                let mut sic = SicReceiver::new(profile);
                let res = sic.recover(&rx, 2);
                if res.payloads.iter().any(|p| p == &data_a) {
                    a_ok += 1;
                }
                if res.payloads.iter().any(|p| p == &data_b) {
                    b_ok += 1;
                }

                let mut dec = Decoder::new(profile);
                dec.push(&rx);
                dec.flush();
                let mut plain = Vec::new();
                while let Some(ev) = dec.next_event() {
                    if let Event::Decoded(m) = ev {
                        plain.push(m);
                    }
                }
                if plain.iter().any(|p| p == &data_b) {
                    plain_b += 1;
                }
            }
            let n = seeds.len() as f32;
            let (ra, rb, rp) = (a_ok as f32 / n, b_ok as f32 / n, plain_b as f32 / n);
            println!(
                "{:>7.0}% | {:>5.1} | {:>9.0}% | {:>9.0}% | {:>11.0}%",
                ov * 100.0,
                gb,
                ra * 100.0,
                rb * 100.0,
                rp * 100.0
            );
            rows.push((ov, gb, ra, rb, rp));
        }
    }

    let mut json = String::from("{\n  \"snr_db\": 28,\n  \"points\": [\n");
    for (i, (ov, gb, ra, rb, rp)) in rows.iter().enumerate() {
        json.push_str(&format!(
            "    {{ \"overlap\": {:.2}, \"gain_b\": {:.1}, \"sic_a\": {:.2}, \"sic_b\": {:.2}, \"plain_b\": {:.2} }}{}\n",
            ov, gb, ra, rb, rp,
            if i + 1 < rows.len() { "," } else { "" }
        ));
    }
    json.push_str("  ]\n}\n");
    let path = "target/multi-sender-overlap.json";
    if std::fs::write(path, &json).is_ok() {
        println!("\nwrote {path}");
    }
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
    println!(
        "{:>5} | {:>14} | {:>14}",
        "SNR", "acquired/total", "false-positive"
    );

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
            acquired, total, false_pos, TRIALS_PER_CELL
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
            None => println!(
                "{:>8.1}% | {:>7} | {:>6} | {:>9} | {:>7}",
                loss_pct, "-", "-", "-", "diverged"
            ),
        }
    }
}

/// A4: real-PHY closed-loop duplex sweep. Unlike [`duplex_sweep`] (which uses a
/// sim `LossModel` on packet indices), this runs each forward fountain packet
/// and each reverse [`AckFrame`] as an *actual* PHY frame through
/// `Channel::room` at a range of SNRs, with strict half-duplex turn-taking. It
/// reports, per SNR, the feedback rounds and forward frames the measured-ACK
/// loop needs vs the open-loop worst-case fixed margin. Writes
/// `target/duplex-sweep-phy.json`.
fn duplex_sweep_phy() {
    use sonance::profile::INTER_FRAME_GAP_SAMPLES;
    use sonance::transport::{MultiTransportReceiver, TransportSender};
    use sonance::{AckFrame, Decoder, Encoder, Event, Profile};

    const MTU: u16 = 180;
    const SRC: u16 = 7;
    const MAX_ROUNDS: usize = 20;
    let data: Vec<u8> = (0..4000)
        .map(|i| (i as u8).wrapping_mul(37).wrapping_add(5))
        .collect();
    let snrs: [f32; 6] = [9.0, 12.0, 15.0, 20.0, 26.0, 32.0];
    let open_loop_frames = TransportSender::new_with_source(&data, MTU, SRC)
        .packets(60)
        .len();

    let phy_round_trip = |enc: &Encoder, ch: &Channel, bytes: &[u8]| -> Vec<Vec<u8>> {
        let mut feed = vec![0.0f32; 1500];
        feed.extend_from_slice(&enc.encode(bytes));
        feed.extend(std::iter::repeat_n(0.0, 1500));
        let rx = ch.process(&feed);
        let mut dec = Decoder::new(enc.profile());
        dec.push(&rx);
        dec.flush();
        let mut out = Vec::new();
        while let Some(ev) = dec.next_event() {
            if let Event::Decoded(m) = ev {
                out.push(m);
            }
        }
        out
    };

    println!(
        "duplex-sweep-phy — {} bytes through Channel::room, open-loop worst case = {} frames",
        data.len(),
        open_loop_frames
    );
    println!(
        "{:>5} | {:>7} | {:>13} | {:>9} | {:>5}",
        "SNR", "rounds", "fwd frames", "saved", "ok"
    );
    println!("{}", "-".repeat(52));

    let mut rows: Vec<(f32, usize, usize, bool)> = Vec::new();
    for &snr in &snrs {
        let fwd_enc = Encoder::new(Profile::Balanced);
        let ack_enc = Encoder::new(Profile::Balanced);
        let fwd_chan = Channel::room(RoomKind::Small, SAMPLE_RATE, snr, 0xF0_0001);
        let rev_chan = Channel::room(RoomKind::Small, SAMPLE_RATE, snr, 0xF0_0002);
        let sender = TransportSender::new_with_source(&data, MTU, SRC);
        let mut rx = MultiTransportReceiver::new();

        let mut repair: u32 = 2;
        let mut sent_so_far = 0usize;
        let mut fwd_frames = 0usize;
        let mut rounds = 0usize;
        let mut done: Option<Vec<u8>> = None;

        for round in 0..MAX_ROUNDS {
            rounds = round + 1;
            let all = sender.packets(repair);
            for pkt in all.iter().skip(sent_so_far) {
                fwd_frames += 1;
                for msg in phy_round_trip(&fwd_enc, &fwd_chan, pkt) {
                    if let Some((_sid, payload)) = rx.push(&msg) {
                        done = Some(payload);
                    }
                }
            }
            sent_so_far = all.len();
            if done.is_some() {
                break;
            }
            let _gap = INTER_FRAME_GAP_SAMPLES; // half-duplex hand-over
            let needed = rx.symbols_needed(SRC);
            let ack = if needed == 0 {
                AckFrame::Complete
            } else {
                AckFrame::NeedMore {
                    needed: if needed == u32::MAX { 2 } else { needed },
                }
            };
            let acked = phy_round_trip(&ack_enc, &rev_chan, &ack.serialize());
            match acked.iter().find_map(|m| AckFrame::parse(m)) {
                Some(AckFrame::Complete) => break,
                Some(AckFrame::NeedMore { needed }) => repair += needed,
                None => repair += 2, // ACK lost: probe forward a little anyway
            }
        }

        let ok = done.as_deref() == Some(&data[..]);
        let saved = open_loop_frames as i64 - fwd_frames as i64;
        println!(
            "{:>5.0} | {:>7} | {:>13} | {:>9} | {:>5}",
            snr,
            rounds,
            fwd_frames,
            saved,
            if ok { "yes" } else { "NO" }
        );
        rows.push((snr, rounds, fwd_frames, ok));
    }

    let mut json = String::from("{\n");
    json.push_str(&format!(
        "  \"payload_bytes\": {},\n  \"open_loop_frames\": {},\n  \"points\": [\n",
        data.len(),
        open_loop_frames
    ));
    for (i, (snr, rounds, frames, ok)) in rows.iter().enumerate() {
        json.push_str(&format!(
            "    {{ \"snr_db\": {:.0}, \"rounds\": {}, \"forward_frames\": {}, \"ok\": {} }}{}\n",
            snr,
            rounds,
            frames,
            ok,
            if i + 1 < rows.len() { "," } else { "" }
        ));
    }
    json.push_str("  ]\n}\n");
    let path = "target/duplex-sweep-phy.json";
    if std::fs::write(path, &json).is_ok() {
        println!("\nwrote {path}");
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
            print!(
                " | {:>7}/{} gp{:>5.0}",
                cell.success, TRIALS, cell.goodput_bps
            );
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

    // Use the production constant so this number tracks the live gap.
    const GAP: usize = sonance::profile::INTER_FRAME_GAP_SAMPLES;
    let sizes = [256usize, 1024, 4096, 16384];

    // (channel label, channel builder, repair_per_block). AWGN is the clean
    // baseline (no repair tax); CloseRange is the realistic target room (~50 ms
    // tail), which needs RaptorQ headroom because a corrupted superframe must be
    // recoverable. reverb_only (no 300-9000 Hz band-limit) so FastWide's 9-14 kHz
    // band is measured fairly, not erased by the harness.
    type ChannelCase = (&'static str, Box<dyn Fn(u64) -> Channel>, u32);
    let channels: [ChannelCase; 2] = [
        ("AWGN 32dB", Box::new(|seed| Channel::awgn(32.0, seed)), 0),
        (
            "CloseRange 28dB",
            Box::new(|seed| Channel::reverb_only(RoomKind::CloseRange, 48_000.0, 28.0, seed)),
            4,
        ),
    ];

    println!(
        "sonance delivered-goodput comparison — per-profile MTU, gap {GAP} samples\n\
         reverb rows carry RaptorQ repair margin (repair/block shown); AWGN row is repair-free.\n"
    );
    println!(
        "{:>7} | {:>22} | {:>16} | {:>6} | {:>7} | {:>10} | {:>11}",
        "bytes", "strategy", "channel", "repair", "frames", "t-o-a (s)", "goodput b/s"
    );
    println!("{}", "-".repeat(96));

    for (chan_label, make_chan, repair) in &channels {
        let repair = *repair;
        // Negotiate the Auto rung once per channel (link doesn't change per size).
        let heard = make_chan(0xA070).process(&sounding_signal(Profile::Auto));
        let auto_rung = select_from_sounding(Profile::Auto, &heard).rung;

        for &n in &sizes {
            let payload: Vec<u8> = (0..n)
                .map(|i| (i as u8).wrapping_mul(37).wrapping_add(11))
                .collect();

            // (label, profile, superframe?, frames)
            let mut variants: Vec<(&str, Profile, bool, Vec<Vec<f32>>)> = Vec::new();

            let bal = StreamSender::new(
                Profile::Balanced,
                MockSink::new(48_000),
                Profile::Balanced.recommended_mtu(),
            );
            variants.push((
                "balanced (1 pkt/frame)",
                Profile::Balanced,
                false,
                bal.encode_frames(&payload, repair),
            ));

            let bal_sf = StreamSender::new(
                Profile::Balanced,
                MockSink::new(48_000),
                Profile::Balanced.recommended_mtu(),
            );
            variants.push((
                "balanced superframe x8",
                Profile::Balanced,
                true,
                bal_sf.encode_superframes(&payload, repair, 8),
            ));

            let fast = StreamSender::new(
                Profile::Fast,
                MockSink::new(48_000),
                Profile::Fast.recommended_mtu(),
            );
            variants.push((
                "fast superframe x8",
                Profile::Fast,
                true,
                fast.encode_superframes(&payload, repair, 8),
            ));

            let fastwide = StreamSender::new(
                Profile::FastWide,
                MockSink::new(48_000),
                Profile::FastWide.recommended_mtu(),
            );
            variants.push((
                "fastwide superframe x8",
                Profile::FastWide,
                true,
                fastwide.encode_superframes(&payload, repair, 8),
            ));

            let auto_tx = StreamSender::new(
                Profile::Auto,
                MockSink::new(48_000),
                Profile::Auto.recommended_mtu(),
            )
            .with_rate(auto_rung.qam, auto_rung.code);
            variants.push((
                "auto superframe x8",
                Profile::Auto,
                true,
                auto_tx.encode_superframes(&payload, repair, 8),
            ));

            for (label, profile, superframe, frames) in variants {
                let chan = make_chan(0x6000);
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
                    "{:>7} | {:>22} | {:>16} | {:>6} | {:>7} | {:>10.3} | {:>11.0}{}",
                    n,
                    label,
                    chan_label,
                    repair,
                    frames.len(),
                    toa,
                    gp,
                    if ok { "" } else { "  (decode FAILED)" }
                );
            }
            println!();
        }
    }

    println!(
        "goodput = payload_bits / total time-on-air (incl. inter-frame gaps).\n\
         superframe rows amortize the per-frame preamble across 8 packets — the speed win.\n\
         CloseRange (~50 ms reverb) is the realistic close-range target; its repair margin is the reliability tax."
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
fn measure_rung_payload(
    rung: RateRung,
    payload_len: usize,
    make_chan: &dyn Fn(u64) -> Channel,
) -> Cell {
    let enc = Encoder::with_rate(Profile::Auto, rung.qam, rung.code);
    let payload: Vec<u8> = (0..payload_len)
        .map(|i| (i as u8).wrapping_mul(31).wrapping_add(7))
        .collect();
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
        println!(
            "sonance goodput / PER sweep — AWGN, {PAYLOAD}-byte packets, {TRIALS} trials/cell\n"
        );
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

/// B4: per-subcarrier bit-loading gain on a frequency-selective channel.
///
/// On a reverberant/selective channel the per-bin SNR varies widely — deep
/// notches in some bins, strong gain in others. A single uniform QAM order is
/// bounded by the *weakest* usable bin; per-subcarrier bit-loading lets strong
/// bins carry dense constellations while faded bins drop to robust orders.
///
/// This sweep drives the water-fill allocator with a frequency-selective SNR
/// profile (a smooth tilt across the band plus periodic notches, centered at
/// each mean SNR) and reports the bit-loaded aggregate bits/symbol vs the best
/// single uniform order. The profile is the controllable, reproducible stand-in
/// for a selective room: the live per-bin probe (`probe_per_bin_from_sounding`)
/// feeds the *same* allocator on real captures, but at pilot_spacing=4 the live
/// probe undersamples a long-reverb channel, so the gain is demonstrated here on
/// a fully-specified selectivity profile.
fn bitload_sweep() {
    use sonance::auto::bitloading_gain;

    // 256 data bins (Balanced-profile scale). Selectivity: a ±SPREAD dB tilt
    // across the band plus a periodic comb of deep notches.
    const N_BINS: usize = 256;
    const SPREAD_DB: f32 = 18.0;
    let mean_snrs: Vec<f32> = (6..=42).step_by(3).map(|x| x as f32).collect();

    println!(
        "sonance per-subcarrier bit-loading gain — frequency-selective profile \
         ({N_BINS} bins, ±{SPREAD_DB:.0} dB tilt + notches)\n"
    );
    println!(
        "{:>8} | {:>14} | {:>14} | {:>10} | {:>6}",
        "mean SNR", "bitloaded b/sym", "uniform b/sym", "uniform Q", "gain x"
    );
    println!("{}", "-".repeat(64));

    let mut json_rows: Vec<String> = Vec::new();
    for &mean in &mean_snrs {
        // Frequency-selective per-bin SNR: linear tilt across the band, with a
        // periodic notch every 8th bin (−SPREAD dB) emulating reverb fades.
        let per_bin: Vec<f32> = (0..N_BINS)
            .map(|i| {
                let tilt = -SPREAD_DB / 2.0 + SPREAD_DB * (i as f32 / (N_BINS - 1) as f32);
                let notch = if i % 8 == 0 { -SPREAD_DB } else { 0.0 };
                mean + tilt + notch
            })
            .collect();

        let (bl, uni, uorder) = bitloading_gain(&per_bin);
        let gain = if uni > 0 {
            bl as f64 / uni as f64
        } else {
            f64::INFINITY
        };
        println!("{mean:>8.0} | {bl:>14} | {uni:>14} | {uorder:>10?} | {gain:>6.2}");
        json_rows.push(format!(
            "    {{ \"mean_snr_db\": {mean:.0}, \"bitloaded_bits_per_symbol\": {bl}, \"uniform_bits_per_symbol\": {uni}, \"gain\": {gain:.3} }}"
        ));
    }

    let json = format!(
        "{{\n  \"bins\": {N_BINS},\n  \"spread_db\": {SPREAD_DB},\n  \"points\": [\n{}\n  ]\n}}\n",
        json_rows.join(",\n")
    );
    let path = "target/bitload-sweep.json";
    if std::fs::write(path, &json).is_ok() {
        println!("\nwrote {path}");
    }
}

/// C3: time-varying (moving-talker) channel sweep.
///
/// A moving talker is modelled by `Channel::with_motion`: a complex-gain
/// envelope ramp (the talker drifting toward/away) plus an accelerating Doppler
/// carrier drift, on top of a small reverberant room. We sweep increasing
/// Doppler acceleration at a comfortable SNR and decode each case with the
/// per-symbol pilot tracker ON vs OFF (`Decoder::set_tracking`), reporting the
/// per-cell success rate and the **max reliable Doppler** (the largest rate at
/// which success stays ≥ `RELIABLE`) for each path — a motion-tolerance proxy.
///
/// This is the measured companion to `sonance/tests/w3_timevarying.rs`: it makes
/// visible the empirical finding documented there — the production stateless
/// front-end (coarse Schmidl-Cox + per-symbol pilot-interpolated re-estimation)
/// already tracks motion up to a sharp cliff, beyond which both paths fail
/// together, so the reference tracker neither wins nor (thanks to the C2
/// confidence gate) regresses. Writes `target/sweep-room-motion.json`.
fn sweep_room_motion() {
    const RELIABLE: f32 = 0.9;
    const MOTION_TRIALS: u32 = 24;
    const SNR_DB: f32 = 30.0;
    // (gain_start, gain_end): static, moving away, moving away hard.
    let gains: [(f32, f32); 3] = [(1.0, 1.0), (1.0, 0.7), (1.0, 0.5)];
    // Doppler acceleration (cycles/sample²). 0 = no carrier drift.
    let dopplers: [f32; 8] = [0.0, 1e-9, 2e-9, 4e-9, 6e-9, 6.5e-9, 7e-9, 8e-9];

    // 96-byte payload spanning many OFDM symbols so drift accumulates.
    let payload: Vec<u8> = (0..PAYLOAD)
        .map(|i| (i as u8).wrapping_mul(31).wrapping_add(7))
        .collect();
    let enc = Encoder::new(Profile::Balanced);
    let frame = {
        let mut f = vec![0.0f32; 2000];
        f.extend_from_slice(&enc.encode(&payload));
        f.extend(std::iter::repeat_n(0.0, 2000));
        f
    };

    let run = |ch: &Channel, track: bool| -> bool {
        let rx = ch.process(&frame);
        let mut dec = Decoder::new(Profile::Balanced);
        dec.set_tracking(track);
        dec.push(&rx);
        dec.flush();
        while let Some(ev) = dec.next_event() {
            if let Event::Decoded(m) = ev {
                return m == payload;
            }
        }
        false
    };
    let success_rate = |gs: f32, ge: f32, dop: f32, track: bool| -> f32 {
        let mut ok = 0u32;
        for t in 0..MOTION_TRIALS {
            let ch = Channel::with_motion(
                RoomKind::Small,
                SAMPLE_RATE,
                SNR_DB,
                gs,
                ge,
                dop,
                0xC3_0000 + t as u64,
            );
            if run(&ch, track) {
                ok += 1;
            }
        }
        ok as f32 / MOTION_TRIALS as f32
    };

    println!(
        "sonance motion sweep — room(Small) + gain ramp + Doppler, {SNR_DB} dB, \
         {PAYLOAD}-byte packets, {MOTION_TRIALS} trials/cell\n"
    );
    println!(
        "{:>12} | {:>11} | {:>10} | {:>10}",
        "gain", "doppler", "track on", "track off"
    );
    println!("{}", "-".repeat(52));

    let mut rows: Vec<(f32, f32, f32, f32, f32)> = Vec::new();
    for &(gs, ge) in &gains {
        let mut max_reliable_on = -1.0f32;
        let mut max_reliable_off = -1.0f32;
        for &dop in &dopplers {
            let on = success_rate(gs, ge, dop, true);
            let off = success_rate(gs, ge, dop, false);
            if on >= RELIABLE {
                max_reliable_on = dop;
            }
            if off >= RELIABLE {
                max_reliable_off = dop;
            }
            println!(
                "{:>5.1}->{:<5.1} | {:>11.1e} | {:>9.0}% | {:>9.0}%",
                gs,
                ge,
                dop,
                on * 100.0,
                off * 100.0
            );
            rows.push((ge, dop, on, off, 0.0));
        }
        println!(
            "  -> gain {gs}->{ge}: max reliable Doppler  on={max_reliable_on:.1e}  off={max_reliable_off:.1e}\n"
        );
    }

    let mut json = String::from("{\n");
    json.push_str(&format!(
        "  \"trials\": {MOTION_TRIALS},\n  \"payload_bytes\": {PAYLOAD},\n  \"snr_db\": {SNR_DB:.0},\n  \"reliable_threshold\": {RELIABLE},\n"
    ));
    json.push_str("  \"cells\": [\n");
    for (i, (ge, dop, on, off, _)) in rows.iter().enumerate() {
        json.push_str(&format!(
            "    {{ \"gain_end\": {:.2}, \"doppler\": {:.3e}, \"success_on\": {:.3}, \"success_off\": {:.3} }}{}\n",
            ge,
            dop,
            on,
            off,
            if i + 1 < rows.len() { "," } else { "" }
        ));
    }
    json.push_str("  ]\n}\n");
    let path = "target/sweep-room-motion.json";
    if std::fs::write(path, &json).is_ok() {
        println!("wrote {path}");
    }
}

#[allow(clippy::type_complexity)]
fn build_json(rows: &[(f32, RateRung, f32, RateRung, f32, Vec<(RateRung, u32, f32)>)]) -> String {
    let mut s = String::from("{\n");
    s.push_str(&format!(
        "  \"trials\": {TRIALS},\n  \"payload_bytes\": {PAYLOAD},\n"
    ));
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
        s.push_str(&format!(
            "] }}{}\n",
            if i + 1 < rows.len() { "," } else { "" }
        ));
    }
    s.push_str("  ]\n}\n");
    s
}

/// E4: head-to-head benchmark of sonance vs Quiet's *documented* published
/// characteristics, on the four axes the roadmap names — **range**,
/// **robustness**, **recovery**, and **goodput**.
///
/// Quiet (<https://github.com/quiet/quiet>) ships no machine-readable benchmark
/// and isn't a Rust crate, so we cannot drive its decoder from this harness.
/// Instead this measures sonance end-to-end through the *same* deterministic
/// channel simulator the rest of the sweeps use, and prints each result beside
/// Quiet's published behavior (clearly labeled `[ref]`) so the comparison is
/// explicit and honest rather than a fabricated capture. The Quiet references:
///   * Range: Quiet's GUI README documents reliable transfer at *close range*
///     (~handset-to-handset / ~1 m) for its audible profiles.
///   * Robustness: Quiet's profiles below ~10–15 dB SNR over the air typically
///     fail; it has no fountain layer, so a lost frame loses that block.
///   * Recovery: a one-shot Quiet transfer interrupted by interference does not
///     self-heal — there is no rateless repair, so the transfer must restart.
///   * Goodput: Quiet's audible profiles sit in the ~1–7 kbps band; its
///     ultrasonic profile is far lower.
///
/// Every reference above is documented behavior, not a measured local capture;
/// only the sonance column is measured here. Writes `target/bench-vs-quiet.json`.
fn bench_vs_quiet() {
    // The Robust profile is the demo's recommended default — the realistic
    // "most reliable" operating mode, and the right thing to compare against
    // Quiet's audible profiles.
    let profile = Profile::Robust;
    let room = RoomKind::CloseRange;
    let payload: Vec<u8> = (0..2000)
        .map(|i| (i as u8).wrapping_mul(37).wrapping_add(11))
        .collect();

    println!(
        "bench-vs-quiet — sonance ({profile:?}) measured through Channel::room vs Quiet [ref]\n\
         (Quiet has no Rust/benchmark API; its column is documented behavior, not a local capture)\n"
    );

    // ---- Axis 1: RANGE (proxy = the hardest room where a byte-exact transfer
    // still holds, each at a representative SNR). Longer reverb tail == larger
    // delay spread == a proxy for greater range/room size.
    let range_cases: [(RoomKind, f32); 4] = [
        (RoomKind::Small, 18.0),
        (RoomKind::CloseRange, 20.0),
        (RoomKind::Normal, 26.0),
        (RoomKind::Hall, 30.0),
    ];
    let mut deepest: Option<(RoomKind, f32)> = None;
    println!("[range] byte-exact transfer vs room reverb (delay-spread proxy for range):");
    for (kind, snr) in range_cases {
        let ok = transfer_completes(&payload, profile, kind, snr, 32, None);
        println!(
            "  {:>10?} @ {:>4.0} dB  ->  {}",
            kind,
            snr,
            if ok { "OK" } else { "fail" }
        );
        if ok {
            deepest = Some((kind, snr));
        }
    }
    let range_note = match deepest {
        Some((k, _)) => format!("{k:?} reverb (delay spread well beyond Quiet's ~1 m close-range)"),
        None => "none in range".to_string(),
    };

    // ---- Axis 2: ROBUSTNESS (lowest SNR with byte-exact transfer in the
    // CloseRange room). Quiet [ref]: typically needs ~10–15 dB over the air.
    println!("\n[robustness] lowest SNR with a byte-exact transfer (CloseRange room):");
    let mut robust_floor: Option<f32> = None;
    for snr in [10.0f32, 13.0, 16.0, 19.0, 22.0] {
        let ok = transfer_completes(&payload, profile, room, snr, 40, None);
        println!("  {:>4.0} dB  ->  {}", snr, if ok { "OK" } else { "fail" });
        if ok && robust_floor.is_none() {
            robust_floor = Some(snr);
        }
    }

    // ---- Axis 3: RECOVERY (a burst of broadband interference partway through
    // the transfer; does it still complete?). sonance's fountain layer should
    // ride through lost frames. Quiet [ref]: no rateless repair — restart.
    println!("\n[recovery] transfer through a mid-stream interference burst (CloseRange, 22 dB):");
    let burst = Some(Burst {
        // Broadband noise (~25% of signal amplitude) over the middle third of
        // the air time — a realistic "someone talks over it" event.
        start_frac: 0.4,
        end_frac: 0.6,
        amplitude: 0.25,
    });
    let clean = transfer_completes(&payload, profile, room, 22.0, 64, None);
    let recovered = transfer_completes(&payload, profile, room, 22.0, 64, burst);
    println!(
        "  clean: {}   with-burst: {}  (extra repair rides through lost frames)",
        if clean { "OK" } else { "fail" },
        if recovered { "RECOVERED" } else { "failed" }
    );

    // ---- Axis 4: GOODPUT (delivered bits/s of the Auto profile in the
    // CloseRange room at 22 dB). Quiet [ref]: ~1–7 kbps audible.
    let make_chan = move |seed: u64| Channel::room(room, SAMPLE_RATE, 22.0, seed);
    let (auto_rung, auto_gp) = measure_auto(22.0, &make_chan);
    println!(
        "\n[goodput] Auto profile @ CloseRange/22 dB: {:.0} b/s on {:?} r{}",
        auto_gp,
        auto_rung.qam,
        auto_rung.code.wire_id()
    );

    println!("\nsummary (sonance measured | Quiet [ref] documented):");
    println!("  range      : {range_note}  |  ~1 m close range");
    println!(
        "  robustness : floor {} dB SNR  |  ~10–15 dB",
        robust_floor
            .map(|f| format!("{f:.0}"))
            .unwrap_or_else(|| ">22".into())
    );
    println!(
        "  recovery   : {}  |  none (must restart)",
        if recovered {
            "rides through interference"
        } else {
            "failed"
        }
    );
    println!("  goodput    : {auto_gp:.0} b/s Auto  |  ~1–7 kbps audible");

    let json = format!(
        "{{\n  \"room\": \"{room:?}\",\n  \"payload_bytes\": {},\n  \"range\": {{ \"deepest_room\": \"{}\" }},\n  \"robustness\": {{ \"floor_snr_db\": {} }},\n  \"recovery\": {{ \"through_interference\": {} }},\n  \"goodput\": {{ \"auto_bps\": {:.1}, \"qam\": \"{:?}\", \"code_id\": {} }},\n  \"quiet_ref\": {{ \"range\": \"~1 m\", \"robustness_snr_db\": \"10-15\", \"recovery\": \"none\", \"goodput_bps\": \"1000-7000\" }}\n}}\n",
        payload.len(),
        deepest.map(|(k, _)| format!("{k:?}")).unwrap_or_else(|| "none".into()),
        robust_floor.map(|f| format!("{f:.0}")).unwrap_or_else(|| "null".into()),
        recovered,
        auto_gp,
        auto_rung.qam,
        auto_rung.code.wire_id(),
    );
    let path = "target/bench-vs-quiet.json";
    if std::fs::write(path, &json).is_ok() {
        println!("\nwrote {path}");
    }
}

/// A burst of broadband interference injected over a fraction of the air time,
/// used by [`bench_vs_quiet`]'s recovery axis.
#[derive(Clone, Copy)]
struct Burst {
    start_frac: f32,
    end_frac: f32,
    amplitude: f32,
}

/// Run a full fountain transfer of `payload` from one `StreamSender` through
/// `Channel::room(kind, .., snr, ..)` into a `MultiStreamReceiver`, optionally
/// injecting a mid-stream interference `burst`, and report whether the payload
/// reconstructs byte-exact. `repair` sets the fountain repair symbols per block.
fn transfer_completes(
    payload: &[u8],
    profile: Profile,
    kind: RoomKind,
    snr_db: f32,
    repair: u32,
    burst: Option<Burst>,
) -> bool {
    const SRC: u16 = 42;
    let tx = StreamSender::new_with_source(profile, MockSink::new(48_000), 180, SRC);
    let frames = tx.encode_frames(payload, repair);

    // Concatenate every frame (with inter-frame gaps) into one air signal, then
    // push the whole thing through the room once.
    let mut air: Vec<f32> = Vec::new();
    for frame in &frames {
        air.extend_from_slice(frame);
        air.extend(std::iter::repeat_n(0.0f32, 1200));
    }
    if let Some(b) = burst {
        inject_burst(&mut air, b);
    }
    let chan = Channel::room(kind, SAMPLE_RATE, snr_db, 0xBEEF_0001);
    let heard = chan.process(&air);

    let src = MockSource::new(48_000, heard);
    let mut rx = MultiStreamReceiver::new(profile, src);
    let got = rx.recv_all().unwrap_or_default();
    got.into_iter()
        .any(|(sid, data)| sid == SRC && data == payload)
}

/// Add broadband (white) interference over the `[start_frac, end_frac)` span of
/// `air`, scaled by `amplitude`. Deterministic via a small inline LCG so xtask
/// needs no RNG dependency.
fn inject_burst(air: &mut [f32], b: Burst) {
    let n = air.len();
    let lo = ((b.start_frac.clamp(0.0, 1.0)) * n as f32) as usize;
    let hi = ((b.end_frac.clamp(0.0, 1.0)) * n as f32) as usize;
    let mut state: u64 = 0x1A7E_B005_DEAD_BEEF;
    for s in air.iter_mut().take(hi).skip(lo) {
        // xorshift64* -> uniform in [-1, 1).
        state ^= state >> 12;
        state ^= state << 25;
        state ^= state >> 27;
        let bits = state.wrapping_mul(0x2545_F491_4F6C_DD1D);
        let unit = ((bits >> 40) as f32 / (1u32 << 24) as f32) * 2.0 - 1.0;
        *s += unit * b.amplitude;
    }
}
