//! Transport-layer tests, written first (M3, test-first).
//!
//! These pin the contract before the implementation exists:
//!   1. A payload fountain-encoded into packets reconstructs from *any*
//!      sufficient subset (the erasure-code promise).
//!   2. Dropping a realistic fraction of packets still reconstructs, as long as
//!      enough arrive.
//!   3. Too few packets => `None` (clean failure, never a wrong answer).
//!   4. The end-to-end integrity hash catches a corrupted reconstruction.
//!   5. Packets are self-describing (carry the OTI), so order doesn't matter
//!      and the receiver needs no out-of-band setup.

use rand::rngs::StdRng;
use rand::seq::SliceRandom;
use rand::SeedableRng;

use sonance_transport::{MultiTransportReceiver, TransportReceiver, TransportSender};

fn payload(n: usize) -> Vec<u8> {
    (0..n).map(|i| (i * 31 + 7) as u8).collect()
}

#[test]
fn round_trips_with_no_loss() {
    let data = payload(4096);
    let tx = TransportSender::new(&data, 200);
    let packets = tx.packets(0); // source symbols only, no repair
    let mut rx = TransportReceiver::new();
    let mut out = None;
    for p in packets {
        if let Some(d) = rx.push(&p) {
            out = Some(d);
            break;
        }
    }
    assert_eq!(out.as_deref(), Some(&data[..]));
}

#[test]
fn reconstructs_from_any_sufficient_subset() {
    // Shuffle the packet order and add repair symbols; reconstruction must not
    // depend on which packets (or in what order) we happened to receive.
    let data = payload(8000);
    let tx = TransportSender::new(&data, 256);
    let mut packets = tx.packets(50); // generous repair overhead
    let mut rng = StdRng::seed_from_u64(0xF0017A1);
    packets.shuffle(&mut rng);

    let mut rx = TransportReceiver::new();
    let mut out = None;
    for p in &packets {
        if let Some(d) = rx.push(p) {
            out = Some(d);
            break;
        }
    }
    assert_eq!(out.as_deref(), Some(&data[..]));
}

#[test]
fn survives_heavy_symbol_loss() {
    // Drop ~35% of packets at random; with enough repair overhead the rest
    // still reconstruct.
    let data = payload(6000);
    let tx = TransportSender::new(&data, 200);
    let mut packets = tx.packets(80);
    let mut rng = StdRng::seed_from_u64(0xBADC0DE);
    packets.shuffle(&mut rng);

    let mut rx = TransportReceiver::new();
    let mut out = None;
    let mut delivered = 0usize;
    for (i, p) in packets.iter().enumerate() {
        // Drop every third packet (~33%).
        if i % 3 == 0 {
            continue;
        }
        delivered += 1;
        if let Some(d) = rx.push(p) {
            out = Some(d);
            break;
        }
    }
    assert_eq!(
        out.as_deref(),
        Some(&data[..]),
        "failed after {delivered} packets"
    );
}

#[test]
fn too_few_packets_yields_none() {
    // With strictly fewer packets than source symbols, the decoder must return
    // None — never a wrong reconstruction.
    let data = payload(4000);
    let tx = TransportSender::new(&data, 200);
    let packets = tx.packets(0);
    let keep = packets.len() / 2; // not enough
    let mut rx = TransportReceiver::new();
    let mut got = None;
    for p in packets.iter().take(keep) {
        if let Some(d) = rx.push(p) {
            got = Some(d);
        }
    }
    assert!(got.is_none(), "decoded from too few packets");
}

#[test]
fn packets_are_self_describing_and_order_independent() {
    // A single packet bootstraps the receiver's config; feeding packets fully
    // reversed must still work.
    let data = payload(3000);
    let tx = TransportSender::new(&data, 220);
    let mut packets = tx.packets(20);
    packets.reverse();
    let mut rx = TransportReceiver::new();
    let mut out = None;
    for p in &packets {
        if let Some(d) = rx.push(p) {
            out = Some(d);
            break;
        }
    }
    assert_eq!(out.as_deref(), Some(&data[..]));
}

#[test]
fn empty_payload_round_trips() {
    let data: Vec<u8> = Vec::new();
    let tx = TransportSender::new(&data, 200);
    let packets = tx.packets(2);
    let mut rx = TransportReceiver::new();
    let mut out = None;
    for p in &packets {
        if let Some(d) = rx.push(p) {
            out = Some(d);
            break;
        }
    }
    assert_eq!(out.as_deref(), Some(&data[..]));
}

/// Round-robin interleave several packet streams into one flat sequence, so the
/// receiver sees the kind of mixed traffic two concurrent senders produce.
fn interleave(streams: Vec<Vec<Vec<u8>>>) -> Vec<Vec<u8>> {
    let max = streams.iter().map(|s| s.len()).max().unwrap_or(0);
    let mut out = Vec::new();
    for i in 0..max {
        for s in &streams {
            if let Some(p) = s.get(i) {
                out.push(p.clone());
            }
        }
    }
    out
}

#[test]
fn multi_receiver_demuxes_two_interleaved_sources() {
    // Two senders with distinct ids transmit different payloads; their packets
    // arrive interleaved on one shared stream. The current single-decoder
    // `TransportReceiver` would feed both senders' packets into one RaptorQ
    // decoder and corrupt it; `MultiTransportReceiver` must keep them apart.
    let data_a = payload(5000);
    let data_b: Vec<u8> = (0..4000).map(|i| (i * 17 + 3) as u8).collect();

    let pa = TransportSender::new_with_source(&data_a, 200, 11).packets(30);
    let pb = TransportSender::new_with_source(&data_b, 200, 22).packets(30);
    let mixed = interleave(vec![pa, pb]);

    let mut rx = MultiTransportReceiver::new();
    let mut got_a = None;
    let mut got_b = None;
    for p in &mixed {
        if let Some((src, data)) = rx.push(p) {
            match src {
                11 => got_a = Some(data),
                22 => got_b = Some(data),
                other => panic!("unexpected source id {other}"),
            }
        }
    }
    assert_eq!(got_a.as_deref(), Some(&data_a[..]), "source 11 payload");
    assert_eq!(got_b.as_deref(), Some(&data_b[..]), "source 22 payload");
}

#[test]
fn multi_receiver_reconstructs_long_multiblock_while_interleaved() {
    // A large (multi-block) payload from one source must reconstruct even while
    // a second source's frames are interleaved with random loss/order.
    let big = payload(60_000);
    let other = payload(2000);

    let pbig = TransportSender::new_with_source(&big, 256, 1).packets(120);
    let poth = TransportSender::new_with_source(&other, 256, 2).packets(40);
    let mut mixed = interleave(vec![pbig, poth]);
    let mut rng = StdRng::seed_from_u64(0x5151);
    mixed.shuffle(&mut rng);

    let mut rx = MultiTransportReceiver::new();
    let mut got_big = None;
    let mut got_other = None;
    for (i, p) in mixed.iter().enumerate() {
        // Drop ~20% to exercise erasure recovery under interleaving.
        if i % 5 == 0 {
            continue;
        }
        if let Some((src, data)) = rx.push(p) {
            match src {
                1 => got_big = Some(data),
                2 => got_other = Some(data),
                other => panic!("unexpected source id {other}"),
            }
        }
    }
    assert_eq!(
        got_big.as_deref(),
        Some(&big[..]),
        "long source reconstructs"
    );
    assert_eq!(
        got_other.as_deref(),
        Some(&other[..]),
        "short source reconstructs"
    );
}

// --- A1: measured ACK (converging upper bound on outstanding symbol need) ---

#[test]
fn symbols_needed_converges_to_zero_as_packets_arrive() {
    // The RaptorQ decoder is opaque (no exact "missing symbols" query), so the
    // receiver can only report a *converging upper bound*: a non-negative count
    // that is monotonically non-increasing as distinct packets arrive and hits
    // exactly 0 once the transfer completes. This is the measured signal that
    // replaces duplex.rs's synthesized `top_up_for_round` guess.
    let data = payload(6000);
    let tx = TransportSender::new(&data, 200);
    let packets = tx.packets(40);

    let mut rx = TransportReceiver::new();
    // Before any packet, the need is unknown-but-finite (we report u32::MAX as
    // "not yet bootstrapped"); after the first header it becomes a real bound.
    let mut last = u32::MAX;
    let mut completed = false;
    for p in &packets {
        let done = rx.push(p);
        let now = rx.symbols_needed();
        if last != u32::MAX {
            assert!(
                now <= last,
                "symbols_needed must be monotonically non-increasing: {now} > {last}"
            );
        }
        last = now;
        if done.is_some() {
            completed = true;
            assert_eq!(now, 0, "a completed transfer needs zero more symbols");
            break;
        }
    }
    assert!(completed, "transfer should complete with 40 repair symbols");
    assert_eq!(rx.symbols_needed(), 0, "stays at zero after completion");
}

#[test]
fn symbols_needed_is_an_upper_bound_not_an_underestimate() {
    // Feed exactly enough source symbols (no repair) one at a time; the reported
    // need must never claim fewer symbols are required than the decoder actually
    // consumes before it completes — i.e. it is a safe over-estimate that the
    // closed loop can top up against without starving the decoder.
    let data = payload(3000);
    let tx = TransportSender::new(&data, 200);
    let packets = tx.packets(20);

    let mut rx = TransportReceiver::new();
    for p in &packets {
        let before = rx.symbols_needed();
        let done = rx.push(p);
        if done.is_some() {
            // We completed; the pre-completion estimate must not have
            // under-promised (it should still claim >=1 symbol was needed).
            assert!(
                before >= 1,
                "should have reported >=1 still needed before the completing packet"
            );
            break;
        }
    }
}

#[test]
fn multi_receiver_surfaces_symbols_needed_per_source() {
    // The closed loop addresses a specific (source_id, hash); the multi-receiver
    // must surface the per-source bound so a sender knows how much to top up.
    let data_a = payload(5000);
    let data_b = payload(2500);
    let pa = TransportSender::new_with_source(&data_a, 200, 11).packets(30);
    let pb = TransportSender::new_with_source(&data_b, 200, 22).packets(30);

    let mut rx = MultiTransportReceiver::new();
    // Push a few of A's packets, then query A's outstanding need.
    for p in pa.iter().take(5) {
        rx.push(p);
    }
    let need_a_early = rx.symbols_needed(11);
    for p in pa.iter().skip(5) {
        rx.push(p);
    }
    let need_a_late = rx.symbols_needed(11);
    assert!(
        need_a_late <= need_a_early,
        "per-source need must converge: late {need_a_late} > early {need_a_early}"
    );

    // An unknown source reports u32::MAX (nothing learned yet).
    assert_eq!(rx.symbols_needed(22), u32::MAX, "source 22 not seen yet");
    rx.push(&pb[0]);
    assert!(
        rx.symbols_needed(22) < u32::MAX,
        "source 22 now bootstrapped"
    );
}
