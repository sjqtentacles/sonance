//! Rate-ladder + adaptive-selection tests — M4, test-first.
//!
//! The rate ladder is the discrete spectral-efficiency menu the `Auto` profile
//! climbs/descends: each rung is a (QAM order x LDPC code rate) pair with a
//! calibrated minimum SNR. These tests pin the two invariants that make
//! adaptation well-behaved:
//!   1. The ladder is *strictly monotonic*: higher rung => more bits/symbol AND
//!      a higher SNR requirement. (No rung is ever strictly worse on both axes.)
//!   2. Selection is *water-filling-correct and monotonic in SNR*: more SNR
//!      never selects a slower rung, and the chosen rung is always decodable at
//!      the measured SNR (required_snr <= measured).

use sonance_link::rate::{select_rung, RateRung, LADDER};

#[test]
fn ladder_is_monotonic_in_efficiency_and_snr() {
    // Strictly increasing spectral efficiency, non-decreasing SNR requirement.
    for w in LADDER.windows(2) {
        let (lo, hi) = (w[0], w[1]);
        assert!(
            hi.spectral_efficiency() > lo.spectral_efficiency(),
            "ladder not strictly increasing in efficiency: {lo:?} -> {hi:?}"
        );
        assert!(
            hi.required_snr_db() >= lo.required_snr_db(),
            "higher rung must require >= SNR: {lo:?} -> {hi:?}"
        );
    }
}

#[test]
fn selection_is_monotonic_in_snr() {
    // Sweep SNR upward; the selected efficiency must never decrease.
    let mut last_eff = f32::MIN;
    let mut snr = -10.0;
    while snr <= 45.0 {
        let rung = select_rung(snr);
        let eff = rung.spectral_efficiency();
        assert!(
            eff >= last_eff - 1e-6,
            "efficiency dropped as SNR rose to {snr} dB: {eff} < {last_eff}"
        );
        last_eff = eff;
        snr += 0.5;
    }
}

#[test]
fn selection_never_picks_an_undecodable_rung() {
    // Above the ladder floor, the chosen rung must be decodable at the measured
    // SNR (with the ladder's built-in margin): required_snr <= snr. (Below the
    // floor, selection intentionally falls back to the most-robust rung even
    // though it's nominally undecodable — there's nothing more robust to pick.)
    let floor = LADDER[0].required_snr_db();
    let mut snr = floor;
    while snr <= 45.0 {
        let rung = select_rung(snr);
        assert!(
            rung.required_snr_db() <= snr + 1e-3,
            "selected {rung:?} (needs {} dB) at only {snr} dB",
            rung.required_snr_db()
        );
        snr += 0.5;
    }
}

#[test]
fn low_snr_picks_the_most_robust_rung() {
    // Very low SNR must fall back to the bottom rung (most robust).
    let rung = select_rung(-100.0);
    assert_eq!(rung, LADDER[0]);
    assert_eq!(rung.spectral_efficiency(), LADDER[0].spectral_efficiency());
}

#[test]
fn high_snr_picks_the_top_rung() {
    // Abundant SNR must select the top (fastest) rung.
    let rung = select_rung(1000.0);
    assert_eq!(rung, *LADDER.last().unwrap());
}

#[test]
fn more_snr_is_weakly_faster_specific_points() {
    // A couple of concrete monotonic checkpoints across the range.
    let a = select_rung(3.0).spectral_efficiency();
    let b = select_rung(12.0).spectral_efficiency();
    let c = select_rung(25.0).spectral_efficiency();
    let d = select_rung(40.0).spectral_efficiency();
    assert!(
        a <= b && b <= c && c <= d,
        "checkpoints not monotonic: {a} {b} {c} {d}"
    );
    // And the range should actually *span* meaningfully (not all one rung).
    assert!(
        d > a,
        "ladder gives no adaptation range: top {d} == bottom {a}"
    );
}

#[test]
fn rung_round_trips_over_the_wire() {
    // Every rung must survive serialization for the header/negotiation.
    for &rung in LADDER {
        let id = rung.wire_id();
        assert_eq!(
            RateRung::from_wire_id(id),
            Some(rung),
            "wire round-trip failed for {rung:?}"
        );
    }
}

// ---- B3: per-subcarrier water-fill allocator -----------------------------

use sonance_dsp::qam::Qam;
use sonance_link::rate::{allocate_bits, qam_min_snr_db};

#[test]
fn allocate_bits_is_monotonic_per_bin() {
    // A bin with more SNR must never be assigned a *lower*-order constellation
    // than a bin with less SNR (per-bin water-filling is monotone).
    let snrs = [-5.0f32, 0.0, 5.0, 12.0, 20.0, 30.0, 45.0];
    let alloc = allocate_bits(&snrs);
    assert_eq!(alloc.len(), snrs.len());
    for w in alloc.windows(2) {
        assert!(
            w[1].bits_per_symbol() >= w[0].bits_per_symbol(),
            "allocation not monotone in SNR: {:?} -> {:?}",
            w[0],
            w[1]
        );
    }
}

#[test]
fn each_bin_order_is_decodable_at_its_snr() {
    // The allocator must never assign a bin an order whose minimum SNR exceeds
    // that bin's measured SNR (clean-failure discipline: don't over-reach).
    // Exception, mirroring `select_rung`'s floor: a bin below even BPSK's
    // threshold still gets BPSK (nothing more robust exists).
    let bpsk_floor = qam_min_snr_db(Qam::Bpsk);
    let snrs = [-2.0f32, 1.0, 7.0, 14.0, 19.0, 26.0, 35.0, 50.0];
    for (q, &snr) in allocate_bits(&snrs).iter().zip(&snrs) {
        if snr < bpsk_floor {
            assert_eq!(*q, Qam::Bpsk, "below-floor bin should fall back to BPSK");
            continue;
        }
        assert!(
            qam_min_snr_db(*q) <= snr + 1e-3,
            "assigned {q:?} (needs {} dB) to a {snr} dB bin",
            qam_min_snr_db(*q)
        );
    }
}

#[test]
fn frequency_selective_beats_best_single_rung() {
    // The whole point of bit-loading: on a frequency-selective channel (some
    // strong bins, some weak), a per-bin allocation carries strictly more total
    // bits than forcing the *single best* uniform QAM order that every bin can
    // sustain. Build a profile with a wide SNR spread.
    let mut snrs = Vec::new();
    // Half the band is strong (30 dB), half is weak (6 dB) — a deep notch.
    for i in 0..64 {
        snrs.push(if i % 2 == 0 { 30.0 } else { 6.0 });
    }

    let perbin = allocate_bits(&snrs);
    let perbin_bits: usize = perbin.iter().map(|q| q.bits_per_symbol()).sum();

    // Best *uniform* order: the highest order every bin can sustain (limited by
    // the weakest bin), times the bin count.
    let worst = snrs.iter().cloned().fold(f32::INFINITY, f32::min);
    let uniform_order = best_uniform_order(worst);
    let uniform_bits = uniform_order.bits_per_symbol() * snrs.len();

    assert!(
        perbin_bits > uniform_bits,
        "bit-loading ({perbin_bits} bits) did not beat best uniform {uniform_order:?} ({uniform_bits} bits)"
    );
}

/// The highest QAM order whose min-SNR is met by `snr` (helper for the test's
/// uniform baseline).
fn best_uniform_order(snr: f32) -> Qam {
    let mut best = Qam::Bpsk;
    for q in Qam::ALL {
        if qam_min_snr_db(q) <= snr {
            best = q;
        }
    }
    best
}
