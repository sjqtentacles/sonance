//! M1 PHY microbenchmarks: the hot-path ops the plan says to watch.
//! Establishes criterion baselines so later regressions fail CI.

use criterion::{black_box, criterion_group, criterion_main, Criterion};
use num_complex::Complex32;
use sonance_dsp::fft::Fft;
use sonance_dsp::ofdm::{OfdmDemod, OfdmMod, OfdmPlan};
use sonance_dsp::qam::Qam;
use sonance_testutil::random_bits;

fn bench_phy(c: &mut Criterion) {
    let plan = OfdmPlan::balanced(2048, 512, 48_000.0, 1000.0, 9000.0);

    // Single FFT (the per-symbol cost).
    let fft = Fft::new(2048);
    c.bench_function("fft_2048_forward", |b| {
        let mut buf = vec![Complex32::new(0.3, -0.1); 2048];
        b.iter(|| {
            fft.forward(black_box(&mut buf));
        })
    });

    // Modulate one OFDM symbol.
    let m = OfdmMod::new(plan.clone(), Qam::Qpsk);
    let bits = random_bits(m.bits_per_symbol(), 1);
    c.bench_function("ofdm_modulate_symbol_qpsk", |b| {
        let mut out = Vec::with_capacity(plan.symbol_len());
        b.iter(|| {
            out.clear();
            m.modulate_symbol(black_box(&bits), &mut out);
            black_box(&out);
        })
    });

    // Demodulate (with equalizer) one OFDM symbol.
    let d = OfdmDemod::new(plan.clone(), Qam::Qpsk);
    let mut sym = Vec::new();
    m.modulate_symbol(&bits, &mut sym);
    c.bench_function("ofdm_demodulate_symbol_qpsk_eq", |b| {
        b.iter(|| black_box(d.demodulate_symbol(black_box(&sym), true)))
    });
}

criterion_group!(benches, bench_phy);
criterion_main!(benches);
