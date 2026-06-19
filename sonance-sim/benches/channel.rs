//! Criterion baseline for the channel simulator. Establishes M0 rails: we
//! measure the cost of pushing a signal through the full impairment chain so
//! later regressions in the test harness itself are caught.

use criterion::{black_box, criterion_group, criterion_main, Criterion};
use sonance_sim::{Channel, RoomKind};

fn bench_channel(c: &mut Criterion) {
    let fs = 48_000.0f32;
    // ~1 second of a swept signal as a stand-in payload.
    let signal: Vec<f32> = (0..48_000)
        .map(|i| {
            let t = i as f32 / fs;
            (2.0 * std::f32::consts::PI * (1000.0 + 3000.0 * t) * t).sin() * 0.5
        })
        .collect();

    let mut group = c.benchmark_group("channel");

    let awgn = Channel::awgn(10.0, 1);
    group.bench_function("awgn_1s", |b| {
        b.iter(|| black_box(awgn.process(black_box(&signal))))
    });

    let room = Channel::room(RoomKind::Normal, fs, 15.0, 1);
    group.bench_function("room_normal_1s", |b| {
        b.iter(|| black_box(room.process(black_box(&signal))))
    });

    group.finish();
}

criterion_group!(benches, bench_channel);
criterion_main!(benches);
