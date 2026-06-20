//! End-to-end codec benchmarks: encode/decode throughput and decode real-time
//! factor (RTF). RTF = audio-duration-processed / CPU-time must be >> 1 so live
//! use never underruns — a hard CI gate per the plan.

use criterion::{black_box, criterion_group, criterion_main, Criterion, Throughput};
use sonance::transport::{TransportReceiver, TransportSender};
use sonance::{Decoder, Encoder, Profile};

const SAMPLE_RATE: f32 = 48_000.0;

fn bench_codec(c: &mut Criterion) {
    let enc = Encoder::new(Profile::Balanced);
    let payload = vec![0x5Au8; 256];

    let mut group = c.benchmark_group("codec");
    group.throughput(Throughput::Bytes(payload.len() as u64));

    group.bench_function("encode_256B", |b| {
        b.iter(|| black_box(enc.encode(black_box(&payload))))
    });

    let pcm = enc.encode(&payload);
    let audio_secs = pcm.len() as f64 / SAMPLE_RATE as f64;
    group.bench_function("decode_256B", |b| {
        b.iter(|| {
            let mut dec = Decoder::new(Profile::Balanced);
            dec.push(black_box(&pcm));
            black_box(dec.next_message())
        })
    });

    group.finish();

    // Report decode RTF informally (criterion handles the timing for the gate;
    // this prints the audio duration so the ratio is interpretable).
    eprintln!(
        "decode benches process {:.3}s of audio per call (RTF = that / per-iter time)",
        audio_secs
    );
}

/// End-to-end fountain (file/AirDrop) path: encode N transport packets into a
/// concatenated PCM stream, then decode + reassemble the whole payload. This is
/// the throughput number the streaming/AirDrop claims actually rest on, so it
/// is measured here rather than asserted.
fn bench_stream(c: &mut Criterion) {
    let enc = Encoder::new(Profile::Balanced);
    let payload = vec![0xA5u8; 4096];
    let mtu = 180u16;
    let repair = 8u32;

    let mut group = c.benchmark_group("stream");
    group.throughput(Throughput::Bytes(payload.len() as u64));

    group.bench_function("encode_stream_4K", |b| {
        b.iter(|| {
            let tx = TransportSender::new(black_box(&payload), mtu);
            let mut out = Vec::new();
            for pkt in tx.packets(repair) {
                out.extend_from_slice(&enc.encode(&pkt));
            }
            black_box(out)
        })
    });

    // Pre-render the stream PCM once for the decode bench.
    let tx = TransportSender::new(&payload, mtu);
    let gap = vec![0.0f32; 1200];
    let mut pcm = Vec::new();
    for pkt in tx.packets(repair) {
        pcm.extend_from_slice(&enc.encode(&pkt));
        pcm.extend_from_slice(&gap);
    }
    let audio_secs = pcm.len() as f64 / SAMPLE_RATE as f64;

    group.bench_function("decode_stream_4K", |b| {
        b.iter(|| {
            let mut dec = Decoder::new(Profile::Balanced);
            let mut rx = TransportReceiver::new();
            let mut done = None;
            // Feed in worklet-sized blocks, mirroring the live/browser path.
            for block in black_box(&pcm).chunks(4096) {
                dec.push(block);
                while let Some(frame) = dec.next_message() {
                    if let Some(d) = rx.push(&frame) {
                        done = Some(d);
                    }
                }
                if done.is_some() {
                    break;
                }
            }
            black_box(done)
        })
    });

    group.finish();
    eprintln!(
        "stream decode processes up to {:.3}s of audio per call ({} B payload)",
        audio_secs,
        payload.len()
    );
}

criterion_group!(benches, bench_codec, bench_stream);
criterion_main!(benches);
