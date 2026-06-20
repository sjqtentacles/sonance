//! A3: end-to-end `Auto` rate-ladder over the streaming path.
//!
//! The standalone negotiation primitives (sounding + `select_from_sounding`)
//! are covered by `m4_auto`. This gate proves the *stream* wiring: a high-SNR
//! link negotiates a rung strictly faster than the Balanced/QPSK-r1/2 default
//! and a fountain-coded payload still round-trips at that operating point.

use sonance::audio::{MockSink, MockSource};
use sonance::auto::{select_from_sounding, sounding_signal};
use sonance::stream::{StreamReceiver, StreamSender};
use sonance::Profile;
use sonance_link::rate::RateRung;
use sonance_sim::Channel;

fn data(n: usize) -> Vec<u8> {
    (0..n)
        .map(|i| (i.wrapping_mul(91).wrapping_add(13)) as u8)
        .collect()
}

/// Negotiate a rung by sounding the channel (loopback: the sender hears its own
/// sounding through the same channel the receiver would).
fn negotiate(chan: &Channel) -> RateRung {
    let sounding = sounding_signal(Profile::Auto);
    let heard = chan.process(&sounding);
    select_from_sounding(Profile::Auto, &heard).rung
}

#[test]
fn auto_stream_picks_faster_rung_and_round_trips_at_high_snr() {
    // A clean, high-SNR link: negotiation should climb well above the Balanced
    // default (QPSK rate-1/2, spectral efficiency 1.0 bits/sym).
    let chan = Channel::awgn(30.0, 0xA17E);
    let rung = negotiate(&chan);
    assert!(
        rung.spectral_efficiency() > 1.0 + 1e-6,
        "high SNR should negotiate above QPSK r1/2, got {:?} (eff {})",
        rung,
        rung.spectral_efficiency()
    );

    // Build both ends of the stream at the negotiated rung and round-trip a
    // multi-frame fountain payload through the channel.
    let payload = data(1500);
    let sink = MockSink::new(48_000);
    let tx = StreamSender::new(Profile::Auto, sink, 180).with_rate(rung.qam, rung.code);
    let frames = tx.encode_frames(&payload, 16);

    let mut pcm: Vec<f32> = Vec::new();
    for frame in &frames {
        pcm.extend_from_slice(&chan.process(frame));
        pcm.extend(std::iter::repeat_n(0.0f32, 1200));
    }

    let src = MockSource::new(48_000, pcm);
    let mut rx = StreamReceiver::new(Profile::Auto, src).with_rate(rung.qam, rung.code);
    let got = rx.recv_blocking().ok().flatten();
    assert_eq!(got.as_deref(), Some(&payload[..]));
}

#[test]
fn negotiate_rate_helper_drives_the_sender_end_to_end() {
    // The one-call helper on the sender: probe a sounding capture, set the rung,
    // and report it — then a payload round-trips at the negotiated rung.
    let chan = Channel::awgn(28.0, 0xBEE5);
    let sounding = sounding_signal(Profile::Auto);
    let heard = chan.process(&sounding);

    let payload = data(1200);
    let mut tx = StreamSender::new(Profile::Auto, MockSink::new(48_000), 180);
    let session = tx.negotiate_rate(&heard);
    assert!(
        session.rung.spectral_efficiency() > 1.0 + 1e-6,
        "helper should climb above QPSK r1/2 at high SNR, got {:?}",
        session.rung
    );

    let frames = tx.encode_frames(&payload, 16);
    let mut pcm: Vec<f32> = Vec::new();
    for frame in &frames {
        pcm.extend_from_slice(&chan.process(frame));
        pcm.extend(std::iter::repeat_n(0.0f32, 1200));
    }
    let src = MockSource::new(48_000, pcm);
    let mut rx =
        StreamReceiver::new(Profile::Auto, src).with_rate(session.rung.qam, session.rung.code);
    assert_eq!(
        rx.recv_blocking().ok().flatten().as_deref(),
        Some(&payload[..])
    );
}
