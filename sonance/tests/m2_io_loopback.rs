//! M2 I/O wiring tests: `Sender`/`Receiver` over the in-memory mock.
//!
//! The plan's promise is that even the audio-bound wrappers are testable
//! without a sound card: a `Sender` writes PCM into a `MockSink`; we splice the
//! deterministic channel simulator in between; a `MockSource` replays it into a
//! `Receiver`. This proves the wiring (encode -> sink -> channel -> source ->
//! decode) end to end, with the same integrity guarantees as the codec core.

use sonance::audio::{MockSink, MockSource};
use sonance::{Profile, Receiver, Sender};
use sonance_sim::Channel;

const FS: u32 = 48_000;

/// Send `payload` through a `Sender` -> channel -> `Receiver` mock loopback.
fn loopback(payload: &[u8], channel: &Channel) -> Option<Vec<u8>> {
    let mut tx = Sender::new(Profile::Balanced, MockSink::new(FS));
    tx.send(payload).expect("mock sink never fails");

    // Pull the emitted PCM, surround with a little silence, push through the
    // channel — exactly what a microphone would hear.
    let mut air = vec![0.0f32; 1500];
    air.extend_from_slice(tx.sink().samples());
    air.extend(std::iter::repeat_n(0.0, 1500));
    let heard = channel.process(&air);

    let mut rx = Receiver::new(
        Profile::Balanced,
        MockSource::new(FS, heard).with_block(777),
    );
    rx.recv_blocking().expect("mock source")
}

#[test]
fn loopback_clean_channel() {
    let got = loopback(b"loopback over the mock audio path", &Channel::ideal());
    assert_eq!(
        got.as_deref(),
        Some(&b"loopback over the mock audio path"[..])
    );
}

#[test]
fn loopback_through_noise() {
    // The wrappers don't change decoder behavior: still decodes at moderate SNR.
    let payload = b"sender receiver wiring survives a noisy mock channel";
    let got = loopback(payload, &Channel::awgn(12.0, 0xA10));
    assert_eq!(got.as_deref(), Some(&payload[..]));
}

#[test]
fn loopback_chunked_source_blocks() {
    // A tiny per-read block size exercises the straddling-boundary buffering in
    // the Receiver/Decoder.
    let payload = b"tiny blocks must not change the result";
    let mut tx = Sender::new(Profile::Balanced, MockSink::new(FS));
    tx.send(payload).unwrap();
    let pcm = tx.into_sink().take();

    let mut rx = Receiver::new(Profile::Balanced, MockSource::new(FS, pcm).with_block(31));
    assert_eq!(rx.recv_blocking().unwrap().as_deref(), Some(&payload[..]));
}

#[test]
fn receiver_surfaces_raw_capture_warning() {
    // A source that reports non-raw capture must propagate through the Receiver
    // so callers can warn the user to disable OS voice processing.
    let src = MockSource::new(FS, vec![0.0; 10]).with_raw_capture(Some(false));
    let rx = Receiver::new(Profile::Balanced, src);
    assert_eq!(rx.raw_capture(), Some(false));
}

#[test]
fn loopback_never_silently_corrupts() {
    // Integrity contract holds through the wrappers too: wrong bytes never
    // come back, even when the channel is too harsh to decode.
    let payload = b"integrity through the io layer";
    for t in 0..8 {
        if let Some(got) = loopback(payload, &Channel::awgn(-12.0, 0xB00 + t)) {
            assert_eq!(got, payload, "SILENT CORRUPTION through Sender/Receiver");
        }
    }
}
