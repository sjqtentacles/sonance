//! `cpal`-backed live audio I/O (feature `cpal-io`).
//!
//! [`CpalSink`] opens the default output device and plays queued samples;
//! [`CpalSource`] opens the default input device and buffers captured samples.
//! Both bridge the real-time audio callback to the codec via a lock-free SPSC
//! ring ([`crate::ring`]), so the audio callback never locks or allocates — the
//! hardening step the original `Mutex<VecDeque>` design deferred.
//!
//! Raw capture: cpal does not expose the OS AEC/NS/AGC toggles directly, so we
//! cannot *guarantee* raw capture from here. [`CpalSource::raw_capture`] returns
//! `Some(false)` to make the caller surface the "disable OS voice processing"
//! warning — honesty over a silent failure.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};

use crate::ring::{spsc, Consumer, Producer};
use crate::{AudioError, AudioSink, AudioSource, Sample};

/// Ring capacity for the callback hand-off (~0.34 s at 48 kHz). Large enough to
/// absorb scheduling jitter between the codec thread and the audio callback.
const RING_CAPACITY: usize = 1 << 14;

fn dev<E: std::fmt::Display>(e: E) -> AudioError {
    AudioError::NoDevice(e.to_string())
}

/// Live speaker output. Samples written are pushed into a lock-free ring and
/// drained by the audio callback. `flush` blocks until the ring empties.
pub struct CpalSink {
    _stream: cpal::Stream,
    producer: Producer,
    /// Tracks how many samples are still queued, so `flush` and back-pressure
    /// in `write` can observe drain progress without locking.
    queued: Arc<AtomicUsize>,
    sample_rate: u32,
    channels: usize,
}

impl CpalSink {
    /// Open the default output device at the device's default sample rate.
    pub fn open_default() -> Result<Self, AudioError> {
        let host = cpal::default_host();
        let device = host
            .default_output_device()
            .ok_or_else(|| AudioError::NoDevice("no default output device".into()))?;
        let config = device.default_output_config().map_err(dev)?;
        let sample_rate = config.sample_rate().0;
        let channels = config.channels() as usize;

        let (producer, consumer) = spsc(RING_CAPACITY);
        let queued = Arc::new(AtomicUsize::new(0));
        let cb_queued = Arc::clone(&queued);
        let mut scratch = vec![0.0f32; 1024];

        let err_fn = |e| eprintln!("sonance cpal output error: {e}");
        let stream = device
            .build_output_stream(
                &config.into(),
                move |data: &mut [f32], _| {
                    let frames = data.len() / channels.max(1);
                    if scratch.len() < frames {
                        scratch.resize(frames, 0.0);
                    }
                    let got = consumer.pop(&mut scratch[..frames]);
                    cb_queued.fetch_sub(got, Ordering::Release);
                    let mut it = scratch[..got].iter();
                    for frame in data.chunks_mut(channels) {
                        let s = it.next().copied().unwrap_or(0.0);
                        for c in frame.iter_mut() {
                            *c = s; // mono -> all channels
                        }
                    }
                },
                err_fn,
                None,
            )
            .map_err(dev)?;
        stream.play().map_err(dev)?;

        Ok(Self {
            _stream: stream,
            producer,
            queued,
            sample_rate,
            channels,
        })
    }
}

impl AudioSink for CpalSink {
    fn sample_rate(&self) -> u32 {
        self.sample_rate
    }

    fn write(&mut self, samples: &[Sample]) -> Result<usize, AudioError> {
        // Push everything, applying simple back-pressure when the ring is full
        // (the codec thread may run ahead of real-time playback).
        let mut off = 0;
        while off < samples.len() {
            let n = self.producer.push(&samples[off..]);
            if n > 0 {
                self.queued.fetch_add(n, Ordering::Release);
                off += n;
            } else {
                std::thread::sleep(std::time::Duration::from_millis(2));
            }
        }
        Ok(samples.len())
    }

    fn flush(&mut self) -> Result<(), AudioError> {
        // Wait for the callback to drain the ring (plus a little for the device
        // buffer).
        while self.queued.load(Ordering::Acquire) > 0 {
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        let _ = self.channels;
        std::thread::sleep(std::time::Duration::from_millis(50));
        Ok(())
    }
}

/// Live microphone input. The audio callback pushes captured (downmixed to
/// mono) samples into a lock-free ring that `read` drains.
pub struct CpalSource {
    _stream: cpal::Stream,
    consumer: Consumer,
    sample_rate: u32,
}

impl CpalSource {
    /// Open the default input device at the device's default sample rate.
    pub fn open_default() -> Result<Self, AudioError> {
        let host = cpal::default_host();
        let device = host
            .default_input_device()
            .ok_or_else(|| AudioError::NoDevice("no default input device".into()))?;
        let config = device.default_input_config().map_err(dev)?;
        let sample_rate = config.sample_rate().0;
        let channels = config.channels() as usize;

        let (producer, consumer) = spsc(RING_CAPACITY);
        let mut scratch = vec![0.0f32; 1024];

        let err_fn = |e| eprintln!("sonance cpal input error: {e}");
        let stream = device
            .build_input_stream(
                &config.into(),
                move |data: &[f32], _| {
                    let frames = data.len() / channels.max(1);
                    if scratch.len() < frames {
                        scratch.resize(frames, 0.0);
                    }
                    for (slot, frame) in scratch.iter_mut().zip(data.chunks(channels)) {
                        *slot = frame.iter().sum::<f32>() / frame.len().max(1) as f32;
                    }
                    // Drop samples if the codec thread falls behind rather than
                    // block the real-time callback.
                    let _ = producer.push(&scratch[..frames]);
                },
                err_fn,
                None,
            )
            .map_err(dev)?;
        stream.play().map_err(dev)?;

        Ok(Self {
            _stream: stream,
            consumer,
            sample_rate,
        })
    }
}

impl AudioSource for CpalSource {
    fn sample_rate(&self) -> u32 {
        self.sample_rate
    }

    fn read(&mut self, out: &mut [Sample]) -> Result<usize, AudioError> {
        Ok(self.consumer.pop(out)) // 0 is valid: "nothing captured yet", caller polls
    }

    fn raw_capture(&self) -> Option<bool> {
        // cpal can't toggle OS voice processing; assume it's on so the caller
        // warns. (Platform-specific raw-capture wiring is a later step.)
        Some(false)
    }
}
