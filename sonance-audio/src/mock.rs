//! In-memory `AudioSink`/`AudioSource` for hardware-free loopback tests.
//!
//! [`MockSink`] collects everything written into a `Vec`. [`MockSource`]
//! replays a `Vec` of samples on `read`. Together they let a `Sender` write to
//! a buffer and a `Receiver` read it back — the wiring test the plan calls for,
//! with no sound card. A shared-buffer loopback (so you can splice a simulated
//! channel between them) is just: take the sink's buffer, push it through
//! `sonance-sim`, and feed it to a source.

use crate::{AudioError, AudioSink, AudioSource, Sample};

/// An `AudioSink` that records every sample written, in order.
#[derive(Debug, Clone)]
pub struct MockSink {
    sample_rate: u32,
    buf: Vec<Sample>,
}

impl MockSink {
    pub fn new(sample_rate: u32) -> Self {
        Self {
            sample_rate,
            buf: Vec::new(),
        }
    }

    /// All samples written so far, in order.
    pub fn samples(&self) -> &[Sample] {
        &self.buf
    }

    /// Take ownership of the recorded samples, clearing the sink.
    pub fn take(&mut self) -> Vec<Sample> {
        core::mem::take(&mut self.buf)
    }
}

impl AudioSink for MockSink {
    fn sample_rate(&self) -> u32 {
        self.sample_rate
    }

    fn write(&mut self, samples: &[Sample]) -> Result<usize, AudioError> {
        self.buf.extend_from_slice(samples);
        Ok(samples.len())
    }
}

/// An `AudioSource` that replays a fixed buffer, then reports `Ended`.
#[derive(Debug, Clone)]
pub struct MockSource {
    sample_rate: u32,
    buf: Vec<Sample>,
    pos: usize,
    /// Max samples to hand out per `read` (models a device block size). 0 = no
    /// cap (return as much as fits `out`).
    block: usize,
    raw_capture: Option<bool>,
}

impl MockSource {
    /// A source that replays `samples` (e.g. a captured/looped-back buffer).
    pub fn new(sample_rate: u32, samples: Vec<Sample>) -> Self {
        Self {
            sample_rate,
            buf: samples,
            pos: 0,
            block: 0,
            raw_capture: None,
        }
    }

    /// Cap each `read` to `block` samples, to exercise chunk-boundary handling.
    pub fn with_block(mut self, block: usize) -> Self {
        self.block = block;
        self
    }

    /// Set the reported raw-capture status (for testing the warning path).
    pub fn with_raw_capture(mut self, raw: Option<bool>) -> Self {
        self.raw_capture = raw;
        self
    }

    /// Whether all buffered samples have been read out.
    pub fn is_exhausted(&self) -> bool {
        self.pos >= self.buf.len()
    }
}

impl AudioSource for MockSource {
    fn sample_rate(&self) -> u32 {
        self.sample_rate
    }

    fn read(&mut self, out: &mut [Sample]) -> Result<usize, AudioError> {
        if self.pos >= self.buf.len() {
            return Err(AudioError::Ended);
        }
        let mut n = (self.buf.len() - self.pos).min(out.len());
        if self.block > 0 {
            n = n.min(self.block);
        }
        out[..n].copy_from_slice(&self.buf[self.pos..self.pos + n]);
        self.pos += n;
        Ok(n)
    }

    fn raw_capture(&self) -> Option<bool> {
        self.raw_capture
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sink_records_in_order() {
        let mut sink = MockSink::new(48_000);
        assert_eq!(sink.write(&[0.1, 0.2]).unwrap(), 2);
        sink.write(&[0.3]).unwrap();
        assert_eq!(sink.samples(), &[0.1, 0.2, 0.3]);
        assert_eq!(sink.sample_rate(), 48_000);
    }

    #[test]
    fn source_replays_then_ends() {
        let mut src = MockSource::new(48_000, vec![1.0, 2.0, 3.0]);
        let mut out = [0.0f32; 2];
        assert_eq!(src.read(&mut out).unwrap(), 2);
        assert_eq!(out, [1.0, 2.0]);
        assert_eq!(src.read(&mut out).unwrap(), 1);
        assert_eq!(out[0], 3.0);
        assert!(matches!(src.read(&mut out), Err(AudioError::Ended)));
    }

    #[test]
    fn source_respects_block_cap() {
        let mut src = MockSource::new(48_000, vec![1.0, 2.0, 3.0, 4.0]).with_block(1);
        let mut out = [0.0f32; 4];
        assert_eq!(src.read(&mut out).unwrap(), 1);
        assert_eq!(src.read(&mut out).unwrap(), 1);
    }

    #[test]
    fn sink_to_source_loopback() {
        // The core wiring: write to a sink, replay through a source.
        let mut sink = MockSink::new(48_000);
        sink.write(&[0.5, -0.5, 0.25]).unwrap();
        let captured = sink.take();
        let mut src = MockSource::new(48_000, captured);
        let mut out = vec![0.0f32; 8];
        let n = src.read(&mut out).unwrap();
        assert_eq!(&out[..n], &[0.5, -0.5, 0.25]);
    }
}
