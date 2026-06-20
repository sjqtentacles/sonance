//! Sample-rate conversion for live devices that don't run at the codec's
//! 48 kHz.
//!
//! Many laptops open their default audio device at 44.1 kHz (or 96 kHz), but
//! the sonance PHY emits/expects 48 kHz. This module bridges the gap so live
//! capture/playback works on whatever rate the hardware grants, instead of
//! merely warning (as the CLI did before).
//!
//! The implementation is linear interpolation: cheap, allocation-light, and
//! adequate here because the acoustic band (~1–9 kHz) sits well below Nyquist
//! at every rate of interest, so the interpolation error stays far under the
//! channel noise floor. (A polyphase FIR would be the upgrade if we ever push
//! toward Nyquist.)

use crate::Sample;

/// Convert `input` from `in_rate` Hz to `out_rate` Hz via linear interpolation.
///
/// Returns a freshly allocated buffer at the new rate. An identity conversion
/// (`in_rate == out_rate`) copies through unchanged. Empty input yields empty
/// output; a single input sample is returned as-is.
pub fn resample_linear(input: &[Sample], in_rate: u32, out_rate: u32) -> Vec<Sample> {
    if in_rate == out_rate || input.len() < 2 {
        return input.to_vec();
    }
    let ratio = out_rate as f64 / in_rate as f64;
    // Number of output samples that span the same duration as the input.
    let out_len = ((input.len() as f64) * ratio).floor() as usize;
    let mut out = Vec::with_capacity(out_len);
    // Step through input positions at the inverse ratio.
    let step = in_rate as f64 / out_rate as f64;
    let last = input.len() - 1;
    for i in 0..out_len {
        let pos = i as f64 * step;
        let idx = pos.floor() as usize;
        if idx >= last {
            out.push(input[last]);
            continue;
        }
        let frac = (pos - idx as f64) as f32;
        let a = input[idx];
        let b = input[idx + 1];
        out.push(a + (b - a) * frac);
    }
    out
}

/// A streaming linear resampler: feed device-rate blocks, get codec-rate blocks
/// out, with the fractional read position carried across calls so block
/// boundaries don't introduce glitches. Useful for the live capture path where
/// audio arrives in small callback-sized chunks.
pub struct Resampler {
    in_rate: u32,
    out_rate: u32,
    /// Fractional source position not yet consumed, plus the last source sample
    /// of the previous block (so interpolation can straddle the boundary).
    prev_last: Option<Sample>,
    /// Source-sample position (in the *current call's* coordinate space, offset
    /// by the carried `prev_last`).
    frac_pos: f64,
}

impl Resampler {
    pub fn new(in_rate: u32, out_rate: u32) -> Self {
        Self {
            in_rate,
            out_rate,
            prev_last: None,
            frac_pos: 0.0,
        }
    }

    /// Whether this resampler is a no-op (rates match).
    pub fn is_identity(&self) -> bool {
        self.in_rate == self.out_rate
    }

    /// Feed one block of `in_rate` samples; append `out_rate` samples to `out`.
    pub fn process(&mut self, block: &[Sample], out: &mut Vec<Sample>) {
        if self.is_identity() {
            out.extend_from_slice(block);
            return;
        }
        if block.is_empty() {
            return;
        }
        // Prepend the carried last sample so interpolation can cross the block
        // boundary continuously.
        let mut src: Vec<Sample> = Vec::with_capacity(block.len() + 1);
        if let Some(p) = self.prev_last {
            src.push(p);
        }
        src.extend_from_slice(block);

        let step = self.in_rate as f64 / self.out_rate as f64;
        let last = src.len() - 1;
        // Generate outputs until the read position would exceed the available
        // source (minus the final sample, which we carry to the next block).
        loop {
            let pos = self.frac_pos;
            let idx = pos.floor() as usize;
            if idx >= last {
                break;
            }
            let frac = (pos - idx as f64) as f32;
            let a = src[idx];
            let b = src[idx + 1];
            out.push(a + (b - a) * frac);
            self.frac_pos += step;
        }
        // Carry: rebase frac_pos relative to the last source sample we keep.
        self.frac_pos -= last as f64;
        if self.frac_pos < 0.0 {
            self.frac_pos = 0.0;
        }
        self.prev_last = Some(src[last]);
    }
}

use crate::{AudioError, AudioSink, AudioSource};

/// Wraps an [`AudioSink`] running at the device's native rate, presenting a
/// `codec_rate` interface: samples written at the codec rate are resampled to
/// the device rate before reaching the inner sink. This is what lets the
/// 48 kHz codec drive a 44.1 kHz output device.
pub struct ResamplingSink<S: AudioSink> {
    inner: S,
    codec_rate: u32,
    resampler: Resampler,
}

impl<S: AudioSink> ResamplingSink<S> {
    /// Wrap `inner` so callers can write `codec_rate` audio into a device that
    /// runs at `inner.sample_rate()`.
    pub fn new(inner: S, codec_rate: u32) -> Self {
        let device_rate = inner.sample_rate();
        Self {
            inner,
            codec_rate,
            resampler: Resampler::new(codec_rate, device_rate),
        }
    }

    pub fn into_inner(self) -> S {
        self.inner
    }
}

impl<S: AudioSink> AudioSink for ResamplingSink<S> {
    fn sample_rate(&self) -> u32 {
        // To the codec we present the codec rate; the conversion is internal.
        self.codec_rate
    }

    fn write(&mut self, samples: &[Sample]) -> Result<usize, AudioError> {
        let mut converted = Vec::new();
        self.resampler.process(samples, &mut converted);
        let mut off = 0;
        while off < converted.len() {
            off += self.inner.write(&converted[off..])?;
        }
        // Report that we accepted all the *codec-rate* samples handed to us.
        Ok(samples.len())
    }

    fn flush(&mut self) -> Result<(), AudioError> {
        self.inner.flush()
    }
}

/// Wraps an [`AudioSource`] running at the device's native rate, presenting a
/// `codec_rate` interface: captured device-rate audio is resampled up/down to
/// the codec rate before the decoder sees it.
pub struct ResamplingSource<S: AudioSource> {
    inner: S,
    codec_rate: u32,
    resampler: Resampler,
    /// Codec-rate samples produced but not yet handed out.
    pending: std::collections::VecDeque<Sample>,
    /// Scratch buffer for reading from the inner device source.
    scratch: Vec<Sample>,
}

impl<S: AudioSource> ResamplingSource<S> {
    pub fn new(inner: S, codec_rate: u32) -> Self {
        let device_rate = inner.sample_rate();
        Self {
            inner,
            codec_rate,
            resampler: Resampler::new(device_rate, codec_rate),
            pending: std::collections::VecDeque::new(),
            scratch: vec![0.0; 4096],
        }
    }

    pub fn into_inner(self) -> S {
        self.inner
    }
}

impl<S: AudioSource> AudioSource for ResamplingSource<S> {
    fn sample_rate(&self) -> u32 {
        self.codec_rate
    }

    fn read(&mut self, out: &mut [Sample]) -> Result<usize, AudioError> {
        // Top up the pending codec-rate queue from the device until we have
        // something to give (or the device has nothing right now).
        while self.pending.is_empty() {
            match self.inner.read(&mut self.scratch) {
                Ok(0) => return Ok(0), // device idle; caller polls again
                Ok(n) => {
                    let mut converted = Vec::new();
                    self.resampler.process(&self.scratch[..n], &mut converted);
                    self.pending.extend(converted);
                }
                Err(e) => return Err(e),
            }
        }
        let n = self.pending.len().min(out.len());
        for slot in out.iter_mut().take(n) {
            *slot = self.pending.pop_front().unwrap();
        }
        Ok(n)
    }

    fn raw_capture(&self) -> Option<bool> {
        self.inner.raw_capture()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone(freq: f32, fs: u32, n: usize) -> Vec<f32> {
        (0..n)
            .map(|i| (2.0 * std::f32::consts::PI * freq * i as f32 / fs as f32).sin())
            .collect()
    }

    #[test]
    fn identity_rate_passes_through() {
        let x = tone(1000.0, 48_000, 1000);
        assert_eq!(resample_linear(&x, 48_000, 48_000), x);
    }

    #[test]
    fn upsampling_lengthens_proportionally() {
        let x = tone(1000.0, 44_100, 4410); // 0.1 s
        let y = resample_linear(&x, 44_100, 48_000);
        // ~0.1 s at 48 kHz = ~4800 samples (within rounding).
        assert!(
            (y.len() as i64 - 4800).abs() <= 2,
            "len {} not ~4800",
            y.len()
        );
    }

    #[test]
    fn downsampling_shortens_proportionally() {
        let x = tone(1000.0, 96_000, 9600); // 0.1 s
        let y = resample_linear(&x, 96_000, 48_000);
        assert!(
            (y.len() as i64 - 4800).abs() <= 2,
            "len {} not ~4800",
            y.len()
        );
    }

    #[test]
    fn resampled_tone_preserves_frequency() {
        // A 1 kHz tone resampled 44.1k -> 48k must still read ~1 kHz: count zero
        // crossings, which scale with frequency not sample rate.
        let secs = 0.2f32;
        let x = tone(1000.0, 44_100, (44_100.0 * secs) as usize);
        let y = resample_linear(&x, 44_100, 48_000);

        let crossings = |s: &[f32]| s.windows(2).filter(|w| w[0] <= 0.0 && w[1] > 0.0).count();
        // ~1000 Hz * 0.2 s = ~200 positive-going crossings either way.
        let cx = crossings(&x);
        let cy = crossings(&y);
        assert!(
            (cx as i64 - cy as i64).abs() <= 2,
            "freq drifted: {cx} vs {cy}"
        );
        assert!(
            (cy as i64 - 200).abs() <= 3,
            "unexpected frequency: {cy} crossings"
        );
    }

    #[test]
    fn streaming_resampler_matches_oneshot_length_across_blocks() {
        let x = tone(1000.0, 44_100, 8820); // 0.2 s
        let oneshot = resample_linear(&x, 44_100, 48_000);

        let mut rs = Resampler::new(44_100, 48_000);
        let mut streamed = Vec::new();
        for block in x.chunks(512) {
            rs.process(block, &mut streamed);
        }
        // Streaming may differ by a sample or two at the tail; lengths must be
        // close and the bulk identical.
        assert!(
            (streamed.len() as i64 - oneshot.len() as i64).abs() <= 4,
            "streamed {} vs oneshot {}",
            streamed.len(),
            oneshot.len()
        );
    }

    #[test]
    fn streaming_identity_is_passthrough() {
        let mut rs = Resampler::new(48_000, 48_000);
        assert!(rs.is_identity());
        let x = tone(2000.0, 48_000, 300);
        let mut out = Vec::new();
        for block in x.chunks(64) {
            rs.process(block, &mut out);
        }
        assert_eq!(out, x);
    }

    #[test]
    fn resampling_sink_converts_codec_rate_to_device_rate() {
        use crate::MockSink;
        // Device runs at 44.1k; codec emits 48k. Writing 4800 codec samples
        // (~0.1 s) should land ~4410 device samples in the inner sink.
        let device = MockSink::new(44_100);
        let mut sink = ResamplingSink::new(device, 48_000);
        assert_eq!(
            sink.sample_rate(),
            48_000,
            "presents codec rate to the codec"
        );
        let codec_pcm = tone(1000.0, 48_000, 4800);
        let accepted = sink.write(&codec_pcm).unwrap();
        assert_eq!(accepted, codec_pcm.len(), "accepts all codec samples");
        let device_pcm = sink.into_inner();
        assert!(
            (device_pcm.samples().len() as i64 - 4410).abs() <= 4,
            "device got {} samples, expected ~4410",
            device_pcm.samples().len()
        );
    }

    #[test]
    fn resampling_source_converts_device_rate_to_codec_rate() {
        use crate::MockSource;
        // Device captured at 44.1k; codec wants 48k. ~0.1 s of 44.1k audio
        // should yield ~4800 codec-rate samples.
        let device_pcm = tone(1000.0, 44_100, 4410);
        let device = MockSource::new(44_100, device_pcm).with_block(512);
        let mut src = ResamplingSource::new(device, 48_000);
        assert_eq!(src.sample_rate(), 48_000);

        let mut total = Vec::new();
        let mut buf = vec![0.0f32; 1024];
        loop {
            match src.read(&mut buf) {
                Ok(0) => continue,
                Ok(n) => total.extend_from_slice(&buf[..n]),
                Err(AudioError::Ended) => break,
                Err(e) => panic!("unexpected error: {e}"),
            }
        }
        assert!(
            (total.len() as i64 - 4800).abs() <= 8,
            "codec got {} samples, expected ~4800",
            total.len()
        );
    }
}
