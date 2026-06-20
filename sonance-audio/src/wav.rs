//! WAV file `AudioSink`/`AudioSource` via `hound`.
//!
//! Used by the CLI (`send --wav out.wav`, `recv --wav in.wav`) and to
//! capture/replay real device recordings for the channel-replay corpus. Mono,
//! 32-bit float WAV — lossless and exactly the codec's sample type.

use std::path::Path;

use crate::{AudioError, AudioSink, AudioSource, Sample};

fn io<E: std::fmt::Display>(e: E) -> AudioError {
    AudioError::Io(e.to_string())
}

/// Writes mono f32 PCM to a WAV file. Call [`WavSink::finalize`] (or drop) to
/// flush the header.
pub struct WavSink {
    writer: Option<hound::WavWriter<std::io::BufWriter<std::fs::File>>>,
    sample_rate: u32,
}

impl WavSink {
    pub fn create<P: AsRef<Path>>(path: P, sample_rate: u32) -> Result<Self, AudioError> {
        let spec = hound::WavSpec {
            channels: 1,
            sample_rate,
            bits_per_sample: 32,
            sample_format: hound::SampleFormat::Float,
        };
        let writer = hound::WavWriter::create(path, spec).map_err(io)?;
        Ok(Self {
            writer: Some(writer),
            sample_rate,
        })
    }

    /// Finalize the WAV header and close the file. Idempotent.
    pub fn finalize(&mut self) -> Result<(), AudioError> {
        if let Some(w) = self.writer.take() {
            w.finalize().map_err(io)?;
        }
        Ok(())
    }
}

impl AudioSink for WavSink {
    fn sample_rate(&self) -> u32 {
        self.sample_rate
    }

    fn write(&mut self, samples: &[Sample]) -> Result<usize, AudioError> {
        let w = self.writer.as_mut().ok_or(AudioError::Ended)?;
        for &s in samples {
            w.write_sample(s).map_err(io)?;
        }
        Ok(samples.len())
    }

    fn flush(&mut self) -> Result<(), AudioError> {
        if let Some(w) = self.writer.as_mut() {
            w.flush().map_err(io)?;
        }
        Ok(())
    }
}

impl Drop for WavSink {
    fn drop(&mut self) {
        let _ = self.finalize();
    }
}

/// Reads mono PCM from a WAV file (int or float samples, any bit depth hound
/// supports), normalizing integers to [-1, 1]. Multi-channel files are
/// downmixed to mono by averaging.
pub struct WavSource {
    samples: Vec<Sample>,
    pos: usize,
    sample_rate: u32,
}

impl WavSource {
    pub fn open<P: AsRef<Path>>(path: P) -> Result<Self, AudioError> {
        let mut reader = hound::WavReader::open(path).map_err(io)?;
        let spec = reader.spec();
        let channels = spec.channels.max(1) as usize;

        let raw: Vec<f32> = match spec.sample_format {
            hound::SampleFormat::Float => reader
                .samples::<f32>()
                .collect::<Result<_, _>>()
                .map_err(io)?,
            hound::SampleFormat::Int => {
                let max = (1i64 << (spec.bits_per_sample - 1)) as f32;
                reader
                    .samples::<i32>()
                    .map(|r| r.map(|v| v as f32 / max))
                    .collect::<Result<_, _>>()
                    .map_err(io)?
            }
        };

        // Downmix to mono.
        let samples = if channels <= 1 {
            raw
        } else {
            raw.chunks(channels)
                .map(|c| c.iter().sum::<f32>() / c.len() as f32)
                .collect()
        };

        Ok(Self {
            samples,
            pos: 0,
            sample_rate: spec.sample_rate,
        })
    }
}

impl AudioSource for WavSource {
    fn sample_rate(&self) -> u32 {
        self.sample_rate
    }

    fn read(&mut self, out: &mut [Sample]) -> Result<usize, AudioError> {
        if self.pos >= self.samples.len() {
            return Err(AudioError::Ended);
        }
        let n = (self.samples.len() - self.pos).min(out.len());
        out[..n].copy_from_slice(&self.samples[self.pos..self.pos + n]);
        self.pos += n;
        Ok(n)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wav_round_trip() {
        let dir = std::env::temp_dir();
        let path = dir.join(format!("sonance_wav_test_{}.wav", std::process::id()));

        let data: Vec<f32> = (0..1000).map(|i| (i as f32 * 0.01).sin() * 0.5).collect();
        {
            let mut sink = WavSink::create(&path, 48_000).unwrap();
            sink.write(&data).unwrap();
            sink.finalize().unwrap();
        }

        let mut src = WavSource::open(&path).unwrap();
        assert_eq!(src.sample_rate(), 48_000);
        let mut out = vec![0.0f32; data.len()];
        let mut got = 0;
        while got < data.len() {
            match src.read(&mut out[got..]) {
                Ok(n) => got += n,
                Err(AudioError::Ended) => break,
                Err(e) => panic!("{e}"),
            }
        }
        assert_eq!(got, data.len());
        for (a, b) in data.iter().zip(&out) {
            assert!((a - b).abs() < 1e-6, "{a} vs {b}");
        }
        let _ = std::fs::remove_file(&path);
    }
}
