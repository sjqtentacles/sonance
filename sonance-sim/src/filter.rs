//! Band-limiting via cascaded biquad filters.
//!
//! Approximates speaker/microphone roll-off and the band-limiting an OS voice
//! processing chain imposes. We build a high-pass + low-pass pair (RBJ cookbook
//! biquads) and run them in series to keep only `[low_hz, high_hz]`.

/// Direct-form-I biquad state + coefficients.
#[derive(Clone, Copy)]
struct Biquad {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    x1: f32,
    x2: f32,
    y1: f32,
    y2: f32,
}

impl Biquad {
    fn run(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.b1 * self.x1 + self.b2 * self.x2
            - self.a1 * self.y1
            - self.a2 * self.y2;
        self.x2 = self.x1;
        self.x1 = x;
        self.y2 = self.y1;
        self.y1 = y;
        y
    }
}

fn lowpass(cutoff: f32, fs: f32, q: f32) -> Biquad {
    let w0 = 2.0 * std::f32::consts::PI * cutoff / fs;
    let (sin, cos) = w0.sin_cos();
    let alpha = sin / (2.0 * q);
    let b1 = 1.0 - cos;
    let b0 = b1 / 2.0;
    let b2 = b0;
    let a0 = 1.0 + alpha;
    let a1 = -2.0 * cos;
    let a2 = 1.0 - alpha;
    Biquad {
        b0: b0 / a0,
        b1: b1 / a0,
        b2: b2 / a0,
        a1: a1 / a0,
        a2: a2 / a0,
        x1: 0.0,
        x2: 0.0,
        y1: 0.0,
        y2: 0.0,
    }
}

fn highpass(cutoff: f32, fs: f32, q: f32) -> Biquad {
    let w0 = 2.0 * std::f32::consts::PI * cutoff / fs;
    let (sin, cos) = w0.sin_cos();
    let alpha = sin / (2.0 * q);
    let b0 = (1.0 + cos) / 2.0;
    let b1 = -(1.0 + cos);
    let b2 = b0;
    let a0 = 1.0 + alpha;
    let a1 = -2.0 * cos;
    let a2 = 1.0 - alpha;
    Biquad {
        b0: b0 / a0,
        b1: b1 / a0,
        b2: b2 / a0,
        a1: a1 / a0,
        a2: a2 / a0,
        x1: 0.0,
        x2: 0.0,
        y1: 0.0,
        y2: 0.0,
    }
}

/// Band-limit `x` in place to `[low_hz, high_hz]` with a cascaded
/// high-pass + low-pass biquad pair.
pub fn band_limit(x: &mut [f32], low_hz: f32, high_hz: f32, fs: f32) {
    let mut hp = highpass(low_hz, fs, 0.707);
    let mut lp = lowpass(high_hz, fs, 0.707);
    for v in x.iter_mut() {
        *v = lp.run(hp.run(*v));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f32::consts::PI;

    fn rms(x: &[f32]) -> f32 {
        (x.iter().map(|v| v * v).sum::<f32>() / x.len() as f32).sqrt()
    }

    fn tone(freq: f32, fs: f32, n: usize) -> Vec<f32> {
        (0..n)
            .map(|i| (2.0 * PI * freq * i as f32 / fs).sin())
            .collect()
    }

    /// A tone inside the passband survives; tones well outside are attenuated.
    #[test]
    fn passband_keeps_inband_rejects_outband() {
        let fs = 48_000.0;
        let n = 9600;

        let mut in_band = tone(3000.0, fs, n);
        let in_rms_before = rms(&in_band);
        band_limit(&mut in_band, 300.0, 9000.0, fs);
        // skip transient
        let in_rms_after = rms(&in_band[1000..]);

        let mut low = tone(60.0, fs, n);
        band_limit(&mut low, 300.0, 9000.0, fs);
        let low_after = rms(&low[1000..]);

        let mut high = tone(18000.0, fs, n);
        band_limit(&mut high, 300.0, 9000.0, fs);
        let high_after = rms(&high[1000..]);

        assert!(
            in_rms_after > 0.5 * in_rms_before,
            "in-band attenuated too much: {in_rms_after} vs {in_rms_before}"
        );
        assert!(
            low_after < 0.2 * in_rms_after,
            "low tone not rejected: {low_after}"
        );
        assert!(
            high_after < 0.2 * in_rms_after,
            "high tone not rejected: {high_after}"
        );
    }
}
