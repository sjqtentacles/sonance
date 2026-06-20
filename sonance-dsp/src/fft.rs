//! FFT front-end.
//!
//! OFDM is built on the FFT: the modulator places QAM symbols on subcarriers
//! and IFFTs to time domain; the demodulator FFTs a received symbol back to
//! subcarriers. With the `std` feature we use `rustfft` (SIMD, auto AVX/NEON);
//! without it we fall back to a portable in-place radix-2 Cooley-Tukey so the
//! `no_std` MCU/WASM core still works. OFDM sizes are powers of two, so radix-2
//! is sufficient.

#[cfg(not(feature = "std"))]
use core::f32::consts::PI;
use num_complex::Complex32;

/// A reusable forward/inverse FFT planner for a fixed power-of-two size.
pub struct Fft {
    n: usize,
    #[cfg(feature = "std")]
    fwd: std::sync::Arc<dyn rustfft::Fft<f32>>,
    #[cfg(feature = "std")]
    inv: std::sync::Arc<dyn rustfft::Fft<f32>>,
}

impl Fft {
    /// Create a planner for size `n` (must be a power of two).
    pub fn new(n: usize) -> Self {
        assert!(n.is_power_of_two(), "FFT size must be a power of two");
        #[cfg(feature = "std")]
        {
            let mut planner = rustfft::FftPlanner::new();
            let fwd = planner.plan_fft_forward(n);
            let inv = planner.plan_fft_inverse(n);
            Self { n, fwd, inv }
        }
        #[cfg(not(feature = "std"))]
        {
            Self { n }
        }
    }

    pub fn size(&self) -> usize {
        self.n
    }

    /// Forward FFT in place. `buf.len()` must equal `size()`.
    pub fn forward(&self, buf: &mut [Complex32]) {
        assert_eq!(buf.len(), self.n);
        #[cfg(feature = "std")]
        {
            self.fwd.process(buf);
        }
        #[cfg(not(feature = "std"))]
        {
            radix2(buf, false);
        }
    }

    /// Inverse FFT in place, normalized by 1/N (so `inverse(forward(x)) == x`).
    /// `buf.len()` must equal `size()`.
    pub fn inverse(&self, buf: &mut [Complex32]) {
        assert_eq!(buf.len(), self.n);
        #[cfg(feature = "std")]
        {
            self.inv.process(buf);
        }
        #[cfg(not(feature = "std"))]
        {
            radix2(buf, true);
        }
        let scale = 1.0 / self.n as f32;
        for v in buf.iter_mut() {
            *v *= scale;
        }
    }
}

/// Portable in-place radix-2 Cooley-Tukey. `inverse` flips the twiddle sign.
/// Used only in `no_std` builds; `std` builds use rustfft.
#[cfg(not(feature = "std"))]
fn radix2(buf: &mut [Complex32], inverse: bool) {
    let n = buf.len();
    if n <= 1 {
        return;
    }
    // Bit-reversal permutation.
    let mut j = 0usize;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if i < j {
            buf.swap(i, j);
        }
    }
    let sign = if inverse { 1.0 } else { -1.0 };
    let mut len = 2;
    while len <= n {
        let ang = sign * 2.0 * PI / len as f32;
        let wlen = Complex32::new(libm::cosf(ang), libm::sinf(ang));
        let mut i = 0;
        while i < n {
            let mut w = Complex32::new(1.0, 0.0);
            for k in 0..len / 2 {
                let u = buf[i + k];
                let v = buf[i + k + len / 2] * w;
                buf[i + k] = u + v;
                buf[i + k + len / 2] = u - v;
                w *= wlen;
            }
            i += len;
        }
        len <<= 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn approx_eq(a: &[Complex32], b: &[Complex32], eps: f32) -> bool {
        a.len() == b.len() && a.iter().zip(b).all(|(x, y)| (x - y).norm() < eps)
    }

    #[test]
    fn inverse_of_forward_is_identity() {
        for &n in &[8usize, 64, 256, 1024] {
            let fft = Fft::new(n);
            let orig: Vec<Complex32> = (0..n)
                .map(|i| Complex32::new((i as f32 * 0.1).sin(), (i as f32 * 0.2).cos()))
                .collect();
            let mut buf = orig.clone();
            fft.forward(&mut buf);
            fft.inverse(&mut buf);
            assert!(approx_eq(&orig, &buf, 1e-4), "ifft(fft(x)) != x for n={n}");
        }
    }

    #[test]
    fn parseval_energy_conserved() {
        // Sum |x|^2 == (1/N) Sum |X|^2 (Parseval for this FFT normalization).
        let n = 256;
        let fft = Fft::new(n);
        let x: Vec<Complex32> = (0..n)
            .map(|i| Complex32::new((i as f32 * 0.3).sin(), 0.0))
            .collect();
        let e_time: f32 = x.iter().map(|v| v.norm_sqr()).sum();
        let mut buf = x.clone();
        fft.forward(&mut buf);
        let e_freq: f32 = buf.iter().map(|v| v.norm_sqr()).sum::<f32>() / n as f32;
        assert!((e_time - e_freq).abs() / e_time < 1e-3, "Parseval off");
    }

    #[test]
    fn dc_input_gives_dc_bin() {
        let n = 64;
        let fft = Fft::new(n);
        let mut buf = vec![Complex32::new(1.0, 0.0); n];
        fft.forward(&mut buf);
        // All energy in bin 0.
        assert!((buf[0].re - n as f32).abs() < 1e-3);
        for b in &buf[1..] {
            assert!(b.norm() < 1e-3);
        }
    }
}
