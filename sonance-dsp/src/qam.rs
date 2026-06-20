//! QAM constellation mapping with Gray coding.
//!
//! Maps bits to complex constellation points and back. Square QAM orders
//! (BPSK as a special case, QPSK/4, 16, 64, 256, 1024) are supported — these
//! are the orders the `Auto` profile water-fills across. Gray coding ensures
//! adjacent constellation points differ by one bit, so a symbol slip costs one
//! bit error, not many.
//!
//! Soft demapping (bits -> LLRs) lands in M2 with the LDPC soft decoder; M1
//! uses hard demapping (nearest point) which is enough for the AWGN BER gates.

#[cfg(not(feature = "std"))]
use alloc::vec::Vec;

use num_complex::Complex32;

use crate::math::sqrtf;

#[inline]
fn sq(x: f32) -> f32 {
    x * x
}

/// A QAM modulation order, expressed as bits per symbol.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Qam {
    /// BPSK — 1 bit/symbol. The most robust.
    Bpsk,
    /// QPSK — 2 bits/symbol.
    Qpsk,
    /// 16-QAM — 4 bits/symbol.
    Qam16,
    /// 64-QAM — 6 bits/symbol.
    Qam64,
    /// 256-QAM — 8 bits/symbol.
    Qam256,
    /// 1024-QAM — 10 bits/symbol.
    Qam1024,
}

impl Qam {
    /// Bits carried per constellation symbol.
    pub const fn bits_per_symbol(self) -> usize {
        match self {
            Qam::Bpsk => 1,
            Qam::Qpsk => 2,
            Qam::Qam16 => 4,
            Qam::Qam64 => 6,
            Qam::Qam256 => 8,
            Qam::Qam1024 => 10,
        }
    }

    /// For square QAM, the number of levels per I or Q axis (e.g. 16-QAM -> 4).
    /// BPSK/QPSK are handled specially.
    const fn axis_levels(self) -> usize {
        match self {
            Qam::Bpsk => 2, // 1D
            Qam::Qpsk => 2,
            Qam::Qam16 => 4,
            Qam::Qam64 => 8,
            Qam::Qam256 => 16,
            Qam::Qam1024 => 32,
        }
    }

    /// All orders in ascending spectral efficiency — the rate ladder.
    pub const ALL: [Qam; 6] = [
        Qam::Bpsk,
        Qam::Qpsk,
        Qam::Qam16,
        Qam::Qam64,
        Qam::Qam256,
        Qam::Qam1024,
    ];

    /// Stable wire id (= index into [`Qam::ALL`]) so a chosen order can travel
    /// in a header or a negotiation control frame.
    pub const fn wire_id(self) -> u8 {
        match self {
            Qam::Bpsk => 0,
            Qam::Qpsk => 1,
            Qam::Qam16 => 2,
            Qam::Qam64 => 3,
            Qam::Qam256 => 4,
            Qam::Qam1024 => 5,
        }
    }

    /// Recover a QAM order from its [`wire_id`](Qam::wire_id).
    pub const fn from_wire_id(id: u8) -> Option<Qam> {
        Some(match id {
            0 => Qam::Bpsk,
            1 => Qam::Qpsk,
            2 => Qam::Qam16,
            3 => Qam::Qam64,
            4 => Qam::Qam256,
            5 => Qam::Qam1024,
            _ => return None,
        })
    }
}

/// Binary-reflected Gray code of `n`.
#[inline]
fn gray(n: u32) -> u32 {
    n ^ (n >> 1)
}

/// Inverse Gray code.
#[inline]
fn inv_gray(mut g: u32) -> u32 {
    let mut n = 0;
    while g != 0 {
        n ^= g;
        g >>= 1;
    }
    n
}

/// Map a single axis index (0..levels) through Gray coding to a PAM amplitude,
/// normalized so the average symbol energy across the square constellation is
/// ~1.0. Returns the amplitude for the Gray-decoded level.
fn pam_levels(levels: usize) -> Vec<f32> {
    // Amplitudes: -(L-1), .., -1, 1, .., (L-1) scaled. We index them by the
    // *natural* level; Gray mapping is applied to the bit grouping, not here.
    let mut amps = Vec::with_capacity(levels);
    for i in 0..levels {
        amps.push((2 * i as i32 - levels as i32 + 1) as f32);
    }
    // Normalize average power of the square constellation to 1.0.
    // For an L x L square QAM, E[|s|^2] = 2 * mean(amp^2).
    let mean_sq: f32 = amps.iter().map(|a| a * a).sum::<f32>() / levels as f32;
    let norm = sqrtf(2.0 * mean_sq);
    for a in amps.iter_mut() {
        *a /= norm;
    }
    amps
}

/// Maps bits <-> complex symbols for a fixed QAM order.
#[derive(Clone, Debug)]
pub struct QamMapper {
    order: Qam,
    amps: Vec<f32>, // PAM amplitudes per natural axis level (normalized)
}

impl QamMapper {
    pub fn new(order: Qam) -> Self {
        Self {
            order,
            amps: pam_levels(order.axis_levels()),
        }
    }

    pub fn order(&self) -> Qam {
        self.order
    }

    /// Map a chunk of `bits_per_symbol` bits (LSB-first) to one symbol.
    fn map_one(&self, bits: &[u8]) -> Complex32 {
        match self.order {
            Qam::Bpsk => {
                // 1 bit -> +/- 1 on the real axis.
                let v = if bits[0] != 0 { -1.0 } else { 1.0 };
                Complex32::new(v, 0.0)
            }
            Qam::Qpsk => {
                let i = if bits[0] != 0 { -1.0 } else { 1.0 };
                let q = if bits[1] != 0 { -1.0 } else { 1.0 };
                Complex32::new(i, q) * core::f32::consts::FRAC_1_SQRT_2
            }
            _ => {
                let half = self.order.bits_per_symbol() / 2;
                let i_bits = &bits[..half];
                let q_bits = &bits[half..];
                let i_idx = inv_gray(bits_to_u32(i_bits)) as usize;
                let q_idx = inv_gray(bits_to_u32(q_bits)) as usize;
                Complex32::new(self.amps[i_idx], self.amps[q_idx])
            }
        }
    }

    /// Hard-demap one symbol back to `bits_per_symbol` bits (LSB-first).
    fn demap_one(&self, s: Complex32, out: &mut Vec<u8>) {
        match self.order {
            Qam::Bpsk => out.push(u8::from(s.re < 0.0)),
            Qam::Qpsk => {
                out.push(u8::from(s.re < 0.0));
                out.push(u8::from(s.im < 0.0));
            }
            _ => {
                let half = self.order.bits_per_symbol() / 2;
                let i_idx = self.nearest_level(s.re);
                let q_idx = self.nearest_level(s.im);
                push_bits(gray(i_idx as u32), half, out);
                push_bits(gray(q_idx as u32), half, out);
            }
        }
    }

    /// Nearest PAM level index for an axis value.
    fn nearest_level(&self, v: f32) -> usize {
        let mut best = 0usize;
        let mut best_d = f32::MAX;
        for (i, &a) in self.amps.iter().enumerate() {
            let d = (v - a).abs();
            if d < best_d {
                best_d = d;
                best = i;
            }
        }
        best
    }

    /// Map a full bit slice to symbols. `bits.len()` must be a multiple of
    /// `bits_per_symbol`.
    pub fn map(&self, bits: &[u8]) -> Vec<Complex32> {
        let bps = self.order.bits_per_symbol();
        debug_assert_eq!(bits.len() % bps, 0);
        let mut out = Vec::with_capacity(bits.len() / bps);
        for chunk in bits.chunks_exact(bps) {
            out.push(self.map_one(chunk));
        }
        out
    }

    /// Hard-demap symbols back to bits.
    pub fn demap(&self, symbols: &[Complex32]) -> Vec<u8> {
        let bps = self.order.bits_per_symbol();
        let mut out = Vec::with_capacity(symbols.len() * bps);
        for &s in symbols {
            self.demap_one(s, &mut out);
        }
        out
    }

    /// Soft-demap one symbol to `bits_per_symbol` LLRs (LSB-first), using the
    /// max-log-MAP approximation. Convention matches `labrador-ldpc`:
    /// **positive LLR favors bit=0, negative favors bit=1.** `noise_var` is the
    /// per-component noise variance (N0/2); pass the equalized-symbol estimate.
    ///
    /// max-log LLR(b) = (min_{s: b=1} |r-s|^2 - min_{s: b=0} |r-s|^2) / (2σ²)
    fn demap_soft_one(&self, r: Complex32, inv_2var: f32, out: &mut Vec<f32>) {
        match self.order {
            Qam::Bpsk => {
                // bit=0 -> +1, bit=1 -> -1. LLR = (|r-(-1)|² - |r-(+1)|²)/2σ²
                // = (4·r.re)/2σ² ... but keep the general distance form.
                let d1 = sq(r.re + 1.0) + r.im * r.im; // nearest 1-point at -1
                let d0 = sq(r.re - 1.0) + r.im * r.im; // nearest 0-point at +1
                out.push((d1 - d0) * inv_2var);
            }
            Qam::Qpsk => {
                // Each axis independent; constellation point = ±FRAC_1_SQRT_2.
                let a = core::f32::consts::FRAC_1_SQRT_2;
                // I bit (bit 0): 0 -> +a, 1 -> -a.
                let i_d1 = sq(r.re + a);
                let i_d0 = sq(r.re - a);
                out.push((i_d1 - i_d0) * inv_2var);
                let q_d1 = sq(r.im + a);
                let q_d0 = sq(r.im - a);
                out.push((q_d1 - q_d0) * inv_2var);
            }
            _ => {
                let half = self.order.bits_per_symbol() / 2;
                self.pam_axis_llrs(r.re, half, inv_2var, out);
                self.pam_axis_llrs(r.im, half, inv_2var, out);
            }
        }
    }

    /// max-log LLRs for the `half` bits carried on one PAM axis at value `v`.
    fn pam_axis_llrs(&self, v: f32, half: usize, inv_2var: f32, out: &mut Vec<f32>) {
        // For each bit position, find the min squared distance to a level whose
        // Gray-coded label has that bit = 0 vs = 1.
        let levels = self.amps.len();
        for bit in 0..half {
            let mut min0 = f32::MAX;
            let mut min1 = f32::MAX;
            for (idx, &a) in self.amps.iter().enumerate() {
                let label = gray(idx as u32);
                let d = sq(v - a);
                if (label >> bit) & 1 == 0 {
                    if d < min0 {
                        min0 = d;
                    }
                } else if d < min1 {
                    min1 = d;
                }
            }
            let _ = levels;
            out.push((min1 - min0) * inv_2var);
        }
    }

    /// Soft-demap symbols to LLRs (LSB-first per symbol). See `demap_soft_one`.
    pub fn demap_soft(&self, symbols: &[Complex32], noise_var: f32) -> Vec<f32> {
        let bps = self.order.bits_per_symbol();
        let inv_2var = 1.0 / (2.0 * noise_var.max(1e-9));
        let mut out = Vec::with_capacity(symbols.len() * bps);
        for &s in symbols {
            self.demap_soft_one(s, inv_2var, &mut out);
        }
        out
    }

    /// Soft-demap with a *per-symbol* noise variance, so subcarriers that fell
    /// in a deep fade (large post-equalization noise `base/|H_k|^2`) yield
    /// proportionally smaller-magnitude LLRs than strong bins. `noise_var` must
    /// have one entry per input symbol. This is the per-subcarrier LLR weighting
    /// the LDPC decoder needs on frequency-selective channels; the scalar
    /// [`Self::demap_soft`] is left intact for the SNR probe and tests.
    pub fn demap_soft_perbin(&self, symbols: &[Complex32], noise_var: &[f32]) -> Vec<f32> {
        debug_assert_eq!(symbols.len(), noise_var.len());
        let bps = self.order.bits_per_symbol();
        let mut out = Vec::with_capacity(symbols.len() * bps);
        for (&s, &nv) in symbols.iter().zip(noise_var.iter()) {
            let inv_2var = 1.0 / (2.0 * nv.max(1e-9));
            self.demap_soft_one(s, inv_2var, &mut out);
        }
        out
    }
}

fn bits_to_u32(bits: &[u8]) -> u32 {
    let mut v = 0u32;
    for (i, &b) in bits.iter().enumerate() {
        if b != 0 {
            v |= 1 << i;
        }
    }
    v
}

fn push_bits(v: u32, n: usize, out: &mut Vec<u8>) {
    for i in 0..n {
        out.push(((v >> i) & 1) as u8);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use sonance_testutil::random_bits;

    #[test]
    fn round_trip_all_orders_no_noise() {
        for order in Qam::ALL {
            let m = QamMapper::new(order);
            let bps = order.bits_per_symbol();
            let bits = random_bits(bps * 500, 0x1234 + bps as u64);
            let syms = m.map(&bits);
            let back = m.demap(&syms);
            assert_eq!(bits, back, "round-trip failed for {order:?}");
        }
    }

    #[test]
    fn average_energy_is_normalized() {
        // Average symbol energy should be ~1.0 so SNR math is consistent across
        // orders. Check over a uniform sweep of all bit patterns for 16-QAM.
        let m = QamMapper::new(Qam::Qam16);
        let mut all_bits = Vec::new();
        for v in 0..16u32 {
            for i in 0..4 {
                all_bits.push(((v >> i) & 1) as u8);
            }
        }
        let syms = m.map(&all_bits);
        let energy: f32 = syms.iter().map(|s| s.norm_sqr()).sum::<f32>() / syms.len() as f32;
        assert!((energy - 1.0).abs() < 0.05, "16-QAM energy {energy}");
    }

    #[test]
    fn gray_adjacent_levels_differ_by_one_bit() {
        // Adjacent PAM levels' Gray codes must differ in exactly one bit.
        for levels_log2 in 1..=5u32 {
            let levels = 1usize << levels_log2;
            for i in 0..levels - 1 {
                let a = gray(i as u32);
                let b = gray((i + 1) as u32);
                assert_eq!((a ^ b).count_ones(), 1, "levels={levels} i={i}");
            }
        }
    }

    #[test]
    fn gray_inverse_is_identity() {
        for n in 0..1024u32 {
            assert_eq!(inv_gray(gray(n)), n);
        }
    }

    #[test]
    fn bpsk_constellation_is_unit_energy() {
        let m = QamMapper::new(Qam::Bpsk);
        let syms = m.map(&[0, 1]);
        assert!((syms[0].norm_sqr() - 1.0).abs() < 1e-6);
        assert!((syms[1].norm_sqr() - 1.0).abs() < 1e-6);
    }

    #[test]
    fn soft_demap_sign_matches_hard_bits_clean() {
        // On a clean (noiseless) symbol, slicing the soft LLRs by sign must
        // reproduce the hard demap. Convention: positive LLR => bit 0.
        for order in Qam::ALL {
            let m = QamMapper::new(order);
            let bps = order.bits_per_symbol();
            let bits = random_bits(bps * 200, 0xABCD + bps as u64);
            let syms = m.map(&bits);
            let llrs = m.demap_soft(&syms, 0.01);
            let sliced: Vec<u8> = llrs.iter().map(|&l| u8::from(l < 0.0)).collect();
            assert_eq!(bits, sliced, "soft-slice != bits for {order:?}");
        }
    }

    #[test]
    fn soft_demap_magnitude_grows_with_confidence() {
        // A point far on the correct side yields a larger |LLR| than one near
        // the decision boundary.
        let m = QamMapper::new(Qam::Bpsk);
        let confident = m.demap_soft(&[Complex32::new(1.0, 0.0)], 0.1)[0];
        let unsure = m.demap_soft(&[Complex32::new(0.05, 0.0)], 0.1)[0];
        assert!(confident.abs() > unsure.abs());
        assert!(confident > 0.0, "clean +1 should be bit 0 (positive LLR)");
    }

    #[test]
    fn perbin_weighting_downscales_faded_bins() {
        // Two identical equalized symbols: a strong bin (low post-eq noise) and
        // a faded bin (high post-eq noise) must yield |LLR| scaled inversely
        // with their noise variance. The scalar `demap_soft` would treat them
        // identically; `demap_soft_perbin` must not.
        let m = QamMapper::new(Qam::Qam16);
        let s = Complex32::new(0.9, 0.3);
        let strong_nv = 0.01f32; // strong bin: small noise
        let faded_nv = 1.0f32; // deep fade: 100x noise
        let llrs = m.demap_soft_perbin(&[s, s], &[strong_nv, faded_nv]);
        let bps = Qam::Qam16.bits_per_symbol();
        let strong = &llrs[..bps];
        let faded = &llrs[bps..];
        for (a, b) in strong.iter().zip(faded.iter()) {
            // Same point, so signs match; the faded bin's magnitude must be far
            // smaller (the LDPC decoder will trust it less).
            assert!(
                a.abs() > b.abs() * 10.0,
                "faded LLR {b} not down-weighted vs strong {a}"
            );
        }
    }

    #[test]
    fn perbin_matches_scalar_when_uniform() {
        // With a flat per-bin noise vector, `demap_soft_perbin` must reproduce
        // the scalar `demap_soft` exactly (additive, non-breaking change).
        let m = QamMapper::new(Qam::Qam64);
        let bps = Qam::Qam64.bits_per_symbol();
        let bits = random_bits(bps * 64, 0x55);
        let syms = m.map(&bits);
        let nv = 0.07f32;
        let scalar = m.demap_soft(&syms, nv);
        let perbin = m.demap_soft_perbin(&syms, &vec![nv; syms.len()]);
        assert_eq!(scalar.len(), perbin.len());
        for (a, b) in scalar.iter().zip(perbin.iter()) {
            assert!((a - b).abs() < 1e-6, "{a} vs {b}");
        }
    }
}
