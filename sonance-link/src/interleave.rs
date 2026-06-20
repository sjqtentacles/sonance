//! Block interleaver — spreads adjacent coded bits across the time/frequency
//! grid so that a *burst* error (a cough, a door slam, a deep frequency fade)
//! becomes many *isolated* bit errors after de-interleaving. Isolated errors
//! are exactly what the LDPC soft decoder is good at; bursts are what kills it.
//! This block sits between FEC and the QAM mapper on TX (interleave) and between
//! the soft demapper and the LDPC decoder on RX (de-interleave).
//!
//! We use a *coprime-stride* permutation: index `i` maps to `(i * stride) % n`
//! where `gcd(stride, n) == 1`, which guarantees a bijection (so it inverts
//! exactly) while scattering originally-adjacent symbols far apart. It's
//! allocation-light, deterministic, and trivially invertible.

/// A reusable interleaver for a fixed block length.
#[derive(Clone, Debug)]
pub struct Interleaver {
    /// Forward permutation: `perm[i]` is the source index that lands at `i`.
    perm: Vec<usize>,
    /// Inverse permutation for de-interleaving.
    inv: Vec<usize>,
}

/// Greatest common divisor.
fn gcd(mut a: usize, mut b: usize) -> usize {
    while b != 0 {
        let t = b;
        b = a % b;
        a = t;
    }
    a
}

/// Pick a stride near `n / golden_ratio` that is coprime with `n`, giving a
/// well-spread permutation. Always returns a value in `1..n` coprime to `n`.
fn pick_stride(n: usize) -> usize {
    if n <= 2 {
        return 1;
    }
    // ~0.618·n is a good scattering stride (golden-ratio hashing).
    let mut s = ((n as f64) * 0.6180339887498949) as usize;
    if s == 0 {
        s = 1;
    }
    // Walk to the nearest coprime stride.
    for delta in 0..n {
        let cand = s + delta;
        if cand < n && gcd(cand, n) == 1 {
            return cand;
        }
        if delta <= s {
            let cand2 = s - delta;
            if cand2 >= 1 && gcd(cand2, n) == 1 {
                return cand2;
            }
        }
    }
    1
}

impl Interleaver {
    /// Build an interleaver for blocks of exactly `n` elements.
    pub fn new(n: usize) -> Self {
        let stride = pick_stride(n.max(1));
        let mut perm = vec![0usize; n];
        let mut inv = vec![0usize; n];
        for (i, p) in perm.iter_mut().enumerate() {
            let src = (i.wrapping_mul(stride)) % n.max(1);
            *p = src;
            inv[src] = i;
        }
        Self { perm, inv }
    }

    /// Block length this interleaver operates on.
    pub fn len(&self) -> usize {
        self.perm.len()
    }

    pub fn is_empty(&self) -> bool {
        self.perm.is_empty()
    }

    /// Interleave `input` (TX side). `input.len()` must equal `len()`.
    pub fn interleave<T: Copy + Default>(&self, input: &[T]) -> Vec<T> {
        debug_assert_eq!(input.len(), self.perm.len());
        let mut out = vec![T::default(); input.len()];
        for (i, &src) in self.perm.iter().enumerate() {
            out[i] = input[src];
        }
        out
    }

    /// De-interleave `input` (RX side), inverting `interleave`.
    pub fn deinterleave<T: Copy + Default>(&self, input: &[T]) -> Vec<T> {
        debug_assert_eq!(input.len(), self.inv.len());
        let mut out = vec![T::default(); input.len()];
        for (i, &src) in self.inv.iter().enumerate() {
            out[i] = input[src];
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip_is_identity() {
        for n in [1usize, 2, 7, 64, 255, 1024, 4096] {
            let il = Interleaver::new(n);
            let data: Vec<u32> = (0..n as u32).collect();
            let woven = il.interleave(&data);
            let back = il.deinterleave(&woven);
            assert_eq!(data, back, "interleave round-trip failed for n={n}");
        }
    }

    #[test]
    fn permutation_is_a_bijection() {
        let n = 1000;
        let il = Interleaver::new(n);
        let data: Vec<u32> = (0..n as u32).collect();
        let mut woven = il.interleave(&data);
        woven.sort_unstable();
        let sorted: Vec<u32> = (0..n as u32).collect();
        assert_eq!(woven, sorted, "interleave dropped/duplicated elements");
    }

    #[test]
    fn adjacent_inputs_are_spread_apart() {
        // A burst of consecutive corrupted positions on the wire should map to
        // scattered original positions after de-interleaving.
        let n = 1024;
        let il = Interleaver::new(n);
        // Mark a burst of 8 consecutive wire positions as errored.
        let mut wire = vec![0u8; n];
        for w in wire.iter_mut().take(8) {
            *w = 1;
        }
        let original = il.deinterleave(&wire);
        // Find positions of the errors in the original ordering.
        let positions: Vec<usize> = original
            .iter()
            .enumerate()
            .filter(|(_, &v)| v == 1)
            .map(|(i, _)| i)
            .collect();
        assert_eq!(positions.len(), 8);
        // The minimum gap between consecutive errored original positions should
        // be large (well above 1) — i.e. the burst got scattered.
        let mut sorted = positions.clone();
        sorted.sort_unstable();
        let min_gap = sorted.windows(2).map(|w| w[1] - w[0]).min().unwrap();
        assert!(min_gap > 10, "burst not spread: min_gap={min_gap}");
    }

    #[test]
    fn stride_is_coprime() {
        for n in [3usize, 16, 100, 255, 1024] {
            let s = pick_stride(n);
            assert_eq!(gcd(s, n), 1, "stride {s} not coprime with {n}");
        }
    }
}
