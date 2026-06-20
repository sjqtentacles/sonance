//! Tiny deterministic PRNG for tests and benchmarks across the workspace.
//!
//! Every crate had its own copy-pasted linear-congruential generator (the same
//! `x = x*6364136223846793005 + 1` recurrence) to make repeatable test
//! vectors: random bits, uniform noise in `[-1, 1)`, bit-flip indices, etc.
//! This crate is the single home for that, used as a `dev-dependency` so it
//! never ships in the public PHY crates.
//!
//! It is intentionally *not* a good statistical RNG — it is fast, allocation
//! free, and bit-for-bit reproducible from a `u64` seed, which is exactly what
//! deterministic tests want.

/// Deterministic linear-congruential generator (the MMIX multiplier).
///
/// Seed it with any `u64`; identical seeds always yield identical streams.
#[derive(Debug, Clone)]
pub struct Lcg {
    state: u64,
}

impl Lcg {
    /// Multiplier from Knuth's MMIX. Paired with an odd increment it has full
    /// period over `u64`.
    const MUL: u64 = 6364136223846793005;
    const INC: u64 = 1;

    /// Create a generator from `seed`.
    pub fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    /// Advance and return the raw 64-bit state.
    #[inline]
    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_mul(Self::MUL).wrapping_add(Self::INC);
        self.state
    }

    /// Next single bit (0 or 1), taken from a high bit to avoid the LCG's weak
    /// low-order bits.
    #[inline]
    pub fn next_bit(&mut self) -> u8 {
        ((self.next_u64() >> 33) & 1) as u8
    }

    /// Next `f32` uniform in `[-1.0, 1.0)`.
    #[inline]
    pub fn next_unit(&mut self) -> f32 {
        // 31 high bits -> [0, 1), then map to [-1, 1).
        let u = (self.next_u64() >> 33) as f32 / (1u64 << 31) as f32;
        u * 2.0 - 1.0
    }

    /// Next `usize` in `[0, n)`. Panics if `n == 0`.
    #[inline]
    pub fn next_index(&mut self, n: usize) -> usize {
        assert!(n > 0, "next_index requires n > 0");
        (self.next_u64() >> 33) as usize % n
    }

    /// Collect `n` random bits (each 0 or 1) into a `Vec<u8>`.
    pub fn bits(&mut self, n: usize) -> Vec<u8> {
        (0..n).map(|_| self.next_bit()).collect()
    }
}

/// Convenience: `n` deterministic bits from `seed` (the most common call site).
pub fn random_bits(n: usize, seed: u64) -> Vec<u8> {
    Lcg::new(seed).bits(n)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn deterministic_for_same_seed() {
        let a = random_bits(256, 0xABCD);
        let b = random_bits(256, 0xABCD);
        assert_eq!(a, b);
    }

    #[test]
    fn different_seeds_differ() {
        let a = random_bits(256, 1);
        let b = random_bits(256, 2);
        assert_ne!(a, b);
    }

    #[test]
    fn bits_are_zero_or_one_and_roughly_balanced() {
        let bits = random_bits(10_000, 7);
        let ones = bits.iter().filter(|&&b| b == 1).count();
        assert!(bits.iter().all(|&b| b == 0 || b == 1));
        // Should be near 50/50; allow generous slack for a toy PRNG.
        assert!((4_000..6_000).contains(&ones), "imbalanced: {ones} ones");
    }

    #[test]
    fn next_unit_stays_in_range() {
        let mut g = Lcg::new(42);
        for _ in 0..100_000 {
            let v = g.next_unit();
            assert!((-1.0..1.0).contains(&v), "out of range: {v}");
        }
    }

    #[test]
    fn next_index_is_in_bounds() {
        let mut g = Lcg::new(99);
        for _ in 0..10_000 {
            assert!(g.next_index(13) < 13);
        }
    }
}
