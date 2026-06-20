//! Room impulse responses (multipath / reverb) and convolution.
//!
//! Reverb is the central acoustic-OFDM tension: energy from one symbol smears
//! into the next over tens-to-hundreds of milliseconds, far exceeding any
//! affordable cyclic prefix. We model a room as a direct path plus a cloud of
//! decaying reflections (an exponentially-decaying random tail), parameterized
//! by a few named room "kinds" so BER sweeps can reference a stable corpus.

use rand::Rng;
use rand_chacha::ChaCha8Rng;

/// Named room presets so tests/sweeps can refer to a stable "reverb-A" etc.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RoomKind {
    /// Almost anechoic — a short, light tail. The easy case.
    Small,
    /// Outdoors or indoors within ~10 ft — light early reflections, a short
    /// reverb tail. The realistic close-range target, between `Small` and
    /// `Normal`.
    CloseRange,
    /// A normal room across-the-table — the north-star target.
    Normal,
    /// A large reverberant space — the hard case.
    Hall,
    /// An auditorium / very long reverb tail — the time-varying / long-range
    /// stress case (delay spread far exceeds the CP, used by the motion sweeps).
    LongHall,
}

impl RoomKind {
    /// (reverb time T60 in seconds, number of reflections).
    fn params(self) -> (f32, usize) {
        match self {
            // ~5 ms tail: delay spread fits inside a moderate CP (the case the
            // M1 single-tap equalizer is designed to handle).
            RoomKind::Small => (0.020, 24),
            // ~50 ms tail: the realistic "within 10 ft" room — a few early
            // reflections beyond the Fast-family CP, well short of a full room.
            RoomKind::CloseRange => (0.050, 40),
            RoomKind::Normal => (0.25, 80),
            RoomKind::Hall => (0.60, 200),
            RoomKind::LongHall => (1.2, 400),
        }
    }
}

/// A room impulse response: the `taps` you convolve a signal with.
#[derive(Clone, Debug)]
pub struct RoomIr {
    pub taps: Vec<f32>,
    pub kind: RoomKind,
    pub sample_rate: f32,
}

impl RoomIr {
    /// Synthesize a reproducible IR for `kind` at `sample_rate` using `rng`.
    /// Normalized so the direct path has unit gain (energy is added by
    /// reflections, matching how a real room boosts then smears energy).
    pub fn synthesize(kind: RoomKind, sample_rate: f32, rng: &mut ChaCha8Rng) -> Self {
        let (t60, n_refl) = kind.params();
        let span = ((t60 * 1.2) * sample_rate).ceil() as usize;
        let mut taps = vec![0.0f32; span.max(1)];
        taps[0] = 1.0; // direct path

        // T60 = time to decay 60 dB => decay constant tau = T60 / 6.908.
        let tau = (t60 / 6.908) * sample_rate;
        for _ in 0..n_refl {
            let pos = rng.gen_range(1..span.max(2));
            let env = (-(pos as f32) / tau).exp();
            let sign = if rng.gen_bool(0.5) { 1.0 } else { -1.0 };
            taps[pos] += sign * env * rng.gen_range(0.1..0.6);
        }
        Self {
            taps,
            kind,
            sample_rate,
        }
    }

    /// Estimated delay spread (samples) — the span over which significant
    /// energy persists. Used to reason about cyclic-prefix sizing.
    pub fn delay_spread(&self) -> usize {
        let total: f32 = self.taps.iter().map(|t| t * t).sum();
        if total <= 0.0 {
            return 0;
        }
        let mut acc = 0.0f32;
        for (i, t) in self.taps.iter().enumerate() {
            acc += t * t;
            if acc >= 0.99 * total {
                return i;
            }
        }
        self.taps.len()
    }
}

/// Linear convolution of `x` with impulse response `h`.
pub fn convolve(x: &[f32], h: &[f32]) -> Vec<f32> {
    if x.is_empty() || h.is_empty() {
        return Vec::new();
    }
    let mut y = vec![0.0f32; x.len() + h.len() - 1];
    for (i, &xi) in x.iter().enumerate() {
        if xi == 0.0 {
            continue;
        }
        for (j, &hj) in h.iter().enumerate() {
            y[i + j] += xi * hj;
        }
    }
    y
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand::SeedableRng;

    #[test]
    fn convolve_with_unit_impulse_is_identity() {
        let x = vec![1.0, 2.0, 3.0, -1.0];
        let y = convolve(&x, &[1.0]);
        assert_eq!(&y[..x.len()], &x[..]);
    }

    #[test]
    fn convolve_with_delayed_impulse_shifts() {
        let x = vec![1.0, 2.0, 3.0];
        // h = delay by 2 samples
        let y = convolve(&x, &[0.0, 0.0, 1.0]);
        assert_eq!(y, vec![0.0, 0.0, 1.0, 2.0, 3.0]);
    }

    #[test]
    fn ir_is_deterministic_for_seed() {
        let a = RoomIr::synthesize(
            RoomKind::Normal,
            48_000.0,
            &mut ChaCha8Rng::seed_from_u64(1),
        );
        let b = RoomIr::synthesize(
            RoomKind::Normal,
            48_000.0,
            &mut ChaCha8Rng::seed_from_u64(1),
        );
        assert_eq!(a.taps, b.taps);
    }

    #[test]
    fn larger_rooms_have_longer_delay_spread() {
        let small =
            RoomIr::synthesize(RoomKind::Small, 48_000.0, &mut ChaCha8Rng::seed_from_u64(5));
        let hall = RoomIr::synthesize(RoomKind::Hall, 48_000.0, &mut ChaCha8Rng::seed_from_u64(5));
        assert!(
            hall.delay_spread() > small.delay_spread(),
            "hall {} should exceed small {}",
            hall.delay_spread(),
            small.delay_spread()
        );
    }

    #[test]
    fn close_range_is_the_missing_middle() {
        // CloseRange is the realistic "outdoors / indoors within ~10 ft" target:
        // strictly between the almost-anechoic Small and the reverberant Normal.
        // This locks the intent and guards the constants from drifting out of
        // that bracket.
        let small =
            RoomIr::synthesize(RoomKind::Small, 48_000.0, &mut ChaCha8Rng::seed_from_u64(7));
        let close = RoomIr::synthesize(
            RoomKind::CloseRange,
            48_000.0,
            &mut ChaCha8Rng::seed_from_u64(7),
        );
        let normal = RoomIr::synthesize(
            RoomKind::Normal,
            48_000.0,
            &mut ChaCha8Rng::seed_from_u64(7),
        );
        assert!(
            close.delay_spread() > small.delay_spread(),
            "close-range {} should exceed small {}",
            close.delay_spread(),
            small.delay_spread()
        );
        assert!(
            close.delay_spread() < normal.delay_spread(),
            "close-range {} should be under normal {}",
            close.delay_spread(),
            normal.delay_spread()
        );
    }

    #[test]
    fn direct_path_is_unit_gain() {
        let ir = RoomIr::synthesize(
            RoomKind::Normal,
            48_000.0,
            &mut ChaCha8Rng::seed_from_u64(9),
        );
        assert_eq!(ir.taps[0], 1.0);
    }
}
