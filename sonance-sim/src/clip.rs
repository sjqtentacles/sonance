//! Hard clipping — models amplifier / ADC saturation.

/// Clamp every sample to `[-threshold, threshold]`. `threshold` should be > 0.
pub fn hard_clip(x: &mut [f32], threshold: f32) {
    let th = threshold.abs();
    for v in x.iter_mut() {
        *v = v.clamp(-th, th);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clips_peaks_only() {
        let mut x = vec![-2.0, -0.5, 0.0, 0.5, 2.0];
        hard_clip(&mut x, 1.0);
        assert_eq!(x, vec![-1.0, -0.5, 0.0, 0.5, 1.0]);
    }

    #[test]
    fn no_change_below_threshold() {
        let orig = vec![-0.9, 0.1, 0.7];
        let mut x = orig.clone();
        hard_clip(&mut x, 1.0);
        assert_eq!(x, orig);
    }
}
