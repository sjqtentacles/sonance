//! Speaker harmonic distortion — a mild memoryless polynomial nonlinearity.
//!
//! Real speakers add (mostly low-order) harmonics. We model this with a
//! controlled cubic term: `y = x + amount*(a2*x^2 + a3*x^3)`, normalized so
//! `amount` in [0,1] is a sane sweep knob. This generates 2nd/3rd harmonics
//! and intermodulation just like a real driver, which is what stresses a
//! QAM demapper.

/// Apply harmonic distortion in place. `amount` in [0,1]; 0 is a no-op.
pub fn harmonic_distortion(x: &mut [f32], amount: f32) {
    if amount <= 0.0 {
        return;
    }
    let a = amount.clamp(0.0, 1.0);
    // Coefficients chosen so the distortion stays bounded and audible-realistic.
    let a2 = 0.15;
    let a3 = 0.25;
    for v in x.iter_mut() {
        let s = *v;
        let d = a2 * s * s + a3 * s * s * s;
        *v = s + a * d;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f32::consts::PI;

    #[test]
    fn zero_amount_is_identity() {
        let orig = vec![-0.5, 0.0, 0.3, 0.9];
        let mut x = orig.clone();
        harmonic_distortion(&mut x, 0.0);
        assert_eq!(x, orig);
    }

    /// A pure tone through the nonlinearity must gain energy at harmonic
    /// frequencies (2f, 3f). We check that total non-fundamental energy rises
    /// with `amount` via a crude DFT at the harmonic bins.
    #[test]
    fn generates_harmonics() {
        let fs = 48_000.0f32;
        let f = 1000.0f32;
        let n = 4800;
        let clean: Vec<f32> = (0..n)
            .map(|i| (2.0 * PI * f * i as f32 / fs).sin())
            .collect();

        let goertzel = |sig: &[f32], freq: f32| -> f32 {
            let w = 2.0 * PI * freq / fs;
            let (mut s1, mut s2) = (0.0f32, 0.0f32);
            let coeff = 2.0 * w.cos();
            for &x in sig {
                let s0 = x + coeff * s1 - s2;
                s2 = s1;
                s1 = s0;
            }
            (s1 * s1 + s2 * s2 - coeff * s1 * s2).abs()
        };

        let h2_clean = goertzel(&clean, 2.0 * f);
        let mut distorted = clean.clone();
        harmonic_distortion(&mut distorted, 0.8);
        let h2_dist = goertzel(&distorted, 2.0 * f);

        assert!(
            h2_dist > h2_clean * 10.0,
            "expected strong 2nd harmonic: clean {h2_clean:.4} dist {h2_dist:.4}"
        );
    }
}
