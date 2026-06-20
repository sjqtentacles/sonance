//! OFDM modulation and demodulation.
//!
//! OFDM packs many narrowband QAM subcarriers into one wideband symbol via an
//! IFFT, then prepends a cyclic prefix (CP) so that — up to the CP length —
//! multipath becomes a simple per-subcarrier complex multiply that the
//! equalizer can invert. This is the technique that lifts acoustic data rates
//! far above ggwave's single-tone FSK.
//!
//! Layout of one OFDM symbol (real passband signal):
//!   - An FFT of size `nfft`. We use a *real* baseband-to-passband scheme:
//!     data is placed on subcarriers in `[k_lo, k_hi]` (a contiguous band that
//!     lands inside the audible/usable acoustic range after up-conversion), and
//!     Hermitian symmetry is enforced so the IFFT output is real (no I/Q mixer
//!     needed — speakers play one real channel).
//!   - Pilot subcarriers at a fixed spacing carry known symbols for channel
//!     estimation (M2) and CFO/SFO tracking.
//!   - A cyclic prefix of `cp` samples is prepended.
//!
//! M1 keeps the demodulator simple (assumes coarse timing is provided by the
//! sync stage and applies a one-tap-per-pilot-interpolated equalizer only when
//! a channel estimate is supplied). The heavy equalization/tracking is M2.

#[cfg(not(feature = "std"))]
use alloc::{vec, vec::Vec};

use num_complex::Complex32;

use crate::fft::Fft;
use crate::math::{atan2f, cosf, log10f, roundf, sinf};
use crate::qam::{Qam, QamMapper};
use crate::Sample;

/// Static description of an OFDM symbol's subcarrier geometry.
#[derive(Clone, Debug)]
pub struct OfdmPlan {
    /// FFT size (power of two).
    pub nfft: usize,
    /// Cyclic prefix length in samples.
    pub cp: usize,
    /// Lowest data/pilot subcarrier bin (inclusive).
    pub k_lo: usize,
    /// Highest data/pilot subcarrier bin (inclusive).
    pub k_hi: usize,
    /// Pilot every `pilot_spacing` subcarriers (the rest carry data).
    pub pilot_spacing: usize,
}

impl OfdmPlan {
    /// A sensible Balanced-profile geometry for `nfft`. The active band
    /// `[k_lo, k_hi]` is chosen to sit in the robust acoustic range when the
    /// sample rate is 48 kHz (≈1–9 kHz: bins 21..192 for nfft=1024).
    pub fn balanced(nfft: usize, cp: usize, sample_rate: f32, lo_hz: f32, hi_hz: f32) -> Self {
        let bin = |hz: f32| roundf((hz / sample_rate) * nfft as f32) as usize;
        let k_lo = bin(lo_hz).max(1);
        let k_hi = bin(hi_hz).min(nfft / 2 - 1);
        Self {
            nfft,
            cp,
            k_lo,
            k_hi,
            pilot_spacing: 4,
        }
    }

    /// Indices of all active subcarriers (data + pilots) in ascending order.
    pub fn active_bins(&self) -> impl Iterator<Item = usize> + '_ {
        self.k_lo..=self.k_hi
    }

    /// Total number of active subcarriers.
    pub fn n_active(&self) -> usize {
        self.k_hi - self.k_lo + 1
    }

    /// Whether bin `k` is a pilot. Pilots are placed at every `pilot_spacing`-th
    /// active subcarrier, anchored at `k_lo`.
    pub fn is_pilot(&self, k: usize) -> bool {
        (k - self.k_lo) % self.pilot_spacing == 0
    }

    /// Number of data-carrying subcarriers per symbol.
    pub fn n_data(&self) -> usize {
        self.active_bins().filter(|&k| !self.is_pilot(k)).count()
    }

    /// Samples per OFDM symbol including the cyclic prefix.
    pub fn symbol_len(&self) -> usize {
        self.nfft + self.cp
    }

    /// Carve this plan's active band `[k_lo, k_hi]` into `n` disjoint sub-bands
    /// for FDMA: several senders transmit *simultaneously* in non-overlapping
    /// frequency ranges that share this plan's `nfft`/`cp` (so their symbols are
    /// the same length and can be summed sample-for-sample on the air).
    ///
    /// A `guard` of bins is left empty between adjacent sub-bands so a little
    /// spectral leakage / channel selectivity at the edges does not bleed one
    /// sender's data into the next. Each returned plan keeps this plan's
    /// `pilot_spacing`. Returns fewer than `n` only if the band is too narrow to
    /// fit `n` sub-bands of at least one pilot+data pair each.
    pub fn sub_bands(&self, n: usize, guard: usize) -> Vec<OfdmPlan> {
        if n == 0 {
            return Vec::new();
        }
        let total = self.n_active();
        // Reserve guards between the n sub-bands (n-1 gaps).
        let guard_total = guard.saturating_mul(n.saturating_sub(1));
        if total <= guard_total {
            return Vec::new();
        }
        let usable = total - guard_total;
        let per = usable / n;
        // Need at least pilot_spacing+1 bins so a sub-band carries >=1 data bin.
        if per < self.pilot_spacing + 1 {
            return Vec::new();
        }
        let mut bands = Vec::with_capacity(n);
        let mut lo = self.k_lo;
        for _ in 0..n {
            let hi = lo + per - 1;
            bands.push(OfdmPlan {
                nfft: self.nfft,
                cp: self.cp,
                k_lo: lo,
                k_hi: hi,
                pilot_spacing: self.pilot_spacing,
            });
            lo = hi + 1 + guard;
        }
        bands
    }
}

/// Deterministic pilot value for bin `k` — a known BPSK-ish reference derived
/// from a fixed PRBS so the receiver can regenerate it. Unit magnitude.
pub fn pilot_symbol(k: usize) -> Complex32 {
    // Simple reproducible pseudo-random sign from a hash of k.
    let h = (k as u32).wrapping_mul(2654435761) ^ 0x9E3779B9;
    let sign = if (h >> 16) & 1 == 0 { 1.0 } else { -1.0 };
    Complex32::new(sign, 0.0)
}

/// Linearly interpolate `h` between the indices in `pilot_idx` (which already
/// hold their estimated values), holding the first/last pilot value flat out to
/// the edges. Shared by the raw and smoothed channel estimators so the two
/// cannot drift apart. `pilot_idx` must be non-empty and sorted ascending.
fn interp_and_hold(h: &mut [Complex32], pilot_idx: &[usize]) {
    for w in pilot_idx.windows(2) {
        let (a, b) = (w[0], w[1]);
        let ha = h[a];
        let hb = h[b];
        let span = (b - a) as f32;
        for (offset, slot) in h[(a + 1)..b].iter_mut().enumerate() {
            let t = (offset + 1) as f32 / span;
            *slot = ha * (1.0 - t) + hb * t;
        }
    }
    let first = pilot_idx[0];
    let hf = h[first];
    for slot in h[..first].iter_mut() {
        *slot = hf;
    }
    let last = *pilot_idx.last().unwrap();
    let hl = h[last];
    for slot in h[(last + 1)..].iter_mut() {
        *slot = hl;
    }
}

/// One-tap zero-forcing equalize of a received bin `y` given channel gain `g`:
/// `y · conj(g) / max(|g|², ε)`. The floor keeps a deeply-faded bin from
/// blowing up. Returns `(equalized_symbol, |g|²_floored)` so callers that also
/// need the noise-amplification factor (`1/|g|²`) avoid recomputing it.
#[inline]
fn zero_force(y: Complex32, g: Complex32) -> (Complex32, f32) {
    let p = g.norm_sqr().max(1e-12);
    (y * g.conj() / p, p)
}

/// OFDM modulator: maps data bits onto subcarriers and produces real PCM.
pub struct OfdmMod {
    plan: OfdmPlan,
    fft: Fft,
    mapper: QamMapper,
}

impl OfdmMod {
    pub fn new(plan: OfdmPlan, qam: Qam) -> Self {
        let fft = Fft::new(plan.nfft);
        Self {
            mapper: QamMapper::new(qam),
            fft,
            plan,
        }
    }

    pub fn plan(&self) -> &OfdmPlan {
        &self.plan
    }

    /// Bits carried by one OFDM symbol.
    pub fn bits_per_symbol(&self) -> usize {
        self.plan.n_data() * self.mapper.order().bits_per_symbol()
    }

    /// Modulate exactly one symbol's worth of bits into `nfft + cp` real
    /// samples. `bits.len()` must equal `bits_per_symbol()`.
    pub fn modulate_symbol(&self, bits: &[u8], out: &mut Vec<Sample>) {
        debug_assert_eq!(bits.len(), self.bits_per_symbol());
        let data_syms = self.mapper.map(bits);

        let mut spectrum = vec![Complex32::new(0.0, 0.0); self.plan.nfft];
        let mut di = 0usize;
        for k in self.plan.active_bins() {
            let val = if self.plan.is_pilot(k) {
                pilot_symbol(k)
            } else {
                let s = data_syms[di];
                di += 1;
                s
            };
            spectrum[k] = val;
            // Hermitian symmetry => real time-domain output.
            spectrum[self.plan.nfft - k] = val.conj();
        }

        self.fft.inverse(&mut spectrum);

        // Emit cyclic prefix (last `cp` samples) then the symbol body. No extra
        // amplitude scaling here: `inverse(forward(x)) == x`, so a channel-free
        // round-trip returns the exact constellation points. The `Encoder`
        // owns output leveling (it knows the whole frame's peak).
        out.reserve(self.plan.symbol_len());
        for i in 0..self.plan.cp {
            out.push(spectrum[self.plan.nfft - self.plan.cp + i].re);
        }
        for s in spectrum.iter() {
            out.push(s.re);
        }
    }
}

/// Per-symbol residual-offset estimate recovered from pilot subcarriers.
///
/// After coarse sync there is always a residual carrier frequency offset (CFO)
/// and a slowly-drifting sampling frequency offset (SFO) because the two
/// devices' clocks are never identical. Within one OFDM symbol these show up,
/// to first order, as:
///   - a **common phase error** (CPE): every subcarrier rotated by the same
///     angle (dominated by residual CFO), and
///   - a **phase slope** across subcarriers: a linear-in-frequency phase ramp
///     (dominated by residual sample-timing offset / SFO).
///
/// Estimating both from the known pilots and removing them keeps long frames
/// from slowly rotating into the wrong constellation quadrant — the failure
/// mode that caps ggwave at tiny messages.
#[derive(Clone, Copy, Debug, Default)]
pub struct PilotOffsets {
    /// Common phase rotation (radians) shared by all subcarriers.
    pub common_phase: f32,
    /// Phase slope (radians per subcarrier bin) from residual timing offset.
    pub phase_slope: f32,
}


pub struct OfdmDemod {
    plan: OfdmPlan,
    fft: Fft,
    mapper: QamMapper,
    /// Reference channel estimate captured from the first symbol of the current
    /// packet, used by the per-symbol tracker ([`Self::demodulate_symbol_soft_tracked`])
    /// to isolate accumulated residual CFO/SFO drift. `None` until the first
    /// tracked symbol of a packet; cleared by [`Self::reset_tracking`].
    h_ref: Option<Vec<Complex32>>,
    /// Running cumulative residual offset (common phase + phase slope) since
    /// `h_ref` was captured. Tracking the *incremental* offset each symbol and
    /// accumulating keeps every pilot phase measurement inside its ±π
    /// unambiguous range, so the total drift can grow past π over a long frame
    /// without aliasing.
    cum_offset: PilotOffsets,
    /// Cached active-bin indices (`active_bins()` collected once), and the
    /// positions within that list that are pilots. These are fixed for the
    /// life of the demod, so precomputing them removes a per-symbol allocation
    /// + scan from the hot `estimate_channel` path.
    bins: Vec<usize>,
    pilot_pos: Vec<usize>,
}

impl OfdmDemod {
    pub fn new(plan: OfdmPlan, qam: Qam) -> Self {
        let fft = Fft::new(plan.nfft);
        let bins: Vec<usize> = plan.active_bins().collect();
        let pilot_pos: Vec<usize> = bins
            .iter()
            .enumerate()
            .filter(|(_, &k)| plan.is_pilot(k))
            .map(|(i, _)| i)
            .collect();
        Self {
            mapper: QamMapper::new(qam),
            fft,
            plan,
            h_ref: None,
            cum_offset: PilotOffsets::default(),
            bins,
            pilot_pos,
        }
    }

    pub fn plan(&self) -> &OfdmPlan {
        &self.plan
    }

    /// Clear the per-packet tracking reference so the next tracked symbol is
    /// treated as symbol 0 (supplies a fresh `h_ref`, no self-derotation). Call
    /// this at the start of each frame's symbol loop.
    pub fn reset_tracking(&mut self) {
        self.h_ref = None;
        self.cum_offset = PilotOffsets::default();
    }

    /// QAM order this demodulator was built for.
    pub fn qam(&self) -> Qam {
        self.mapper.order()
    }

    /// Bits carried by one OFDM data symbol (= `n_data * qam_bits`).
    pub fn bits_per_symbol(&self) -> usize {
        self.plan.n_data() * self.mapper.order().bits_per_symbol()
    }

    /// Estimate the per-subcarrier channel (complex gain) from pilots, then
    /// linearly interpolate across data subcarriers. Returns a gain per active
    /// bin index (aligned to `active_bins()` order). Used by `demodulate_symbol`.
    ///
    /// Note on smoothing: a frequency-domain moving average over the pilot LS
    /// estimates *does* lower the channel-MSE under flat AWGN (it averages down
    /// per-pilot noise — see `smoothed_channel_estimate_beats_raw_ls_mse`). But
    /// the goodput sweeps showed it badly hurts the **frequency-selective room**
    /// channel — even a light center-weighted kernel blurred reverb fades enough
    /// to put a hard error floor on 64-QAM (PER 0.25 vs 0.04 unsmoothed). Since
    /// the robust real-room path is the priority, we keep the raw per-pilot LS
    /// estimate here and instead denoise across *symbols* implicitly via the
    /// per-symbol re-estimation. The static bin/pilot index tables are still
    /// precomputed in [`Self::new`] (removing a per-symbol alloc + scan).
    fn estimate_channel(&self, spectrum: &[Complex32]) -> Vec<Complex32> {
        let bins = &self.bins;
        let mut h = vec![Complex32::new(1.0, 0.0); bins.len()];

        let pilot_idx = &self.pilot_pos;
        if pilot_idx.is_empty() {
            return h;
        }

        // Per-pilot LS estimate H_k = Y_k / pilot_k.
        for &i in pilot_idx {
            let k = bins[i];
            h[i] = spectrum[k] / pilot_symbol(k);
        }

        interp_and_hold(&mut h, pilot_idx);
        h
    }

    /// Smoothed channel estimate: like [`Self::estimate_channel`] but applies a
    /// center-weighted 3-tap average to the pilot LS estimates before
    /// interpolation. Lower channel-MSE than raw LS under flat AWGN. Exposed for
    /// the MSE unit test and any flat-channel use; the equalize path uses the
    /// unsmoothed estimate because smoothing regresses frequency-selective rooms.
    #[cfg(test)]
    fn estimate_channel_smoothed(&self, spectrum: &[Complex32]) -> Vec<Complex32> {
        let bins = &self.bins;
        let mut h = vec![Complex32::new(1.0, 0.0); bins.len()];
        let pilot_idx = &self.pilot_pos;
        if pilot_idx.is_empty() {
            return h;
        }
        let mut praw: Vec<Complex32> = Vec::with_capacity(pilot_idx.len());
        for &i in pilot_idx {
            let k = bins[i];
            praw.push(spectrum[k] / pilot_symbol(k));
        }
        let np = praw.len();
        for (j, &i) in pilot_idx.iter().enumerate() {
            let c = praw[j];
            let l = if j > 0 { praw[j - 1] } else { c };
            let r = if j + 1 < np { praw[j + 1] } else { c };
            h[i] = c * 0.5 + (l + r) * 0.25;
        }
        interp_and_hold(&mut h, pilot_idx);
        h
    }

    /// Demodulate one time-aligned symbol (length `nfft + cp`) back to bits.
    /// When `equalize` is true, a pilot-based one-tap equalizer is applied
    /// (needed once the channel is non-trivial). `bits_per_symbol` bits out.
    pub fn demodulate_symbol(&self, symbol: &[Sample], equalize: bool) -> Vec<u8> {
        debug_assert_eq!(symbol.len(), self.plan.symbol_len());
        let spectrum = self.symbol_spectrum(symbol);

        let h = if equalize {
            self.estimate_channel(&spectrum)
        } else {
            Vec::new()
        };

        let mut data_syms: Vec<Complex32> = Vec::with_capacity(self.plan.n_data());
        for (i, k) in self.plan.active_bins().enumerate() {
            if self.plan.is_pilot(k) {
                continue;
            }
            let mut s = spectrum[k];
            if equalize {
                s = zero_force(s, h[i]).0;
            }
            data_syms.push(s);
        }
        self.mapper.demap(&data_syms)
    }

    /// Demodulate one time-aligned symbol to soft LLRs (LSB-first), applying
    /// the pilot-based equalizer and estimating noise variance from the pilot
    /// residuals. This is the soft input the LDPC `decode_ms` consumes.
    /// Returns `n_data * bits_per_qam` LLRs (positive => bit 0).
    ///
    /// Stateless: estimates the channel from *this* symbol's pilots and applies
    /// no cross-symbol tracking. This is the **production packet decode path** —
    /// per-symbol stateless re-estimation beat the experimental tracker
    /// ([`Self::demodulate_symbol_soft_tracked`]) at the operating points we
    /// measured.
    pub fn demodulate_symbol_soft(&self, symbol: &[Sample]) -> Vec<f32> {
        debug_assert_eq!(symbol.len(), self.plan.symbol_len());
        let spectrum = self.symbol_spectrum(symbol);
        let h = self.estimate_channel(&spectrum);
        self.soft_llrs(&spectrum, &h)
    }

    /// **Experimental / diagnostic.** Like [`Self::demodulate_symbol_soft`] but
    /// tracks residual CFO/SFO across the packet. The first symbol after
    /// [`Self::reset_tracking`] captures a reference channel `h_ref` and is
    /// *not* derotated against itself. Every subsequent symbol has its
    /// accumulated common-phase + phase-slope drift (relative to `h_ref`)
    /// estimated from the pilots and removed *before* equalization, so a small
    /// residual carrier offset no longer rotates the back half of a long frame
    /// into the wrong quadrant.
    ///
    /// Not used on the production decode path (see
    /// [`Self::demodulate_symbol_soft`]); retained for the A/B diagnostics in
    /// `sonance/tests/r1_tracking.rs` and the dsp unit tests.
    pub fn demodulate_symbol_soft_tracked(&mut self, symbol: &[Sample]) -> Vec<f32> {
        debug_assert_eq!(symbol.len(), self.plan.symbol_len());
        let mut spectrum = self.symbol_spectrum(symbol);

        match &self.h_ref {
            None => {
                // Symbol 0: establish the reference channel; no derotation.
                let h = self.estimate_channel(&spectrum);
                let llrs = self.soft_llrs(&spectrum, &h);
                self.h_ref = Some(h);
                llrs
            }
            Some(h_ref) => {
                // First remove the drift accumulated through the *previous*
                // symbol; what remains is the small per-symbol increment, which
                // stays inside the pilot tracker's ±π unambiguous range. Add it
                // to the running total and derotate by the full amount, then
                // equalize with the (now-aligned) reference channel.
                let predicted = self.cum_offset;
                derotate_spectrum(&mut spectrum, predicted);
                let delta = self.estimate_offsets(&spectrum, h_ref);
                derotate_spectrum(&mut spectrum, delta);
                self.cum_offset = PilotOffsets {
                    common_phase: predicted.common_phase + delta.common_phase,
                    phase_slope: predicted.phase_slope + delta.phase_slope,
                };
                self.soft_llrs(&spectrum, h_ref)
            }
        }
    }

    /// FFT one time-aligned symbol (CP stripped) into its bin spectrum.
    fn symbol_spectrum(&self, symbol: &[Sample]) -> Vec<Complex32> {
        let mut spectrum: Vec<Complex32> = symbol[self.plan.cp..]
            .iter()
            .map(|&s| Complex32::new(s, 0.0))
            .collect();
        self.fft.forward(&mut spectrum);
        spectrum
    }

    /// Equalize `spectrum` with channel estimate `h` and emit soft LLRs, with
    /// the noise variance taken from the post-equalization pilot residuals.
    ///
    /// Per-subcarrier weighting: after zero-forcing, the noise on bin `k` is
    /// amplified by `1/|H_k|²`, so a faded bin carries far noisier soft bits
    /// than a strong one. We estimate the *pre-equalization* base noise from the
    /// pilots, then feed `base/|H_k|²` per data bin into the demapper so the
    /// LDPC decoder discounts faded subcarriers. (Min-sum is scale-invariant, so
    /// only the relative weighting matters.)
    fn soft_llrs(&self, spectrum: &[Complex32], h: &[Complex32]) -> Vec<f32> {
        // Estimate noise variance from pilot residuals: after equalizing the
        // pilot, the deviation from the known pilot value is noise. Multiplying
        // the post-equalization residual by |H_pilot|² removes the per-pilot ZF
        // amplification, recovering the channel's pre-equalization base noise.
        let mut noise_acc = 0.0f32;
        let mut npil = 0usize;
        for (i, k) in self.plan.active_bins().enumerate() {
            if !self.plan.is_pilot(k) {
                continue;
            }
            let (eq, p) = zero_force(spectrum[k], h[i]);
            let resid = eq - pilot_symbol(k);
            noise_acc += resid.norm_sqr() * p;
            npil += 1;
        }
        let base_noise = if npil > 0 {
            (noise_acc / npil as f32).max(1e-9)
        } else {
            0.01
        };

        let mut data_syms: Vec<Complex32> = Vec::with_capacity(self.plan.n_data());
        let mut noise_per_bin: Vec<f32> = Vec::with_capacity(self.plan.n_data());
        for (i, k) in self.plan.active_bins().enumerate() {
            if self.plan.is_pilot(k) {
                continue;
            }
            let (eq, p) = zero_force(spectrum[k], h[i]);
            data_syms.push(eq);
            // Post-equalization noise on this bin: base noise amplified by ZF.
            noise_per_bin.push((base_noise / p).max(1e-9));
        }
        self.mapper.demap_soft_perbin(&data_syms, &noise_per_bin)
    }

    /// Probe the channel SNR (in dB) from one received training/data symbol.
    ///
    /// Estimates per-pilot channel gain, derives the noise variance from pilot
    /// residuals (deviation of the equalized pilot from its known value), and
    /// reports `10*log10(mean|H|^2 / noise_var)`. This is the effective
    /// post-equalization SNR the rate ladder ([`crate`]-side `select_rung`)
    /// uses to choose an operating point. Returns `None` if there are no pilots
    /// to measure against.
    ///
    /// The constellation is unit-average-energy, so `mean|H|^2 / noise_var` is a
    /// direct Es/N0 proxy comparable across QAM orders.
    pub fn probe_snr_db(&self, symbol: &[Sample]) -> Option<f32> {
        debug_assert_eq!(symbol.len(), self.plan.symbol_len());
        let spectrum = self.symbol_spectrum(symbol);

        // Raw per-pilot channel estimates H_k = Y_k / pilot_k. The *true* channel
        // is smooth across neighbouring pilots, so the high-frequency component
        // of the H_k sequence is noise. We therefore estimate noise from the
        // first difference of consecutive pilot estimates (which cancels the
        // smooth channel and leaves noise*sqrt(2)), and signal from mean |H|^2.
        // Measuring pilot residuals against their *own* LS estimate would always
        // read zero, so this difference-based estimator is what gives a usable
        // SNR.
        let mut hs: Vec<Complex32> = Vec::new();
        for k in self.plan.active_bins() {
            if self.plan.is_pilot(k) {
                hs.push(spectrum[k] / pilot_symbol(k));
            }
        }
        if hs.len() < 2 {
            return None;
        }
        let sig_acc: f32 = hs.iter().map(|h| h.norm_sqr()).sum();
        let sig = (sig_acc / hs.len() as f32).max(1e-12);

        let mut diff_acc = 0.0f32;
        for w in hs.windows(2) {
            diff_acc += (w[1] - w[0]).norm_sqr();
        }
        // Var(noise) ~= mean|H_{k+1}-H_k|^2 / 2 (independent noise on each pilot).
        let noise = (diff_acc / (2.0 * (hs.len() - 1) as f32)).max(1e-12);
        Some(10.0 * log10f(sig / noise))
    }

    /// Estimate residual common-phase + phase-slope offsets from this symbol's
    /// pilots, *given a reference channel estimate* `h_ref` (taken from an
    /// earlier symbol, e.g. the first data symbol or training). This isolates
    /// the drift that accumulated since `h_ref` was measured — the CFO/SFO
    /// tracking signal. Returns offsets you can pass to [`derotate_spectrum`].
    pub fn estimate_offsets(&self, spectrum: &[Complex32], h_ref: &[Complex32]) -> PilotOffsets {
        // Residual phase at each pilot: arg( received / (H_ref * known) ).
        let mut ks: Vec<f32> = Vec::new();
        let mut phases: Vec<f32> = Vec::new();
        for (i, k) in self.plan.active_bins().enumerate() {
            if !self.plan.is_pilot(k) {
                continue;
            }
            let known = pilot_symbol(k);
            let expected = h_ref[i] * known;
            if expected.norm_sqr() < 1e-12 {
                continue;
            }
            let resid = spectrum[k] * expected.conj();
            ks.push(k as f32);
            phases.push(atan2f(resid.im, resid.re));
        }
        if ks.len() < 2 {
            let cp = phases.first().copied().unwrap_or(0.0);
            return PilotOffsets {
                common_phase: cp,
                phase_slope: 0.0,
            };
        }
        // Unwrap phases so the linear fit isn't broken by 2π wraps.
        for w in 1..phases.len() {
            let mut d = phases[w] - phases[w - 1];
            while d > core::f32::consts::PI {
                d -= 2.0 * core::f32::consts::PI;
            }
            while d < -core::f32::consts::PI {
                d += 2.0 * core::f32::consts::PI;
            }
            phases[w] = phases[w - 1] + d;
        }
        // Least-squares line phase ≈ common + slope·k.
        let n = ks.len() as f32;
        let sx: f32 = ks.iter().sum();
        let sy: f32 = phases.iter().sum();
        let sxx: f32 = ks.iter().map(|x| x * x).sum();
        let sxy: f32 = ks.iter().zip(&phases).map(|(x, y)| x * y).sum();
        let denom = n * sxx - sx * sx;
        let (slope, intercept) = if denom.abs() < 1e-9 {
            (0.0, sy / n)
        } else {
            let slope = (n * sxy - sx * sy) / denom;
            let intercept = (sy - slope * sx) / n;
            (slope, intercept)
        };
        PilotOffsets {
            common_phase: intercept,
            phase_slope: slope,
        }
    }
}

/// Remove a [`PilotOffsets`] estimate from a symbol spectrum in place: rotate
/// each bin `k` by `-(common_phase + phase_slope·k)`. Applied before
/// equalization to undo residual CFO/SFO drift.
pub fn derotate_spectrum(spectrum: &mut [Complex32], off: PilotOffsets) {
    for (k, s) in spectrum.iter_mut().enumerate() {
        let ang = -(off.common_phase + off.phase_slope * k as f32);
        *s *= Complex32::new(cosf(ang), sinf(ang));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use sonance_testutil::{random_bits, Lcg};

    fn plan() -> OfdmPlan {
        OfdmPlan::balanced(1024, 256, 48_000.0, 1000.0, 9000.0)
    }

    #[test]
    fn plan_geometry_sane() {
        let p = plan();
        assert!(p.k_lo >= 1);
        assert!(p.k_hi < p.nfft / 2);
        assert!(p.n_data() > 0);
        assert!(p.n_data() < p.n_active()); // some pilots exist
        assert_eq!(p.symbol_len(), 1024 + 256);
    }

    #[test]
    fn sub_bands_are_disjoint_and_guarded() {
        let p = plan();
        let guard = 3;
        let bands = p.sub_bands(3, guard);
        assert_eq!(bands.len(), 3);
        for b in &bands {
            assert_eq!(b.nfft, p.nfft);
            assert_eq!(b.cp, p.cp);
            assert!(b.k_lo >= p.k_lo && b.k_hi <= p.k_hi);
            assert!(b.n_data() > 0, "sub-band carries no data");
        }
        // Disjoint with at least `guard` empty bins between consecutive bands.
        for w in bands.windows(2) {
            assert!(
                w[1].k_lo > w[0].k_hi + guard,
                "sub-bands {}..{} and {}..{} not guarded",
                w[0].k_lo,
                w[0].k_hi,
                w[1].k_lo,
                w[1].k_hi
            );
        }
    }

    #[test]
    fn sub_bands_refuses_when_band_too_narrow() {
        // A tiny band cannot host many sub-bands with a data bin each.
        let narrow = OfdmPlan::balanced(1024, 256, 48_000.0, 1000.0, 1200.0);
        assert!(narrow.sub_bands(8, 4).is_empty());
    }

    #[test]
    fn two_fdma_senders_overlap_without_cross_band_bleed() {
        // Two senders modulate in disjoint sub-bands, their symbols are summed
        // on the air (same nfft/cp), and each demodulator recovers ITS bits
        // exactly while ignoring the other band — no FDMA cross-talk.
        let p = plan();
        let bands = p.sub_bands(2, 4);
        assert_eq!(bands.len(), 2);

        let m0 = OfdmMod::new(bands[0].clone(), Qam::Qpsk);
        let m1 = OfdmMod::new(bands[1].clone(), Qam::Qpsk);
        let d0 = OfdmDemod::new(bands[0].clone(), Qam::Qpsk);
        let d1 = OfdmDemod::new(bands[1].clone(), Qam::Qpsk);

        let bits0 = random_bits(m0.bits_per_symbol(), 7);
        let bits1 = random_bits(m1.bits_per_symbol(), 9);

        let mut s0 = Vec::new();
        let mut s1 = Vec::new();
        m0.modulate_symbol(&bits0, &mut s0);
        m1.modulate_symbol(&bits1, &mut s1);
        assert_eq!(s0.len(), s1.len(), "sub-bands must share symbol length");

        // Sum on the air.
        let mixed: Vec<Sample> = s0.iter().zip(&s1).map(|(a, b)| a + b).collect();

        let back0 = d0.demodulate_symbol(&mixed, true);
        let back1 = d1.demodulate_symbol(&mixed, true);
        assert_eq!(back0, bits0, "sender 0 corrupted by sender 1's band");
        assert_eq!(back1, bits1, "sender 1 corrupted by sender 0's band");
    }

    #[test]
    fn modulated_symbol_is_real_and_right_length() {
        let m = OfdmMod::new(plan(), Qam::Qpsk);
        let bits = random_bits(m.bits_per_symbol(), 1);
        let mut out = Vec::new();
        m.modulate_symbol(&bits, &mut out);
        assert_eq!(out.len(), m.plan().symbol_len());
        assert!(out.iter().all(|s| s.is_finite()));
    }

    #[test]
    fn ofdm_round_trip_no_channel_all_qam() {
        // Without a channel, demod (no equalize) must recover bits exactly.
        for qam in [Qam::Bpsk, Qam::Qpsk, Qam::Qam16, Qam::Qam64] {
            let m = OfdmMod::new(plan(), qam);
            let d = OfdmDemod::new(plan(), qam);
            let bits = random_bits(m.bits_per_symbol(), 42 + qam.bits_per_symbol() as u64);
            let mut sym = Vec::new();
            m.modulate_symbol(&bits, &mut sym);
            let back = d.demodulate_symbol(&sym, false);
            assert_eq!(bits, back, "OFDM round-trip failed for {qam:?}");
        }
    }

    #[test]
    fn cyclic_prefix_is_a_copy_of_tail() {
        let m = OfdmMod::new(plan(), Qam::Bpsk);
        let bits = random_bits(m.bits_per_symbol(), 7);
        let mut sym = Vec::new();
        m.modulate_symbol(&bits, &mut sym);
        let cp = m.plan().cp;
        let nfft = m.plan().nfft;
        // The CP must equal the last `cp` samples of the body.
        for i in 0..cp {
            let a = sym[i];
            let b = sym[cp + nfft - cp + i];
            assert!((a - b).abs() < 1e-5, "CP mismatch at {i}: {a} vs {b}");
        }
    }

    #[test]
    fn equalizer_recovers_through_flat_phase_shift() {
        // Apply a uniform complex gain (a pure phase + scale) to every bin and
        // confirm the pilot-based equalizer undoes it.
        let qam = Qam::Qam16;
        let m = OfdmMod::new(plan(), qam);
        let d = OfdmDemod::new(plan(), qam);
        let bits = random_bits(m.bits_per_symbol(), 99);
        let mut sym = Vec::new();
        m.modulate_symbol(&bits, &mut sym);

        // Scale whole signal by 0.5 and rotate by applying a fixed delay-free
        // gain in time domain == same complex scale per bin.
        let gain = 0.5f32;
        for s in sym.iter_mut() {
            *s *= gain;
        }
        let back = d.demodulate_symbol(&sym, true);
        assert_eq!(bits, back, "equalizer failed to recover scaled symbol");
    }

    #[test]
    fn soft_demod_slices_to_correct_bits_clean() {
        // The soft LLRs from a clean OFDM symbol must slice back to the bits.
        let qam = Qam::Qpsk;
        let m = OfdmMod::new(plan(), qam);
        let d = OfdmDemod::new(plan(), qam);
        let bits = random_bits(m.bits_per_symbol(), 0xBEEF);
        let mut sym = Vec::new();
        m.modulate_symbol(&bits, &mut sym);
        let llrs = d.demodulate_symbol_soft(&sym);
        assert_eq!(llrs.len(), m.bits_per_symbol());
        let sliced: Vec<u8> = llrs.iter().map(|&l| u8::from(l < 0.0)).collect();
        assert_eq!(bits, sliced, "soft OFDM demod mis-sliced");
    }

    #[test]
    fn faded_subcarrier_llrs_are_weighted_lower() {
        // Frequency-selective channel: notch the lower half of the active band
        // (deep fade) and leave the upper half strong. With per-subcarrier LLR
        // weighting the faded-bin bits must carry much smaller |LLR| than the
        // strong-bin bits. (With the old flat scalar they were identical.)
        let qam = Qam::Qam16;
        let m = OfdmMod::new(plan(), qam);
        let d = OfdmDemod::new(plan(), qam);
        let p = plan();
        let bits = random_bits(m.bits_per_symbol(), 0xFADE);

        // Build the symbol's spectrum directly so we can shape |H| per bin, then
        // round-trip through demod. Easiest: modulate, FFT, apply per-bin gain,
        // IFFT, then demod_soft.
        let mut sym = Vec::new();
        m.modulate_symbol(&bits, &mut sym);

        // Apply a per-bin gain by going to the frequency domain on the body.
        let fft = crate::fft::Fft::new(p.nfft);
        let mut spec: Vec<Complex32> = sym[p.cp..].iter().map(|&s| Complex32::new(s, 0.0)).collect();
        fft.forward(&mut spec);
        let mid = (p.k_lo + p.k_hi) / 2;
        for k in p.k_lo..=p.k_hi {
            let gain = if k < mid { 0.05 } else { 1.0 };
            spec[k] *= gain;
            // Hermitian mirror to keep the time signal real.
            let mirror = p.nfft - k;
            if mirror < p.nfft {
                spec[mirror] *= gain;
            }
        }
        fft.inverse(&mut spec);
        let mut faded = vec![0.0f32; p.symbol_len()];
        for i in 0..p.nfft {
            faded[p.cp + i] = spec[i].re;
        }
        for i in 0..p.cp {
            faded[i] = faded[p.cp + p.nfft - p.cp + i];
        }

        let llrs = d.demodulate_symbol_soft(&faded);
        // Split data bins into faded (below mid) and strong (above mid) groups.
        let bps = qam.bits_per_symbol();
        let mut faded_mag = 0.0f32;
        let mut faded_n = 0usize;
        let mut strong_mag = 0.0f32;
        let mut strong_n = 0usize;
        let mut di = 0usize;
        for k in p.active_bins() {
            if p.is_pilot(k) {
                continue;
            }
            let group = &llrs[di * bps..(di + 1) * bps];
            let mag: f32 = group.iter().map(|l| l.abs()).sum::<f32>() / bps as f32;
            if k < mid {
                faded_mag += mag;
                faded_n += 1;
            } else {
                strong_mag += mag;
                strong_n += 1;
            }
            di += 1;
        }
        let faded_avg = faded_mag / faded_n.max(1) as f32;
        let strong_avg = strong_mag / strong_n.max(1) as f32;
        assert!(
            strong_avg > faded_avg * 3.0,
            "faded bins not down-weighted: strong {strong_avg} vs faded {faded_avg}"
        );
    }

    #[test]
    fn smoothed_channel_estimate_beats_raw_ls_mse() {
        // Build a known *smooth* channel H_true(k) (slowly varying across the
        // band), form the received spectrum Y_k = H_true(k)·X_k + noise, and
        // compare the MSE of the (smoothed) `estimate_channel` output against
        // the raw per-pilot LS estimate + linear interpolation. Smoothing must
        // lower MSE because it averages down the per-pilot noise.
        let qam = Qam::Qpsk;
        let m = OfdmMod::new(plan(), qam);
        let d = OfdmDemod::new(plan(), qam);
        let p = plan();
        let bits = random_bits(m.bits_per_symbol(), 0xC0FFEE);
        let mut sym = Vec::new();
        m.modulate_symbol(&bits, &mut sym);
        let mut spec: Vec<Complex32> = sym[p.cp..].iter().map(|&s| Complex32::new(s, 0.0)).collect();
        d.fft.forward(&mut spec);

        // True smooth channel: gentle magnitude ripple + linear phase.
        let h_true = |k: usize| -> Complex32 {
            let kf = k as f32;
            let mag = 1.0 + 0.3 * (kf * 0.01).sin();
            let ph = 0.002 * kf;
            Complex32::new(mag * ph.cos(), mag * ph.sin())
        };

        // Apply channel + AWGN to the spectrum (deterministic noise).
        let mut rng = Lcg::new(0x1234_5678);
        let sigma = 0.25f32;
        for (k, sk) in spec.iter_mut().enumerate() {
            let n = Complex32::new(rng.next_unit() * sigma, rng.next_unit() * sigma);
            *sk = *sk * h_true(k) + n;
        }

        // Smoothed estimate (compared below against a hand-built raw-LS one).
        let h_smooth = d.estimate_channel_smoothed(&spec);

        // Raw LS + linear interpolation baseline (no smoothing).
        let bins: Vec<usize> = p.active_bins().collect();
        let mut h_raw = vec![Complex32::new(1.0, 0.0); bins.len()];
        let mut pilot_idx = Vec::new();
        for (i, &k) in bins.iter().enumerate() {
            if p.is_pilot(k) {
                h_raw[i] = spec[k] / pilot_symbol(k);
                pilot_idx.push(i);
            }
        }
        interp_and_hold(&mut h_raw, &pilot_idx);

        let mse = |h: &[Complex32]| -> f32 {
            let mut acc = 0.0f32;
            for (i, &k) in bins.iter().enumerate() {
                acc += (h[i] - h_true(k)).norm_sqr();
            }
            acc / bins.len() as f32
        };
        let mse_raw = mse(&h_raw);
        let mse_smooth = mse(&h_smooth);
        assert!(
            mse_smooth < mse_raw,
            "smoothing did not reduce channel MSE: smooth {mse_smooth} vs raw {mse_raw}"
        );
    }

    #[test]
    fn pilot_tracker_recovers_common_phase_and_slope() {
        // Inject a known common phase + per-bin slope onto a clean symbol's
        // spectrum, then confirm the tracker estimates them and de-rotation
        // restores correct bits.
        let qam = Qam::Qpsk;
        let m = OfdmMod::new(plan(), qam);
        let d = OfdmDemod::new(plan(), qam);
        let bits = random_bits(m.bits_per_symbol(), 0x5151);
        let mut sym = Vec::new();
        m.modulate_symbol(&bits, &mut sym);

        // Reference channel (clean, flat) measured from the unrotated symbol.
        let clean_spec = d.symbol_spectrum(&sym);
        let h_ref = d.estimate_channel(&clean_spec);

        // Apply a known offset to the spectrum.
        let injected = PilotOffsets {
            common_phase: 0.4,
            phase_slope: 0.0007,
        };
        let mut spec = clean_spec.clone();
        for (k, s) in spec.iter_mut().enumerate() {
            let ang = injected.common_phase + injected.phase_slope * k as f32;
            *s *= Complex32::new(ang.cos(), ang.sin());
        }

        let est = d.estimate_offsets(&spec, &h_ref);
        assert!(
            (est.common_phase - injected.common_phase).abs() < 0.05,
            "common phase est {} vs {}",
            est.common_phase,
            injected.common_phase
        );
        assert!(
            (est.phase_slope - injected.phase_slope).abs() < 1e-4,
            "slope est {} vs {}",
            est.phase_slope,
            injected.phase_slope
        );

        // De-rotate then demap: bits must come back.
        derotate_spectrum(&mut spec, est);
        let mut data_syms = Vec::new();
        for k in d.plan.active_bins() {
            if d.plan.is_pilot(k) {
                continue;
            }
            data_syms.push(spec[k]);
        }
        let back = d.mapper.demap(&data_syms);
        assert_eq!(bits, back, "de-rotation failed to recover symbol");
    }

    #[test]
    fn tracked_demod_follows_accumulating_common_phase() {
        // End-to-end check of the wired tracking path: drive many symbols
        // through `demodulate_symbol_soft_tracked` where each symbol carries an
        // ever-growing common phase (a residual CFO). The total phase runs well
        // past 2π, so a naive single-reference estimator would alias; the
        // incremental accumulator must keep recovering the bits.
        let qam = Qam::Qpsk;
        let m = OfdmMod::new(plan(), qam);
        let mut d = OfdmDemod::new(plan(), qam);
        d.reset_tracking();

        // Per-symbol common-phase increment (radians); over 30 symbols this
        // accumulates to ~12 rad, far beyond the ±π single-shot range.
        let per_symbol_phase = 0.4f32;
        let nfft = d.plan.nfft;

        for sidx in 0..30usize {
            let bits = random_bits(m.bits_per_symbol(), 0xA11CE ^ sidx as u64);
            let mut sym = Vec::new();
            m.modulate_symbol(&bits, &mut sym);

            // Rotate this symbol's spectrum by the accumulated common phase,
            // then resynthesize the time-domain symbol the demod will see.
            let cum = per_symbol_phase * sidx as f32;
            let mut spec: Vec<Complex32> = sym[d.plan.cp..]
                .iter()
                .map(|&s| Complex32::new(s, 0.0))
                .collect();
            d.fft.forward(&mut spec);
            for s in spec.iter_mut() {
                *s *= Complex32::new(cum.cos(), cum.sin());
            }
            // Inverse FFT back to time domain (real part), re-add the CP.
            d.fft.inverse(&mut spec);
            let body: Vec<Sample> = spec.iter().map(|c| c.re).collect();
            let mut rotated = Vec::with_capacity(d.plan.symbol_len());
            rotated.extend_from_slice(&body[nfft - d.plan.cp..]);
            rotated.extend_from_slice(&body);

            let llrs = d.demodulate_symbol_soft_tracked(&rotated);
            let sliced: Vec<u8> = llrs.iter().map(|&l| u8::from(l < 0.0)).collect();
            assert_eq!(
                bits, sliced,
                "tracked demod mis-sliced at symbol {sidx} (cum phase {cum:.2})"
            );
        }
    }
}
