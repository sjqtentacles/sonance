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
    /// sample rate is 48 kHz (≈1–9 kHz: bins 43..384 for the shipping nfft=2048).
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
///
/// Each data subcarrier carries its own QAM order (`mappers`, one entry per
/// data bin in `active_bins()` order). The common single-order path
/// ([`Self::new`]) builds a uniform allocation; the bit-loading path
/// ([`Self::new_per_bin`]) supplies a per-bin order vector.
pub struct OfdmMod {
    plan: OfdmPlan,
    fft: Fft,
    /// One mapper per *data* subcarrier (pilots excluded), in `active_bins()`
    /// order. Length == `plan.n_data()`.
    mappers: Vec<QamMapper>,
}

impl OfdmMod {
    pub fn new(plan: OfdmPlan, qam: Qam) -> Self {
        let n_data = plan.n_data();
        Self::new_per_bin(plan, vec![qam; n_data])
    }

    /// Build a modulator with a per-data-bin QAM allocation (true bit-loading).
    /// `alloc.len()` must equal `plan.n_data()`; entry `i` is the order of the
    /// `i`-th data subcarrier in `active_bins()` order.
    pub fn new_per_bin(plan: OfdmPlan, alloc: Vec<Qam>) -> Self {
        debug_assert_eq!(alloc.len(), plan.n_data());
        let fft = Fft::new(plan.nfft);
        let mappers = alloc.into_iter().map(QamMapper::new).collect();
        Self { mappers, fft, plan }
    }

    pub fn plan(&self) -> &OfdmPlan {
        &self.plan
    }

    /// Per-data-bin QAM orders, in `active_bins()` order.
    pub fn allocation(&self) -> Vec<Qam> {
        self.mappers.iter().map(|m| m.order()).collect()
    }

    /// Bits carried by one OFDM symbol (sum of all data bins' orders).
    pub fn bits_per_symbol(&self) -> usize {
        self.mappers
            .iter()
            .map(|m| m.order().bits_per_symbol())
            .sum()
    }

    /// Modulate exactly one symbol's worth of bits into `nfft + cp` real
    /// samples. `bits.len()` must equal `bits_per_symbol()`.
    pub fn modulate_symbol(&self, bits: &[u8], out: &mut Vec<Sample>) {
        debug_assert_eq!(bits.len(), self.bits_per_symbol());

        let mut spectrum = vec![Complex32::new(0.0, 0.0); self.plan.nfft];
        let mut di = 0usize; // data-bin index
        let mut bi = 0usize; // bit cursor
        for k in self.plan.active_bins() {
            let val = if self.plan.is_pilot(k) {
                pilot_symbol(k)
            } else {
                let mapper = &self.mappers[di];
                let nb = mapper.order().bits_per_symbol();
                let sym = mapper.map(&bits[bi..bi + nb]);
                bi += nb;
                di += 1;
                sym[0]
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
    /// One mapper per *data* subcarrier (pilots excluded), in `active_bins()`
    /// order. Length == `plan.n_data()`. A uniform allocation reproduces the
    /// old single-order behaviour exactly.
    mappers: Vec<QamMapper>,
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
    /// Minimum coherent pilot-SNR confidence (resultant-length², ∈ [0,1])
    /// required before the decision-directed tracker accepts a per-symbol
    /// drift increment. Below this the residual phases are noise-scattered and
    /// folding them in hurts more than it helps, so the tracker holds its
    /// accumulated offset and defers to stateless reference equalization. Tuned
    /// so 0-4 dB AWGN stays break-even while genuine motion (strongly coherent
    /// pilots) still tracks.
    const TRACK_CONF_MIN: f32 = 0.65;

    pub fn new(plan: OfdmPlan, qam: Qam) -> Self {
        let n_data = plan.n_data();
        Self::new_per_bin(plan, vec![qam; n_data])
    }

    /// Build a demodulator with a per-data-bin QAM allocation (bit-loading).
    /// `alloc.len()` must equal `plan.n_data()`; entry `i` is the order of the
    /// `i`-th data subcarrier in `active_bins()` order.
    pub fn new_per_bin(plan: OfdmPlan, alloc: Vec<Qam>) -> Self {
        debug_assert_eq!(alloc.len(), plan.n_data());
        let fft = Fft::new(plan.nfft);
        let bins: Vec<usize> = plan.active_bins().collect();
        let pilot_pos: Vec<usize> = bins
            .iter()
            .enumerate()
            .filter(|(_, &k)| plan.is_pilot(k))
            .map(|(i, _)| i)
            .collect();
        let mappers = alloc.into_iter().map(QamMapper::new).collect();
        Self {
            mappers,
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

    /// Per-data-bin QAM orders, in `active_bins()` order.
    pub fn allocation(&self) -> Vec<Qam> {
        self.mappers.iter().map(|m| m.order()).collect()
    }

    /// Mapper for the `i`-th data bin (in `active_bins()` order).
    pub fn mapper_for(&self, i: usize) -> &QamMapper {
        &self.mappers[i]
    }

    /// Clear the per-packet tracking reference so the next tracked symbol is
    /// treated as symbol 0 (supplies a fresh `h_ref`, no self-derotation). Call
    /// this at the start of each frame's symbol loop.
    pub fn reset_tracking(&mut self) {
        self.h_ref = None;
        self.cum_offset = PilotOffsets::default();
    }

    /// QAM order this demodulator was built for. For a per-bin allocation this
    /// returns the order of the first data bin (kept for back-compat with the
    /// single-order callers); use [`Self::allocation`] for the full map.
    pub fn qam(&self) -> Qam {
        self.mappers.first().map(|m| m.order()).unwrap_or(Qam::Bpsk)
    }

    /// Bits carried by one OFDM data symbol (sum of all data bins' orders).
    pub fn bits_per_symbol(&self) -> usize {
        self.mappers
            .iter()
            .map(|m| m.order().bits_per_symbol())
            .sum()
    }

    /// Estimate the per-subcarrier channel (complex gain) from pilots, then
    /// linearly interpolate across data subcarriers. Returns a gain per active
    /// bin index (aligned to `active_bins()` order). Used by `demodulate_symbol`.
    ///
    /// Note on smoothing: a frequency-domain moving average over the pilot LS
    /// estimates *does* lower the channel-MSE under flat AWGN (it averages down
    /// per-pilot noise). But the goodput sweeps showed it badly hurts the
    /// **frequency-selective room** channel — even a light center-weighted kernel
    /// blurred reverb fades enough to put a hard error floor on 64-QAM
    /// (PER 0.25 vs 0.04 unsmoothed). Since the robust real-room path is the
    /// priority, we keep the raw per-pilot LS estimate here and instead denoise
    /// across *symbols* implicitly via the per-symbol re-estimation. The static
    /// bin/pilot index tables are still precomputed in [`Self::new`] (removing a
    /// per-symbol alloc + scan).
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

        let mut out: Vec<u8> = Vec::with_capacity(self.bits_per_symbol());
        let mut di = 0usize;
        for (i, k) in self.plan.active_bins().enumerate() {
            if self.plan.is_pilot(k) {
                continue;
            }
            let mut s = spectrum[k];
            if equalize {
                s = zero_force(s, h[i]).0;
            }
            let mapper = &self.mappers[di];
            di += 1;
            out.extend(mapper.demap(&[s]));
        }
        out
    }

    /// Equalize one time-aligned symbol and return the post-equalization data-
    /// carrier symbols as `(re, im)` pairs — the points a constellation plot
    /// draws. Pilots are excluded (they're known reference points). This is a
    /// pure visualization/diagnostic readout: it runs the same per-symbol LS
    /// channel estimate + zero-forcing as the decode path, but emits the complex
    /// samples instead of bits, so a UI can show the constellation tightening as
    /// SNR improves. Returns `n_data` points.
    pub fn equalized_data_iq(&self, symbol: &[Sample]) -> Vec<(f32, f32)> {
        debug_assert_eq!(symbol.len(), self.plan.symbol_len());
        let spectrum = self.symbol_spectrum(symbol);
        let h = self.estimate_channel(&spectrum);
        let mut out = Vec::with_capacity(self.plan.n_data());
        for (i, k) in self.plan.active_bins().enumerate() {
            if self.plan.is_pilot(k) {
                continue;
            }
            let s = zero_force(spectrum[k], h[i]).0;
            out.push((s.re, s.im));
        }
        out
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
            Some(_) => {
                // Decision-directed tracking made *safe at low SNR*.
                //
                // The danger that kept this tracker off-by-default was twofold:
                // (a) a stale symbol-0 reference channel drifts wrong under a
                // moving talker's envelope, and (b) at low SNR the per-symbol
                // pilot-offset estimate is noise, so derotating by it — and
                // worse, *accumulating* it into a running offset that then
                // corrupts every later symbol — injects phase noise. We avoid
                // both:
                //
                //   * Channel magnitude/shape comes from a fresh per-symbol LS
                //     estimate (exactly like the stateless decoder), so the
                //     envelope is always tracked and there is no stale reference.
                //   * We accumulate the residual CFO/SFO *phase* drift across
                //     symbols and derotate by it before that estimate, but only
                //     fold in a new increment when the post-fit pilot confidence
                //     clears `TRACK_CONF_MIN`. Because the channel is then
                //     re-estimated *after* derotation, any small wrongly-accepted
                //     common phase is absorbed by H rather than accumulating —
                //     the update is self-correcting. At 0-4 dB the increment is
                //     rejected and the symbol decodes via the identical stateless
                //     estimate, i.e. break-even (the floor `low_snr_no_regression`
                //     enforces).
                let predicted = self.cum_offset;
                let mut probe = spectrum.clone();
                derotate_spectrum(&mut probe, predicted);
                let h_pred = self.estimate_channel(&probe);
                let (delta, conf) = self.estimate_offsets_conf(&probe, &h_pred);
                if conf >= Self::TRACK_CONF_MIN {
                    self.cum_offset = PilotOffsets {
                        common_phase: predicted.common_phase + delta.common_phase,
                        phase_slope: predicted.phase_slope + delta.phase_slope,
                    };
                }
                derotate_spectrum(&mut spectrum, self.cum_offset);
                let h = self.estimate_channel(&spectrum);
                self.soft_llrs(&spectrum, &h)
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

        let mut out: Vec<f32> = Vec::with_capacity(self.bits_per_symbol());
        let mut di = 0usize;
        for (i, k) in self.plan.active_bins().enumerate() {
            if self.plan.is_pilot(k) {
                continue;
            }
            let (eq, p) = zero_force(spectrum[k], h[i]);
            // Post-equalization noise on this bin: base noise amplified by ZF.
            let nv = (base_noise / p).max(1e-9);
            let mapper = &self.mappers[di];
            di += 1;
            out.extend(mapper.demap_soft_perbin(&[eq], &[nv]));
        }
        out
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

    /// Probe a *per-data-subcarrier* SNR (dB) from one received symbol — the
    /// input the water-fill bit-loader (`sonance_link::rate::allocate_bits`)
    /// needs.
    ///
    /// The pilots give a smooth channel estimate (`|H_k|^2` interpolated across
    /// the band) and a single base noise variance (from the pilot first
    /// differences, as in [`Self::probe_snr_db`]). The per-bin SNR is then
    /// `10*log10(|H_k|^2 / noise)` for each *data* bin, in `active_bins()` data
    /// order — so a faded bin reports a low SNR and the allocator drops it to a
    /// robust order while strong bins get dense constellations.
    pub fn probe_per_bin_snr_db(&self, symbol: &[Sample]) -> Vec<f32> {
        debug_assert_eq!(symbol.len(), self.plan.symbol_len());
        let spectrum = self.symbol_spectrum(symbol);
        let h = self.estimate_channel(&spectrum);

        // Raw per-pilot LS channel estimates.
        let mut hs: Vec<Complex32> = Vec::new();
        for k in self.plan.active_bins() {
            if self.plan.is_pilot(k) {
                hs.push(spectrum[k] / pilot_symbol(k));
            }
        }
        // Noise estimate that does NOT conflate channel *selectivity* with
        // noise: on a frequency-selective channel adjacent pilots genuinely
        // differ (channel slope), so a plain first-difference reads that slope
        // as "noise" and collapses the SNR everywhere. Instead compare each
        // raw pilot estimate to a locally *smoothed* (3-tap) version — the
        // smooth part is the channel, the residual is noise. This keeps strong
        // bins reading high SNR through reverb so bit-loading can actually use
        // them.
        let noise = if hs.len() < 3 {
            1e-6
        } else {
            let mut acc = 0.0f32;
            for w in 1..hs.len() - 1 {
                let smooth = (hs[w - 1] + hs[w] + hs[w + 1]) / 3.0;
                acc += (hs[w] - smooth).norm_sqr();
            }
            // The 3-tap average residual has a known variance-reduction factor
            // (~2/3 of the noise power lands in the residual); divide it back
            // out so the SNR scale matches the scalar probe.
            ((acc / (hs.len() - 2) as f32) / (2.0 / 3.0)).max(1e-9)
        };

        let mut out = Vec::with_capacity(self.plan.n_data());
        for (i, k) in self.plan.active_bins().enumerate() {
            if self.plan.is_pilot(k) {
                continue;
            }
            let g2 = h[i].norm_sqr().max(1e-12);
            out.push(10.0 * log10f(g2 / noise));
        }
        out
    }

    /// Estimate residual common-phase + phase-slope offsets from this symbol's
    /// pilots, *given a reference channel estimate* `h_ref` (taken from an
    /// earlier symbol, e.g. the first data symbol or training). This isolates
    /// the drift that accumulated since `h_ref` was measured — the CFO/SFO
    /// tracking signal. Returns offsets you can pass to [`derotate_spectrum`].
    pub fn estimate_offsets(&self, spectrum: &[Complex32], h_ref: &[Complex32]) -> PilotOffsets {
        self.estimate_offsets_conf(spectrum, h_ref).0
    }

    /// Like [`Self::estimate_offsets`] but also returns a **confidence** in the
    /// estimate: the coherent pilot SNR, expressed as the ratio of the squared
    /// resultant of the unit pilot-residual phasors to their count. A value near
    /// `1.0` means every pilot residual points the same way (a real, trustworthy
    /// drift); a value near `0.0` means the residual phases are noise-scattered
    /// (the offset estimate is dominated by noise and derotating by it would
    /// *inject* noise). The tracker uses this to stay stateless at low SNR.
    pub fn estimate_offsets_conf(
        &self,
        spectrum: &[Complex32],
        h_ref: &[Complex32],
    ) -> (PilotOffsets, f32) {
        // Residual phase at each pilot: arg( received / (H_ref * known) ).
        let mut ks: Vec<f32> = Vec::new();
        let mut phases: Vec<f32> = Vec::new();
        // Mean pilot magnitude after referencing: a weak/noisy symbol has small
        // coherent pilot energy. We pair this with the post-fit residual scatter
        // to form the confidence below.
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
            let ph = atan2f(resid.im, resid.re);
            ks.push(k as f32);
            phases.push(ph);
        }
        if ks.len() < 2 {
            let cp = phases.first().copied().unwrap_or(0.0);
            return (
                PilotOffsets {
                    common_phase: cp,
                    phase_slope: 0.0,
                },
                0.0,
            );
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
        // Confidence ∈ [0,1]: how tightly the pilot residual phases hug the
        // fitted line. We sum unit phasors of the *post-fit* residuals
        // `φ_k − (intercept + slope·k)`; if the line genuinely explains the
        // drift (real CFO/SFO, strong pilots) the leftovers cluster near 0 and
        // the resultant length → 1. At low SNR the leftovers are noise-scattered
        // and the resultant collapses → 0. Crucially this does NOT penalize a
        // real `slope` (unlike a raw phasor sum), so honest SFO still scores
        // high and gets tracked.
        let mut resultant = Complex32::new(0.0, 0.0);
        for (x, y) in ks.iter().zip(&phases) {
            let leftover = y - (intercept + slope * x);
            resultant += Complex32::new(cosf(leftover), sinf(leftover));
        }
        let conf = resultant.norm_sqr() / (n * n);
        (
            PilotOffsets {
                common_phase: intercept,
                phase_slope: slope,
            },
            conf,
        )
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

    use sonance_testutil::random_bits;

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
    fn per_bin_qam_round_trip_no_channel() {
        // B1 RED: a symbol whose data bins carry *different* QAM orders must
        // modulate and demodulate bit-exact with no channel. The per-bin
        // allocation assigns ascending orders cycling across the data bins.
        let p = plan();
        let orders = [Qam::Bpsk, Qam::Qpsk, Qam::Qam16, Qam::Qam64];
        let alloc: Vec<Qam> = (0..p.n_data()).map(|i| orders[i % orders.len()]).collect();

        let m = OfdmMod::new_per_bin(p.clone(), alloc.clone());
        let d = OfdmDemod::new_per_bin(p.clone(), alloc.clone());

        let bits = random_bits(m.bits_per_symbol(), 0xB17);
        let mut sym = Vec::new();
        m.modulate_symbol(&bits, &mut sym);
        assert_eq!(sym.len(), p.symbol_len());
        let back = d.demodulate_symbol(&sym, false);
        assert_eq!(bits, back, "per-bin QAM round-trip mismatch");

        // bits_per_symbol must equal the sum of per-bin orders.
        let expected_bps: usize = alloc.iter().map(|q| q.bits_per_symbol()).sum();
        assert_eq!(m.bits_per_symbol(), expected_bps);
    }

    #[test]
    fn per_bin_uniform_matches_scalar_modulator() {
        // A per-bin allocation that is uniformly one order must produce the
        // exact same samples as the scalar single-QAM modulator (non-breaking).
        let p = plan();
        let qam = Qam::Qam16;
        let alloc = vec![qam; p.n_data()];
        let scalar = OfdmMod::new(p.clone(), qam);
        let perbin = OfdmMod::new_per_bin(p.clone(), alloc);
        let bits = random_bits(scalar.bits_per_symbol(), 0x5A5A);
        let mut a = Vec::new();
        let mut b = Vec::new();
        scalar.modulate_symbol(&bits, &mut a);
        perbin.modulate_symbol(&bits, &mut b);
        assert_eq!(a.len(), b.len());
        for (x, y) in a.iter().zip(&b) {
            assert!((x - y).abs() < 1e-6, "{x} vs {y}");
        }
    }

    #[test]
    fn per_bin_soft_demod_slices_clean() {
        // Soft LLRs from a per-bin clean symbol slice back to the input bits.
        let p = plan();
        let orders = [Qam::Qpsk, Qam::Qam16, Qam::Qam64, Qam::Qam256];
        let alloc: Vec<Qam> = (0..p.n_data()).map(|i| orders[i % orders.len()]).collect();
        let m = OfdmMod::new_per_bin(p.clone(), alloc.clone());
        let d = OfdmDemod::new_per_bin(p.clone(), alloc);
        let bits = random_bits(m.bits_per_symbol(), 0xC0FFEE);
        let mut sym = Vec::new();
        m.modulate_symbol(&bits, &mut sym);
        let llrs = d.demodulate_symbol_soft(&sym);
        assert_eq!(llrs.len(), m.bits_per_symbol());
        let sliced: Vec<u8> = llrs.iter().map(|&l| u8::from(l < 0.0)).collect();
        assert_eq!(bits, sliced, "per-bin soft demod mis-sliced");
    }

    #[test]
    fn per_bin_snr_probe_tracks_a_notch() {
        // A frequency-selective symbol (lower half deeply faded, upper half
        // strong) must report a clearly lower per-bin SNR on the faded bins than
        // on the strong bins — the signal the water-fill allocator consumes.
        let qam = Qam::Qam16;
        let m = OfdmMod::new(plan(), qam);
        let d = OfdmDemod::new(plan(), qam);
        let p = plan();
        let bits = random_bits(m.bits_per_symbol(), 0x533);
        let mut sym = Vec::new();
        m.modulate_symbol(&bits, &mut sym);

        let fft = crate::fft::Fft::new(p.nfft);
        let mut spec: Vec<Complex32> = sym[p.cp..]
            .iter()
            .map(|&s| Complex32::new(s, 0.0))
            .collect();
        fft.forward(&mut spec);
        let mid = (p.k_lo + p.k_hi) / 2;
        for k in p.k_lo..=p.k_hi {
            let gain = if k < mid { 0.05 } else { 1.0 };
            spec[k] *= gain;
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

        let snrs = d.probe_per_bin_snr_db(&faded);
        assert_eq!(snrs.len(), p.n_data());
        // Group by faded vs strong (data bins only).
        let mut faded_acc = 0.0f32;
        let mut faded_n = 0usize;
        let mut strong_acc = 0.0f32;
        let mut strong_n = 0usize;
        let mut di = 0usize;
        for k in p.active_bins() {
            if p.is_pilot(k) {
                continue;
            }
            if k < mid {
                faded_acc += snrs[di];
                faded_n += 1;
            } else {
                strong_acc += snrs[di];
                strong_n += 1;
            }
            di += 1;
        }
        let faded_avg = faded_acc / faded_n.max(1) as f32;
        let strong_avg = strong_acc / strong_n.max(1) as f32;
        assert!(
            strong_avg > faded_avg + 10.0,
            "per-bin SNR did not track notch: strong {strong_avg} vs faded {faded_avg}"
        );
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
        let mut spec: Vec<Complex32> = sym[p.cp..]
            .iter()
            .map(|&s| Complex32::new(s, 0.0))
            .collect();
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
        let back = d.mapper_for(0).demap(&data_syms);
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
