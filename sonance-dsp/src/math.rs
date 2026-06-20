//! `std`/`no_std` float-math shims.
//!
//! `f32` methods like `.cos()` live in `std`; under `no_std` we route the same
//! calls through `libm`. Every DSP module needs a handful of these, so they
//! live here once instead of being copy-pasted (with subtly different sets) per
//! module. All are `#[inline]` so there is no call overhead in either build.

#[cfg(feature = "std")]
#[inline]
pub fn cosf(x: f32) -> f32 {
    x.cos()
}
#[cfg(not(feature = "std"))]
#[inline]
pub fn cosf(x: f32) -> f32 {
    libm::cosf(x)
}

#[cfg(feature = "std")]
#[inline]
pub fn sinf(x: f32) -> f32 {
    x.sin()
}
#[cfg(not(feature = "std"))]
#[inline]
pub fn sinf(x: f32) -> f32 {
    libm::sinf(x)
}

#[cfg(feature = "std")]
#[inline]
pub fn atan2f(y: f32, x: f32) -> f32 {
    y.atan2(x)
}
#[cfg(not(feature = "std"))]
#[inline]
pub fn atan2f(y: f32, x: f32) -> f32 {
    libm::atan2f(y, x)
}

#[cfg(feature = "std")]
#[inline]
pub fn roundf(x: f32) -> f32 {
    x.round()
}
#[cfg(not(feature = "std"))]
#[inline]
pub fn roundf(x: f32) -> f32 {
    libm::roundf(x)
}

#[cfg(feature = "std")]
#[inline]
pub fn sqrtf(x: f32) -> f32 {
    x.sqrt()
}
#[cfg(not(feature = "std"))]
#[inline]
pub fn sqrtf(x: f32) -> f32 {
    libm::sqrtf(x)
}

#[cfg(feature = "std")]
#[inline]
pub fn log10f(x: f32) -> f32 {
    x.log10()
}
#[cfg(not(feature = "std"))]
#[inline]
pub fn log10f(x: f32) -> f32 {
    libm::log10f(x)
}
