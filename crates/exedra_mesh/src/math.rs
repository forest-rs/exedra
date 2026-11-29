// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Internal float math helpers: libm whenever that feature is enabled,
//! otherwise the standard library.
//!
//! None of these functions is correctly rounded, so the two backends may
//! differ in the last bits. Preferring libm whenever it is enabled, even
//! alongside `std`, keeps results independent of the platform's math library
//! for callers such as constructive evaluation that enable it for that reason.

pub(crate) trait FloatExt {
    fn acos_ext(self) -> Self;
    fn atan2_ext(self, other: Self) -> Self;
    fn cos_ext(self) -> Self;
    fn sin_ext(self) -> Self;
}

#[cfg(all(feature = "std", not(feature = "libm")))]
impl FloatExt for f32 {
    #[inline]
    fn acos_ext(self) -> Self {
        self.acos()
    }

    #[inline]
    fn atan2_ext(self, other: Self) -> Self {
        self.atan2(other)
    }

    #[inline]
    fn cos_ext(self) -> Self {
        self.cos()
    }

    #[inline]
    fn sin_ext(self) -> Self {
        self.sin()
    }
}

#[cfg(feature = "libm")]
impl FloatExt for f32 {
    #[inline]
    fn acos_ext(self) -> Self {
        libm::acosf(self)
    }

    #[inline]
    fn atan2_ext(self, other: Self) -> Self {
        libm::atan2f(self, other)
    }

    #[inline]
    fn cos_ext(self) -> Self {
        libm::cosf(self)
    }

    #[inline]
    fn sin_ext(self) -> Self {
        libm::sinf(self)
    }
}

#[cfg(all(feature = "std", not(feature = "libm")))]
impl FloatExt for f64 {
    #[inline]
    fn acos_ext(self) -> Self {
        self.acos()
    }

    #[inline]
    fn atan2_ext(self, other: Self) -> Self {
        self.atan2(other)
    }

    #[inline]
    fn cos_ext(self) -> Self {
        self.cos()
    }

    #[inline]
    fn sin_ext(self) -> Self {
        self.sin()
    }
}

#[cfg(feature = "libm")]
impl FloatExt for f64 {
    #[inline]
    fn acos_ext(self) -> Self {
        libm::acos(self)
    }

    #[inline]
    fn atan2_ext(self, other: Self) -> Self {
        libm::atan2(self, other)
    }

    #[inline]
    fn cos_ext(self) -> Self {
        libm::cos(self)
    }

    #[inline]
    fn sin_ext(self) -> Self {
        libm::sin(self)
    }
}
