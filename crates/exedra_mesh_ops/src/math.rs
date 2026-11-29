// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Internal float math helpers: libm whenever that feature is enabled,
//! otherwise the standard library.
//!
//! `sqrt`, `ceil` and `rem_euclid` are exact under both backends, but the
//! trigonometric functions are not correctly rounded, so the two backends may
//! differ in the last bits. Preferring libm whenever it is enabled, even
//! alongside `std`, keeps results independent of the platform's math library
//! for callers such as constructive evaluation that enable it for that reason.

pub(crate) trait FloatExt {
    fn atan2_ext(self, x: Self) -> Self;
    fn rem_euclid_ext(self, rhs: Self) -> Self;
    fn acos_ext(self) -> Self;
    fn ceil_ext(self) -> Self;
    fn cos_ext(self) -> Self;
    fn sin_ext(self) -> Self;
    fn sqrt_ext(self) -> Self;
}

#[cfg(all(feature = "std", not(feature = "libm")))]
impl FloatExt for f32 {
    #[inline]
    fn atan2_ext(self, x: Self) -> Self {
        self.atan2(x)
    }

    #[inline]
    fn rem_euclid_ext(self, rhs: Self) -> Self {
        self.rem_euclid(rhs)
    }

    #[inline]
    fn acos_ext(self) -> Self {
        self.acos()
    }

    #[inline]
    fn ceil_ext(self) -> Self {
        self.ceil()
    }

    #[inline]
    fn cos_ext(self) -> Self {
        self.cos()
    }

    #[inline]
    fn sin_ext(self) -> Self {
        self.sin()
    }

    #[inline]
    fn sqrt_ext(self) -> Self {
        self.sqrt()
    }
}

#[cfg(feature = "libm")]
impl FloatExt for f32 {
    #[inline]
    fn atan2_ext(self, x: Self) -> Self {
        libm::atan2f(self, x)
    }

    #[inline]
    fn rem_euclid_ext(self, rhs: Self) -> Self {
        let rhs_abs = libm::fabsf(rhs);
        let mut remainder = self % rhs;
        if remainder < 0.0 {
            remainder += rhs_abs;
        }
        remainder
    }

    #[inline]
    fn acos_ext(self) -> Self {
        libm::acosf(self)
    }

    #[inline]
    fn ceil_ext(self) -> Self {
        libm::ceilf(self)
    }

    #[inline]
    fn cos_ext(self) -> Self {
        libm::cosf(self)
    }

    #[inline]
    fn sin_ext(self) -> Self {
        libm::sinf(self)
    }

    #[inline]
    fn sqrt_ext(self) -> Self {
        libm::sqrtf(self)
    }
}

#[cfg(all(feature = "std", not(feature = "libm")))]
impl FloatExt for f64 {
    #[inline]
    fn atan2_ext(self, x: Self) -> Self {
        self.atan2(x)
    }

    #[inline]
    fn rem_euclid_ext(self, rhs: Self) -> Self {
        self.rem_euclid(rhs)
    }

    #[inline]
    fn acos_ext(self) -> Self {
        self.acos()
    }

    #[inline]
    fn ceil_ext(self) -> Self {
        self.ceil()
    }

    #[inline]
    fn cos_ext(self) -> Self {
        self.cos()
    }

    #[inline]
    fn sin_ext(self) -> Self {
        self.sin()
    }

    #[inline]
    fn sqrt_ext(self) -> Self {
        self.sqrt()
    }
}

#[cfg(feature = "libm")]
impl FloatExt for f64 {
    #[inline]
    fn atan2_ext(self, x: Self) -> Self {
        libm::atan2(self, x)
    }

    #[inline]
    fn rem_euclid_ext(self, rhs: Self) -> Self {
        let rhs_abs = if rhs < 0.0 { -rhs } else { rhs };
        let mut remainder = self % rhs;
        if remainder < 0.0 {
            remainder += rhs_abs;
        }
        remainder
    }

    #[inline]
    fn acos_ext(self) -> Self {
        libm::acos(self)
    }

    #[inline]
    fn ceil_ext(self) -> Self {
        libm::ceil(self)
    }

    #[inline]
    fn cos_ext(self) -> Self {
        libm::cos(self)
    }

    #[inline]
    fn sin_ext(self) -> Self {
        libm::sin(self)
    }

    #[inline]
    fn sqrt_ext(self) -> Self {
        libm::sqrt(self)
    }
}
