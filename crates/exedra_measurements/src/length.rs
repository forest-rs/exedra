// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Exact positive lengths and signed linear displacements.

use core::num::NonZeroU64;

use joto_constants::length::{i64 as signed_iota, u64 as unsigned_iota};

/// An exact, strictly positive physical size stored in joto iotas.
///
/// The type excludes zero as well as every invalid floating-point state. Use
/// [`Offset`] for signed differences or coordinates.
#[derive(Copy, Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct Length(NonZeroU64);

impl Length {
    /// The smallest representable positive length: one joto iota.
    pub const MIN: Self = Self(NonZeroU64::MIN);

    /// Creates a length from an exact iota count.
    ///
    /// Returns `None` when `value` is zero.
    #[must_use]
    pub const fn from_iota(value: u64) -> Option<Self> {
        match NonZeroU64::new(value) {
            Some(value) => Some(Self(value)),
            None => None,
        }
    }

    /// Creates an exact whole-millimeter length.
    ///
    /// Returns `None` for zero or when conversion to iotas overflows.
    #[must_use]
    pub const fn millimeters(value: u64) -> Option<Self> {
        match value.checked_mul(unsigned_iota::MILLIMETER) {
            Some(value) => Self::from_iota(value),
            None => None,
        }
    }

    /// Creates an exact positive whole-micrometer length.
    ///
    /// Returns `None` for zero or when conversion to iotas overflows.
    #[must_use]
    pub const fn micrometers(value: u64) -> Option<Self> {
        match value.checked_mul(unsigned_iota::MICROMETER) {
            Some(value) => Self::from_iota(value),
            None => None,
        }
    }

    /// Creates an exact whole-meter length.
    ///
    /// Returns `None` for zero or when conversion to iotas overflows.
    #[must_use]
    pub const fn meters(value: u64) -> Option<Self> {
        match value.checked_mul(unsigned_iota::METER) {
            Some(value) => Self::from_iota(value),
            None => None,
        }
    }

    /// Returns the exact underlying iota count.
    #[must_use]
    pub const fn iota(self) -> u64 {
        self.0.get()
    }

    /// Lowers this exact length directly to floating-point millimeters.
    ///
    /// Use this when the geometry calculation works in millimeters. This
    /// avoids rounding to meters first and then rescaling the result.
    #[must_use]
    pub fn as_millimeters(self) -> f64 {
        self.iota() as f64 / unsigned_iota::MILLIMETER as f64
    }

    /// Lowers this exact length to meters at a floating-point geometry boundary.
    #[must_use]
    pub fn as_meters(self) -> f64 {
        self.iota() as f64 / unsigned_iota::METER as f64
    }

    /// Adds two lengths without overflowing the exact representation.
    #[must_use]
    pub const fn checked_add(self, other: Self) -> Option<Self> {
        match self.iota().checked_add(other.iota()) {
            Some(value) => Self::from_iota(value),
            None => None,
        }
    }

    /// Subtracts a length while preserving the strictly positive domain.
    ///
    /// Returns `None` when `other` is greater than or equal to `self`, or when
    /// the subtraction otherwise cannot be represented.
    #[must_use]
    pub const fn checked_sub(self, other: Self) -> Option<Self> {
        match self.iota().checked_sub(other.iota()) {
            Some(value) => Self::from_iota(value),
            None => None,
        }
    }

    /// Scales a length by a positive integer without overflowing.
    ///
    /// Returns `None` when `factor` is zero because zero is not a [`Length`].
    #[must_use]
    pub const fn checked_mul(self, factor: u64) -> Option<Self> {
        match self.iota().checked_mul(factor) {
            Some(value) => Self::from_iota(value),
            None => None,
        }
    }

    /// Converts this length to a positive signed [`Offset`] when representable.
    #[must_use]
    pub const fn checked_offset(self) -> Option<Offset> {
        if self.iota() <= i64::MAX.cast_unsigned() {
            Some(Offset::from_iota(self.iota().cast_signed()))
        } else {
            None
        }
    }

    /// Applies a signed displacement while preserving a positive result.
    #[must_use]
    pub const fn checked_add_offset(self, offset: Offset) -> Option<Self> {
        let value = if offset.iota() >= 0 {
            self.iota().checked_add(offset.iota().unsigned_abs())
        } else {
            self.iota().checked_sub(offset.iota().unsigned_abs())
        };
        match value {
            Some(value) => Self::from_iota(value),
            None => None,
        }
    }

    /// Subtracts a signed displacement while preserving a positive result.
    ///
    /// This operation is distinct from negating `offset` and adding it: the
    /// most-negative [`Offset`] has no signed positive counterpart, while its
    /// magnitude is representable by the unsigned [`Length`] domain.
    #[must_use]
    pub const fn checked_sub_offset(self, offset: Offset) -> Option<Self> {
        let value = if offset.iota() >= 0 {
            self.iota().checked_sub(offset.iota().unsigned_abs())
        } else {
            self.iota().checked_add(offset.iota().unsigned_abs())
        };
        match value {
            Some(value) => Self::from_iota(value),
            None => None,
        }
    }
}

/// An exact signed displacement stored in joto iotas.
///
/// Offsets describe coordinates, translations, and differences. Use
/// [`Length`] when the value is intrinsically a positive physical size.
#[derive(Copy, Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct Offset(i64);

impl Offset {
    /// The zero displacement.
    pub const ZERO: Self = Self(0);

    /// Creates an offset from an exact signed iota count.
    #[must_use]
    pub const fn from_iota(value: i64) -> Self {
        Self(value)
    }

    /// Creates an exact whole-millimeter offset.
    ///
    /// Returns `None` when conversion to iotas overflows.
    #[must_use]
    pub const fn millimeters(value: i64) -> Option<Self> {
        match value.checked_mul(signed_iota::MILLIMETER) {
            Some(value) => Some(Self(value)),
            None => None,
        }
    }

    /// Creates an exact whole-micrometer offset.
    ///
    /// Returns `None` when conversion to iotas overflows.
    #[must_use]
    pub const fn micrometers(value: i64) -> Option<Self> {
        match value.checked_mul(signed_iota::MICROMETER) {
            Some(value) => Some(Self(value)),
            None => None,
        }
    }

    /// Creates an exact whole-meter offset.
    ///
    /// Returns `None` when conversion to iotas overflows.
    #[must_use]
    pub const fn meters(value: i64) -> Option<Self> {
        match value.checked_mul(signed_iota::METER) {
            Some(value) => Some(Self(value)),
            None => None,
        }
    }

    /// Returns the exact underlying signed iota count.
    #[must_use]
    pub const fn iota(self) -> i64 {
        self.0
    }

    /// Lowers this exact offset directly to floating-point millimeters.
    ///
    /// Use this when the geometry calculation works in millimeters. This
    /// avoids rounding to meters first and then rescaling the result.
    #[must_use]
    pub fn as_millimeters(self) -> f64 {
        self.iota() as f64 / signed_iota::MILLIMETER as f64
    }

    /// Lowers this exact offset to meters at a floating-point geometry boundary.
    #[must_use]
    pub fn as_meters(self) -> f64 {
        self.iota() as f64 / signed_iota::METER as f64
    }

    /// Adds two offsets without overflowing the exact representation.
    #[must_use]
    pub const fn checked_add(self, other: Self) -> Option<Self> {
        match self.iota().checked_add(other.iota()) {
            Some(value) => Some(Self(value)),
            None => None,
        }
    }

    /// Subtracts two offsets without overflowing the exact representation.
    #[must_use]
    pub const fn checked_sub(self, other: Self) -> Option<Self> {
        match self.iota().checked_sub(other.iota()) {
            Some(value) => Some(Self(value)),
            None => None,
        }
    }

    /// Measures the strictly positive distance from this offset to `target`.
    ///
    /// Returns `None` when `target` is not greater than `self`. The result uses
    /// the unsigned [`Length`] domain, so it can represent the full distance
    /// from [`i64::MIN`] to [`i64::MAX`] without overflowing signed arithmetic.
    #[must_use]
    pub const fn checked_positive_distance_to(self, target: Self) -> Option<Length> {
        if target.iota() <= self.iota() {
            return None;
        }
        Length::from_iota(self.iota().abs_diff(target.iota()))
    }

    /// Translates this displacement by a positive length.
    #[must_use]
    pub const fn checked_add_length(self, length: Length) -> Option<Self> {
        if length.iota() <= i64::MAX.cast_unsigned() {
            return match self.iota().checked_add(length.iota().cast_signed()) {
                Some(value) => Some(Self(value)),
                None => None,
            };
        }
        if self.iota() >= 0 {
            return None;
        }
        let value = length.iota() - self.iota().unsigned_abs();
        if value <= i64::MAX.cast_unsigned() {
            Some(Self(value.cast_signed()))
        } else {
            None
        }
    }

    /// Translates this displacement by a negative length.
    #[must_use]
    pub const fn checked_sub_length(self, length: Length) -> Option<Self> {
        if length.iota() <= i64::MAX.cast_unsigned() {
            return match self.iota().checked_sub(length.iota().cast_signed()) {
                Some(value) => Some(Self(value)),
                None => None,
            };
        }
        if self.iota() < 0 {
            return None;
        }
        let magnitude = length.iota() - self.iota().cast_unsigned();
        if magnitude == 1_u64 << 63 {
            Some(Self(i64::MIN))
        } else if magnitude < 1_u64 << 63 {
            Some(Self(-magnitude.cast_signed()))
        } else {
            None
        }
    }

    /// Negates this offset without overflowing the exact representation.
    #[must_use]
    pub const fn checked_neg(self) -> Option<Self> {
        match self.iota().checked_neg() {
            Some(value) => Some(Self(value)),
            None => None,
        }
    }

    /// Returns this offset as a [`Length`] when it is strictly positive.
    #[must_use]
    pub const fn positive_length(self) -> Option<Length> {
        if self.iota() > 0 {
            Length::from_iota(self.iota() as u64)
        } else {
            None
        }
    }

    /// Returns the nonzero magnitude as a [`Length`].
    ///
    /// Zero has no length under the crate's strictly positive definition.
    #[must_use]
    pub const fn magnitude(self) -> Option<Length> {
        Length::from_iota(self.iota().unsigned_abs())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn length_excludes_non_positive_and_overflowed_sizes() {
        // A physical size cannot carry the invalid states that formerly
        // required finite-and-positive checks at each geometry call site.
        assert_eq!(Length::MIN.iota(), 1);
        assert_eq!(Length::from_iota(0), None);
        assert_eq!(Length::millimeters(0), None);
        assert_eq!(
            Length::millimeters(u64::MAX / unsigned_iota::MILLIMETER + 1),
            None
        );
    }

    #[test]
    fn exact_values_lower_only_at_the_geometry_boundary() {
        // Construction and arithmetic remain integral until a caller asks for
        // the floating-point meters consumed by a geometry kernel.
        let length = Length::millimeters(25).unwrap();
        let offset = Offset::millimeters(-25).unwrap();

        assert_eq!(length.iota(), 25 * unsigned_iota::MILLIMETER);
        assert_eq!(offset.iota(), -25 * signed_iota::MILLIMETER);
        assert_eq!(length.as_meters(), 0.025);
        assert_eq!(offset.as_meters(), -0.025);
    }

    #[test]
    fn millimeters_include_fractional_sizes_and_signed_coordinates() {
        let width = Length::micrometers(67_500).unwrap();
        let setback = Offset::micrometers(-1_250).unwrap();
        assert_eq!(width.as_millimeters(), 67.5);
        assert_eq!(setback.as_millimeters(), -1.25);
        assert_eq!(Offset::ZERO.as_millimeters(), 0.0);
        assert!(Length::MIN.as_millimeters() > 0.);
    }

    #[test]
    fn length_and_offset_conversions_preserve_their_domains() {
        // Only positive offsets are sizes, while magnitude intentionally turns
        // either displacement direction into a positive physical length.
        let positive = Offset::millimeters(25).unwrap();
        let negative = Offset::millimeters(-25).unwrap();

        assert_eq!(positive.positive_length(), Length::millimeters(25));
        assert_eq!(negative.positive_length(), None);
        assert_eq!(negative.magnitude(), Length::millimeters(25));
        assert_eq!(Offset::ZERO.magnitude(), None);
        // The signed minimum still has a representable unsigned magnitude,
        // while conversion in the other direction stops at signed maximum.
        assert_eq!(
            Offset::from_iota(i64::MIN).magnitude(),
            Length::from_iota(1_u64 << 63)
        );
        assert_eq!(
            Length::from_iota(i64::MAX.cast_unsigned())
                .unwrap()
                .checked_offset(),
            Some(Offset::from_iota(i64::MAX))
        );
        assert_eq!(
            Length::from_iota(i64::MAX.cast_unsigned() + 1)
                .unwrap()
                .checked_offset(),
            None
        );
    }

    #[test]
    fn checked_arithmetic_rejects_values_outside_the_target_domain() {
        // Overflow and multiplication by zero cannot manufacture an invalid
        // Length, and the most-negative Offset cannot be negated in i64.
        let one = Length::MIN;
        let largest = Length::from_iota(u64::MAX).unwrap();

        assert_eq!(largest.checked_add(one), None);
        assert_eq!(one.checked_sub(one), None);
        assert_eq!(one.checked_mul(0), None);
        assert_eq!(one.checked_add_offset(Offset::from_iota(-1)), None);
        assert_eq!(
            one.checked_sub_offset(Offset::from_iota(i64::MIN)),
            Length::from_iota((1_u64 << 63) + 1)
        );
        assert_eq!(
            Offset::ZERO.checked_add_length(one),
            Some(Offset::from_iota(1))
        );
        assert_eq!(
            Offset::ZERO.checked_sub_length(one),
            Some(Offset::from_iota(-1))
        );
        let unsigned_sign_bit = Length::from_iota(1_u64 << 63).unwrap();
        assert_eq!(
            Offset::from_iota(i64::MIN).checked_add_length(unsigned_sign_bit),
            Some(Offset::ZERO)
        );
        assert_eq!(
            Offset::ZERO.checked_sub_length(unsigned_sign_bit),
            Some(Offset::from_iota(i64::MIN))
        );
        // The widest pair of signed coordinates has a valid unsigned
        // distance, so measuring it must not route through signed subtraction.
        assert_eq!(
            Offset::from_iota(i64::MIN).checked_positive_distance_to(Offset::from_iota(i64::MAX)),
            Length::from_iota(u64::MAX)
        );
        assert_eq!(Offset::from_iota(i64::MIN).checked_neg(), None);
    }
}
