// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Orthocenters that stay accurate for nearly flat tetrahedra.
//!
//! A tetrahedron whose corners lie nearly on one circle, as mirror-image
//! samples on the two faces beside a symmetric edge do, has its orthocenter
//! anywhere along that circle's axis as far as binary64 arithmetic can tell:
//! the determinant dividing the solution cancels to rounding noise. The
//! field's sign there then decides at random which faces are restricted,
//! and the surface folds across the edge. Such tetrahedra are rare, so each
//! orthocenter is computed in binary64 first and again in double-double
//! arithmetic, about 106 bits, when the determinant is too small to trust.
//!
//! Either way the result is rounded to binary64, and a tetrahedron flatter
//! than double-double resolves still gets a poor one: orthocenters are
//! accurate, not exact.

use exedra_math::{cross, dot, sub};

/// The point with equal power distance to four weighted points, rounded.
pub(super) fn orthocenter(p: [[f64; 3]; 4], w: [f64; 4]) -> [f64; 3] {
    let a = p[0];
    let [b, c, d] = [p[1], p[2], p[3]].map(|q| sub(q, a));
    let (bc, cd, db) = (cross(b, c), cross(c, d), cross(d, b));
    let determinant = dot(b, cd);
    // The determinant's rounding error is a few units of this bound; well
    // above it, binary64 is accurate to many digits.
    let scale = exedra_math::norm(b) * exedra_math::norm(c) * exedra_math::norm(d);
    if determinant.abs() > 1.0e-6 * scale {
        let (rb, rc, rd) = (
            dot(b, b) - (w[1] - w[0]),
            dot(c, c) - (w[2] - w[0]),
            dot(d, d) - (w[3] - w[0]),
        );
        return core::array::from_fn(|k| {
            a[k] + (rb * cd[k] + rc * db[k] + rd * bc[k]) / (2.0 * determinant)
        });
    }
    precise(p, w)
}

/// [`orthocenter`] in double-double arithmetic: differences of coordinates
/// are exact, and every product and sum keeps about 106 bits.
fn precise(p: [[f64; 3]; 4], w: [f64; 4]) -> [f64; 3] {
    let a = p[0];
    let [b, c, d] = [p[1], p[2], p[3]]
        .map(|q| -> [Dd; 3] { core::array::from_fn(|k| Dd::difference(q[k], a[k])) });
    let (bc, cd, db) = (dd_cross(b, c), dd_cross(c, d), dd_cross(d, b));
    let determinant = dd_dot(b, cd).value();
    let power = |v: [Dd; 3], weight: f64| {
        let shift = Dd::difference(weight, w[0]);
        dd_dot(v, v).add(Dd {
            hi: -shift.hi,
            lo: -shift.lo,
        })
    };
    let (rb, rc, rd) = (power(b, w[1]), power(c, w[2]), power(d, w[3]));
    core::array::from_fn(|k| {
        let numerator = rb.mul(cd[k]).add(rc.mul(db[k])).add(rd.mul(bc[k]));
        a[k] + numerator.value() / (2.0 * determinant)
    })
}

/// An unevaluated sum of two binary64 values, `hi` holding the rounded sum.
#[derive(Copy, Clone, Debug)]
struct Dd {
    hi: f64,
    lo: f64,
}

impl Dd {
    /// `a - b` exactly.
    fn difference(a: f64, b: f64) -> Self {
        two_sum(a, -b)
    }

    fn value(self) -> f64 {
        self.hi + self.lo
    }

    fn add(self, other: Self) -> Self {
        let s = two_sum(self.hi, other.hi);
        let t = two_sum(self.lo, other.lo);
        let s = quick_two_sum(s.hi, s.lo + t.hi);
        quick_two_sum(s.hi, s.lo + t.lo)
    }

    fn mul(self, other: Self) -> Self {
        let p = two_product(self.hi, other.hi);
        quick_two_sum(p.hi, p.lo + (self.hi * other.lo + self.lo * other.hi))
    }
}

/// `a + b` and its rounding error.
fn two_sum(a: f64, b: f64) -> Dd {
    let hi = a + b;
    let b_virtual = hi - a;
    let lo = (a - (hi - b_virtual)) + (b - b_virtual);
    Dd { hi, lo }
}

/// `a + b` and its rounding error, for `|a| >= |b|`.
fn quick_two_sum(a: f64, b: f64) -> Dd {
    let hi = a + b;
    Dd {
        hi,
        lo: b - (hi - a),
    }
}

/// `a` split into two halves of 26 significant bits each.
fn split(a: f64) -> (f64, f64) {
    let c = 134_217_729.0 * a;
    let hi = c - (c - a);
    (hi, a - hi)
}

/// `a * b` and its rounding error, by Dekker's product.
fn two_product(a: f64, b: f64) -> Dd {
    let hi = a * b;
    let (ah, al) = split(a);
    let (bh, bl) = split(b);
    let lo = ((ah * bh - hi) + ah * bl + al * bh) + al * bl;
    Dd { hi, lo }
}

fn dd_cross(u: [Dd; 3], v: [Dd; 3]) -> [Dd; 3] {
    let term = |i: usize, j: usize| {
        let n = u[j].mul(v[i]);
        u[i].mul(v[j]).add(Dd {
            hi: -n.hi,
            lo: -n.lo,
        })
    };
    [term(1, 2), term(2, 0), term(0, 1)]
}

fn dd_dot(u: [Dd; 3], v: [Dd; 3]) -> Dd {
    u[0].mul(v[0]).add(u[1].mul(v[1])).add(u[2].mul(v[2]))
}

#[cfg(test)]
mod tests {
    use alloc::vec::Vec;

    use super::{orthocenter, precise};

    /// An integer of any size, sign and magnitude, with the magnitude's
    /// 32-bit limbs least significant first and no zero limb on top.
    #[derive(Clone, Debug)]
    struct Big {
        negative: bool,
        limbs: Vec<u32>,
    }

    #[expect(
        clippy::cast_possible_truncation,
        reason = "limbs take the low 32 bits"
    )]
    impl Big {
        fn new(value: i128) -> Self {
            let mut magnitude = value.unsigned_abs();
            let mut limbs = Vec::new();
            while magnitude != 0 {
                limbs.push(magnitude as u32);
                magnitude >>= 32;
            }
            Self {
                negative: value < 0,
                limbs,
            }
        }

        /// Finite `value` times `2^shift`, which must be a whole number.
        fn scaled(value: f64, shift: i32) -> Self {
            let bits = value.to_bits();
            let field = i32::try_from((bits >> 52) & 0x7ff).unwrap();
            let fraction = i128::from(bits & ((1 << 52) - 1));
            // `value` is `mantissa * 2^exponent`.
            let (mantissa, exponent) = if field == 0 {
                (fraction, -1074)
            } else {
                (fraction | (1 << 52), field - 1075)
            };
            let mut mantissa = Self::new(if value < 0.0 { -mantissa } else { mantissa });
            let mut power = exponent + shift;
            while power < 0 {
                assert!(mantissa.limbs.first().is_none_or(|low| low & 1 == 0));
                mantissa = mantissa.halved();
                power += 1;
            }
            let mut limbs = alloc::vec![0_u32; usize::try_from(power / 32).unwrap()];
            limbs.push(1 << (power % 32));
            mantissa.mul(&Self {
                negative: false,
                limbs,
            })
        }

        /// `self / 2`, for an even `self`.
        fn halved(mut self) -> Self {
            let mut carry = 0;
            for limb in self.limbs.iter_mut().rev() {
                let low = *limb & 1;
                *limb = (*limb >> 1) | (carry << 31);
                carry = low;
            }
            self.trimmed()
        }

        fn trimmed(mut self) -> Self {
            while self.limbs.last() == Some(&0) {
                self.limbs.pop();
            }
            if self.limbs.is_empty() {
                self.negative = false;
            }
            self
        }

        fn negated(mut self) -> Self {
            self.negative = !self.negative;
            self.trimmed()
        }

        fn larger_magnitude(a: &[u32], b: &[u32]) -> bool {
            if a.len() != b.len() {
                return a.len() > b.len();
            }
            a.iter().rev().cmp(b.iter().rev()).is_gt()
        }

        fn add(&self, other: &Self) -> Self {
            let (a, b) = (&self.limbs, &other.limbs);
            if self.negative == other.negative {
                let mut limbs = Vec::new();
                let mut carry = 0_u64;
                for k in 0..a.len().max(b.len()) {
                    let sum = u64::from(a.get(k).copied().unwrap_or(0))
                        + u64::from(b.get(k).copied().unwrap_or(0))
                        + carry;
                    limbs.push(sum as u32);
                    carry = sum >> 32;
                }
                limbs.push(carry as u32);
                return Self {
                    negative: self.negative,
                    limbs,
                }
                .trimmed();
            }
            // Opposite signs: the larger magnitude less the smaller.
            let (big, small, negative) = if Self::larger_magnitude(a, b) {
                (a, b, self.negative)
            } else {
                (b, a, other.negative)
            };
            let mut limbs = Vec::new();
            let mut borrow = 0_u64;
            for (k, &limb) in big.iter().enumerate() {
                let subtrahend = u64::from(small.get(k).copied().unwrap_or(0)) + borrow;
                let difference = (u64::from(limb) + (1 << 32)) - subtrahend;
                borrow = u64::from(difference < 1 << 32);
                limbs.push(difference as u32);
            }
            Self { negative, limbs }.trimmed()
        }

        fn sub(&self, other: &Self) -> Self {
            self.add(&other.clone().negated())
        }

        fn mul(&self, other: &Self) -> Self {
            let mut limbs = alloc::vec![0_u32; self.limbs.len() + other.limbs.len()];
            for (i, &a) in self.limbs.iter().enumerate() {
                let mut carry = 0_u64;
                for (j, &b) in other.limbs.iter().enumerate() {
                    let product = u64::from(a) * u64::from(b) + u64::from(limbs[i + j]) + carry;
                    limbs[i + j] = product as u32;
                    carry = product >> 32;
                }
                limbs[i + other.limbs.len()] = carry as u32;
            }
            Self {
                negative: self.negative != other.negative,
                limbs,
            }
            .trimmed()
        }

        /// Whether `|self| <= |other|`.
        fn within(&self, other: &Self) -> bool {
            !Self::larger_magnitude(&self.limbs, &other.limbs)
        }
    }

    fn dot(u: &[Big; 3], v: &[Big; 3]) -> Big {
        u[0].mul(&v[0]).add(&u[1].mul(&v[1])).add(&u[2].mul(&v[2]))
    }

    fn cross(u: &[Big; 3], v: &[Big; 3]) -> [Big; 3] {
        let term = |i: usize, j: usize| u[i].mul(&v[j]).sub(&u[j].mul(&v[i]));
        [term(1, 2), term(2, 0), term(0, 1)]
    }

    /// Whether `c` lies within `2^-40` of the orthocenter of `p` weighted by
    /// `w` along each axis, by exact integer arithmetic on the inputs scaled
    /// by `2^64`, which must leave them whole.
    fn near_exact(c: [f64; 3], p: [[f64; 3]; 4], w: [f64; 4]) -> bool {
        const SHIFT: i32 = 64;
        let points = p.map(|q| q.map(|v| Big::scaled(v, SHIFT)));
        let weights = w.map(|v| Big::scaled(v, 2 * SHIFT));
        let edge =
            |k: usize| -> [Big; 3] { core::array::from_fn(|i| points[k][i].sub(&points[0][i])) };
        let (b, c_, d) = (edge(1), edge(2), edge(3));
        let power = |v: &[Big; 3], k: usize| dot(v, v).sub(&weights[k].sub(&weights[0]));
        let (rb, rc, rd) = (power(&b, 1), power(&c_, 2), power(&d, 3));
        let (bc, cd, db) = (cross(&b, &c_), cross(&c_, &d), cross(&d, &b));
        let twice = dot(&b, &cd).mul(&Big::new(2));
        // Scaled, the center is `a + numerator / twice`; off by `error`, it
        // is `a + (numerator + error * twice) / twice`.
        let bound = twice.mul(&Big::new(1 << (SHIFT - 40)));
        (0..3).all(|k| {
            let numerator = rb.mul(&cd[k]).add(&rc.mul(&db[k])).add(&rd.mul(&bc[k]));
            let offset = Big::scaled(c[k], SHIFT).sub(&points[0][k]);
            offset.mul(&twice).sub(&numerator).within(&bound)
        })
    }

    #[test]
    fn exact_centers_are_checked_exactly() {
        // The four points of the nearly flat fixture below round their
        // power distances alike from a point this far off.
        let p = [
            [-0.6, -0.461_217_968_589_104_35, -0.016_704_270_203_070_977],
            [-0.461_217_968_589_104_35, -0.6, -0.016_704_270_203_070_98],
            [-0.6, -0.462_270_928_256_010_35, -0.017_215_839_586_478_862],
            [-0.462_270_928_256_010_35, -0.6, -0.017_215_839_586_478_862],
        ];
        assert!(!near_exact([1.0e20; 3], p, [0.0; 4]));
        // The unit tetrahedron's circumcenter, and the point where the
        // power distances of these weights meet, a third past it.
        let unit = [[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        assert!(near_exact([0.5; 3], unit, [0.0; 4]));
        assert!(!near_exact([0.5 + 1.0e-11, 0.5, 0.5], unit, [0.0; 4]));
        let tall = [[0.0; 3], [3.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        assert!(near_exact(
            [4.0 / 3.0, 0.5, 0.5],
            tall,
            [0.0, 1.0, 0.0, 0.0]
        ));
    }

    #[test]
    fn nearly_flat_tetrahedra_keep_their_orthocenter() {
        // Mirror images across the plane x = y, on the two faces beside a
        // box's edge: the four points lie on one circle to rounding.
        let p = [
            [-0.6, -0.461_217_968_589_104_35, -0.016_704_270_203_070_977],
            [-0.461_217_968_589_104_35, -0.6, -0.016_704_270_203_070_98],
            [-0.6, -0.462_270_928_256_010_35, -0.017_215_839_586_478_862],
            [-0.462_270_928_256_010_35, -0.6, -0.017_215_839_586_478_862],
        ];
        let w = [0.0; 4];
        let c = orthocenter(p, w);
        assert!(near_exact(c, p, w), "{c:?}");
    }

    #[test]
    fn both_paths_agree_where_binary64_suffices() {
        let p = [
            [0.1, 0.2, 0.3],
            [1.3, 0.1, 0.2],
            [0.2, 1.1, 0.4],
            [0.3, 0.2, 0.9],
        ];
        let w = [0.01, 0.0, 0.04, 0.02];
        let (fast, exact) = (orthocenter(p, w), precise(p, w));
        assert!(near_exact(fast, p, w), "{fast:?}");
        for k in 0..3 {
            assert!((fast[k] - exact[k]).abs() < 1.0e-12, "{fast:?} {exact:?}");
        }
    }
}
