// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Where natively built bodies lie, and how two are related, exactly.
//!
//! Every relation lowering needs between two bodies, or between a body and
//! a tool authored in a node's coordinates, is computed here, and only
//! here, from the structure that placed them: the chain of placements from
//! a node's coordinates down to a body's, each exactly as authored or as
//! exact geometry derived it. A frame composed out to the world rounds,
//! and far from the origin it rounds by more than the geometry it places,
//! so no relation is ever read off two such frames.
//!
//! Placements two chains share are taken off both. What remains is
//! evaluated exactly: a placement applied in expansion arithmetic, and one
//! taken back by its exact inverse, as an exact numerator over the exact
//! determinant of its turn, never by its transpose, which is no exact
//! inverse of a turn rounded to `f64`s. The result is rounded once: a
//! translation is the correctly rounded value of the exact one wherever
//! every turn taken back is a signed permutation, and otherwise within a
//! few units in its last place, of the result itself, never of where the
//! bodies lie. So whatever two chains share, however far from the origin,
//! cancels exactly, and a relation depends only on what differs between
//! them.
//!
//! The arithmetic is exact for values whose products stay below about
//! `2^996`, where Dekker's split of a factor would overflow, and above
//! about `1e-307`, below which a product underflows and rounds; geometry
//! is well inside both. Rounding doubles a value by adding it to itself,
//! which is exact up to the largest `f64`.
//!
//! A relative turn whose axes are each exactly one of the other's, or
//! reversed, is that signed permutation exactly. Nothing is snapped: a
//! turn any nearer one than that, as the `f64` cosine of a right angle is
//! near an exact quarter turn, is the turn it is.

use alloc::vec::Vec;
use exedra_math::Placement3;

/// Where a body's coordinates lie in the coordinates of the node that
/// built it: the placements from those coordinates down to the body's,
/// outermost first.
#[derive(Clone, Debug, Default, PartialEq)]
pub(super) struct Chain(Vec<Placement3>);

impl Chain {
    /// These coordinates, placed further by `placement`.
    pub(super) fn then(&self, placement: Placement3) -> Self {
        let mut chain = self.clone();
        chain.push(placement);
        chain
    }

    /// Appends `placement`. A translation after a translation is summed
    /// into it where the sum is exact, so that a chain of them stays short;
    /// turns are kept apart, so that one two chains share is never
    /// composed into what they do not, where it could not be taken back
    /// out exactly. A placement and its [`rigid_inverse`] are kept too,
    /// and cancel only where a relation is evaluated, past what the two
    /// chains share, so that cancelling never takes a placement out of
    /// what two siblings share.
    pub(super) fn push(&mut self, placement: Placement3) {
        if placement == Placement3::IDENTITY {
            return;
        }
        if let Some(last) = self.0.last_mut()
            && let Some(sum) = translated(*last, placement)
        {
            if sum == Placement3::IDENTITY {
                self.0.pop();
            } else {
                *last = sum;
            }
            return;
        }
        self.0.push(placement);
    }

    /// How many placements the chain holds, once each next to its rigid
    /// inverse is cancelled.
    pub(super) fn len(&self) -> usize {
        cancelled(&self.0).len()
    }

    /// The frame the chain places its body by, composed in `f64`, once each
    /// placement next to its rigid inverse is cancelled, so that a body
    /// written beneath a placement and its inverse is reported where the
    /// placement alone puts it.
    pub(super) fn frame(&self) -> Placement3 {
        cancelled(&self.0)
            .iter()
            .fold(Placement3::IDENTITY, |frame, &next| frame * next)
    }

    /// A chain from this one's body down `inner`, which starts there.
    pub(super) fn and(&self, inner: &Self) -> Self {
        let mut chain = self.clone();
        for &placement in &inner.0 {
            chain.push(placement);
        }
        chain
    }

    /// The placement taking a body at `other`, a chain from the same
    /// coordinates, into this one's body coordinates: its translation
    /// exact but for one rounding, its turn a signed permutation exactly
    /// where the two turns' axes match exactly, each possibly reversed.
    pub(super) fn relative(&self, other: &Self) -> Placement3 {
        let (to, from) = unshared(&self.0, &other.0);
        let (to, from) = (&to[..], &from[..]);
        let translation = round(unapply(to, apply(from, zero(), true), true));
        let turn = match matched(turn_of(to), turn_of(from)) {
            Some(turn) => turn,
            None => core::array::from_fn(|k| {
                let mut axis = zero();
                axis[k] = Exact::of(1.0);
                round(unapply(to, apply(from, axis, false), false))
            }),
        };
        Placement3 {
            rows: core::array::from_fn(|i| [turn[0][i], turn[1][i], turn[2][i], translation[i]]),
        }
    }

    /// `p`, of `other`'s body, in this one's, exactly but for one
    /// rounding: a point where `point`, otherwise a direction.
    pub(super) fn map(&self, other: &Self, p: [f64; 3], point: bool) -> [f64; 3] {
        let (to, from) = unshared(&self.0, &other.0);
        round(unapply(&to, apply(&from, exact(p), point), point))
    }

    /// `p`, in the coordinates this chain starts from, in its body's.
    pub(super) fn local(&self, p: [f64; 3], point: bool) -> [f64; 3] {
        round(unapply(&cancelled(&self.0), Rational::of(exact(p)), point))
    }

    /// The plane `normal . x = distance`, in the coordinates this chain
    /// starts from, in its body's. With `x = R y + t`, it is
    /// `(R^T normal) . y = distance - normal . t`, for the turn as given,
    /// so both are exact but for one rounding each.
    pub(super) fn plane(&self, normal: [f64; 3], distance: f64) -> ([f64; 3], f64) {
        let chain = cancelled(&self.0);
        let origin = apply(&chain, zero(), true).numerator;
        let mut offset = Exact::of(distance);
        for (n, t) in normal.iter().zip(&origin) {
            offset = offset.plus(&t.times(-n));
        }
        let mut normal = exact(normal);
        for placement in &chain {
            normal = turned(placement, &normal, true);
        }
        (normal.map(|n| n.round()), offset.round())
    }
}

/// The rigid inverse of `placement`: its turn transposed, and its
/// translation turned back and negated.
///
/// A turn written in `f64`s stands for a rotation, and its transpose for
/// the inverse rotation, though the two products round apart from the
/// identity by an ulp. Native lowering takes a placement next to this
/// inverse, either way round, for the identity the pair stands for, and
/// cancels both, exactly, once what the chains it relates share is taken
/// off, so that it never cancels a placement two siblings share against
/// an inverse only one of them has. So an operation can be written in a placed
/// solid's own coordinates, beneath the solid's placements, over a node
/// placed by them, with those placements' inverses between: nothing about
/// it rounds, however the solid is turned or wherever it lies.
#[must_use]
pub fn rigid_inverse(placement: Placement3) -> Placement3 {
    let r = |i: usize, j: usize| placement.rows[i][j];
    let rows = core::array::from_fn(|i| {
        let translation = -(r(0, i) * r(0, 3) + r(1, i) * r(1, 3) + r(2, i) * r(2, 3));
        [r(0, i), r(1, i), r(2, i), translation]
    });
    Placement3 { rows }
}

/// The placements of `a` and `b` past those they share, each with every
/// placement next to its rigid inverse cancelled, and what that leaves
/// them sharing taken off again.
fn unshared(a: &[Placement3], b: &[Placement3]) -> (Vec<Placement3>, Vec<Placement3>) {
    let (mut a, mut b) = (a.to_vec(), b.to_vec());
    loop {
        let shared = a.iter().zip(&b).take_while(|(a, b)| a == b).count();
        let (left, right) = (cancelled(&a[shared..]), cancelled(&b[shared..]));
        if shared == 0 && left.len() == a.len() && right.len() == b.len() {
            return (a, b);
        }
        (a, b) = (left, right);
    }
}

/// `chain` with every placement next to its rigid inverse, either way
/// round, cancelled, as on a stack, so that nested pairs go too.
fn cancelled(chain: &[Placement3]) -> Vec<Placement3> {
    let mut kept: Vec<Placement3> = Vec::with_capacity(chain.len());
    for &placement in chain {
        match kept.last() {
            Some(&last) if last == rigid_inverse(placement) || placement == rigid_inverse(last) => {
                kept.pop();
            }
            _ => kept.push(placement),
        }
    }
    kept
}

/// Two translations' sum, where both are translations and it is exact.
fn translated(a: Placement3, b: Placement3) -> Option<Placement3> {
    let turn = |p: Placement3| p.rows.map(|[x, y, z, _]| [x, y, z]);
    let identity = turn(Placement3::IDENTITY);
    if turn(a) != identity || turn(b) != identity {
        return None;
    }
    let mut sum = a;
    for (row, other) in sum.rows.iter_mut().zip(b.rows) {
        let (total, roundoff) = two_sum(row[3], other[3]);
        if roundoff != 0.0 {
            return None;
        }
        row[3] = total;
    }
    Some(sum)
}

/// The turn a chain's placements compose to, in floating point; columns
/// are axes.
fn turn_of(chain: &[Placement3]) -> [[f64; 3]; 3] {
    let turn = chain
        .iter()
        .fold(Placement3::IDENTITY, |turn, next| turn * *next);
    core::array::from_fn(|k| turn.rows.map(|row| row[k]))
}

/// The turn taking axes `from` into the coordinates of axes `to`, as
/// columns, where each of `from` is exactly one of `to`, or reversed.
fn matched(to: [[f64; 3]; 3], from: [[f64; 3]; 3]) -> Option<[[f64; 3]; 3]> {
    let mut turn = [[0.0; 3]; 3];
    for (k, column) in turn.iter_mut().enumerate() {
        let (j, sign) = (0..3)
            .flat_map(|j| [(j, 1.0), (j, -1.0)])
            .find(|&(j, sign)| to[j].map(|v| v * sign) == from[k])?;
        column[j] = sign;
    }
    Some(turn)
}

fn zero() -> [Exact; 3] {
    core::array::from_fn(|_| Exact::default())
}

fn exact(p: [f64; 3]) -> [Exact; 3] {
    p.map(Exact::of)
}

/// A vector held exactly as a numerator over a common denominator.
struct Rational {
    numerator: [Exact; 3],
    denominator: Exact,
}

impl Rational {
    fn of(numerator: [Exact; 3]) -> Self {
        Self {
            numerator,
            denominator: Exact::of(1.0),
        }
    }
}

/// The vector, each component rounded: correctly where the denominator is
/// one term, as it is through signed permutations, and otherwise within a
/// few units in its last place.
fn round(v: Rational) -> [f64; 3] {
    let denominator = v.denominator.round();
    v.numerator.map(|n| {
        let numerator = n.round();
        if denominator == 1.0 {
            numerator
        } else {
            numerator / denominator
        }
    })
}

/// `v` turned by `placement`'s turn, or by its transpose where
/// `transposed`, exactly.
fn turned(placement: &Placement3, v: &[Exact; 3], transposed: bool) -> [Exact; 3] {
    core::array::from_fn(|i| {
        let mut sum = Exact::default();
        for (j, component) in v.iter().enumerate() {
            let entry = if transposed {
                placement.rows[j][i]
            } else {
                placement.rows[i][j]
            };
            sum = sum.plus(&component.times(entry));
        }
        sum
    })
}

/// `v`, of a chain's body, in the coordinates the chain starts from: each
/// placement applied, innermost first, exactly.
fn apply(chain: &[Placement3], v: [Exact; 3], point: bool) -> Rational {
    let mut v = v;
    for placement in chain.iter().rev() {
        v = turned(placement, &v, false);
        if point {
            for (component, row) in v.iter_mut().zip(placement.rows) {
                *component = component.plus(&Exact::of(row[3]));
            }
        }
    }
    Rational::of(v)
}

/// `v`, in the coordinates a chain starts from, in its body's: each
/// placement taken back by its exact inverse, outermost first. A turn's
/// inverse is its adjugate over its determinant; the determinants gather
/// in the denominator, so nothing rounds.
fn unapply(chain: &[Placement3], v: Rational, point: bool) -> Rational {
    let Rational {
        mut numerator,
        mut denominator,
    } = v;
    for placement in chain {
        if point {
            for (component, row) in numerator.iter_mut().zip(placement.rows) {
                *component = component.plus(&denominator.times_exact(&Exact::of(-row[3])));
            }
        }
        let r = |i: usize, j: usize| placement.rows[i][j];
        // The cofactor of entry (i, j), exactly.
        let cofactor = |i: usize, j: usize| {
            let (a, b) = ((i + 1) % 3, (i + 2) % 3);
            let (c, d) = ((j + 1) % 3, (j + 2) % 3);
            Exact::of(r(a, c))
                .times(r(b, d))
                .plus(&Exact::of(r(a, d)).times(-r(b, c)))
        };
        let determinant = (0..3).fold(Exact::default(), |sum, j| {
            sum.plus(&cofactor(0, j).times(r(0, j)))
        });
        numerator = core::array::from_fn(|i| {
            (0..3).fold(Exact::default(), |sum, j| {
                // The adjugate's (i, j) entry is the cofactor of (j, i).
                sum.plus(&numerator[j].times_exact(&cofactor(j, i)))
            })
        });
        denominator = denominator.times_exact(&determinant);
    }
    Rational {
        numerator,
        denominator,
    }
}

/// A real number held exactly, as a nonoverlapping expansion of `f64`s
/// in increasing magnitude, after Jonathan Richard Shewchuk, *Adaptive
/// Precision Floating-Point Arithmetic and Fast Robust Geometric
/// Predicates* (1997).
#[derive(Clone, Debug, Default)]
struct Exact(Vec<f64>);

impl Exact {
    fn of(value: f64) -> Self {
        if value == 0.0 {
            Self::default()
        } else {
            Self(alloc::vec![value])
        }
    }

    /// The exact sum, compressed.
    fn plus(&self, other: &Self) -> Self {
        let mut sum = self.0.clone();
        for &term in &other.0 {
            sum = grow(&sum, term);
        }
        Self(compress(&sum))
    }

    /// The exact product by `factor`, compressed.
    fn times(&self, factor: f64) -> Self {
        let mut product = Vec::new();
        for &term in &self.0 {
            let (high, low) = two_product(term, factor);
            product = grow(&product, low);
            product = grow(&product, high);
        }
        Self(compress(&product))
    }

    /// The exact product by another expansion, compressed.
    fn times_exact(&self, other: &Self) -> Self {
        other
            .0
            .iter()
            .fold(Self::default(), |sum, &term| sum.plus(&self.times(term)))
    }

    /// The sign of the value: that of its largest term, as no term is zero.
    fn sign(&self) -> f64 {
        self.0.last().map_or(0.0, |term| term.signum())
    }

    /// The value correctly rounded, to nearest, ties to even: from an
    /// estimate, stepping to a neighbouring `f64` while the exact value
    /// lies past the midpoint toward it.
    fn round(&self) -> f64 {
        let mut value: f64 = self.0.iter().sum();
        if !value.is_finite() {
            return value;
        }
        let even = |v: f64| v.to_bits() & 1 == 0;
        // The sign of the value less the midpoint of `value` and `next`, as
        // that of twice the value less both, so that no halving rounds.
        let past = |value: f64, next: f64| {
            self.plus(self)
                .plus(&Self::of(-value))
                .plus(&Self::of(-next))
                .sign()
        };
        loop {
            let (up, down) = (value.next_up(), value.next_down());
            let above = past(value, up);
            if above > 0.0 || (above == 0.0 && even(up)) {
                value = up;
                continue;
            }
            let below = past(value, down);
            if below < 0.0 || (below == 0.0 && even(down)) {
                value = down;
                continue;
            }
            return value;
        }
    }
}

/// Knuth's exact two-term sum: `(a + b, roundoff)`.
fn two_sum(a: f64, b: f64) -> (f64, f64) {
    let x = a + b;
    let bv = x - a;
    let av = x - bv;
    (x, (a - av) + (b - bv))
}

/// Dekker's exact product: `(a * b, roundoff)`.
fn two_product(a: f64, b: f64) -> (f64, f64) {
    const SPLITTER: f64 = 134_217_729.0;
    let split = |a: f64| {
        let c = SPLITTER * a;
        let high = c - (c - a);
        (high, a - high)
    };
    let x = a * b;
    let (ahi, alo) = split(a);
    let (bhi, blo) = split(b);
    let err = x - ahi * bhi - alo * bhi - ahi * blo;
    (x, alo * blo - err)
}

/// `b` added into the expansion `e`, zeros eliminated.
fn grow(e: &[f64], b: f64) -> Vec<f64> {
    let mut sum = Vec::with_capacity(e.len() + 1);
    let mut q = b;
    for &term in e {
        let (high, low) = two_sum(q, term);
        if low != 0.0 {
            sum.push(low);
        }
        q = high;
    }
    if q != 0.0 {
        sum.push(q);
    }
    sum
}

/// The expansion `e` with no two terms adjacent, so that its terms stay
/// few, Shewchuk's `compress`.
fn compress(e: &[f64]) -> Vec<f64> {
    let Some((&top, rest)) = e.split_last() else {
        return Vec::new();
    };
    let mut high = Vec::with_capacity(e.len());
    let mut q = top;
    for &term in rest.iter().rev() {
        let sum = q + term;
        let low = term - (sum - q);
        if low != 0.0 {
            high.push(sum);
            q = low;
        } else {
            q = sum;
        }
    }
    let mut out = Vec::with_capacity(e.len());
    for &term in high.iter().rev() {
        let sum = term + q;
        let low = q - (sum - term);
        if low != 0.0 {
            out.push(low);
        }
        q = sum;
    }
    if q != 0.0 {
        out.push(q);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn far_translations_cancel_exactly() {
        let far = 2.0_f64.powi(53);
        let turn = Placement3::rotate_z_then_translate(0.3, 0.0, 0.0, 0.0);
        let a = Chain(alloc::vec![Placement3::translate(far, 0.0, 0.0), turn]);
        // An exact composition merges; a rounding one does not.
        assert_eq!(a.len(), 2);
        let mut merged = Chain::default();
        merged.push(Placement3::translate(far, 0.0, 0.0));
        merged.push(Placement3::translate(2.0, 0.0, 0.0));
        assert_eq!(merged.len(), 1);
        merged.push(Placement3::translate(1.0, 0.0, 0.0));
        assert_eq!(merged.len(), 2);
        merged.push(turn);
        merged.push(Placement3::translate(1.0, 0.0, 0.0));
        assert_eq!(merged.len(), 4);
        let b = a.then(Placement3::translate(1.0, 0.0, 0.0));
        let relative = a.relative(&b);
        assert_eq!(relative, Placement3::translate(1.0, 0.0, 0.0));
        // A point one past the far origin, which a frame composed out to
        // the world could not hold.
        let back = Chain(alloc::vec![Placement3::translate(-far, 0.0, 0.0)]);
        let there = back.and(&Chain(alloc::vec![Placement3::translate(far, 0.5, 0.0)]));
        assert_eq!(there.local([0.0; 3], true), [0.0, -0.5, 0.0]);
        let (normal, distance) = there.plane([0.0, 1.0, 0.0], 2.0);
        assert_eq!((normal, distance), ([0.0, 1.0, 0.0], 1.5));
    }

    #[test]
    fn expansions_round_correctly() {
        let (tiny, big) = (2.0_f64.powi(-53), 2.0_f64.powi(53));
        let of = |terms: &[f64]| Exact(terms.to_vec());
        // Past the midpoint between 2^53 and 2^53 + 2 by a hair: up.
        assert_eq!(of(&[tiny, 1.0, big]).round(), big + 2.0);
        assert_eq!(of(&[-tiny, -1.0, -big]).round(), -(big + 2.0));
        // On it: to the even neighbour; just short of it: down.
        assert_eq!(of(&[1.0, big]).round(), big);
        assert_eq!(of(&[1.0, big + 2.0]).round(), big + 4.0);
        assert_eq!(of(&[-tiny, 1.0, big]).round(), big);
        assert_eq!(of(&[-tiny, -1.0, -big]).round(), -(big + 2.0));
        assert_eq!(of(&[tiny, -1.0, -big]).round(), -big);
        // Through a chain of translations the chain cannot merge.
        let chain = Chain(alloc::vec![
            Placement3::translate(big, 0.0, 0.0),
            Placement3::translate(1.0, 0.0, 0.0),
            Placement3::translate(tiny, 0.0, 0.0),
        ]);
        assert_eq!(Chain::default().relative(&chain).rows[0][3], big + 2.0);
    }

    #[test]
    fn huge_values_round_correctly() {
        // A hair past the midpoint above each, which summing from the least
        // rounds onto the midpoint and then to the even neighbour.
        // Each with an even significand, so that the tie goes to it.
        for big in [
            4e302_f64,
            1e301_f64.next_up(),
            1e307_f64.next_up(),
            (f64::MAX / 4.0).next_down(),
        ] {
            let half = (big.next_up() - big) / 2.0;
            let hair = half * 2.0_f64.powi(-60);
            let exact = Exact(alloc::vec![hair, half, big]);
            assert_eq!(exact.round(), big.next_up(), "{big:e}");
        }
    }

    #[test]
    fn subnormals_round_to_themselves() {
        for bits in [1_u64, 2, 3, 5, 0x000f_ffff_ffff_ffff] {
            let value = f64::from_bits(bits);
            assert_eq!(Exact::of(value).round(), value, "{bits}");
            assert_eq!(Exact::of(-value).round(), -value, "{bits}");
        }
    }

    #[test]
    fn placements_cancel_their_rigid_inverses() {
        let far = 2.0_f64.powi(53);
        let turned = |x, y, z| {
            Placement3::rotate_x_then_translate(0.2, 0.0, 0.0, 0.0)
                * Placement3::rotate_y_then_translate(0.3, 0.0, 0.0, 0.0)
                * Placement3::rotate_z_then_translate(0.4, x, y, z)
        };
        for placement in [turned(far, -far, far), turned(1.0, 2.0, 3.0)] {
            let inverse = rigid_inverse(placement);
            for pair in [[inverse, placement], [placement, inverse]] {
                let mut chain = Chain::default();
                pair.into_iter().for_each(|p| chain.push(p));
                assert_eq!(chain.len(), 0);
            }
            // Over what the placement placed, the pair leaves it where it
            // was, exactly.
            let mut chain = Chain::default();
            chain.push(inverse);
            let placed = chain.and(&Chain(alloc::vec![
                placement,
                Placement3::translate(1.0, 0.0, 0.0)
            ]));
            assert_eq!(placed.local([0.0; 3], true), [-1.0, 0.0, 0.0]);
        }
    }

    #[test]
    fn turns_taken_back_exactly() {
        // A turn its transpose does not exactly invert.
        let c = core::f64::consts::FRAC_1_SQRT_2;
        let turn = Placement3::from_axes([c, c, 0.0], [-c, c, 0.0], [0.0, 0.0, 1.0], [0.0; 3]);
        let chain = Chain(alloc::vec![turn]);
        assert_eq!(chain.map(&chain, [1.0, 0.0, 0.0], true), [1.0, 0.0, 0.0]);
        assert_eq!(chain.relative(&chain), Placement3::IDENTITY);
        let moved = chain.then(Placement3::translate(1.0, 0.0, 0.0));
        assert_eq!(chain.map(&moved, [0.0; 3], true), [1.0, 0.0, 0.0]);
        // Out to the world and back through the exact inverse.
        let p = [3.0, -2.0, 1.0];
        let world = apply(&chain.0, exact(p), true);
        assert_eq!(round(unapply(&chain.0, world, true)), p);
    }

    #[test]
    fn expansions_hold_sums_exactly() {
        let big = Exact::of(2.0_f64.powi(60));
        let sum = big
            .plus(&Exact::of(1.0))
            .plus(&Exact::of(-(2.0_f64.powi(60))));
        assert_eq!(sum.round(), 1.0);
        let product = Exact::of(0.1).times(3.0).plus(&Exact::of(0.1).times(-3.0));
        assert_eq!(product.round(), 0.0);
    }
}
