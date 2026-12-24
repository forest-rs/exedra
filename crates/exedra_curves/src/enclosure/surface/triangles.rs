// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Pointwise error of a triangulated rectangle inside one knot cell.

use super::{Control, EnclosureScratch, Error, I, NurbsSurface, Piece, span_at};
use crate::enclosure::checked;
use core::array::from_fn;

type Point = [I; 3];

impl Piece<'_> {
    // The ith Bezier control on [a,b] is the blossom evaluated with
    // degree-i copies of a followed by i copies of b.
    fn bezier(
        self,
        row: &mut [Control],
        i: usize,
        admit: &mut impl FnMut() -> bool,
    ) -> Result<Control, Error> {
        let switch = row.len() - i;
        self.reduce_with(
            row,
            |r| {
                I::p(if r < switch {
                    self.parameter.lo
                } else {
                    self.parameter.hi
                })
            },
            admit,
        )
    }
}

fn charge(admit: &mut impl FnMut() -> bool) -> Result<(), Error> {
    admit().then_some(()).ok_or(Error::WorkLimit)
}

impl NurbsSurface {
    /// Bound the distance from a spline rectangle to either triangulation
    /// of four supplied points. Supply corners in perimeter order, starting
    /// at minimum U and V and moving first in increasing U.
    ///
    /// The rectangle `[[u_min,u_max], [v_min,v_max]]` must have positive
    /// widths and fit within one knot span in each direction. Subdivide at
    /// intervening knots first. Each triangle interpolates the supplied
    /// points affinely in knot coordinates. The bound covers every parameter
    /// pair and includes any discrepancy at the corners, for example from
    /// rounding positions or sharing vertices with adjacent faces.
    ///
    /// The query allocates nothing. Provide scratch sized for the **product**
    /// of the two orders. Work admission covers knot lookups, control loads,
    /// rational blends and products. A large bound is inconclusive. This
    /// measures position error alone, without checking orientation or topology.
    ///
    /// # Errors
    /// Refuses invalid inputs, interior knots, jumps at the upper bounds,
    /// insufficient scratch, denied work or unresolved arithmetic.
    pub fn triangle_pair_gap_upper(
        &self,
        range: [[f64; 2]; 2],
        corners: [[f64; 3]; 4],
        scratch: &mut EnclosureScratch,
        mut admit: impl FnMut() -> bool,
    ) -> Result<f64, Error> {
        if !corners.iter().flatten().all(|x| x.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let orders = self.orders().map(|n| n as usize);
        let [nu, nv] = orders;
        let count = nu.checked_mul(nv).ok_or(Error::Capacity)?;
        if scratch.row.len() < count {
            return Err(Error::Capacity);
        }
        let mut piece = |axis: usize| {
            let [lo, hi] = range[axis];
            let [a, b] = self.domain()[axis];
            if !(a <= lo && lo < hi && hi <= b) {
                return Err(Error::InvalidInput);
            }
            charge(&mut admit)?;
            let knots = self.knots()[axis];
            let n = orders[axis];
            let index = span_at(knots, n, lo);
            // An interior knot with full multiplicity has a different
            // right-hand value, outside this span's Bezier hull.
            if hi > knots[index + 1] || (hi < b && hi == knots[index + n]) {
                return Err(Error::InvalidInput);
            }
            Ok(Piece {
                knots,
                index,
                parameter: I { lo, hi },
            })
        };
        let (u, v) = (piece(0)?, piece(1)?);
        let stride = self.dimensions()[1];
        let row = &mut scratch.row;
        let columns = &mut scratch.left;
        let patch = &mut scratch.right;
        // Restrict each V curve, then each resulting U curve. The
        // positive homogeneous weights travel with the new controls.
        for i in 0..nu {
            let start = (u.index + 1 - nu + i) * stride + (v.index + 1 - nv);
            for j in 0..nv {
                for (k, slot) in row[..nv].iter_mut().enumerate() {
                    charge(&mut admit)?;
                    *slot = Control {
                        point: self.points()[start + k].map(I::p),
                        weight: I::p(self.weights().map_or(1., |w| w[start + k])),
                    };
                }
                columns[j * nu + i] = v.bezier(&mut row[..nv], j, &mut admit)?;
            }
        }
        for j in 0..nv {
            for i in 0..nu {
                for k in 0..nu {
                    charge(&mut admit)?;
                    row[k] = columns[j * nu + k];
                }
                patch[i * nv + j] = u.bezier(&mut row[..nu], i, &mut admit)?;
            }
        }
        let [a, b, c, d] = corners.map(|p| p.map(I::p));
        let gap = bilinear_gap(&patch[..count], self.orders(), [[a, d], [b, c]], &mut admit)?;
        // xy differs from its piecewise affine interpolant on either
        // diagonal by at most 1/4. All other terms interpolate exactly.
        let twist: Point = from_fn(|k| (a[k] - b[k]) + (c[k] - d[k]));
        Ok(checked(I::p(gap) + I::p(0.25) * I::norm(twist))?.hi)
    }
}

// Multiply the rational denominator by the bilinear interpolant and
// degree-elevate the numerator to match. Each coefficient uses at most
// four neighboring controls. In one direction the Bernstein product
// factors are (n-i)/n and i/n for order n. The common divisors cancel
// in the ratio. Positive denominator coefficients make the residual a
// convex combination of these coefficient ratios.
fn bilinear_gap(
    patch: &[Control],
    [nu, nv]: [u32; 2],
    corners: [[Point; 2]; 2],
    admit: &mut impl FnMut() -> bool,
) -> Result<f64, Error> {
    let mut gap = 0_f64;
    for i in 0..=nu {
        for j in 0..=nv {
            let mut sum = I::ZERO;
            let mut delta = [I::ZERO; 3];
            for (a, u) in [nu - i, i].into_iter().enumerate() {
                for (b, v) in [nv - j, j].into_iter().enumerate() {
                    if u == 0 || v == 0 {
                        continue;
                    }
                    charge(admit)?;
                    let p = patch[(i as usize - a) * nv as usize + (j as usize - b)];
                    let w = I::p(f64::from(u)) * I::p(f64::from(v)) * p.weight;
                    sum = sum + w;
                    for (k, x) in delta.iter_mut().enumerate() {
                        *x = *x + w * (p.point[k] - corners[a][b][k]);
                    }
                }
            }
            if checked(sum)?.lo <= 0. {
                return Err(Error::NumericLimit);
            }
            gap = gap.max(checked(I::norm(delta.map(|x| x / sum)))?.hi);
        }
    }
    Ok(gap)
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec;

    #[test]
    fn a_twisted_bilinear_patch_needs_the_diagonal_term() {
        let [a, b, c, d] = [[0., 0., 0.], [1., 0., 0.], [1., 1., 1.], [0., 1., 0.]];
        let net = NurbsSurface::new(
            [2, 2],
            [vec![0., 0., 1., 1.], vec![0., 0., 1., 1.]],
            vec![a, d, b, c],
            None,
        )
        .unwrap();
        let mut scratch = EnclosureScratch::new(4).unwrap();
        let gap = net
            .triangle_pair_gap_upper([[0., 1.]; 2], [a, b, c, d], &mut scratch, || true)
            .unwrap();
        // At the center xy = 1/4 and the two interpolants give 1/2 and 0.
        assert!((0.25..0.250000000001).contains(&gap));
        let corners = [a, b, [1., 1., 0.], d];
        let moved = net
            .triangle_pair_gap_upper([[0., 1.]; 2], corners, &mut scratch, || true)
            .unwrap();
        assert!((1.0..1.000000000001).contains(&moved));
        assert_eq!(
            net.triangle_pair_gap_upper([[0., 1.]; 2], corners, &mut scratch, || false),
            Err(Error::WorkLimit)
        );
        assert_eq!(
            net.triangle_pair_gap_upper(
                [[0., 1.]; 2],
                corners,
                &mut EnclosureScratch::new(3).unwrap(),
                || true
            ),
            Err(Error::Capacity)
        );
    }

    #[test]
    fn clipped_rational_cells_cover_both_diagonals_and_shared_vertices() {
        let s = NurbsSurface::new(
            [3, 2],
            [vec![2., 2., 2., 3., 6., 6., 6.], vec![-3., -3., 1., 1.]],
            vec![
                [0., 0., 0.],
                [0., 3., 1.],
                [1., 0., 2.],
                [1., 3., 4.],
                [3., 0., 3.],
                [3., 3., -1.],
                [4., 0., 0.],
                [4., 3., 0.],
            ],
            Some(vec![1., 0.9, 0.75, 1.25, 1., 2., 1.5, 1.]),
        )
        .unwrap();
        let mut scratch = EnclosureScratch::new(6).unwrap();
        for [a, b] in [[2., 3.], [3., 6.], [3.1, 3.4]] {
            let [c, d] = [-2.3, -1.9];
            let mut corners = [[a, c], [b, c], [b, d], [a, d]].map(|uv| s.evaluate(uv).unwrap());
            corners[1][2] += 0.002;
            let gap = s
                .triangle_pair_gap_upper([[a, b], [c, d]], corners, &mut scratch, || true)
                .unwrap();
            for i in 0..=16 {
                for j in 0..=16 {
                    let (u, v) = (f64::from(i) / 16., f64::from(j) / 16.);
                    let point = s.evaluate([a + (b - a) * u, c + (d - c) * v]).unwrap();
                    // Barycentric interpolants on the two triangulations.
                    for t in [u.min(v), (u + v - 1.).max(0.)] {
                        let weights = [1. - u - v + t, u - t, t, v - t];
                        let tri = from_fn(|k| (0..4).map(|l| weights[l] * corners[l][k]).sum());
                        assert!(exedra_math::distance_squared(tri, point) <= gap * gap);
                    }
                }
            }
        }
        assert_eq!(
            s.triangle_pair_gap_upper([[2.9, 3.1], [-1., 0.]], [[0.; 3]; 4], &mut scratch, || true),
            Err(Error::InvalidInput)
        );
    }

    #[test]
    fn a_jump_at_the_upper_corner_cannot_be_hidden_by_the_left_span() {
        let s = NurbsSurface::new(
            [2, 2],
            [vec![0., 0., 1., 1., 2., 2.], vec![0., 0., 1., 1.]],
            [0., 1., 5., 6.]
                .into_iter()
                .flat_map(|x| [[x, 0., 0.], [x, 1., 0.]])
                .collect(),
            None,
        )
        .unwrap();
        let mut scratch = EnclosureScratch::new(4).unwrap();
        assert_eq!(
            s.triangle_pair_gap_upper([[0., 1.]; 2], [[0.; 3]; 4], &mut scratch, || true),
            Err(Error::InvalidInput)
        );
        let corners = [[5., 0., 0.], [6., 0., 0.], [6., 1., 0.], [5., 1., 0.]];
        assert!(
            s.triangle_pair_gap_upper([[1., 2.], [0., 1.]], corners, &mut scratch, || true)
                .unwrap()
                < 1e-12
        );
    }
}
