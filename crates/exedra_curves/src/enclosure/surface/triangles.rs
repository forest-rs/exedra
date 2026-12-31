// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Pointwise error of a triangulated rectangle across knot cells.

use super::{Control, EnclosureScratch, Error, I, NurbsSurface, Piece, alpha, pieces};
use crate::enclosure::checked;
use core::array::from_fn;

type Point = [I; 3];

impl Piece<'_> {
    fn fractions(self, [a, b]: [f64; 2], order: usize, domain_end: f64) -> Result<[I; 2], Error> {
        let I { lo, hi } = self.parameter;
        // A full-multiplicity interior knot can have a different value
        // on the right, outside the preceding span's Bezier hull.
        if hi < domain_end && hi == self.knots[self.index + order] {
            return Err(Error::InvalidInput);
        }
        Ok([alpha(I::p(lo), a, b)?, alpha(I::p(hi), a, b)?])
    }

    // The ith Bezier control on [a,b] uses degree-i copies of a followed
    // by i copies of b in the blossom. Visit the controls backwards so
    // each new prefix needs just one more de Boor level at a. Finish at
    // b in scratch to keep the same order of outward-rounded operations.
    fn bezier_row(
        self,
        prefix: &mut [Control],
        work: &mut [Control],
        [a, b]: [I; 2],
        mut emit: impl FnMut(usize, Control),
        admit: &mut impl FnMut() -> bool,
    ) -> Result<(), Error> {
        let n = prefix.len();
        let work = &mut work[..n];
        // A constant restriction has one blossom. Its outward
        // evaluation encloses every choice in the common interval.
        if a.lo == b.lo && a.hi == b.hi {
            let point = Self {
                parameter: a,
                ..self
            }
            .reduce(prefix, admit)?;
            for i in 0..n {
                charge(admit)?;
                emit(i, point);
            }
            return Ok(());
        }
        for r in 1..n {
            self.reduce_from(Some(prefix), work, r, b, admit)?;
            for level in r + 1..n {
                self.reduce_level(work, level, b, admit)?;
            }
            emit(n - r, work[n - 1]);
            self.reduce_level(prefix, r, a, admit)?;
        }
        emit(0, prefix[n - 1]);
        Ok(())
    }
}

fn charge(admit: &mut impl FnMut() -> bool) -> Result<(), Error> {
    admit().then_some(()).ok_or(Error::WorkLimit)
}

impl NurbsSurface {
    /// Bound pointwise position error on one parameter triangle.
    ///
    /// Supply knot coordinates and corresponding spatial vertices in the
    /// same order. Vertices may be sampled from adjacent patches. The bound
    /// compares the surface with affine interpolation of those vertices over
    /// the entire triangle, including any intervening knots. It does not
    /// check winding, degeneracy or connectivity.
    ///
    /// Use [`Self::triangle_pair_gap_upper`] for a rectangular cell with two
    /// triangles. Scratch capacity and work accounting are the same, plus
    /// up to four surface evaluations for the enclosing rectangle. Each
    /// evaluation requires admission and uses [`Self::evaluate`]'s scratch.
    ///
    /// # Errors
    /// Requires finite vertices, a bounding rectangle of positive width
    /// on both axes and the same conditions as [`Self::triangle_pair_gap_upper`].
    pub fn triangle_gap_upper(
        &self,
        uv: [[f64; 2]; 3],
        vertices: [[f64; 3]; 3],
        scratch: &mut EnclosureScratch,
        admit: impl FnMut() -> bool,
    ) -> Result<f64, Error> {
        self.vertex_gap_upper(uv, vertices, scratch, admit)
    }

    /// Bound position error on either triangulation of four parameter points.
    ///
    /// Supply knot coordinates and corresponding spatial vertices in the
    /// same order. The points need not form an axis-aligned rectangle.
    /// This bounds every triangle using three of the supplied vertices.
    /// Winding, connectivity and coverage are separate checks.
    ///
    /// When both triangles have the same bounding box, this gives the
    /// same bound as the maximum of two [individual checks](Self::triangle_gap_upper)
    /// while visiting the knot cells once. Otherwise the larger box can
    /// loosen the bound. For an axis-aligned cell prefer
    /// [the rectangle proof](Self::triangle_pair_gap_upper).
    ///
    /// # Errors
    /// Uses the same scratch and failure conditions as [an individual
    /// triangle](Self::triangle_gap_upper), applied to the combined box.
    pub fn quadrilateral_gap_upper(
        &self,
        uv: [[f64; 2]; 4],
        vertices: [[f64; 3]; 4],
        scratch: &mut EnclosureScratch,
        admit: impl FnMut() -> bool,
    ) -> Result<f64, Error> {
        self.vertex_gap_upper(uv, vertices, scratch, admit)
    }

    fn vertex_gap_upper<const N: usize>(
        &self,
        uv: [[f64; 2]; N],
        vertices: [[f64; 3]; N],
        scratch: &mut EnclosureScratch,
        mut admit: impl FnMut() -> bool,
    ) -> Result<f64, Error> {
        if !uv
            .iter()
            .flatten()
            .chain(vertices.iter().flatten())
            .all(|x| x.is_finite())
        {
            return Err(Error::InvalidInput);
        }
        let range = from_fn(|axis| {
            uv[1..].iter().fold([uv[0][axis]; 2], |[a, b], p| {
                [a.min(p[axis]), b.max(p[axis])]
            })
        });
        let [[u, v], [s, t]] = range;
        let mut corners = [[0.; 3]; 4];
        for (corner, p) in corners.iter_mut().zip([[u, s], [v, s], [v, t], [u, t]]) {
            charge(&mut admit)?;
            *corner = self.evaluate(p).ok_or(Error::InvalidInput)?;
        }
        let gap = self.triangle_pair_gap_upper(range, corners, scratch, admit)?;
        // The rectangle proof bounds S-B and adds |twist|/4 for the
        // bilinear interpolant B. This term also covers any triangle:
        // E[xy]-E[x]E[y] is a covariance under its barycentric weights.
        // Each coordinate in [0,1] has variance <= 1/4. The remaining
        // vertex residuals interpolate convexly, so take their maximum.
        let [a, b, c, d] = corners.map(|p| p.map(I::p));
        let mut residual = 0_f64;
        for ([x, y], p) in uv.into_iter().zip(vertices) {
            let x = alpha(I::p(x), u, v)?;
            let y = alpha(I::p(y), s, t)?;
            let delta: Point =
                from_fn(|k| a[k].lerp(b[k], x).lerp(d[k].lerp(c[k], x), y) - I::p(p[k]));
            residual = residual.max(checked(I::norm(delta))?.hi);
        }
        Ok(checked(I::p(gap) + I::p(residual))?.hi)
    }

    /// Bound the distance from a spline rectangle to either triangulation
    /// of four supplied points. Supply corners in perimeter order, starting
    /// at minimum U and V and moving first in increasing U.
    ///
    /// The rectangle `[[u_min,u_max], [v_min,v_max]]` must have positive
    /// widths. Interior knots split the proof internally. The triangles
    /// can cross those knots. Each triangle interpolates the supplied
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
    /// Refuses invalid inputs, jumps inside or at the upper bounds,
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
        for ([lo, hi], [a, b]) in range.into_iter().zip(self.domain()) {
            if !(a <= lo && lo < hi && hi <= b) {
                return Err(Error::InvalidInput);
            }
        }
        let [a, b, c, d] = corners.map(|p| p.map(I::p));
        // Keep the bilinear interpolant of the original four vertices.
        // Evaluate it at knot cuts without inserting any new mesh vertices.
        let [ku, kv] = self.knots();
        charge(&mut admit)?;
        let vs = pieces(kv, nv, range[1]);
        charge(&mut admit)?;
        let mut gap = 0_f64;
        for u in pieces(ku, nu, range[0]) {
            if u.parameter.lo == u.parameter.hi {
                continue;
            }
            let us = u.fractions(range[0], nu, self.domain()[0][1])?;
            for v in vs.clone() {
                if v.parameter.lo == v.parameter.hi {
                    continue;
                }
                charge(&mut admit)?;
                let ts = v.fractions(range[1], nv, self.domain()[1][1])?;
                let clipped = us.map(|x| {
                    ts.map(|y| from_fn(|k| a[k].lerp(b[k], x).lerp(d[k].lerp(c[k], x), y)))
                });
                let ends = [u, v].map(|p| [I::p(p.parameter.lo), I::p(p.parameter.hi)]);
                self.bezier_patch([u, v], ends, scratch, &mut admit)?;
                gap = gap.max(bilinear_gap(
                    &scratch.right[..count],
                    self.orders(),
                    clipped,
                    &mut admit,
                )?);
            }
        }
        // xy differs from its piecewise affine interpolant on either
        // diagonal by at most 1/4. All other terms interpolate exactly.
        let twist: Point = from_fn(|k| (a[k] - b[k]) + (c[k] - d[k]));
        Ok(checked(I::p(gap) + I::p(0.25) * I::norm(twist))?.hi)
    }

    pub(in crate::enclosure) fn bezier_patch(
        &self,
        [u, v]: [Piece<'_>; 2],
        [us, vs]: [[I; 2]; 2],
        scratch: &mut EnclosureScratch,
        admit: &mut impl FnMut() -> bool,
    ) -> Result<(), Error> {
        let [nu, nv] = self.orders().map(|n| n as usize);
        let stride = self.dimensions()[1];
        let row = &mut scratch.row;
        let columns = &mut scratch.left;
        let patch = &mut scratch.right;
        // Restrict each V curve, then each resulting U curve. The
        // positive homogeneous weights travel with the new controls.
        // Both orders are at least two, so the nu * nv scratch holds
        // two V rows. Reuse each intermediate U row in place.
        let (prefix, work) = row.split_at_mut(nv);
        for i in 0..nu {
            let start = (u.index + 1 - nu + i) * stride + (v.index + 1 - nv);
            for (k, slot) in prefix.iter_mut().enumerate() {
                charge(admit)?;
                *slot = Control {
                    point: self.points()[start + k].map(I::p),
                    weight: I::p(self.weights().map_or(1., |w| w[start + k])),
                };
            }
            v.bezier_row(
                prefix,
                work,
                vs,
                |j, control| columns[j * nu + i] = control,
                admit,
            )?;
        }
        for (j, column) in columns[..nu * nv].chunks_exact_mut(nu).enumerate() {
            u.bezier_row(
                column,
                row,
                us,
                |i, control| patch[i * nv + j] = control,
                admit,
            )?;
        }
        Ok(())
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
    fn shared_cubic_blossoms_match_independent_outward_evaluations() {
        let knots = [0., 0., 0., 0., 0.4, 0.8, 1., 1., 1., 1.];
        let span = pieces(&knots, 4, [0.5, 0.7]).next().unwrap();
        let ends = [I::p(0.5), I { lo: 0.69, hi: 0.7 }];
        let row = [0.75, 1., 1.5, 2.].map(|w| Control {
            point: [w, 1. - w, w * w].map(I::p),
            weight: I::p(w),
        });
        let mut controls = [Control::ZERO; 4];
        let mut shared = row.len();
        let mut prefix = row;
        span.bezier_row(
            &mut prefix,
            &mut [Control::ZERO; 4],
            ends,
            |i, p| controls[i] = p,
            &mut || {
                shared += 1;
                true
            },
        )
        .unwrap();
        let bounds = |c: Control| {
            [c.point[0], c.point[1], c.point[2], c.weight].map(|x| [x.lo.to_bits(), x.hi.to_bits()])
        };
        let mut separate = 0;
        for (i, control) in controls.into_iter().enumerate() {
            let mut reference = row;
            separate += row.len();
            for r in 1..row.len() {
                let parameter = ends[usize::from(r >= row.len() - i)];
                span.reduce_level(&mut reference, r, parameter, &mut || {
                    separate += 1;
                    true
                })
                .unwrap();
            }
            assert_eq!(bounds(control), bounds(reference[3]));
        }
        assert!(shared < separate);
    }

    #[test]
    fn a_fixed_coordinate_reuses_a_single_outward_evaluation() {
        let knots = [0., 0., 0., 1., 1., 1.];
        let span = pieces(&knots, 3, [0.5, 0.5]).next().unwrap();
        let row = [1., 2., 3.].map(|x| Control {
            point: [I::p(x); 3],
            weight: I::p(x),
        });
        let mut cost = 0;
        let mut output = [Control::ZERO; 3];
        let mut prefix = row;
        span.bezier_row(
            &mut prefix,
            &mut [Control::ZERO; 3],
            [span.parameter; 2],
            |i, p| output[i] = p,
            &mut || {
                cost += 1;
                true
            },
        )
        .unwrap();
        assert_eq!(cost, 9); // Both interval ends for three rational blends, then three writes.
        let mut prefix = row;
        for c in output {
            assert!(c.point[0].contains(I::p(2.25)));
            assert!(c.weight.contains(I::p(2.)));
        }
        assert_eq!(
            span.bezier_row(
                &mut prefix,
                &mut [Control::ZERO; 3],
                [span.parameter; 2],
                |_, _| {},
                &mut || {
                    cost -= 1;
                    cost > 0
                }
            ),
            Err(Error::WorkLimit)
        );
    }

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
    fn a_transition_triangle_includes_the_shared_edge_displacement() {
        let s = NurbsSurface::new(
            [2, 2],
            [vec![0., 0., 1., 1.], vec![0., 0., 1., 1.]],
            vec![[0., 0., 0.], [0., 1., 0.], [1., 0., 0.], [1., 1., 1.]],
            None,
        )
        .unwrap();
        let mut scratch = EnclosureScratch::new(4).unwrap();
        let uv = [[0., 0.], [1., 0.25], [0.4, 1.]];
        let mut xyz = uv.map(|p| s.evaluate(p).unwrap());
        xyz[2][2] += 0.5;
        let gap = s
            .triangle_gap_upper(uv, xyz, &mut scratch, || true)
            .unwrap();
        assert!((0.75..0.750000000001).contains(&gap));
        assert_eq!(
            s.triangle_gap_upper(uv, xyz, &mut scratch, || false),
            Err(Error::WorkLimit)
        );
        assert_eq!(
            s.triangle_gap_upper([[0.; 2]; 3], xyz, &mut scratch, || true),
            Err(Error::InvalidInput)
        );
    }

    fn rational_net() -> NurbsSurface {
        NurbsSurface::new(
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
        .unwrap()
    }

    #[test]
    fn skew_pair_crossing_a_knot_pays_for_one_box_and_keeps_both_residuals() {
        let s = rational_net();
        let mut scratch = EnclosureScratch::new(6).unwrap();
        let uv = [[2.9, -2.3], [3.1, -2.2], [3.1, -1.9], [2.9, -2.]];
        for displaced in [1, 3] {
            let mut xyz = uv.map(|p| s.evaluate(p).unwrap());
            xyz[displaced][2] += 0.5;
            let mut separate = 0;
            let [a, b] = [[0, 1, 2], [0, 2, 3]].map(|t| {
                s.triangle_gap_upper(t.map(|i| uv[i]), t.map(|i| xyz[i]), &mut scratch, || {
                    separate += 1;
                    true
                })
                .unwrap()
            });
            assert_eq!(a > b, displaced == 1);
            let mut shared = 0;
            let gap = s
                .quadrilateral_gap_upper(uv, xyz, &mut scratch, || {
                    shared += 1;
                    true
                })
                .unwrap();
            assert_eq!(gap, a.max(b));
            assert_eq!(2 * shared, separate);
            assert_eq!(
                s.quadrilateral_gap_upper(uv, xyz, &mut scratch, || {
                    shared -= 1;
                    shared > 0
                }),
                Err(Error::WorkLimit)
            );
        }
    }

    #[test]
    fn clipped_rational_cells_cover_both_diagonals_and_shared_vertices() {
        let s = rational_net();
        let mut scratch = EnclosureScratch::new(6).unwrap();
        for [a, b] in [[2., 3.], [3., 6.], [3.1, 3.4], [2.9, 3.1]] {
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
    }

    #[test]
    fn intervening_knots_are_proof_cuts_only() {
        let nodes = [0., 0.45, 0.45_f64.next_up(), 1.];
        let knots = vec![0., 0., nodes[1], nodes[2], 1., 1.];
        let surface = |bump| {
            NurbsSurface::new(
                [2, 2],
                [knots.clone(), knots.clone()],
                nodes
                    .into_iter()
                    .flat_map(|x| {
                        nodes.map(move |y| {
                            [
                                x,
                                y,
                                if x == nodes[2] && y == nodes[1] {
                                    bump
                                } else {
                                    0.
                                },
                            ]
                        })
                    })
                    .collect(),
                None,
            )
            .unwrap()
        };
        let corners = [[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.]];
        let mut scratch = EnclosureScratch::new(4).unwrap();
        let mut gap = |height| {
            surface(height)
                .triangle_pair_gap_upper([[0., 1.]; 2], corners, &mut scratch, || true)
                .unwrap()
        };
        assert!(gap(0.) < 1e-12);
        assert!((0.125..0.125000000001).contains(&gap(0.125)));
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
