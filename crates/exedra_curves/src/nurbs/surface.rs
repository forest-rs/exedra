// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Tensor products of two spline bases. Work stays in homogeneous coordinates
//! until both parameters have been evaluated.

use super::{
    NurbsError, de_boor_levels, rational, span_at, validate_axis, validate_controls, with_scratch,
};
use crate::{NurbsCurve, WeightedPoint};
use alloc::vec::Vec;
use core::fmt;

type H = WeightedPoint<3>;

mod restrict;
mod revolution;

/// A checked tensor-product B-spline in 3D. Controls and optional weights
/// run along V first, at offset `u * dimensions()[1] + v`.
///
/// U and V are independent knot parameters. Coincident boundary controls,
/// repeated knots and singular points are allowed. A net by itself says
/// nothing about trim loops, periodic identification or a solid's orientation.
#[derive(Clone, Debug, PartialEq)]
pub struct NurbsSurface {
    orders: [u32; 2],
    knots: [Vec<f64>; 2],
    points: Vec<[f64; 3]>,
    weights: Option<Vec<f64>>,
}

/// Invalid tensor-product data.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NurbsSurfaceError {
    /// Invalid order, knots or domain in U.
    U(NurbsError),
    /// Invalid order, knots or domain in V.
    V(NurbsError),
    /// The two knot vectors imply a different number of controls.
    Size {
        /// Required control counts along U and V.
        dimensions: [usize; 2],
        /// Actual number of points.
        points: usize,
    },
    /// A control point or weight failed validation. Indices are flat offsets.
    Controls(NurbsError),
}

impl fmt::Display for NurbsSurfaceError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::U(e) => write!(f, "U axis: {e}"),
            Self::V(e) => write!(f, "V axis: {e}"),
            Self::Size {
                dimensions: [u, v],
                points,
            } => write!(f, "{points} points for a {u} by {v} net"),
            Self::Controls(e) => e.fmt(f),
        }
    }
}
impl core::error::Error for NurbsSurfaceError {}

/// Position and derivatives in the original knot parameters. The partials
/// may be zero or parallel, for example at a pole.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfacePartials {
    /// Surface position.
    pub point: [f64; 3],
    /// U tangent.
    pub du: [f64; 3],
    /// V tangent.
    pub dv: [f64; 3],
    /// Second U derivative.
    pub duu: [f64; 3],
    /// Mixed derivative.
    pub duv: [f64; 3],
    /// Second V derivative.
    pub dvv: [f64; 3],
}

impl NurbsSurface {
    /// Build a net using degrees plus one and expanded knot vectors in
    /// `[U, V]` order. Each axis has `knots.len() - order` controls.
    /// Omit the weights for a polynomial surface.
    ///
    /// # Errors
    /// Both axes and all controls must satisfy the same requirements as
    /// [a curve](super::Nurbs::validate). A ragged or incomplete net is invalid.
    pub fn new(
        orders: [u32; 2],
        knots: [Vec<f64>; 2],
        points: Vec<[f64; 3]>,
        weights: Option<Vec<f64>>,
    ) -> Result<Self, NurbsSurfaceError> {
        let surface = Self {
            orders,
            knots,
            points,
            weights,
        };
        let dimensions = surface.dimensions();
        for (i, wrap) in [NurbsSurfaceError::U, NurbsSurfaceError::V]
            .into_iter()
            .enumerate()
        {
            validate_axis(orders[i], &surface.knots[i], dimensions[i]).map_err(wrap)?;
            if surface.knots[i][orders[i] as usize - 1] >= surface.knots[i][dimensions[i]] {
                return Err(wrap(NurbsError::EmptyDomain));
            }
        }
        if dimensions[0].checked_mul(dimensions[1]) != Some(surface.points.len()) {
            return Err(NurbsSurfaceError::Size {
                dimensions,
                points: surface.points.len(),
            });
        }
        validate_controls(&surface.points, surface.weights())
            .map_err(NurbsSurfaceError::Controls)?;
        Ok(surface)
    }

    /// U and V orders.
    #[must_use]
    pub fn orders(&self) -> [u32; 2] {
        self.orders
    }

    /// Expanded knot vectors, U first.
    #[must_use]
    pub fn knots(&self) -> [&[f64]; 2] {
        self.knots.each_ref().map(Vec::as_slice)
    }

    /// Number of controls along each axis.
    #[must_use]
    pub fn dimensions(&self) -> [usize; 2] {
        core::array::from_fn(|i| self.knots[i].len().saturating_sub(self.orders[i] as usize))
    }

    /// Original control points in U rows, V varying fastest.
    #[must_use]
    pub fn points(&self) -> &[[f64; 3]] {
        &self.points
    }

    /// Original weights in control order, if supplied.
    #[must_use]
    pub fn weights(&self) -> Option<&[f64]> {
        self.weights.as_deref()
    }

    /// Closed parameter intervals `[[u_min, u_max], [v_min, v_max]]`.
    #[must_use]
    pub fn domain(&self) -> [[f64; 2]; 2] {
        let counts = self.dimensions();
        core::array::from_fn(|i| {
            [
                self.knots[i][self.orders[i] as usize - 1],
                self.knots[i][counts[i]],
            ]
        })
    }

    fn span(&self, axis: usize, t: f64) -> Option<Span<'_>> {
        let knots = self.knots[axis].as_slice();
        let order = self.orders[axis] as usize;
        if !(knots[order - 1] <= t && t <= knots[knots.len() - order]) {
            return None;
        }
        Some(Span {
            knots,
            k: span_at(knots, order, t),
            t,
            order,
        })
    }

    fn load(&self, index: usize, step: usize, row: &mut [H]) {
        for (i, slot) in row.iter_mut().enumerate() {
            let j = index + i * step;
            *slot = H::new(self.points[j], self.weights.as_ref().map_or(1., |w| w[j]));
        }
    }

    /// Hold U fixed and extract the rational curve along V. Preserves
    /// the V knots and order without fitting or sampling. At a clamped
    /// U endpoint the original points and weights are copied exactly.
    /// Other sections incur floating-point rounding. Uses the same
    /// one-sided limits as [`Self::evaluate`]. Returns `None` outside the
    /// U domain or when the resulting controls are unrepresentable.
    #[must_use]
    pub fn iso_u(&self, u: f64) -> Option<NurbsCurve> {
        self.isocurve(0, u)
    }

    /// Hold V fixed and extract the curve along U. See [`Self::iso_u`]
    /// for the corresponding operation and limits on the other axis.
    #[must_use]
    pub fn iso_v(&self, v: f64) -> Option<NurbsCurve> {
        self.isocurve(1, v)
    }

    fn isocurve(&self, fixed: usize, t: f64) -> Option<NurbsCurve> {
        let span = self.span(fixed, t)?;
        let varying = 1 - fixed;
        let dims = self.dimensions();
        let steps = [dims[1], 1];
        let count = dims[varying];
        // At a clamped end a single basis function is one. Avoid even
        // the round trip through homogeneous coordinates on this row.
        let end = if span.knots[0] == t {
            Some(0)
        } else if span.knots.last() == Some(&t) {
            Some(dims[fixed] - 1)
        } else {
            None
        };
        if let Some(end) = end {
            let indices = (0..count).map(|i| end * steps[fixed] + i * steps[varying]);
            return NurbsCurve::new(
                self.orders[varying],
                self.knots[varying].clone(),
                indices.clone().map(|j| self.points[j]).collect(),
                self.weights().map(|w| indices.map(|j| w[j]).collect()),
            )
            .ok();
        }
        let mut points = Vec::with_capacity(count);
        let mut weights = self.weights.as_ref().map(|_| Vec::with_capacity(count));
        with_scratch(span.order, |row| {
            for i in 0..count {
                let index = span.first() * steps[fixed] + i * steps[varying];
                self.load(index, steps[fixed], row);
                let h = span.value(row);
                if let Some(w) = &mut weights {
                    w.push(h.weight);
                    points.push(h.point());
                } else {
                    points.push(h.weighted);
                }
            }
        });
        NurbsCurve::new(
            self.orders[varying],
            self.knots[varying].clone(),
            points,
            weights,
        )
        .ok()
    }

    /// Position inside the closed domain, or `None` outside it or on arithmetic
    /// overflow. Interior knots use right limits and the upper bounds use left
    /// limits. Only the active control block is read. Orders summing to at most
    /// 16 need no heap scratch.
    #[must_use]
    pub fn evaluate(&self, uv: [f64; 2]) -> Option<[f64; 3]> {
        let u = self.span(0, uv[0])?;
        let v = self.span(1, uv[1])?;
        let stride = self.dimensions()[1];
        let point = with_scratch(u.order + v.order, |scratch| {
            let (rows, row) = scratch.split_at_mut(u.order);
            for (i, h) in rows.iter_mut().enumerate() {
                self.load((u.first() + i) * stride + v.first(), 1, row);
                *h = v.value(row);
            }
            u.value(rows).point()
        });
        point.iter().all(|x| x.is_finite()).then_some(point)
    }

    /// Position and first and second derivatives on the same one-sided spans
    /// as [`Self::evaluate`]. Returns `None` outside the domain or if any
    /// component is nonfinite. Uses `3 * u_order + v_order` homogeneous
    /// scratch points, on the stack up to 16.
    #[must_use]
    pub fn evaluation(&self, uv: [f64; 2]) -> Option<SurfacePartials> {
        let u = self.span(0, uv[0])?;
        let v = self.span(1, uv[1])?;
        let stride = self.dimensions()[1];
        with_scratch(3 * u.order + v.order, |scratch| {
            let (rows, rest) = scratch.split_at_mut(u.order);
            let (dv, rest) = rest.split_at_mut(u.order);
            let (dvv, row) = rest.split_at_mut(u.order);
            for i in 0..u.order {
                self.load((u.first() + i) * stride + v.first(), 1, row);
                [rows[i], dv[i], dvv[i]] = v.jet(row);
            }
            let [h, hu, huu] = u.jet(rows);
            let [hv, huv, _] = u.jet(dv);
            let hvv = u.value(dvv);
            let a = rational(h, hu, huu);
            let b = rational(h, hv, hvv);
            let duv = core::array::from_fn(|i| {
                (huv.weighted[i]
                    - huv.weight * a.point[i]
                    - hu.weight * b.first[i]
                    - hv.weight * a.first[i])
                    / h.weight
            });
            let result = SurfacePartials {
                point: a.point,
                du: a.first,
                dv: b.first,
                duu: a.second,
                duv,
                dvv: b.second,
            };
            [
                result.point,
                result.du,
                result.dv,
                result.duu,
                duv,
                result.dvv,
            ]
            .iter()
            .flatten()
            .all(|x| x.is_finite())
            .then_some(result)
        })
    }
}

struct Span<'a> {
    knots: &'a [f64],
    k: usize,
    t: f64,
    order: usize,
}

impl Span<'_> {
    fn first(&self) -> usize {
        self.k + 1 - self.order
    }

    fn value(&self, d: &mut [H]) -> H {
        de_boor_levels(self.knots, self.k, d, self.order - 1, |_| self.t)
    }

    // At level r, the derivative of each blossom with r copies of t
    // is r times the divided difference of its two parents. Only the
    // last two levels are needed for both derivatives.
    fn jet(&self, d: &mut [H]) -> [H; 3] {
        let p = self.order - 1;
        let k = self.k;
        let knots = self.knots;
        let width = knots[k + 1] - knots[k];
        let (a, b, second) = if p == 1 {
            (d[0], d[1], H::ZERO)
        } else {
            de_boor_levels(knots, k, d, p - 2, |_| self.t);
            let (l, m, r) = (d[p - 2], d[p - 1], d[p]);
            let left = knots[k + 1] - knots[k - 1];
            let right = knots[k + 2] - knots[k];
            let a = H::lerp(l, m, (self.t - knots[k - 1]) / left);
            let b = H::lerp(m, r, (self.t - knots[k]) / right);
            let diff = H::minus(H::minus(r, m).divided(right), H::minus(m, l).divided(left));
            (
                a,
                b,
                H::times(diff.divided(width), p as f64 * (p - 1) as f64),
            )
        };
        [
            H::lerp(a, b, (self.t - knots[k]) / width),
            H::times(H::minus(b, a).divided(width), p as f64),
            second,
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Nurbs;
    use alloc::vec;

    fn close(a: [f64; 3], b: [f64; 3]) {
        for (x, y) in a.into_iter().zip(b) {
            assert!((x - y).abs() < 1e-9 * (1. + y.abs()), "{a:?} != {b:?}");
        }
    }

    #[test]
    fn clamped_sections_preserve_original_controls_exactly() {
        let points = vec![[0.1; 3], [0.2; 3], [0.3; 3], [0.4; 3]];
        let weights = vec![3., 3., 3., 3.];
        let s = NurbsSurface::new(
            [2, 2],
            [vec![1., 1., 2., 2.], vec![-1., -1., 3., 3.]],
            points.clone(),
            Some(weights),
        )
        .unwrap();
        assert_eq!(s.iso_u(1.).unwrap().points(), &points[..2]);
        assert_eq!(s.iso_u(2.).unwrap().points(), &points[2..]);
        assert_eq!(s.iso_v(-1.).unwrap().points(), &[points[0], points[2]]);
        assert_eq!(s.iso_v(3.).unwrap().points(), &[points[1], points[3]]);
        assert_eq!(s.iso_v(3.).unwrap().weights().unwrap(), &[3., 3.]);
    }

    #[test]
    fn mixed_partial_on_a_bilinear_saddle_uses_knot_units() {
        let s = NurbsSurface::new(
            [2, 2],
            [vec![1., 1., 3., 3.], vec![-1., -1., 3., 3.]],
            vec![[0.; 3], [0., 4., 0.], [2., 0., 0.], [2., 4., 8.]],
            None,
        )
        .unwrap();
        let e = s.evaluation([2., 2.]).unwrap();
        assert_eq!(e.point, [1., 3., 3.]);
        assert_eq!(e.du, [1., 0., 3.]);
        assert_eq!(e.dv, [0., 1., 1.]);
        assert_eq!(e.duv, [0., 0., 1.]);
        assert_eq!([e.duu, e.dvv], [[0.; 3]; 2]);
        assert_eq!(s.evaluate([3., 3.]), Some([2., 4., 8.]));
        assert!(s.iso_u(0.).is_none());
        assert!(s.iso_v(f64::NAN).is_none());
        assert_eq!(s.iso_u(1.).unwrap().weights(), None);
        assert_eq!(s.iso_v(2.).unwrap().view().evaluate(2.), e.point);
        assert!(s.evaluate([0., 0.]).is_none());
        assert!(s.evaluation([2., f64::NAN]).is_none());
    }

    #[test]
    fn nonuniform_rational_net_matches_independent_curve_slices() {
        let knots = vec![0., 0., 0., 0., 0.25, 0.25, 0.25, 0.8, 1., 1., 1., 1.];
        let points: Vec<_> = (0..8)
            .map(|i| [f64::from(i), f64::from(i % 3), 0.])
            .collect();
        let weights = [1., 2., 0.5, 1., 3., 0.7, 1.2, 1.];
        let curve = Nurbs {
            order: 4,
            knots: &knots,
            points: &points,
            weights: Some(&weights),
        }
        .validate()
        .unwrap();
        // Doubling the weights on the V=1 edge gives z(u,v) = x(u) * 2v/(1+v).
        let s = NurbsSurface::new(
            [4, 2],
            [knots.clone(), vec![0., 0., 1., 1.]],
            points
                .iter()
                .flat_map(|&[x, y, _]| [[x, y, 0.], [x, y, x]])
                .collect(),
            Some(weights.iter().flat_map(|&w| [w, w * 2.]).collect()),
        )
        .unwrap();
        for u in [0., 0.1, 0.25, 0.4, 0.8, 0.84, 1.] {
            let c = curve.evaluation(u);
            for v in [0., 0.4, 1.] {
                let e = s.evaluation([u, v]).unwrap();
                let along_v = s.iso_u(u).unwrap();
                let along_u = s.iso_v(v).unwrap();
                assert_eq!(along_u.knots(), s.knots()[0]);
                assert_eq!(along_v.knots(), s.knots()[1]);
                let a = along_u.view().evaluation(u);
                let b = along_v.view().evaluation(v);
                close(a.point, e.point);
                close(b.point, e.point);
                close(a.first, e.du);
                close(b.first, e.dv);
                close(a.second, e.duu);
                close(b.second, e.dvv);
                let t = 2. * v / (1. + v);
                let dt = 2. / ((1. + v) * (1. + v));
                for (a, b) in [(e.point, c.point), (e.du, c.first), (e.duu, c.second)] {
                    close(a, [b[0], b[1], t * b[0]]);
                }
                close(e.point, s.evaluate([u, v]).unwrap());
                close(e.dv, [0., 0., dt * c.point[0]]);
                close(e.dvv, [0., 0., -2. * dt * c.point[0] / (1. + v)]);
                close(e.duv, [0., 0., dt * c.first[0]]);
            }
        }
    }

    #[test]
    fn check_both_axes_and_the_complete_net_before_evaluation() {
        let knots = || vec![0., 0., 1., 1.];
        let make = |v, n, w| NurbsSurface::new([2, 2], [knots(), v], vec![[0.; 3]; n], w);
        assert!(matches!(
            make(vec![], 4, None),
            Err(NurbsSurfaceError::V(_))
        ));
        assert!(matches!(
            make(vec![0., 1., 1., 2.], 4, None),
            Err(NurbsSurfaceError::V(NurbsError::EmptyDomain))
        ));
        assert!(matches!(
            make(knots(), 3, None),
            Err(NurbsSurfaceError::Size { .. })
        ));
        assert!(matches!(
            make(knots(), 4, Some(vec![1., 1., 1., 0.])),
            Err(NurbsSurfaceError::Controls(NurbsError::Weight { index: 3 }))
        ));
    }

    #[test]
    fn rational_window_keeps_knot_coordinates_and_mixed_derivatives() {
        let s = NurbsSurface::new(
            [4, 3],
            [
                vec![-2., -2., -2., -2., -1., 1., 1., 4., 4., 4., 4.],
                vec![0., 1., 2., 3., 4., 5., 6., 7.],
            ],
            (0..35)
                .map(|i| [(i / 5) as f64, (i % 5) as f64, (i * i % 11) as f64])
                .collect(),
            Some((0..35).map(|i| 1. + (i % 3) as f64).collect()),
        )
        .unwrap();
        for domain in [
            s.domain(),
            [[-1.75, 2.5], [2.25, 4.75]],
            [[-1., 1.], [3., 4.]],
            [[1., 2.], [3.2, 3.3]],
            [[-1., 1.0_f64.next_up()], [2.5, 5.]],
        ] {
            let cut = s.restrict(domain).unwrap();
            assert_eq!(cut.domain(), domain);
            assert!(cut.weights().is_some());
            for i in 0..=12 {
                for j in 0..=12 {
                    let uv = core::array::from_fn(|k| {
                        let [a, b] = domain[k];
                        a + (b - a) * ([i, j][k] as f64 / 12.)
                    });
                    let x = s.evaluation(uv).unwrap();
                    let y = cut.evaluation(uv).unwrap();
                    close(x.point, y.point);
                    if i > 0 && i < 12 && j > 0 && j < 12 && uv[0] != 1. {
                        close(x.duv, y.duv);
                    }
                }
            }
        }
    }

    #[test]
    fn jump_keeps_the_limit_on_the_retained_side() {
        let s = NurbsSurface::new(
            [2, 2],
            [vec![0., 0., 1., 1., 2., 2.], vec![0., 0., 1., 1.]],
            (0..8)
                .map(|i| [(i / 2) as f64, (i % 2) as f64, 0.])
                .collect(),
            None,
        )
        .unwrap();
        let cut = |u| s.restrict([u, [0., 1.]]);
        assert_eq!(
            cut([0., 1.]).unwrap().evaluate([1., 0.]),
            Some([1., 0., 0.])
        );
        assert_eq!(
            cut([1., 2.]).unwrap().evaluate([1., 0.]),
            Some([2., 0., 0.])
        );
        for u in [[1., 1.], [1., 0.], [-1., 1.], [1., 3.], [f64::NAN, 1.]] {
            assert!(cut(u).is_none());
        }
    }
}
