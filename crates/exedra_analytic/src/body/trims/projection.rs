// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Continuous angular projection in the original spline parameter.

use super::{Curve, ParameterRange, Surface, TrimCurve, source::ProjectionSource};
use crate::geometry::{Nurbs, SourceBudget};
use alloc::{borrow::Cow, boxed::Box};
use core::f64::consts::{PI, TAU};
use exedra_curves::enclosure::{
    AngularDirection, EnclosureScratch, PreparedNurbsEnclosure, SourceRange,
};

/// A continuous projection bound to one spline, parameter range and support.
/// Construct with [`TrimCurve::from_projected_nurbs`].
#[derive(Clone, Debug, PartialEq)]
pub struct ProjectedSpline {
    pub(super) source: ProjectionSource,
    surface: Surface,
    extent: [[f64; 2]; 2],
    pub(super) speed: [f64; 2],
    graph: Option<Graph>,
    pub(crate) ordered_u: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Graph {
    Meridian(AngularDirection, f64),
    Diagonal([f64; 2], f64),
}

// The radial proof fixes the original axial height. Nearest projection
// on a cone would move that coordinate and invalidate the graph bound.
fn parameters(surface: &Surface, point: [f64; 3]) -> Option<[f64; 2]> {
    match surface {
        Surface::Torus(_) => surface.parameters(point),
        Surface::Cylinder(_) | Surface::Cone(_) => super::rim::parameters(point, surface.frame()),
        _ => None,
    }
}

fn near(angle: f64, center: f64) -> f64 {
    angle + TAU * libm::round((center - angle) / TAU)
}

// Each direction rectangle misses the origin. Its image is an arc shorter
// than pi with extrema at corners. Consecutive arcs share the direction of
// the common knot, so exactly one pair of periodic copies can overlap.
#[derive(Clone, Copy)]
struct Lift {
    last: [f64; 2],
    bounds: [f64; 2],
    minimum: f64,
}
impl Lift {
    fn new(start: f64) -> Self {
        Self {
            last: [start; 2],
            bounds: [start; 2],
            minimum: f64::INFINITY,
        }
    }
    fn extend(&mut self, [x, y]: [[f64; 2]; 2], scale: f64) -> Option<()> {
        // A lower bound on the norm also bounds the derivative of atan2.
        let minimum = x[0].max(-x[1]).max(y[0]).max(-y[1]);
        if minimum <= 0. {
            return None;
        }
        self.minimum = self.minimum.min(minimum);
        let guard = 1024. * f64::EPSILON * (scale / self.minimum).max(1.);
        let center = libm::atan2(y[0].midpoint(y[1]), x[0].midpoint(x[1]));
        let mut lo = center;
        let mut hi = center;
        for a in x {
            for b in y {
                let angle = near(libm::atan2(b, a), center);
                lo = lo.min(angle);
                hi = hi.max(angle);
            }
        }
        let mid = lo.midpoint(hi);
        let shift = near(mid, self.last[0].midpoint(self.last[1])) - mid;
        let lo = (lo + shift - guard).next_down();
        let hi = (hi + shift + guard).next_up();
        if hi - lo >= PI || hi < self.last[0] || lo > self.last[1] {
            return None;
        }
        self.last = [lo, hi];
        self.bounds = [lo.min(self.bounds[0]), hi.max(self.bounds[1])];
        // Keep one unambiguous branch for random-access evaluation.
        (self.bounds[1] - self.bounds[0] < TAU - 2. * guard).then_some(())
    }
}

impl TrimCurve {
    /// Project a full clamped spline after setting the two endpoint
    /// controls of its chart copy in canonical edge order.
    ///
    /// Use this to meet a shared seam on a torus, cone or cylinder.
    /// The spatial edge stays unchanged. Its maximum control displacement
    /// and the recomputed projection error must fit `max_gap` together.
    /// All angular, extent and speed bounds use the adjusted curve.
    ///
    /// Returns `None` for partial or unclamped curves, invalid replacement
    /// points or any failure of [`Self::from_projected_nurbs`].
    #[must_use]
    pub fn from_projected_nurbs_with_vertices(
        surface: &Surface,
        curve: &Curve,
        range: ParameterRange,
        vertices: [[f64; 3]; 2],
        max_gap: f64,
    ) -> Option<Self> {
        super::source::anchored(
            surface,
            curve,
            range,
            vertices,
            max_gap,
            Self::project_spline,
        )
    }

    /// Project a bounded spatial spline onto a cylinder, cone or ring torus
    /// at its original fractions. Angles start on their principal copies and
    /// may cross a branch cut or reverse. Adjust both turns independently
    /// on a torus. On a cylinder or cone, V is the original local height
    /// and the projected XY control bounds must exclude the axis.
    ///
    /// Prefer [`Self::from_revolved_nurbs`] for monotone cylinder or cone
    /// rims. Its stronger direction proof also handles longer sweeps.
    ///
    /// Checks the whole source against `max_gap` in model units. This proves
    /// correspondence only. It does not establish that a trim is simple,
    /// closes a loop or covers the support once.
    ///
    /// Returns `None` for an invalid tolerance, other geometry, inconclusive
    /// direction or distance bounds, a chart needing a full turn on either
    /// axis or exhaustion of the 65,536 control or 1,000,000 work limits.
    #[must_use]
    pub fn from_projected_nurbs(
        surface: &Surface,
        curve: &Curve,
        range: ParameterRange,
        max_gap: f64,
    ) -> Option<Self> {
        let trim = Self::project_spline(surface, Cow::Borrowed(curve), range, max_gap)?;
        (trim.correspondence_bound(surface, curve, range)? <= max_gap).then_some(trim)
    }

    fn project_spline(
        surface: &Surface,
        curve: Cow<'_, Curve>,
        range: ParameterRange,
        max_gap: f64,
    ) -> Option<Self> {
        let Curve::Nurbs(n) = curve.as_ref() else {
            return None;
        };
        let radius = match surface {
            Surface::Torus(t) => t.major_radius(),
            Surface::Cylinder(c) => c.radius(),
            Surface::Cone(c) => c.radius(),
            _ => return None,
        };
        if !max_gap.is_finite() || max_gap < 0. {
            return None;
        }
        let mut budget = SourceBudget::default();
        let source = PreparedNurbsEnclosure::prepare(
            n.curve().view(),
            SourceRange {
                parameters: range.bounds(),
                reversed: false,
            },
            budget.source(&curve)?,
        )
        .ok()?;
        let order = source.order();
        let frame = surface.frame();
        let start = parameters(surface, n.curve().view().evaluate(range.bounds()[0]))?;
        let scale = frame
            .rows
            .iter()
            .map(|r| r[3])
            .chain(n.curve().points().iter().flatten().copied())
            .map(f64::abs)
            .fold(radius, f64::max)
            * f64::from(n.curve().order());
        let mut admit = || budget.enclosure();
        let width = if matches!(surface, Surface::Torus(_)) {
            order.checked_mul(2)? - 1
        } else {
            order
        };
        let mut scratch = EnclosureScratch::new(width).ok()?;
        let graph;
        let (extent, divisors, gap) = if let Surface::Torus(t) = surface {
            let mut lifts = Some(start.map(Lift::new));
            let mut gap = 0_f64;
            let mut ordered = true;
            let mut meridian = None;
            source
                .torus_spans(
                    t.frame(),
                    [t.major_radius(), t.minor_radius()],
                    max_gap,
                    &mut scratch,
                    &mut admit,
                    |span| {
                        gap = gap.max(span.gap_upper);
                        if let Some((sense, slope)) = span.meridian_graph {
                            let (direction, limit) = meridian.get_or_insert((sense, slope));
                            ordered &= *direction == sense;
                            *limit = limit.max(slope);
                        } else {
                            ordered = false;
                        }
                        lifts = lifts.and_then(|mut axes| {
                            axes[0].extend(span.azimuth, scale)?;
                            axes[1].extend(span.meridian, scale)?;
                            Some(axes)
                        });
                    },
                )
                .ok()?;
            graph = meridian
                .filter(|_| ordered)
                .map(|(direction, slope)| Graph::Meridian(direction, slope));
            let axes = lifts?;
            (axes.map(|a| a.bounds), axes.map(|a| a.minimum), gap)
        } else {
            let slope = if let Surface::Cone(c) = surface {
                c.slope()
            } else {
                0.
            };
            let gap = source
                .refined_radial_gap_upper(frame, radius, slope, max_gap, &mut scratch, &mut admit)
                .ok()?;
            let mut coordinate = |i: usize| {
                source
                    .project(
                        [0., 1.],
                        frame.rows.map(|r| r[3]),
                        frame.rows.map(|r| r[i]),
                        &mut scratch,
                        &mut admit,
                    )
                    .ok()
                    .map(|p| p.bounds())
            };
            let mut u = Lift::new(start[0]);
            u.extend([coordinate(0)?, coordinate(1)?], scale)?;
            let heights = coordinate(2)?;
            let end = parameters(surface, n.curve().view().evaluate(range.bounds()[1]))?;
            let scales = [
                radius.copysign(near(end[0], start[0]) - start[0]),
                1_f64.copysign(end[1] - start[1]),
            ];
            graph = source
                .cylindrical_graph_slope(frame, scales, &mut scratch, &mut admit)
                .ok()?
                .map(|k| Graph::Diagonal(scales, k));
            ([u.bounds, heights], [u.minimum, 1.], gap)
        };
        if gap > max_gap {
            return None;
        }
        // Transposition of the checked rigid frame stretches by <1+8e-12.
        // (x,y,z) -> (hypot(x,y)-R,z) is nonexpansive.
        let velocity = (source.speed_upper(|| budget.enclosure()).ok()? * (1. + 8e-12)).next_up();
        let speed = divisors.map(|d| (velocity / d).next_up());
        if !speed.into_iter().all(f64::is_finite) {
            return None;
        }
        // The lift fixes a unique branch. A separate angular order proof
        // allows endpoints to locate the extrema even at the periodic cut.
        let ordered_u = matches!(surface, Surface::Torus(_))
            && source
                .angular_traversal(frame, &mut scratch, || budget.enclosure())
                .ok()
                .flatten()
                .is_some();
        Some(Self::ProjectedSpline {
            projection: Box::new(ProjectedSpline {
                source: ProjectionSource::new(curve, range, gap, max_gap)?,
                surface: surface.clone(),
                extent,
                graph,
                ordered_u,
                speed,
            }),
            turns: [0; 2],
        })
    }
}

impl ProjectedSpline {
    pub(crate) fn chart_source(&self) -> (&exedra_curves::NurbsCurve<3>, ParameterRange) {
        (self.source.spline.curve(), self.source.range)
    }

    /// Requested world-space gap for rebuilding this projection from its edge.
    #[must_use]
    pub const fn target(&self) -> f64 {
        self.source.target
    }

    /// Replacement controls to replay with
    /// [`TrimCurve::from_projected_nurbs_with_vertices`], in edge order.
    /// Returns `None` when projection uses the original spline.
    #[must_use]
    pub fn chart_vertices(&self) -> Option<[[f64; 3]; 2]> {
        self.source.chart_vertices()
    }

    // From either endpoint the graph lies in a cone of slopes [-L,L].
    // Enclose each half by a triangle from its endpoint to the common
    // midpoint section. Cover both cone widths there, even after rounding.
    pub(crate) fn graph_hull(&self, a: [f64; 2], b: [f64; 2], gap: f64) -> Option<[[f64; 2]; 4]> {
        let (direction, slope) = match self.graph? {
            Graph::Meridian(direction, slope) => (direction, slope),
            Graph::Diagonal([x, y], k) => {
                // With X=xU and Y=yV the graph advances in X+Y. At
                // the middle section, enclose X-Y from both endpoints.
                // Moving by (w,-w) in (X,Y) changes X-Y by twice w.
                let dx = x * (b[0] - a[0]);
                let dy = y * (b[1] - a[1]);
                let pad = gap * (x.abs() + y.abs());
                if dx + dy <= pad {
                    return None;
                }
                // Allow the chart guard in both transformed coordinates,
                // including the slope times the midpoint error in X+Y.
                let w = (k * (dx + dy) + (dx - dy).abs()) * 0.25 + (1. + k) * pad;
                let mid = [a[0].midpoint(b[0]), a[1].midpoint(b[1])];
                let corner = |w: f64| [mid[0] + w / x, mid[1] - w / y];
                return Some([a, corner(w), corner(-w), b]);
            }
        };
        let dv = b[1] - a[1];
        if dv.abs() <= gap || (dv > 0.) != (direction == AngularDirection::Increasing) {
            return None;
        }
        let v = a[1].midpoint(b[1]);
        if v == a[1] || v == b[1] {
            return None;
        }
        let half = (v - a[1]).abs().max((b[1] - v).abs()).next_up();
        let reach = (half * slope).next_up() + gap;
        let lo = (a[0].min(b[0]) - reach).next_down();
        let hi = (a[0].max(b[0]) + reach).next_up();
        Some([a, [lo, v], [hi, v], b])
    }

    pub(super) fn gap(
        &self,
        surface: &Surface,
        n: &Nurbs,
        range: ParameterRange,
        turns: [i32; 2],
    ) -> Option<f64> {
        (self.valid_copy(turns)
            && &self.surface == surface
            && self.source.range == range
            && self.source.matches_source(n))
        .then_some(self.source.gap)
    }
    fn valid_copy(&self, turns: [i32; 2]) -> bool {
        turns[1] == 0 || self.surface.periods()[1].is_some()
    }
    pub(super) fn evaluate(&self, fraction: f64, turns: [i32; 2]) -> Option<[f64; 2]> {
        if !self.valid_copy(turns) {
            return None;
        }
        let point = self
            .source
            .spline
            .curve()
            .view()
            .evaluate(self.source.range.at(fraction)?);
        let angles = parameters(&self.surface, point)?;
        Some(core::array::from_fn(|i| {
            let [lo, hi] = self.extent[i];
            if self.surface.periods()[i].is_some() {
                near(angles[i], lo.midpoint(hi)) + TAU * f64::from(turns[i])
            } else {
                angles[i]
            }
        }))
    }
    pub(super) fn bounds(&self, turns: [i32; 2]) -> Option<[[f64; 2]; 2]> {
        self.valid_copy(turns).then(|| {
            core::array::from_fn(|i| self.extent[i].map(|a| a + TAU * f64::from(turns[i])))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::NurbsCurve;
    use alloc::vec;
    use exedra_math::{Placement3, norm, sub};

    fn spline(points: [[f64; 3]; 3]) -> Curve {
        Curve::nurbs(
            NurbsCurve::new(3, vec![0., 0., 0., 1., 1., 1.], points.to_vec(), None).unwrap(),
        )
        .unwrap()
    }

    #[test]
    fn anchored_torus_projection_binds_the_original_edge_and_both_turns() {
        let surface = Surface::torus(Placement3::IDENTITY, 3., 1.).unwrap();
        let points = [[-2., 1e-6, 0.], [-2., 0.0005, 0.], [-2., 0.001, 0.]];
        let edge = spline(points);
        let anchors = [[-2., 0., 0.], points[2]];
        let unit = ParameterRange::UNIT;
        let project = |range, tol| {
            TrimCurve::from_projected_nurbs_with_vertices(&surface, &edge, range, anchors, tol)
        };
        assert!(project(unit, 5e-7).is_none());
        assert!(project(ParameterRange::new(0., 0.5).unwrap(), 1e-5).is_none());
        let mut trim = project(unit, 2e-6).unwrap();
        let TrimCurve::ProjectedSpline {
            ref projection,
            ref mut turns,
        } = trim
        else {
            panic!()
        };
        assert_eq!(projection.chart_vertices(), Some(anchors));
        assert_eq!(projection.target(), 2e-6);
        *turns = [-1, 1];
        assert_eq!(trim.evaluate(0.), Some([-PI, PI + TAU]));
        let bound = trim.correspondence_bound(&surface, &edge, unit).unwrap();
        assert!((1e-6..=2e-6).contains(&bound));
        for i in 0..=32 {
            let t = f64::from(i) / 32.;
            let point = surface.evaluate(trim.evaluate(t).unwrap()).unwrap().point;
            assert!(norm(sub(point, edge.evaluate(t).unwrap().point)) <= bound);
        }
        for i in 0..3 {
            let mut changed = points;
            changed[i][1] = changed[i][1].next_up();
            assert_eq!(
                trim.correspondence_bound(&surface, &spline(changed), unit),
                None
            );
        }
        let plain = TrimCurve::from_projected_nurbs(&surface, &edge, unit, 2e-6);
        assert!(plain.is_some());
        assert_eq!(
            TrimCurve::from_projected_nurbs_with_vertices(
                &surface,
                &edge,
                unit,
                [points[0], points[2]],
                2e-6
            ),
            plain
        );
    }

    #[test]
    fn both_angles_can_reverse_across_the_cut_in_random_access_order() {
        let surface = Surface::torus(Placement3::IDENTITY, 3., 1.).unwrap();
        let curve = spline([[-2., 0.01, 0.01], [-2., -0.03, -0.03], [-2., 0.01, 0.01]]);
        let range = ParameterRange::new(0.05, 0.95).unwrap();
        let mut trim = TrimCurve::from_projected_nurbs(&surface, &curve, range, 1e-3).unwrap();
        assert!(TrimCurve::from_projected_nurbs(&surface, &curve, range, 1e-6).is_none());
        assert!(
            trim.correspondence_bound(&surface, &curve, ParameterRange::UNIT)
                .is_none()
        );
        let other = Surface::torus(Placement3::IDENTITY, 3., 0.999).unwrap();
        assert!(trim.correspondence_bound(&other, &curve, range).is_none());
        assert!(trim.evaluate(0.5).unwrap().into_iter().all(|v| v > PI));
        assert!(trim.evaluate(1.).unwrap().into_iter().all(|v| v < PI));
        let TrimCurve::ProjectedSpline { turns, .. } = &mut trim else {
            panic!()
        };
        *turns = [1, -1];
        let bound = trim.correspondence_bound(&surface, &curve, range).unwrap();
        let extent = trim.bounds().unwrap();
        let speed = trim.derivative_bounds();
        for i in 0..257 {
            let f = f64::from((i * 71) % 257) / 256.;
            let uv = trim.evaluate(f).unwrap();
            let p = curve.evaluate(range.at(f).unwrap()).unwrap().point;
            assert!(norm(sub(p, surface.evaluate(uv).unwrap().point)) <= bound);
            let next = trim.evaluate((f + 1. / 256.).min(1.)).unwrap();
            for axis in 0..2 {
                assert!(extent[axis][0] <= uv[axis] && uv[axis] <= extent[axis][1]);
                assert!((uv[axis] - next[axis]).abs() * 256. <= speed[axis]);
            }
        }
    }

    #[test]
    fn cone_projection_keeps_the_height_used_in_the_residual() {
        let surface = Surface::cone(Placement3::IDENTITY, 1., 0.5).unwrap();
        let curve = spline([[1., 0., 0.], [1., 0.001, 0.], [1., 0., 0.]]);
        let trim =
            TrimCurve::from_projected_nurbs(&surface, &curve, ParameterRange::UNIT, 1e-6).unwrap();
        let mid = trim.evaluate(0.5).unwrap();
        assert_eq!(mid[1], 0.);
        let point = curve.evaluate(0.5).unwrap().point;
        assert!(surface.parameters(point).unwrap()[1] > 0.);
        let error = norm(sub(point, surface.evaluate(mid).unwrap().point));
        assert!(
            error
                <= trim
                    .correspondence_bound(&surface, &curve, ParameterRange::UNIT)
                    .unwrap()
        );
    }

    #[test]
    fn local_cylinder_projection_does_not_claim_angular_order() {
        let surface = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap();
        let curve = spline([[1., 0., 0.], [1., 0.001, 1.], [1., 0., 2.]]);
        let range = ParameterRange::UNIT;
        assert!(TrimCurve::from_revolved_nurbs(&surface, &curve, range, 1e-6).is_none());
        let mut trim = TrimCurve::from_projected_nurbs(&surface, &curve, range, 1e-6).unwrap();
        assert!(trim.evaluate(0.5).unwrap()[0] > 0.0004);
        assert_eq!(trim.evaluate(1.), Some([0., 2.]));
        let TrimCurve::ProjectedSpline { turns, .. } = &mut trim else {
            panic!()
        };
        turns[1] = 1;
        assert!(trim.correspondence_bound(&surface, &curve, range).is_none());
        assert!(trim.evaluate(0.5).is_none());
        assert!(trim.bounds().is_none());
    }

    #[test]
    fn a_complete_turn_has_no_single_continuous_branch() {
        let surface = Surface::torus(Placement3::IDENTITY, 3., 1.).unwrap();
        let w = core::f64::consts::FRAC_1_SQRT_2;
        let circle = Curve::nurbs(
            NurbsCurve::new(
                3,
                vec![0., 0., 0., 1., 1., 2., 2., 3., 3., 4., 4., 4.],
                vec![
                    [4., 0., 0.],
                    [4., 4., 0.],
                    [0., 4., 0.],
                    [-4., 4., 0.],
                    [-4., 0., 0.],
                    [-4., -4., 0.],
                    [0., -4., 0.],
                    [4., -4., 0.],
                    [4., 0., 0.],
                ],
                Some(vec![1., w, 1., w, 1., w, 1., w, 1.]),
            )
            .unwrap(),
        )
        .unwrap();
        let project = |end| {
            TrimCurve::from_projected_nurbs(
                &surface,
                &circle,
                ParameterRange::new(0., end).unwrap(),
                1e-9,
            )
        };
        assert!(project(4.).is_none());
        let partial = project(3.).unwrap();
        assert!((partial.evaluate(1.).unwrap()[0] - 1.5 * PI).abs() < 1e-12);
    }
}
