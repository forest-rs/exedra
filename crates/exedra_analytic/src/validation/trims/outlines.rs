// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Sufficient test for a planar outline with lines, elliptic arcs and splines.
//! A rational quadratic with middle weight in (0, 1] stays within half
//! the altitude of its control triangle from the chord. Prove those
//! regions disjoint for nonincident pieces. At a join prove that the
//! arcs meet only there while straightening in a consistent order.

use super::{Coedge, TrimCurve, bezier, cross, dot, minimum_scale, norm, sub};
use crate::geometry::ParameterRange;
use alloc::{borrow::Cow, rc::Rc, vec::Vec};
use exedra_math::predicates::{Orientation, orient2d};

type Point = [f64; 2];

enum Interior<'a> {
    Quadratic(Point, f64),
    Spline(&'a [Point]),
    Extracted(Rc<Vec<Point>>, core::ops::Range<usize>),
}

struct Hull<'a> {
    start: Point,
    control: Interior<'a>,
    end: Point,
}

// Initially bisect at most twice. A quarter-turn limit keeps each chord at least
// 1/sqrt(2) from the center in the unit circle, before the affine map.
// Admission charges this same count. No native edges are split.
// In a two-edge loop an arc needs an interior corner so the chord
// polygon has at least three sides and distinct neighboring pairs.
pub(super) fn pieces(span: f64, edges: usize) -> u32 {
    let limit = core::f64::consts::FRAC_PI_2;
    if span <= limit && edges != 2 {
        1
    } else if span <= 2. * limit {
        2
    } else {
        4
    }
}

fn append<'a>(
    hulls: &mut Vec<Hull<'a>>,
    curve: &'a TrimCurve,
    reversed: bool,
    gap: f64,
    edges: usize,
    refinement: u32,
) -> Option<()> {
    if let TrimCurve::Harmonic {
        origin,
        linear,
        cosine,
        sine,
        range,
    } = *curve
    {
        if range.span() >= core::f64::consts::TAU {
            return None;
        }
        let count = pieces(range.span(), edges) * refinement;
        let at = |i| range.at(f64::from(i) / f64::from(count));
        for i in 0..count {
            let j = if reversed { count - 1 - i } else { i };
            let piece = TrimCurve::Harmonic {
                origin,
                linear,
                cosine,
                sine,
                range: ParameterRange::new(at(j)?, at(j + 1)?).ok()?,
            };
            hulls.push(Hull::new(&piece, reversed, gap)?);
        }
    } else if let TrimCurve::Nurbs { curve, range } = curve {
        let count = bezier::pieces(curve, *range)?;
        let degree = curve.order() as usize - 1;
        // Borrow existing chains. Smooth splines share one extracted
        // control buffer between all their hulls, even in reverse.
        let points =
            bezier::Spans::new(curve, count)?.refined_points(degree, refinement as usize)?;
        let count = count.checked_mul(refinement as usize)?;
        let extracted = match points {
            Cow::Borrowed(_) => None,
            Cow::Owned(points) => Some(Rc::new(points)),
        };
        let chain = extracted.as_deref().map_or(curve.points(), Vec::as_slice);
        for i in 0..count {
            let j = if reversed { count - 1 - i } else { i };
            let a = j * degree;
            let b = a + degree;
            let points = &chain[a..=b];
            let (start, end) = if reversed {
                (points[degree], points[0])
            } else {
                (points[0], points[degree])
            };
            // Strict order on this span's chord makes it a graph and
            // keeps its straightening inside the same control hull.
            let control = match &extracted {
                None => Interior::Spline(&curve.points()[a + 1..b]),
                Some(chain) => Interior::Extracted(Rc::clone(chain), a + 1..b),
            };
            let hull = Hull {
                start,
                end,
                control,
            };
            let axis = hull.direction()?;
            if !points.windows(2).all(|w| {
                let [a, b] = if reversed { [w[1], w[0]] } else { [w[0], w[1]] };
                dot(sub(b, a), axis) > gap
            }) {
                return None;
            }
            hulls.push(hull);
        }
    } else {
        hulls.push(Hull::new(curve, reversed, gap)?);
    }
    Some(())
}

// Each join can require one incident piece to straighten first.
// The only possible dependency cycle runs all the way around the
// ring in one direction. A free join permits either order.
#[derive(Default)]
struct Order {
    forward: bool,
    backward: bool,
}

impl Order {
    fn permit_either(&mut self) -> bool {
        self.forward = true;
        self.backward = true;
        true
    }

    fn consistent(&self) -> bool {
        self.forward && self.backward
    }
}

impl Hull<'_> {
    fn inner(&self) -> &[Point] {
        match &self.control {
            Interior::Quadratic(p, _) => core::slice::from_ref(p),
            Interior::Spline(points) => points,
            Interior::Extracted(points, range) => &points[range.clone()],
        }
    }

    fn project(&self, origin: Point, axis: Point) -> [f64; 2] {
        let value = |p| dot(sub(p, origin), axis);
        let x = value(self.start);
        let z = value(self.end);
        let lo = x.min(z);
        let hi = x.max(z);
        match self.control {
            Interior::Quadratic(p, _) => {
                // At any t the rational point is between the chord
                // and the ordinary quadratic (raise w <= 1 to 1).
                // When y lies outside the endpoint interval the
                // ordinary extremum extends past the nearer endpoint
                // by d²/(d+e), with d and e the distances to y.
                let y = value(p);
                let excess = |d: f64, e: f64| d * (d / (d + e));
                if y < lo {
                    [lo - excess(lo - y, hi - y), hi]
                } else if y > hi {
                    [lo, hi + excess(y - hi, y - lo)]
                } else {
                    [lo, hi]
                }
            }
            Interior::Spline(_) | Interior::Extracted(..) => {
                self.inner().iter().fold([lo, hi], |[a, b], &p| {
                    let v = value(p);
                    [a.min(v), b.max(v)]
                })
            }
        }
    }

    fn new(curve: &TrimCurve, reversed: bool, margin: f64) -> Option<Self> {
        let mut start = curve.evaluate(0.)?;
        let mut end = curve.evaluate(1.)?;
        if reversed {
            core::mem::swap(&mut start, &mut end);
        }
        let (control, weight) = match *curve {
            TrimCurve::Line { .. } => (curve.evaluate(0.5)?, 1.),
            TrimCurve::Harmonic {
                origin,
                linear,
                cosine,
                sine,
                range,
            } if linear == [0.; 2] => {
                // The two endpoint tangents meet at the mid-angle point
                // scaled about the center by sec(half sweep). Restrict the
                // weight away from zero to keep the roundoff bound small.
                let half = range.span() * 0.5;
                let weight = libm::cos(half);
                if half >= core::f64::consts::FRAC_PI_2
                    || weight < 0.7
                    || minimum_scale(cosine, sine) <= margin
                {
                    return None;
                }
                let mid = curve.evaluate(0.5)?;
                (
                    core::array::from_fn(|i| origin[i] + (mid[i] - origin[i]) / weight),
                    weight,
                )
            }
            _ => return None,
        };
        let hull = Self {
            start,
            control: Interior::Quadratic(control, weight),
            end,
        };
        // Strictly increasing projection also rules out a folded segment
        // throughout the deformation to its chord.
        let axis = hull.direction()?;
        (dot(sub(control, start), axis) > margin && dot(sub(end, control), axis) > margin)
            .then_some(hull)
    }

    fn direction(&self) -> Option<Point> {
        let d = sub(self.end, self.start);
        let length = norm(d);
        (length > 0. && length.is_finite()).then(|| d.map(|x| x / length))
    }

    fn meets_only_at_end(
        &self,
        next: &Self,
        margin: f64,
        order: &mut Order,
        ends: Option<[(&TrimCurve, bool); 2]>,
    ) -> bool {
        if self.end != next.start {
            return false;
        }
        // Look for a line through the join with the remaining hull
        // vertices strictly on opposite sides. Reflect the incoming
        // vectors so all directions must fit in one open half-plane.
        // If they do, the two extreme rays have a separating bisector.
        let rays = || {
            self.inner()
                .iter()
                .copied()
                .chain([self.start])
                .map(|p| sub(self.end, p))
                .chain(
                    next.inner()
                        .iter()
                        .copied()
                        .chain([next.end])
                        .map(|p| sub(p, self.end)),
                )
        };
        // Find extreme directions in one pass. They only propose an
        // axis. Recheck every control even if the angular order wrapped.
        let mut left = sub(self.end, self.start);
        let mut right = left;
        for ray in rays() {
            if cross(left, ray) > 0. {
                left = ray;
            }
            if cross(right, ray) < 0. {
                right = ray;
            }
        }
        let unit = |r: Point| {
            let len = norm(r);
            r.map(|x| x / len)
        };
        let [a, b] = [left, right].map(unit);
        let axis = [a[0] + b[0], a[1] + b[1]];
        // A narrow return makes the bisector arbitrarily short.
        // Bring it back to unit length in that case. Keeping the
        // factor of two covers the maximum length of the sum.
        let normal = if dot(axis, axis) < 1. {
            unit(axis)
        } else {
            axis
        };
        if rays().all(|v| dot(v, normal) > 2. * margin) {
            return order.permit_either();
        }
        let (Interior::Quadratic(a, w), Interior::Quadratic(b, v)) = (&self.control, &next.control)
        else {
            return false;
        };
        let join = self.end;
        let left = [sub(*a, join), sub(self.start, join)];
        let right = [sub(*b, join), sub(next.end, join)];
        if Self::parabolic_separator(left, *w, right, *v, margin, ends) {
            order.forward = true;
            true
        } else if Self::parabolic_separator(right, *v, left, *w, margin, ends.map(|[a, b]| [b, a]))
        {
            order.backward = true;
            true
        } else {
            false
        }
    }

    // Hold the second arc fixed while moving the first control to
    // its chord midpoint. Then hold the resulting chord fixed.
    fn parabolic_separator(
        first: [Point; 2],
        w: f64,
        second: [Point; 2],
        v: f64,
        gap: f64,
        ends: Option<[(&TrimCurve, bool); 2]>,
    ) -> bool {
        let unit = |p: Point| {
            let len = norm(p);
            p.map(|v| v / len)
        };
        let a = unit(first[0]);
        let b = unit(second[0]);
        if dot(a, b) <= 0. {
            return false;
        }
        let x = unit([a[0] + b[0], a[1] + b[1]]);
        let mut y = [-x[1], x[0]];
        if dot(a, y) < 0. {
            y = [x[1], -x[0]];
        }
        let project = |p| [dot(p, x), dot(p, y)];
        let [[sx, sy], [ex, ey]] = first.map(project);
        let [[lx, ly], [fx, fy]] = second.map(project);
        if !(sx > gap && ex > gap && lx > gap && fx > gap && ey > gap) {
            return false;
        }
        // The proof below needs the signs of the two tangent heights,
        // not a gap between the arcs at their shared endpoint. For a
        // shallow return, verify both the rounded controls and the
        // original derivatives. Subdivision joins lack source ends.
        if !(sy > gap && ly < -gap)
            && !ends.is_some_and(|[a, b]| {
                let above = |(curve, start), sign: f64| {
                    arc_tangent(curve, start).is_some_and(|(ray, error)| {
                        error.is_normal() && dot(ray, x) > error && sign * dot(ray, y) > error
                    })
                };
                sy > 128. * f64::EPSILON * norm(first[0])
                    && -ly > 128. * f64::EPSILON * norm(second[0])
                    && above(a, 1.)
                    && above(b, -1.)
            })
        {
            return false;
        }
        // With the join at zero, X = t (2w(1-t) Cx + t Ex) / D,
        // D = (1-t)^2 + 2wt(1-t) + t^2. Since Cy > 0 on the
        // first arc, Y/X² >= Ey / Q, with Q = (X/t)^2 D. The
        // reverse inequality holds on the second arc where Cy < 0.
        // Q is a weighted mean of (2w Cx)^2, 2 Cx Ex and Ex².
        // Moving Cx to Ex/2 cannot increase their common upper
        // bound because w <= 1. Allow for rounding of both weights.
        let upper = (2. * (w + 64. * f64::EPSILON) * (sx + gap)).max(ex + gap);
        let lower = (2. * (v - 64. * f64::EPSILON) * (lx - gap)).min(fx - gap);
        let high = (upper * upper).max(2. * (sx + gap) * (ex + gap));
        let low = (lower * lower).min(2. * (lx - gap) * (fx - gap));
        // The first chord must clear the entire second triangle
        // throughout the remaining deformation.
        low.is_normal()
            && high.is_normal()
            && (ey - gap) / (ex + gap) > (fy + gap) / (fx - gap)
            && (ey - gap) / high > (fy.max(0.) + gap) / low
    }

    fn directions(&self) -> impl Iterator<Item = Point> + '_ {
        core::iter::once(sub(self.end, self.start)).chain(
            self.inner()
                .iter()
                .flat_map(|&p| [sub(p, self.start), sub(p, self.end)]),
        )
    }

    fn separated(&self, other: &Self, gap: f64) -> bool {
        let separates = |axis| {
            let [lo, hi] = self.project([0.; 2], axis);
            let [min, max] = other.project([0.; 2], axis);
            hi + gap < min || max + gap < lo
        };
        // A line has a degenerate control triangle. Two collinear segments
        // can only be distinguished along their length, not by their normals.
        separates([1., 0.])
            || separates([0., 1.])
            || [self, other].into_iter().any(|h| {
                h.directions().any(|[x, y]| {
                    let length = norm([x, y]);
                    length.is_finite()
                        && length > gap
                        && (separates([-y / length, x / length])
                            || separates([x / length, y / length]))
                })
            })
    }
}

pub(super) struct Outline<'a> {
    hulls: Vec<Hull<'a>>,
    pub(super) winding: f64,
}

// Curved loops are stored in loop order. Walk them alongside the chord
// shapes without allocating a second index for straight loops.
pub(super) fn clear(curved: &[(usize, Outline<'_>)], shapes: &[super::Shape], gap: f64) -> bool {
    curved.iter().all(|(i, outline)| {
        let mut arcs = curved.iter().peekable();
        shapes.iter().enumerate().all(|(j, shape)| {
            if let Some((_, other)) = arcs.next_if(|(k, _)| *k == j) {
                return j <= *i
                    || outline
                        .hulls
                        .iter()
                        .all(|a| other.hulls.iter().all(|b| a.separated(b, 2. * gap)));
            }
            match shape {
                super::Shape::Polygon(points) => outline.clears_polygon(points, gap),
                super::Shape::Ellipse {
                    center,
                    cosine,
                    sine,
                    ..
                } if j == 0 => outline.inside_ellipse(*center, *cosine, *sine, gap),
                super::Shape::Ellipse {
                    center,
                    cosine,
                    sine,
                    ..
                } => outline.clears_ellipse(*center, *cosine, *sine, gap),
            }
        })
    })
}

// A finer chord on one ring changes the comparisons against every
// other ring. Reserve the whole face before rebuilding any outline.
// Initial work was reserved by arrangement_checks.
pub(super) fn levels<'a>(
    charts: &'a [Cow<'_, [TrimCurve]>],
    policy: &super::BoundaryValidationPolicy,
    work: &'a mut usize,
) -> impl Iterator<Item = u32> + 'a {
    let limit = policy.max_pair_tests;
    [1_u32, 2, 4, 8].into_iter().map_while(move |factor| {
        if factor > 1 {
            let pieces = charts.iter().try_fold(0_usize, |total, curves| {
                let count = hull_count(curves, factor).unwrap_or(curves.len());
                total.checked_add(count.max(4))
            })?;
            let total = work.checked_add(pieces.checked_mul(pieces)?)?;
            if total > limit {
                return None;
            }
            *work = total;
        }
        Some(factor)
    })
}

impl<'a> Outline<'a> {
    pub(super) fn chords(&self) -> Vec<Point> {
        self.hulls.iter().map(|h| h.start).collect()
    }

    // A polygon hole must stay disjoint from the entire deformation to
    // the chord polygon. Containment and nesting are checked separately.
    pub(super) fn clears_polygon(&self, points: &[Point], gap: f64) -> bool {
        points
            .iter()
            .zip(points.iter().cycle().skip(1))
            .all(|(&start, &end)| {
                let segment = Hull {
                    start,
                    control: Interior::Quadratic(
                        [start[0].midpoint(end[0]), start[1].midpoint(end[1])],
                        1.,
                    ),
                    end,
                };
                self.hulls.iter().all(|h| h.separated(&segment, 2. * gap))
            })
    }

    // In normalized coordinates the filled ellipse is a convex disk.
    // Require clearance for every vertex of the control hull.
    fn inside_ellipse(&self, center: Point, cosine: Point, sine: Point, gap: f64) -> bool {
        let limit = 1. - 2. * gap / minimum_scale(cosine, sine) - 2048. * f64::EPSILON;
        self.hulls.iter().all(|h| {
            [h.start, h.end]
                .into_iter()
                .chain(h.inner().iter().copied())
                .all(|p| {
                    super::inverse(cosine, sine, sub(p, center)).is_some_and(|q| norm(q) < limit)
                })
        })
    }

    // Require the entire filled ellipse to clear each swept region.
    // Straightening the outline then preserves containment.
    pub(super) fn clears_ellipse(
        &self,
        center: Point,
        cosine: Point,
        sine: Point,
        gap: f64,
    ) -> bool {
        self.hulls.iter().all(|h| {
            h.directions()
                .map(|[x, y]| [-y, x])
                .chain(
                    [h.start, h.end]
                        .into_iter()
                        .chain(h.inner().iter().copied())
                        .map(|p| sub(p, center)),
                )
                .any(|axis| {
                    let length = norm(axis);
                    if !length.is_finite() || length <= gap {
                        return false;
                    }
                    let unit = axis.map(|x| x / length);
                    let radius = libm::hypot(dot(unit, cosine), dot(unit, sine));
                    let limit = radius + 2. * gap;
                    let [lo, hi] = h.project(center, unit);
                    lo > limit || hi < -limit
                })
        })
    }
}

// At an angular cut, sin(t + TAU) and sin(t) can round differently. Only
// identify the two hull corners when the directed arcs use the very same
// ellipse and the parameters differ by one period in both directions.
fn wraps(a: &TrimCurve, b: &TrimCurve) -> bool {
    let TrimCurve::Harmonic {
        origin,
        linear,
        cosine,
        sine,
        range,
    } = *a
    else {
        return false;
    };
    let TrimCurve::Harmonic { range: next, .. } = *b else {
        return false;
    };
    let end = range.bounds()[1];
    let start = next.bounds()[0];
    end == start + core::f64::consts::TAU
        && end - core::f64::consts::TAU == start
        && *b
            == (TrimCurve::Harmonic {
                origin,
                linear,
                cosine,
                sine,
                range: next,
            })
}

// Leave single-center cycles to the exact one-turn check. In
// particular, rounded endpoint equality cannot prove a period.
fn hull_count(curves: &[TrimCurve], factor: u32) -> Option<usize> {
    let mut spans = 0_usize;
    let mut lines = 0_usize;
    let mut center = None;
    let mut composite = false;
    let mut spline = false;
    for curve in curves {
        match *curve {
            TrimCurve::Line { .. } => {
                composite = true;
                lines += 1;
            }
            TrimCurve::Nurbs { ref curve, range } => {
                composite = true;
                spline = true;
                spans = spans.checked_add(bezier::pieces(curve, range)?)?;
            }
            TrimCurve::Harmonic {
                origin,
                linear,
                range,
                ..
            } if linear == [0.; 2] && range.span() < core::f64::consts::TAU => {
                composite |= *center.get_or_insert(origin) != origin;
                spans = spans.checked_add(pieces(range.span(), curves.len()) as usize)?;
            }
            _ => return None,
        }
    }
    // Straight pieces do not split on a retry.
    if lines.checked_add(spans)? < 3 || !composite || !(center.is_some() || spline) {
        return None;
    }
    lines.checked_add(spans.checked_mul(factor as usize)?)
}

#[derive(Debug)]
pub(super) enum Failure {
    CurveFamily,
    Join,
    Separation,
}

pub(super) fn check<'a>(
    curves: &'a [TrimCurve],
    uses: &[Coedge],
    gap: f64,
    factor: u32,
) -> Result<Outline<'a>, Failure> {
    let capacity = hull_count(curves, factor).ok_or(Failure::CurveFamily)?;
    let hulls = joined_hulls(curves, uses, gap, capacity, factor).ok_or(Failure::Join)?;
    let n = hulls.len();
    for (i, h) in hulls.iter().enumerate() {
        for (j, k) in hulls.iter().enumerate().skip(i + 2) {
            if !(i == 0 && j == n - 1) && !h.separated(k, 2. * gap) {
                return Err(Failure::Separation);
            }
        }
    }
    let winding = chord_winding(n, |i| hulls[i].start).ok_or(Failure::Separation)?;
    Ok(Outline { winding, hulls })
}

// A line and its neighbor can double back at too small an angle for
// the bisector test. Prove the open curve and its straightening lie
// on one side of the entire line, including next to the join.
fn line_supports_curve(
    [a, b]: [&TrimCurve; 2],
    [left, right]: [&Hull<'_>; 2],
    [rev_a, rev_b]: [bool; 2],
    gap: f64,
) -> bool {
    if left.end != right.start {
        return false;
    }
    let (curve, at_start, line, end, inner) = match (a, b) {
        (TrimCurve::Line { .. }, curve) => (curve, !rev_b, left.start, right.end, right.inner()),
        (curve, TrimCurve::Line { .. }) => (curve, rev_a, right.end, left.start, left.inner()),
        _ => return false,
    };
    let d = sub(line, left.end);
    let length = norm(d);
    let side = cross(d, sub(end, left.end));
    // Keep a full margin on both sides at the far end. Only
    // the common endpoint is exempt from strict clearance.
    if !(length > 2. * gap && side.abs() > 2. * gap * length) {
        return false;
    }
    if let TrimCurve::Nurbs { curve, .. } = curve {
        // append has checked clamping and the complete knot domain.
        // The end span is supported by the first or last n controls.
        // Strict orientation of all but the common endpoint
        // survives positive rational blending and knot insertion.
        // Check the stored controls as well as the extracted piece so
        // rounding during subdivision cannot hide a second crossing.
        let join = left.end;
        let direction = orient2d(join, line, end);
        let n = curve.order() as usize;
        let points = curve.points();
        let (corner, rest) = if at_start {
            (points[0], &points[1..n])
        } else {
            let k = points.len();
            (points[k - 1], &points[k - n..k - 1])
        };
        return corner == join
            && direction != Orientation::Collinear
            && rest
                .iter()
                .chain(inner)
                .all(|&p| orient2d(join, line, p) == direction);
    }
    // At an arc endpoint the tangent triangle can lose the departure
    // angle to cancellation. Test the derivative in the join frame.
    let Some((ray, error)) = arc_tangent(curve, at_start) else {
        return false;
    };
    let error = length * error;
    // Reserve this proof for returns. A transverse join still
    // has to pass the usual separating bisector test.
    error.is_normal() && dot(d, ray) > error && cross(d, ray) * side.signum() > error
}

// A ray directed away from the join. Bound the cancellation in
// projections onto a unit vector by the original basis lengths.
fn arc_tangent(curve: &TrimCurve, at_start: bool) -> Option<(Point, f64)> {
    let TrimCurve::Harmonic {
        cosine,
        sine,
        range,
        ..
    } = *curve
    else {
        return None;
    };
    let t = range.bounds()[usize::from(!at_start)];
    let (s, c) = (libm::sin(t), libm::cos(t));
    let derivative = core::array::from_fn(|i| sine[i] * c - cosine[i] * s);
    let ray = if at_start {
        derivative
    } else {
        derivative.map(|x| -x)
    };
    Some((ray, 128. * f64::EPSILON * (norm(cosine) + norm(sine))))
}

fn joined_hulls<'a>(
    curves: &'a [TrimCurve],
    uses: &[Coedge],
    gap: f64,
    count: usize,
    refinement: u32,
) -> Option<Vec<Hull<'a>>> {
    // The caller has bounded all chart operands' arithmetic error by
    // gap/4. Leave an extra gap at each nonincident hull pair.
    let mut hulls = Vec::with_capacity(count);
    let mut order = Order::default();
    for (i, (curve, coedge)) in curves.iter().zip(uses).enumerate() {
        let first = hulls.len();
        append(
            &mut hulls,
            curve,
            coedge.reversed,
            gap,
            curves.len(),
            refinement,
        )?;
        let j = (i + 1) % curves.len();
        let (a, b) = if coedge.reversed { (j, i) } else { (i, j) };
        if coedge.reversed == uses[j].reversed && wraps(&curves[a], &curves[b]) {
            let end = &mut hulls.last_mut()?.end;
            let start = curves[j].evaluate(if coedge.reversed { 1. } else { 0. })?;
            if norm(sub(*end, start)) > gap * 0.25 {
                return None;
            }
            *end = start;
        }
        if !hulls[first..]
            .windows(2)
            .all(|w| w[0].meets_only_at_end(&w[1], gap, &mut order, None))
        {
            return None;
        }
        let mut meets = |a: usize, b: usize, l: usize, r: usize| {
            hulls[l].meets_only_at_end(
                &hulls[r],
                gap,
                &mut order,
                Some([
                    (&curves[a], uses[a].reversed),
                    (&curves[b], !uses[b].reversed),
                ]),
            ) || line_supports_curve(
                [&curves[a], &curves[b]],
                [&hulls[l], &hulls[r]],
                [uses[a].reversed, uses[b].reversed],
                gap,
            ) && order.permit_either()
        };
        if (i > 0 && !meets(i - 1, i, first - 1, first))
            || (j == 0 && !meets(i, j, hulls.len() - 1, 0))
        {
            return None;
        }
    }
    order.consistent().then_some(hulls)
}

pub(super) fn chord_winding(n: usize, point: impl Fn(usize) -> Point) -> Option<f64> {
    // A simple chord polygon has its winding at its leftmost, lowest corner.
    let i = (0..n).min_by(|&i, &j| {
        let a = point(i);
        let b = point(j);
        if a[0] == b[0] {
            a[1].total_cmp(&b[1])
        } else {
            a[0].total_cmp(&b[0])
        }
    })?;
    let winding = match orient2d(point((i + n - 1) % n), point(i), point((i + 1) % n)) {
        Orientation::Ccw => 1.,
        Orientation::Cw => -1.,
        _ => return None,
    };
    Some(winding)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::EdgeId;
    use alloc::vec;

    fn retry_outline<'a>(
        curves: &'a [TrimCurve],
        uses: &[Coedge],
        policy: &super::super::BoundaryValidationPolicy,
        work: &mut usize,
    ) -> Option<Outline<'a>> {
        levels(&[Cow::Borrowed(curves)], policy, work)
            .skip(1)
            .find_map(|factor| super::check(curves, uses, policy.chart_separation, factor).ok())
    }

    // Complete an elliptic quadrant with straight segments. Use the exact
    // evaluated endpoints so the test can distinguish a gap from a crossing.
    fn outline(via: &[Point]) -> Vec<TrimCurve> {
        let arc = TrimCurve::Harmonic {
            origin: [0.; 2],
            linear: [0.; 2],
            cosine: [2., 0.],
            sine: [0., 1.],
            range: ParameterRange::new(0., core::f64::consts::FRAC_PI_2).unwrap(),
        };
        let start = arc.evaluate(0.).unwrap();
        let mut last = arc.evaluate(1.).unwrap();
        let mut curves = vec![arc];
        for &end in via.iter().chain([start].iter()) {
            curves.push(TrimCurve::Line { start: last, end });
            last = end;
        }
        curves
    }

    fn check(curves: &[TrimCurve], reversed: bool) -> Option<f64> {
        super::check(
            curves,
            &vec![
                Coedge {
                    edge: EdgeId(0),
                    reversed
                };
                curves.len()
            ],
            1e-8,
            1,
        )
        .ok()
        .map(|o| o.winding)
    }

    #[test]
    fn a_shallow_spline_return_must_stay_on_one_side_of_the_line() {
        use crate::geometry::NurbsCurve;
        // The returning quadratic has y(t) = (2*t*(1-t)*w*dy + t*t)/D.
        // Changing only the first tangent introduces another zero
        // arbitrarily close to the join without changing the chords.
        for dy in [1e-12, -1e-12] {
            let join = [2., 0.];
            let end = [0., 1.];
            let mut curves = [
                TrimCurve::Line {
                    start: [0.; 2],
                    end: join,
                },
                TrimCurve::Nurbs {
                    curve: NurbsCurve::new(
                        3,
                        vec![0., 0., 0., 1., 1., 1.],
                        vec![join, [1., dy], end],
                        Some(vec![1., 0.75, 1.]),
                    )
                    .unwrap(),
                    range: ParameterRange::UNIT,
                },
                TrimCurve::Line {
                    start: end,
                    end: [0.; 2],
                },
            ];
            assert_eq!(check(&curves, false), (dy > 0.).then_some(1.));
            curves.reverse();
            assert_eq!(check(&curves, true), (dy > 0.).then_some(-1.));
        }
    }

    #[test]
    fn a_returning_line_must_leave_on_the_outside_of_the_arc() {
        // Both lines turn back almost along the endpoint tangent.
        // A negative offset cuts the ellipse a second time. A zero
        // or numerically ambiguous angle needs a different proof.
        for delta in [1e-10, 0., 1e-15, -1e-10] {
            for corner in [[2. + delta, 1. + 1e-10], [2. + 1e-10, 1. + delta]] {
                let mut curves = outline(&[corner]);
                let expected = (delta == 1e-10).then_some(-1.);
                assert_eq!(check(&curves, false), expected);
                curves.reverse();
                assert_eq!(check(&curves, true), expected.map(|w| -w));
            }
        }
    }

    #[test]
    fn an_arc_and_its_chord_have_distinct_incident_pieces() {
        let mut curves = outline(&[]);
        assert_eq!(hull_count(&curves, 1), Some(3));
        assert_eq!(check(&curves, false), Some(1.));
        curves.reverse();
        assert_eq!(check(&curves, true), Some(-1.));
        let TrimCurve::Line { start, .. } = &mut curves[0] else {
            unreachable!()
        };
        start[0] += 1e-6;
        assert_eq!(check(&curves, true), None);
    }

    #[test]
    fn a_quadrant_with_an_off_center_extremum_clears_a_nearby_line() {
        use core::f64::consts::{FRAC_PI_3, FRAC_PI_6};
        let arc = TrimCurve::Harmonic {
            origin: [0.; 2],
            linear: [0.; 2],
            cosine: [1., 0.],
            sine: [0., 1.],
            range: ParameterRange::new(-FRAC_PI_6, FRAC_PI_3).unwrap(),
        };
        // The endpoint tangents meet at x = 1.366..., so a uniform
        // half-weight bound reaches x = 1.116... even though max x = 1.
        for reversed in [false, true] {
            let h = Hull::new(&arc, reversed, 1e-8).unwrap();
            for (x, clear) in [(1.06, true), (1., false), (0.99, false)] {
                let line = TrimCurve::Line {
                    start: [x, -1.],
                    end: [x, 1.],
                };
                let l = Hull::new(&line, false, 1e-8).unwrap();
                assert_eq!(h.separated(&l, 1e-8), clear);
                assert_eq!(l.separated(&h, 1e-8), clear);
            }
        }
    }

    #[test]
    fn a_mixed_outline_must_clear_the_hole_between_spline_ends() {
        use crate::geometry::NurbsCurve;
        let ring = |height| {
            let mut curves = outline(&[[0., 0.]]);
            curves[2] = TrimCurve::Nurbs {
                curve: NurbsCurve::new(
                    4,
                    vec![0., 0., 0., 0., 1., 1., 1., 1.],
                    vec![[0., 0.], [0.5, height], [1.5, height], [2., 0.]],
                    Some(vec![1., 2., 2., 1.]),
                )
                .unwrap(),
                range: ParameterRange::UNIT,
            };
            curves
        };
        for reversed in [false, true] {
            let uses = [Coedge {
                edge: EdgeId(0),
                reversed,
            }; 3];
            // At half parameter the two middle controls have combined
            // weight 6/7. The second curve goes through the hole center.
            for (y, clear) in [(-0.175, true), (0.175, false)] {
                let mut curves = ring(y);
                if reversed {
                    curves.reverse();
                }
                let result = super::check(&curves, &uses, 1e-8, 1).unwrap();
                assert_eq!(result.winding, if reversed { -1. } else { 1. });
                assert_eq!(
                    result.clears_ellipse([1., 0.15], [0.05, 0.], [0., 0.05], 1e-8),
                    clear
                );
            }
        }
        // Identical endpoints, but the curve crosses the ellipse arc.
        assert_eq!(check(&ring(2.), false), None);
    }

    #[test]
    fn a_smooth_spline_and_an_arc_share_one_proof_piece_budget() {
        use crate::geometry::NurbsCurve;
        let mut curves = outline(&[]);
        let start = curves[0].evaluate(1.).unwrap();
        let end = curves[0].evaluate(0.).unwrap();
        let ring = |bend| TrimCurve::Nurbs {
            curve: NurbsCurve::new(
                3,
                vec![0., 0., 0., 0.5, 1., 1., 1.],
                vec![start, [0., bend], [0.8, bend], end],
                Some(vec![1., 0.8, 0.9, 1.]),
            )
            .unwrap(),
            range: ParameterRange::UNIT,
        };
        curves[1] = ring(0.);
        // A two-edge loop splits both the arc and the spline.
        assert_eq!(hull_count(&curves, 1), Some(4));
        assert_eq!(check(&curves, false), Some(1.));
        curves.reverse();
        assert_eq!(check(&curves, true), Some(-1.));
        curves[0] = ring(1.4);
        assert_eq!(check(&curves, true), None);
    }

    #[test]
    fn a_thin_lens_needs_both_curves_refined_within_budget() {
        use crate::geometry::NurbsCurve;
        let check_lens = |k, reversed, max_pair_tests| {
            let mut curves = outline(&[]);
            let a = curves[0].evaluate(1.).unwrap();
            let b = curves[0].evaluate(0.).unwrap();
            curves[1] = TrimCurve::Nurbs {
                curve: NurbsCurve::new(
                    3,
                    vec![0., 0., 0., 1., 1., 1.],
                    vec![a, [2. * k, k], b],
                    Some(vec![1., 0.9, 1.]),
                )
                .unwrap(),
                range: ParameterRange::UNIT,
            };
            if reversed {
                curves.reverse();
            }
            let uses = [0, 1].map(|i| Coedge {
                edge: EdgeId(i),
                reversed,
            });
            let policy = super::super::BoundaryValidationPolicy {
                max_pair_tests,
                ..Default::default()
            };
            assert!(super::check(&curves, &uses, policy.chart_separation, 1).is_err());
            let mut work = 16;
            let proof = retry_outline(&curves, &uses, &policy, &mut work);
            (proof.map(|o| o.winding), work)
        };
        let (forward, cost) = check_lens(0.9, false, 10_000);
        assert_eq!(forward, Some(1.));
        assert_eq!(check_lens(0.9, true, cost), (Some(-1.), cost));
        let (tight, charged) = check_lens(0.9, false, cost - 1);
        assert_eq!(tight, None);
        assert!(charged < cost);
        // Both tangents point inward but the rational midpoint lies
        // outside the ellipse. Subdivision must retain both crossings.
        assert_eq!(check_lens(0.99, false, 10_000).0, None);
    }

    #[test]
    fn nested_bends_need_more_than_a_line_through_the_join() {
        // Both quadrants start at zero. The short arc starts just
        // above the long one but below its chord. Their control
        // triangles overlap. A negative slope gives a second crossing.
        let arc = |cosine: Point, sine| TrimCurve::Harmonic {
            origin: cosine.map(|x| -x),
            linear: [0.; 2],
            cosine,
            sine,
            range: ParameterRange::new(0., core::f64::consts::FRAC_PI_2).unwrap(),
        };
        let winding = |slope, reverse| {
            let short = arc([0., -1.], [1., slope]);
            let long = arc([-8., -2.], [10., 0.]);
            let link = TrimCurve::Line {
                start: short.evaluate(1.).unwrap(),
                end: long.evaluate(1.).unwrap(),
            };
            let mut curves = [short, link, long];
            let mut uses = [0, 1, 2].map(|i| Coedge {
                edge: EdgeId(i),
                reversed: (i == 2) != reverse,
            });
            if reverse {
                curves.reverse();
                uses.reverse();
            }
            super::check(&curves, &uses, 1e-8, 1)
                .ok()
                .map(|o| o.winding)
        };
        assert_eq!(winding(0.001, false), Some(-1.));
        assert_eq!(winding(0.001, true), Some(1.));
        assert_eq!(winding(1e-10, false), Some(-1.));
        assert_eq!(winding(1e-10, true), Some(1.));
        for slope in [-0.001, 0., -1e-10] {
            assert_eq!(winding(slope, false), None);
            assert_eq!(winding(slope, true), None);
        }
    }

    #[test]
    fn shallow_arc_returns_need_the_departure_sign_even_below_chart_clearance() {
        // Both arcs leave the origin to the right. At x = 0.5 the
        // tighter bend lies above the flatter one for either slope.
        // A negative initial slope therefore forces another intersection.
        let arc = |radius, sweep, slope| TrimCurve::Harmonic {
            origin: [0., radius],
            linear: [0.; 2],
            cosine: [0., -radius],
            sine: [radius, slope],
            range: ParameterRange::new(0., sweep).unwrap(),
        };
        for slope in [1e-9, -1e-9, 0., 1e-16] {
            let tight = arc(1., 1.2, slope);
            let flat = arc(12., 0.18, 0.);
            let link = TrimCurve::Line {
                start: tight.evaluate(1.).unwrap(),
                end: flat.evaluate(1.).unwrap(),
            };
            let mut curves = [tight, link, flat];
            let mut uses = [0, 1, 2].map(|i| Coedge {
                edge: EdgeId(i),
                reversed: i == 2,
            });
            for sign in [-1., 1.] {
                let proof = super::check(&curves, &uses, 1e-8, 1);
                assert_eq!(
                    proof.ok().map(|o| o.winding),
                    (slope == 1e-9).then_some(sign)
                );
                curves.reverse();
                uses.reverse();
                for co in &mut uses {
                    co.reversed = !co.reversed;
                }
            }
        }
    }

    #[test]
    fn a_tighter_bend_can_need_to_straighten_before_a_short_flat_arc() {
        // Both leave toward +X. The flatter arc's chord would cut the
        // tighter arc, even though their original graphs are disjoint.
        let arc = |radius, sweep, slope| TrimCurve::Harmonic {
            origin: [0., radius],
            linear: [0.; 2],
            cosine: [0., -radius],
            sine: [radius, slope],
            range: ParameterRange::new(0., sweep).unwrap(),
        };
        let tight = arc(1., 1.2, 0.);
        let flat = arc(1.5, 0.18, -0.001);
        let mut order = Order::default();
        let a = Hull::new(&flat, true, 1e-8).unwrap();
        let b = Hull::new(&tight, false, 1e-8).unwrap();
        assert!(a.meets_only_at_end(&b, 1e-8, &mut order, None));
        assert!(order.backward && !order.forward);
        // Repeating that same dependency all the way around a ring
        // would not give a legal order.
        assert!(!order.consistent());
        for slope in [-0.001, 0., 0.001] {
            let flat = arc(1.5, 0.18, slope);
            let via = [1.5, 0.37];
            let mut curves = [
                TrimCurve::Line {
                    start: flat.evaluate(1.).unwrap(),
                    end: via,
                },
                TrimCurve::Line {
                    start: via,
                    end: tight.evaluate(1.).unwrap(),
                },
                tight.clone(),
                flat,
            ];
            let mut uses = [false, false, true, false].map(|reversed| Coedge {
                edge: EdgeId(0),
                reversed,
            });
            for sign in [1., -1.] {
                let proof = super::check(&curves, &uses, 1e-8, 1);
                assert_eq!(proof.ok().map(|o| o.winding), (slope < 0.).then_some(sign));
                curves.reverse();
                uses.reverse();
                for co in &mut uses {
                    co.reversed = !co.reversed;
                }
            }
        }
    }

    #[test]
    fn tangent_and_chord_order_can_agree_despite_an_interior_crossing() {
        // For unit weights, at x = 0.75 the short quadratic has y < 0.03
        // while the long one has y > 0.04. At x = 2 the short one is
        // above again. Checking the two slopes alone would miss both roots.
        let short = Hull {
            start: [2., 0.201],
            control: Interior::Quadratic([1., 0.001], 1.),
            end: [0., 0.],
        };
        let long = Hull {
            start: [0., 0.],
            control: Interior::Quadratic([0.5, 0.], 1.),
            end: [5., 0.4],
        };
        assert!(!short.meets_only_at_end(&long, 1e-8, &mut Order::default(), None));
    }

    #[test]
    fn concentric_arcs_stay_clear_when_one_long_chord_would_cut_the_inner_arc() {
        // One outer chord would reach radius 1.2 cos(1) < 1.
        let arc = |r| TrimCurve::Harmonic {
            origin: [0.; 2],
            linear: [0.; 2],
            cosine: [r, 0.],
            sine: [0., r],
            range: ParameterRange::new(0., 2.).unwrap(),
        };
        let outer = arc(1.2);
        let inner = arc(1.);
        let far = TrimCurve::Line {
            start: outer.evaluate(1.).unwrap(),
            end: inner.evaluate(1.).unwrap(),
        };
        let near = TrimCurve::Line {
            start: [1., 0.],
            end: [1.2, 0.],
        };
        let uses = [0, 1, 2, 3].map(|i| Coedge {
            edge: EdgeId(i),
            reversed: i == 2,
        });
        let curves = [outer, far, inner, near];
        let outline = super::check(&curves, &uses, 1e-8, 1).unwrap();
        assert_eq!(outline.winding, 1.);
        assert_eq!(outline.hulls.len(), 6);
    }

    #[test]
    fn a_thin_annular_sector_can_refine_both_arcs_within_budget() {
        let arc = |r| TrimCurve::Harmonic {
            origin: [0.; 2],
            linear: [0.; 2],
            cosine: [r, 0.],
            sine: [0., r],
            range: ParameterRange::new(0., 5.).unwrap(),
        };
        let outer = arc(1.1);
        let inner = arc(1.);
        let line = |a: &TrimCurve, b: &TrimCurve, t| TrimCurve::Line {
            start: a.evaluate(t).unwrap(),
            end: b.evaluate(t).unwrap(),
        };
        let curves = [
            outer.clone(),
            line(&outer, &inner, 1.),
            inner.clone(),
            line(&inner, &outer, 0.),
        ];
        let uses = [0, 1, 2, 3].map(|i| Coedge {
            edge: EdgeId(i),
            reversed: i == 2,
        });
        let policy = super::super::BoundaryValidationPolicy::default();
        assert!(super::check(&curves, &uses, policy.chart_separation, 1).is_err());
        let mut work = 100;
        let proof = retry_outline(&curves, &uses, &policy, &mut work).unwrap();
        assert_eq!(proof.winding, 1.);
        let limit = super::super::BoundaryValidationPolicy {
            max_pair_tests: work - 1,
            ..policy
        };
        let mut charged = 100;
        assert!(retry_outline(&curves, &uses, &limit, &mut charged).is_none());
        assert!(charged < work);
    }

    #[test]
    fn adjacent_arcs_can_cross_the_angular_cut_in_either_direction() {
        use core::f64::consts::{FRAC_PI_2, TAU};
        let arc = |a, b| TrimCurve::Harmonic {
            origin: [0.; 2],
            linear: [0.; 2],
            cosine: [2., 0.],
            sine: [0., 1.],
            range: ParameterRange::new(a, b).unwrap(),
        };
        let first = arc(TAU - FRAC_PI_2, TAU);
        let second = arc(0., FRAC_PI_2);
        let chord = TrimCurve::Line {
            start: second.evaluate(1.).unwrap(),
            end: first.evaluate(0.).unwrap(),
        };
        let mut curves = [second, chord, first];
        assert_eq!(check(&curves, false), Some(1.));
        curves.reverse();
        assert_eq!(check(&curves, true), Some(-1.));
        // A small gap or a different basis cannot establish a common phase.
        curves[2] = arc(f64::EPSILON, FRAC_PI_2);
        assert_eq!(check(&curves, true), None);
        curves[2] = arc(0., FRAC_PI_2);
        if let TrimCurve::Harmonic { cosine, .. } = &mut curves[2] {
            cosine[0] = cosine[0].next_up();
        }
        assert_eq!(check(&curves, true), None);
    }

    #[test]
    fn control_triangle_can_extend_past_a_clear_neighbor() {
        // A quarter ellipse reaches x + 2y = 2 sqrt(2). Its tangent
        // intersection reaches 4. The truncated hull reaches only 3.
        let arc = Hull::new(&outline(&[[0., 0.]])[0], false, 1e-8).unwrap();
        let line = |c| {
            Hull::new(
                &TrimCurve::Line {
                    start: [0., 0.5 * c],
                    end: [c, 0.],
                },
                false,
                1e-8,
            )
            .unwrap()
        };
        assert!(arc.separated(&line(3.1), 1e-8));
        assert!(!arc.separated(&line(2.8), 1e-8));
    }

    #[test]
    fn collinear_straight_segments_must_clear_each_other_along_the_line() {
        let diagonal = |from: f64, to: f64| {
            Hull::new(
                &TrimCurve::Line {
                    start: [from, from],
                    end: [to, to],
                },
                false,
                1e-8,
            )
            .unwrap()
        };
        let a = diagonal(0., 1.);
        assert!(a.separated(&diagonal(1.1, 2.), 1e-8));
        assert!(!a.separated(&diagonal(0.9, 2.), 1e-8));
        assert!(!a.separated(&diagonal(1. + 5e-9, 2.), 1e-8));
    }

    #[test]
    fn a_clear_chord_can_hide_an_arc_crossing_a_hole() {
        let curves = outline(&[[0., 0.]]);
        let uses = [Coedge {
            edge: EdgeId(0),
            reversed: false,
        }; 3];
        let outer = super::check(&curves, &uses, 1e-8, 1).unwrap();
        let axes = ([0.08, 0.03], [-0.03, 0.08]);
        assert!(outer.clears_ellipse([0.3, 0.3], axes.0, axes.1, 1e-8));
        // Inside the tangent triangle, beyond the swept region. A later
        // containment check still has to reject this as an outside hole.
        assert!(outer.clears_ellipse([1.8, 0.9], axes.0, axes.1, 1e-8));
        // The x=1.2 point on the ellipse has y=0.8. Its chord is at y=0.4.
        assert!(!outer.clears_ellipse([1.2, 0.8], axes.0, axes.1, 1e-8));
    }

    #[test]
    fn reversing_the_outline_reverses_the_proved_winding() {
        let mut curves = outline(&[[0., 0.]]);
        assert_eq!(check(&curves, false), Some(1.));
        curves.reverse();
        assert_eq!(check(&curves, true), Some(-1.));
    }

    #[test]
    fn simple_chords_do_not_prove_a_clear_arc() {
        // The segment at y = 0.5 crosses the arc inside its control
        // triangle. The chord polygon alone would be simple.
        let curves = outline(&[
            [-1., 1.],
            [-1., 1.5],
            [1.5, 1.5],
            [1.5, 0.5],
            [2.5, 0.5],
            [2.5, 0.],
        ]);
        assert_eq!(check(&curves, false), None);
        let mut gap = outline(&[[0., 0.]]);
        if let TrimCurve::Line { start, .. } = &mut gap[1] {
            start[0] += 1e-14;
        }
        assert_eq!(check(&gap, false), None);
    }
}
