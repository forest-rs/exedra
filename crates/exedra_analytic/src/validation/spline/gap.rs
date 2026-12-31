// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Whole-curve correspondence for the sides of a clamped net.

use super::{Curve, Error, Point, distance, ends};
use crate::geometry::{NurbsCurve, ParameterRange, SourceBudget};
use alloc::vec;
use core::f64::consts::TAU;
use exedra_curves::enclosure::{
    AngularDirection, EnclosureScratch, PreparedNurbsEnclosure as Prepared, SourceRange,
    line_enclosure,
};

// Face-local proof state. Borrowing the same two sets of rows across
// edges avoids allocating de Casteljau scratch for every comparison.
#[derive(Default)]
pub(super) struct Scratch(Option<(usize, EnclosureScratch)>);

impl Scratch {
    pub(super) fn rows(&mut self, order: usize) -> Result<&mut EnclosureScratch, Error> {
        if self
            .0
            .as_ref()
            .is_none_or(|(capacity, _)| *capacity < order)
        {
            self.0 = Some((order, EnclosureScratch::new(order)?));
        }
        Ok(&mut self.0.as_mut().unwrap().1)
    }
}

pub(super) struct Work<'a> {
    pub(super) budget: &'a mut SourceBudget,
    pub(super) left: Scratch,
    pub(super) right: Scratch,
}

impl<'a> Work<'a> {
    pub(super) fn new(budget: &'a mut SourceBudget) -> Self {
        Self {
            budget,
            left: Scratch::default(),
            right: Scratch::default(),
        }
    }

    pub(super) fn endpoint_gap(
        &mut self,
        source: &Prepared<'_>,
        t: f64,
        p: Point,
    ) -> Result<f64, Error> {
        let scratch = self.left.rows(source.order())?;
        Ok(source
            .enclose([t, t], scratch, || self.budget.enclosure())?
            .distance_bounds(p)?[1])
    }
}

pub(super) fn prepare<'a>(
    curve: &'a Curve,
    range: Option<ParameterRange>,
    reversed: bool,
    work: &mut Work<'_>,
) -> Result<Prepared<'a>, Error> {
    let Curve::Nurbs(n) = curve else {
        return Err(Error::Input);
    };
    let traversal = SourceRange {
        parameters: range.unwrap_or_else(|| n.domain()).bounds(),
        reversed,
    };
    let limits = work.budget.source(curve).ok_or(Error::Limit)?;
    Ok(Prepared::prepare(n.curve().view(), traversal, limits)?)
}

fn compare(
    a: &Prepared<'_>,
    b: &Prepared<'_>,
    points: Option<[Point; 2]>,
    tol: f64,
    work: &mut Work<'_>,
) -> Result<f64, Error> {
    let left = work.left.rows(a.order())?;
    let right = work.right.rows(b.order())?;
    let mut admit = || work.budget.enclosure();
    let mut endpoints = 0_f64;
    if let Some([p, q]) = points {
        for (t, vertex) in [(0., p), (1., q)] {
            let gap = b
                .enclose([t, t], right, &mut admit)?
                .distance_bounds(vertex)?[1];
            endpoints = endpoints.max(gap);
        }
    }
    let mut pair = Pair {
        side: a,
        edge: b,
        left,
        right,
        tol,
    };
    let gap = pair.check(
        [[0., 1.]; 2],
        &mut admit,
        if points.is_some() { 7 } else { 0 },
    )?;
    Ok(endpoints.max(gap))
}

struct Pair<'a, 's> {
    side: &'a Prepared<'a>,
    edge: &'a Prepared<'a>,
    left: &'s mut EnclosureScratch,
    right: &'s mut EnclosureScratch,
    tol: f64,
}

impl Pair<'_, '_> {
    // Every accepted leaf covers its whole interval, including both
    // shared endpoints. Guesses affect the partition, never acceptance.
    fn check(
        &mut self,
        intervals: [[f64; 2]; 2],
        admit: &mut impl FnMut() -> bool,
        depth: u8,
    ) -> Result<f64, Error> {
        let gap = self.side.traversal_gap_upper(
            self.edge,
            intervals,
            [self.left, self.right],
            &mut *admit,
        )?;
        if gap <= self.tol || depth == 0 {
            return Ok(gap);
        }
        let [[s, t], [a, b]] = intervals;
        let mid = (a + b) * 0.5;
        let p = self
            .edge
            .enclose([mid; 2], self.right, &mut *admit)?
            .midpoint();
        let Some(cut) = self.corresponding(p, [s, t], admit)? else {
            return Ok(gap);
        };
        let first = self.check([[s, cut], [a, mid]], admit, depth - 1)?;
        if first > self.tol {
            return Ok(gap);
        }
        let last = self.check([[cut, t], [mid, b]], admit, depth - 1)?;
        Ok(gap.min(first.max(last)))
    }

    // Project onto a short secant to propose a side parameter. Working
    // with the prepared hulls keeps all searches metered and in scratch.
    fn corresponding(
        &mut self,
        p: Point,
        [a, b]: [f64; 2],
        admit: &mut impl FnMut() -> bool,
    ) -> Result<Option<f64>, Error> {
        use exedra_math::{dot, sub};
        let mut sample = |t| self.side.enclose([t; 2], self.left, &mut *admit);
        let mut t = 0.5 * (a + b);
        let h = (b - a) / 1024.;
        // Keep the split independent of the acceptance threshold. An
        // early near miss can spend the entire error allowance at one
        // end of a child interval and make its interior unprovable.
        let mut best = (f64::INFINITY, t);
        for _ in 0..6 {
            if !(a < t && t < b) {
                break;
            }
            let q = sample(t)?;
            let [lower, upper] = q.distance_bounds(p)?;
            if upper >= best.0 {
                break;
            }
            best = (upper, t);
            if lower == 0. {
                break;
            }
            let l = (t - h).max(a);
            let r = (t + h).min(b);
            let d = sub(sample(r)?.midpoint(), sample(l)?.midpoint());
            let step = dot(sub(p, q.midpoint()), d) / dot(d, d);
            t += (r - l) * step;
        }
        Ok((best.0 <= self.tol).then_some(best.1))
    }
}

pub(super) fn seam(a: &Curve, b: &Curve, tol: f64, work: &mut Work<'_>) -> Result<f64, Error> {
    let a = prepare(a, None, false, work)?;
    let b = prepare(b, None, false, work)?;
    compare(&a, &b, None, tol, work)
}

pub(super) fn edge(
    side: &Curve,
    reverse: bool,
    edge: &Curve,
    range: ParameterRange,
    vertices: [Point; 2],
    tol: f64,
    work: &mut Work<'_>,
) -> Result<Option<f64>, Error> {
    let a = prepare(side, None, reverse, work)?;
    let mut pair = ends(side);
    if reverse {
        pair.reverse();
    }
    piece(&a, Some(pair), edge, range, vertices, tol, work)
}

pub(super) fn line_segment(
    line: &crate::geometry::Line,
    range: ParameterRange,
    vertices: [Point; 2],
) -> Result<(Curve, f64, f64), Error> {
    // Represent the segment by its rounded endpoints. Affinity
    // bounds the substitution error by the larger endpoint error.
    let traversal = SourceRange {
        parameters: range.bounds(),
        reversed: false,
    };
    let mut points = [[0.; 3]; 2];
    let mut error = 0_f64;
    let mut endpoint = 0_f64;
    for (i, t) in [0., 1.].into_iter().enumerate() {
        let p = line_enclosure(line.origin(), line.direction(), traversal, [t, t])?;
        points[i] = p.midpoint();
        error = error.max(p.distance_bounds(points[i])?[1]);
        endpoint = endpoint.max(p.distance_bounds(vertices[i])?[1]);
    }
    let segment = NurbsCurve::new(2, vec![0., 0., 1., 1.], points.to_vec(), None)
        .map_err(|_| Error::Numeric)?;
    let segment = Curve::nurbs(segment).map_err(|_| Error::Numeric)?;
    Ok((segment, error, endpoint))
}

pub(super) fn piece(
    a: &Prepared<'_>,
    exact_ends: Option<[Point; 2]>,
    edge: &Curve,
    range: ParameterRange,
    vertices: [Point; 2],
    tol: f64,
    work: &mut Work<'_>,
) -> Result<Option<f64>, Error> {
    match edge {
        Curve::Nurbs(_) => {
            let b = prepare(edge, Some(range), false, work)?;
            Ok(Some(compare(a, &b, Some(vertices), tol, work)?))
        }
        Curve::Line(line) => {
            let (segment, error, endpoint) = line_segment(line, range, vertices)?;
            let b = prepare(&segment, None, false, work)?;
            let gap = compare(a, &b, None, tol, work)?;
            Ok(Some((gap + error).next_up().max(endpoint)))
        }
        Curve::Circle(_) | Curve::Ellipse(_) => {
            let Some(gap) = arc(a, exact_ends, edge, range, tol, work)? else {
                return Ok(None);
            };
            let (frame, [major, _]) = edge.harmonic().ok_or(Error::Input)?;
            let scale = frame.rows.iter().map(|r| r[3].abs()).fold(major, f64::max);
            let mut bound = gap;
            for (t, v) in range.bounds().into_iter().zip(vertices) {
                let p = edge.evaluate(t).ok_or(Error::Numeric)?.point;
                bound = bound.max((distance(p, v)? + 256. * f64::EPSILON * scale).next_up());
            }
            Ok(Some(bound))
        }
    }
}

// A rational conic arc need not move at uniform angular speed.
// Project to the conic, then linearly adjust the *angle* to map
// the two projected ends to the bounded edge's actual end angles.
fn arc(
    source: &Prepared<'_>,
    exact_ends: Option<[Point; 2]>,
    edge: &Curve,
    range: ParameterRange,
    tol: f64,
    work: &mut Work<'_>,
) -> Result<Option<f64>, Error> {
    let scratch = work.left.rows(source.order())?;
    let mut admit = || work.budget.enclosure();
    let [lo, hi] = range.bounds();
    let (frame, [major, minor]) = edge.harmonic().ok_or(Error::Input)?;
    if range.span() > TAU || lo.abs().max(hi.abs()) > 2. * TAU {
        return Ok(None);
    }
    // Positive scaling of Y preserves strict angular orientation
    // and whole turns, though it changes the angle within a turn.
    let Some(travel) = source.angular_traversal(frame, scratch, &mut admit)? else {
        return Ok(None);
    };
    let full = range.span() == TAU;
    if travel.direction != AngularDirection::Increasing
        || travel.complete_turns != Some(usize::from(full))
        || (full && !exact_ends.is_some_and(|[a, b]| a == b))
    {
        return Ok(None);
    }
    let radial =
        source.elliptic_cylinder_gap_upper(frame, [major, minor], tol, scratch, &mut admit)?;
    if radial >= minor * 0.25 || radial > tol {
        return Ok(None);
    }
    let z = source
        .project(
            [0., 1.],
            frame.rows.map(|r| r[3]),
            frame.rows.map(|r| r[2]),
            scratch,
            &mut admit,
        )?
        .bounds();
    let height = z[0].abs().max(z[1].abs());
    // A cut inside a knot span has no exact endpoint control. Enclose
    // both endpoints and propagate midpoint uncertainty into the angles.
    let mut uncertainty = 0_f64;
    let pair = if let Some(pair) = exact_ends {
        pair
    } else {
        let mut pair = [[0.; 3]; 2];
        for (p, t) in pair.iter_mut().zip([0., 1.]) {
            let bounds = source.enclose([t, t], scratch, &mut admit)?;
            *p = bounds.midpoint();
            uncertainty = uncertainty.max(bounds.distance_bounds(*p)?[1]);
        }
        pair
    };
    let [Some(a), Some(b)] = pair.map(|p| match edge {
        Curve::Circle(c) => c.parameter(p),
        Curve::Ellipse(e) => e.parameter(p),
        _ => None,
    }) else {
        return Ok(None);
    };
    let scale = frame.rows.iter().map(|r| r[3].abs()).fold(major, f64::max);
    // The radial bound keeps both projected endpoints off the axis.
    // Guard subtraction in a translated frame and the angle branch.
    let guard = 1024. * f64::EPSILON * (scale / minor) + 4. * uncertainty / minor;
    let sweep = if full {
        TAU
    } else {
        let sweep = if b < a { b - a + TAU } else { b - a };
        if sweep <= guard || TAU - sweep <= guard {
            return Ok(None);
        }
        sweep
    };
    let start = a + TAU * libm::round((lo - a) / TAU);
    let correction = (start - lo).abs().max((start + sweep - hi).abs()) + guard;
    // The column dot products of the checked frame A differ from
    // identity by at most FRAME_TOLERANCE up to rounding. The row sum
    // bound on AᵀA - I also bounds AAᵀ - I. Leave room for roundoff.
    let defect = 8. * crate::geometry::FRAME_TOLERANCE;
    let stretch = 1. + defect;
    let gap = radial + stretch * (height + major * correction);
    if gap <= tol || major != minor {
        return Ok(gap.is_finite().then_some(gap.next_up()));
    }
    // On a circle, radial and angular errors combine by the cosine
    // law. The local squared gap is (rho-R)² + z² + 2 rho R (1-cos θ).
    // Bound the last term by max(rho,R)² θ². On an ellipse the radial
    // direction need not be perpendicular to the tangent.
    let add = |a: f64, b: f64| (a + b).next_up();
    let mul = |a: f64, b: f64| (a * b).next_up();
    // For source displacement d and projected cylinder coordinates q,
    // |d - A q| <= radial. Bound |Aᵀd - q| and |d - A Aᵀd| separately.
    let size = add(major, height);
    let r = add(mul(stretch, radial), mul(defect, size));
    let reconstruction = mul(defect, add(radial, mul(stretch, size)));
    let tangent = mul(add(major, r), correction);
    let local = super::PointEnclosure::point([r, height, tangent])?.distance_bounds([0.; 3])?[1];
    let bound = add(reconstruction, mul(stretch, local));
    Ok(bound.is_finite().then_some(bound))
}
