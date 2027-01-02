// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Conic edges and their trims on planar and periodic faces.

use super::*;
use core::f64::consts::{PI, TAU};
use exedra_math::{Placement3, cross};

fn column(frame: Placement3, i: usize) -> [f64; 3] {
    frame.rows.map(|row| row[i])
}

impl Entity<'_> {
    pub(super) fn cone(self, unit: f64) -> Result<Surface> {
        const KIND: &str = "CONICAL_SURFACE";
        let (frame, radius) = self.round_parameters(KIND, unit)?;
        let angle = self.arg(KIND, 3)?.text().parse::<f64>().unwrap_or(0.);
        if !(angle > 0. && angle < core::f64::consts::FRAC_PI_2) {
            return Err(self.problem(Problem::Expected("cone semi-angle in (0, pi/2)")));
        }
        // The native chart uses axial height, not slant distance.
        let (sin, cos) = exedra_math::Real::sin_cos(angle);
        Surface::cone(frame, radius, sin / cos).map_err(|_| self.problem(Problem::Expected("cone")))
    }

    pub(super) fn round_parameters(
        self,
        kind: &'static str,
        unit: f64,
    ) -> Result<(Placement3, f64)> {
        let frame = self.follow(kind, 1)?.frame(unit)?;
        Ok((frame, self.radius(kind, unit)?))
    }

    pub(super) fn radius(self, kind: &'static str, unit: f64) -> Result<f64> {
        let radius = self.arg(kind, 2)?.text().parse::<f64>().unwrap_or(0.) * unit;
        if !radius.is_finite() || radius <= 0. {
            return Err(self.problem(Problem::Expected("positive finite radius")));
        }
        Ok(radius)
    }

    pub(super) fn conic(
        self,
        unit: f64,
        same: bool,
        a: [f64; 3],
        b: [f64; 3],
        closed: bool,
    ) -> Result<(Curve, ParameterRange)> {
        let ellipse = self.find("ELLIPSE")?.is_some();
        let kind = if ellipse { "ELLIPSE" } else { "CIRCLE" };
        let (frame, major) = self.round_parameters(kind, unit)?;
        let center = column(frame, 3);
        let z = scale(column(frame, 2), if same { 1. } else { -1. });
        // Circles have no distinguished major axis. Use a common basis
        // across independently authored arcs, even when their reference
        // directions differ. For a closed circle keep the seam at zero.
        let x = if ellipse {
            column(frame, 0)
        } else if closed {
            sub(a, center)
        } else if z[0].abs() < 0.9 {
            [1., 0., 0.]
        } else {
            [0., 1., 0.]
        };
        let y = normalize(cross(z, x)).ok_or_else(|| self.problem(Problem::Axes))?;
        let frame = Placement3::from_axes(cross(y, z), y, z, center);
        let invalid = || self.problem(Problem::Expected("conic edge interval"));
        let curve = if ellipse {
            let minor = self
                .arg(kind, 3)?
                .text()
                .parse::<f64>()
                .map_err(|_| invalid())?
                * unit;
            Curve::ellipse(frame, major, minor)
                .map_err(|_| self.problem(Problem::Expected("ordered positive ellipse radii")))?
        } else {
            Curve::circle(frame, major).map_err(|_| invalid())?
        };
        // Opposite axes negate the sine basis. Choose the period before
        // negating the interval so adjacent arcs still share bit-exact
        // parameters, even at a cut or with opposite edge directions.
        let reflected =
            !closed && !ellipse && z.into_iter().find(|v| *v != 0.).is_some_and(|v| v < 0.);
        let angle = |p| {
            let u = match &curve {
                Curve::Circle(c) => c.parameter(p),
                Curve::Ellipse(e) => e.parameter(p),
                _ => unreachable!(),
            }
            .ok_or_else(invalid)?;
            let u = if reflected { -u } else { u };
            Ok::<_, DataError>(if u < 0. { u + TAU } else { u })
        };
        let (a, b) = if reflected { (b, a) } else { (a, b) };
        let start = if closed && !ellipse { 0. } else { angle(a)? };
        let end = if closed {
            start + TAU
        } else {
            let end = angle(b)?;
            let end = if end < start { end + TAU } else { end };
            if end - start >= TAU {
                return Err(invalid());
            }
            end
        };
        let (start, end) = if reflected {
            (-end, -start)
        } else {
            (start, end)
        };
        Ok((
            curve,
            ParameterRange::new(start, end).map_err(|_| invalid())?,
        ))
    }
}

impl Reader {
    // A single vertex names the cut in both periodic directions. Keep
    // the support frame and put the chart origin at its two parameters.
    pub(super) fn vertex_torus(
        &mut self,
        source: Entity<'_>,
        surface: Surface,
        sense: Sense,
        point: Entity<'_>,
    ) -> Result<()> {
        let Surface::Torus(torus) = &surface else {
            unreachable!()
        };
        self.remaining = self
            .remaining
            .checked_sub(4)
            .ok_or_else(|| source.problem(Problem::Expected("coedge budget")))?;
        let vertex = self.vertex(point)?;
        let p = self.parts.vertices[vertex.index()];
        let invalid = || point.problem(Problem::Expected("point on ring torus"));
        let [u, v] = surface.parameters(p).ok_or_else(invalid)?;
        let corner = surface.evaluate([u, v]).ok_or_else(invalid)?.point;
        if exedra_math::norm(sub(p, corner)) > self.max_gap {
            return Err(invalid());
        }
        let frame = torus.frame();
        let (su, cu) = exedra_math::Real::sin_cos(u);
        let (sv, cv) = exedra_math::Real::sin_cos(v);
        let radial = frame.transform_vector([cu, su, 0.]);
        let z = column(frame, 2);
        let center = column(frame, 3);
        let major = torus.major_radius();
        let minor = torus.minor_radius();
        let mut parallel = frame;
        for (row, x) in parallel
            .rows
            .iter_mut()
            .zip(add(center, scale(z, minor * sv)))
        {
            row[3] = x;
        }
        let meridian = Placement3::from_axes(
            radial,
            z,
            cross(radial, z),
            add(center, scale(radial, major)),
        );
        let turn = |start: f64| ParameterRange::new(start, start + TAU).map_err(|_| invalid());
        let domain = ParameterDomain {
            u: turn(u)?,
            v: turn(v)?,
        };
        let mut seam = |frame, radius, range| {
            let curve = Curve::circle(frame, radius).map_err(|_| invalid())?;
            let id = EdgeId(index(source, self.parts.edges.len())?);
            self.parts
                .edges
                .push(Edge::new(curve, range, vertex, vertex, source.number()));
            Ok::<_, DataError>(id)
        };
        let a = seam(parallel, major + minor * cv, domain.u)?;
        let b = seam(meridian, minor, domain.v)?;
        let mut coedges = Vec::with_capacity(4);
        let mut curves = Vec::with_capacity(4);
        // A trim follows its native edge even when its use is reversed.
        for (edge, reversed, start, end) in [
            (a, false, [u, v], [u + TAU, v]),
            (b, false, [u + TAU, v], [u + TAU, v + TAU]),
            (a, true, [u, v + TAU], [u + TAU, v + TAU]),
            (b, true, [u, v], [u, v + TAU]),
        ] {
            coedges.push(Coedge {
                edge,
                reversed: reversed != (sense == Sense::Reverse),
            });
            curves.push(TrimCurve::Line { start, end });
        }
        if sense == Sense::Reverse {
            coedges.reverse();
            curves.reverse();
        }
        let loop_id = LoopId(index(source, self.parts.loops.len())?);
        self.parts.loops.push(BoundaryLoop { coedges });
        self.parts.trims.push(LoopTrims { loop_id, curves });
        self.loop_sources.push(source.number());
        self.parts.faces.push(Face {
            surface,
            domain,
            sense,
            loops: alloc::vec![loop_id],
            role: source.number(),
        });
        Ok(())
    }

    // A vertex loop fixes a point but leaves the seam free. Choose
    // the polar axis through it and the better conditioned transverse
    // frame axis. The kernel still checks the actual point at the pole.
    pub(super) fn vertex_sphere(
        &mut self,
        source: Entity<'_>,
        sphere: &exedra_analytic::geometry::Sphere,
        sense: Sense,
        point: Entity<'_>,
    ) -> Result<()> {
        self.remaining = self
            .remaining
            .checked_sub(2)
            .ok_or_else(|| source.problem(Problem::Expected("coedge budget")))?;
        let id = self.vertex(point)?;
        let frame = sphere.frame();
        let center = column(frame, 3);
        let z = normalize(sub(center, self.parts.vertices[id.index()]))
            .ok_or_else(|| point.problem(Problem::Expected("point on sphere")))?;
        let [a, b] = [0, 1].map(|i| column(frame, i));
        let reference = if dot(z, a).abs() <= dot(z, b).abs() {
            a
        } else {
            b
        };
        let y = normalize(cross(z, reference)).ok_or_else(|| source.problem(Problem::Axes))?;
        let axes = Placement3::from_axes(cross(y, z), y, z, center);
        let surface =
            Surface::sphere(axes, sphere.radius()).map_err(|_| source.problem(Problem::Axes))?;
        let opposite = axes.transform_point([0., 0., sphere.radius()]);
        let lower = self.collapsed_rim(source, id, sense == Sense::Reverse)?;
        let other = self.pole_vertex(source, opposite)?;
        let upper = self.collapsed_rim(source, other, sense == Sense::Forward)?;
        self.finish_band(surface, sense, [lower, upper], source.number(), false)
    }

    // The longitude at a polar corner cannot serve both incident arcs.
    // With no authored chart, center the loop on the equator instead.
    // The proposal still has to pass the usual projection, winding and
    // whole-interval checks. Preserve every explicit parameter curve.
    pub(super) fn sphere_chart(
        &self,
        support: Entity<'_>,
        ring: Entity<'_>,
        sphere: &exedra_analytic::geometry::Sphere,
    ) -> Result<Option<Surface>> {
        let list = ring.arg("EDGE_LOOP", 1)?;
        if list.kind() != Kind::List || list.children().len() > self.remaining {
            return Ok(None);
        }
        let frame = sphere.frame();
        let center = column(frame, 3);
        let axis = column(frame, 2);
        let mut sum = [0.; 3];
        let mut polar = false;
        let mut all_polar = true;
        let threshold = self.max_gap.max(128. * f64::EPSILON * sphere.radius());
        for value in list.children() {
            let oriented = ring.resolve(value)?;
            let edge = oriented.follow("ORIENTED_EDGE", 3)?;
            // A closed rim with a doubled meridian needs the original
            // seam and pole layout. Rotating it would fold the seam back
            // onto itself in the new chart.
            if edge.follow("EDGE_CURVE", 1)?.number() == edge.follow("EDGE_CURVE", 2)?.number() {
                return Ok(None);
            }
            let (curve, chart) = edge.follow("EDGE_CURVE", 3)?.edge_geometry(support)?;
            if !matches!(chart, Chart::Projected) || curve.find("CIRCLE")?.is_none() {
                return Ok(None);
            }
            let start = if oriented.flag("ORIENTED_EDGE", 4)? {
                1
            } else {
                2
            };
            let p = edge
                .follow("EDGE_CURVE", start)?
                .follow("VERTEX_POINT", 1)?
                .coordinates("CARTESIAN_POINT")?;
            let v = sub(scale(p, self.unit), center);
            let distance = exedra_math::norm(cross(axis, v));
            polar |= distance <= threshold;
            all_polar &= distance <= 128. * f64::EPSILON * sphere.radius();
            sum = add(sum, v);
        }
        // Two meridians can bound a lune. Its antipodal vertices
        // cannot select a new axis by averaging their directions.
        if !polar || (all_polar && list.children().len() == 2) {
            return Ok(None);
        }
        let Some(x) = normalize(sum) else {
            return Ok(None);
        };
        let Some(y) = normalize(cross(axis, x)) else {
            return Ok(None);
        };
        let frame = Placement3::from_axes(x, y, cross(x, y), center);
        Ok(Surface::sphere(frame, sphere.radius()).ok())
    }
}

pub(super) fn section(
    source: Entity<'_>,
    surface: &Surface,
    edge: &Curve,
    range: ParameterRange,
    endpoints: [[f64; 3]; 2],
    max_gap: f64,
    remaining: &mut usize,
) -> Result<TrimCurve> {
    let analytic = match TrimCurve::from_conic(surface, edge, range) {
        Some(trim)
            if trim
                .correspondence_bound(surface, edge, range)
                .is_some_and(|gap| gap <= max_gap) =>
        {
            return Ok(trim);
        }
        other => other,
    };
    // Charge four units per control, as for authored linear splines.
    // Aim below the limit because realization adds the native gap twice.
    let limit = (*remaining / 4).saturating_sub(1).min(4096);
    let fit = |gap| {
        TrimCurve::from_projected_conic(
            surface,
            edge,
            range,
            endpoints,
            gap,
            u32::try_from(limit).unwrap(),
        )
    };
    // If neither fit succeeds, retain any analytic proposal for body
    // validation. It reports the offending face and the geometric gap.
    let trim = fit(max_gap / 4.)
        .or_else(|| fit(max_gap))
        .or(analytic)
        .ok_or_else(|| {
            source.problem(Problem::Expected(
                "conic projection within tolerance and work budget",
            ))
        })?;
    if let TrimCurve::Nurbs { curve, .. } = &trim {
        spline::charge(source, remaining, curve.points().len(), curve.order())?;
    }
    Ok(trim)
}

pub(super) fn angles(curve: &TrimCurve, axis: usize) -> [f64; 2] {
    match curve {
        TrimCurve::Line { start, end } => [start[axis], end[axis]],
        TrimCurve::Harmonic {
            origin,
            linear,
            range,
            ..
        } => range.bounds().map(|t| origin[axis] + linear[axis] * t),
        TrimCurve::ProjectedRim { .. }
        | TrimCurve::ProjectedSpline { .. }
        | TrimCurve::Nurbs { .. } => {
            [0., 1.].map(|t| curve.evaluate(t).expect("checked rim endpoint")[axis])
        }
    }
}

pub(super) fn nearest_copy(delta: f64) -> i32 {
    // A reversed rim can start a full turn away from its
    // principal angle and another turn across the branch cut.
    let count = if delta.abs() > 3. * PI {
        2
    } else if delta.abs() > PI {
        1
    } else {
        0
    };
    if delta < 0. { -count } else { count }
}

// Select the adjacent copy of each trim on the unrolled surface. A shared
// seam edge gets two independent chart lines, one at each end of the period.
pub(super) fn unwrap_loop(
    curves: &mut [TrimCurve],
    coedges: &[Coedge],
    source: Entity<'_>,
    axis: usize,
) -> Result<()> {
    let mut previous: Option<f64> = None;
    for (curve, coedge) in curves.iter_mut().zip(coedges) {
        let [mut a, mut b] = angles(curve, axis);
        if coedge.reversed {
            core::mem::swap(&mut a, &mut b);
        }
        if let Some(u) = previous {
            let copy = nearest_copy(u - a);
            let shift = f64::from(copy) * TAU;
            shift_curve(curve, axis, copy, source)?;
            b += shift;
            if (a + shift - u).abs() > PI {
                return Err(source.problem(Problem::Expected("one angular period")));
            }
        }
        previous = Some(b);
    }
    Ok(())
}

fn shift_curve(curve: &mut TrimCurve, axis: usize, copy: i32, source: Entity<'_>) -> Result<()> {
    let shift = f64::from(copy) * TAU;
    match curve {
        TrimCurve::Line { start, end } => {
            start[axis] += shift;
            end[axis] += shift;
        }
        TrimCurve::Harmonic { origin, .. } => origin[axis] += shift,
        TrimCurve::ProjectedRim { turns, .. } => *turns += copy,
        TrimCurve::ProjectedSpline { turns, .. } => turns[axis] += copy,
        TrimCurve::Nurbs { curve, .. } => {
            if copy != 0 {
                let mut points = curve.points().to_vec();
                for p in &mut points {
                    p[axis] += shift;
                }
                *curve = exedra_analytic::geometry::NurbsCurve::new(
                    curve.order(),
                    curve.knots().to_vec(),
                    points,
                    curve.weights().map(<[f64]>::to_vec),
                )
                .map_err(|_| source.problem(Problem::NonFinite))?;
            }
        }
    }
    Ok(())
}

// Unwrap each ring locally first. Moving an entire hole by the same
// integer number of turns preserves its traversal and chart closure.
pub(super) fn lift_holes(
    trims: &mut [LoopTrims],
    outer: usize,
    source: Entity<'_>,
) -> Result<[f64; 2]> {
    let extent = |ring: &LoopTrims| {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for c in &ring.curves {
            let [a, b] = c
                .bounds()
                .ok_or_else(|| source.problem(Problem::NonFinite))?[0];
            lo = lo.min(a);
            hi = hi.max(b);
        }
        Ok::<_, DataError>([lo, hi])
    };
    let [lo, hi] = extent(&trims[outer])?;
    for (i, ring) in trims.iter_mut().enumerate() {
        if i == outer {
            continue;
        }
        let [a, b] = extent(ring)?;
        // The first trim is on its original turn. The remaining
        // occurrences are at most two copies away after unwrapping.
        let fits = |n: i32| lo < a + f64::from(n) * TAU && b + f64::from(n) * TAU < hi;
        let copy = (-4..=4).find(|&n| fits(n)).ok_or_else(|| {
            source.problem(Problem::Expected("hole inside the cylindrical chart"))
        })?;
        if fits(copy - 1) || fits(copy + 1) {
            return Err(source.problem(Problem::Ambiguous("angular copy of hole")));
        }
        if copy != 0 {
            for c in &mut ring.curves {
                shift_curve(c, 0, copy, source)?;
            }
        }
    }
    Ok([lo, hi])
}

// A circle split into several edges can have independently rounded radii.
// Share the minimax radius only in the inferred chart. Keep every angle
// interval so the native one-turn check still sees gaps and backtracking.
fn split_circle(
    surface: &Surface,
    edges: &[Edge<u64>],
    uses: &[Coedge],
    curves: &[TrimCurve],
) -> Option<Vec<TrimCurve>> {
    if curves.len() < 2 {
        return None;
    }
    let TrimCurve::Harmonic { origin, .. } = curves[0] else {
        return None;
    };
    let (Curve::Circle(first), _) = edges[uses[0].edge.index()].regular()? else {
        return None;
    };
    let frame = first.frame();
    let (mut min, mut max) = (first.radius(), first.radius());
    for (co, trim) in uses.iter().zip(curves).skip(1) {
        let (Curve::Circle(circle), _) = edges[co.edge.index()].regular()? else {
            return None;
        };
        let flip = co.reversed != uses[0].reversed;
        if !matches!(*trim, TrimCurve::Harmonic { origin: p, .. } if p == origin)
            || (0..3).any(|i| {
                let sign = if flip && i != 0 { -1. } else { 1. };
                scale(column(frame, i), sign) != column(circle.frame(), i)
            })
        {
            return None;
        }
        min = min.min(circle.radius());
        max = max.max(circle.radius());
    }
    if min == max {
        return None;
    }
    uses.iter()
        .map(|co| {
            let (Curve::Circle(c), range) = edges[co.edge.index()].regular()? else {
                return None;
            };
            let circle = Curve::circle(c.frame(), min.midpoint(max)).ok()?;
            TrimCurve::from_conic(surface, &circle, range)
        })
        .collect()
}

// At a join between independently rounded conics, prefer translating
// an arc whose other end meets a line. Otherwise fix the opposite end
// so the correction stays local, even in a loop made entirely of arcs.
fn join_planar_arcs(uses: &[Coedge], curves: &mut [TrimCurve]) {
    let n = curves.len();
    for i in 0..n {
        let j = (i + 1) % n;
        let (TrimCurve::Harmonic { origin: a, .. }, TrimCurve::Harmonic { origin: b, .. }) =
            (&curves[i], &curves[j])
        else {
            continue;
        };
        if a == b {
            // Preserve common bases, including arcs split at a period.
            continue;
        }
        let (moving, fixed) = if matches!(curves[(j + 1) % n], TrimCurve::Line { .. }) {
            (j, i)
        } else if matches!(
            curves[if i == 0 { n - 1 } else { i - 1 }],
            TrimCurve::Line { .. }
        ) {
            (i, j)
        } else {
            let Some(target) = curves[j].evaluate(if uses[j].reversed { 1. } else { 0. }) else {
                continue;
            };
            fit_arc_end(&mut curves[i], uses[i].reversed, target);
            continue;
        };
        let corner =
            |k: usize| curves[k].evaluate(if (k == j) != uses[k].reversed { 0. } else { 1. });
        let (Some(from), Some(to)) = (corner(moving), corner(fixed)) else {
            continue;
        };
        if let TrimCurve::Harmonic { origin, .. } = &mut curves[moving] {
            for axis in 0..2 {
                origin[axis] += to[axis] - from[axis];
            }
        }
    }
}

// A similarity can leave a few bits of cancellation at either end.
// Rephase around the mid-angle. In this basis the endpoints are the
// chord midpoint plus or minus sine * sin(half). Keep the radial vector
// and solve for the translation and the other basis vector.
fn centered_arc(curve: &TrimCurve, a: [f64; 2], b: [f64; 2]) -> Option<TrimCurve> {
    let TrimCurve::Harmonic {
        cosine,
        sine,
        range,
        ..
    } = *curve
    else {
        return None;
    };
    if a == b || range.span() >= TAU {
        return None;
    }
    let (s, c) = exedra_math::Real::sin_cos(range.at(0.5)?);
    let radial: [f64; 2] = core::array::from_fn(|k| cosine[k] * c + sine[k] * s);
    let mut half = range.span() * 0.5;
    // A rounded quotient need not multiply back to the dividend.
    // Try nearby representable half angles and radial coefficients.
    // Require exact evaluation at both corners.
    for _ in 0..16 {
        let (s, c) = exedra_math::Real::sin_cos(half);
        let mut cosine = radial;
        let mut origin = [0.; 2];
        for k in 0..2 {
            let mid = a[k].midpoint(b[k]);
            for trial in 0..4 {
                origin[k] = mid - cosine[k] * c;
                if origin[k] + cosine[k] * c == mid || trial == 3 {
                    break;
                }
                cosine[k] = cosine[k].next_up();
            }
        }
        let candidate = TrimCurve::Harmonic {
            origin,
            linear: [0.; 2],
            cosine,
            sine: core::array::from_fn(|k| 0.5 * (b[k] - a[k]) / s),
            range: ParameterRange::new(-half, half).ok()?,
        };
        if candidate.evaluate(0.) == Some(a) && candidate.evaluate(1.) == Some(b) {
            return Some(candidate);
        }
        half = half.next_down();
    }
    None
}

// Close inferred planar outlines containing elliptic arcs. Leave
// common bases intact for the validator's directed period check.
fn centered_outline(uses: &[Coedge], curves: &[TrimCurve]) -> Option<Vec<TrimCurve>> {
    if curves.len() < 2
        || !curves
            .iter()
            .any(|c| matches!(c, TrimCurve::Harmonic { .. }))
    {
        return None;
    }
    let mut scale = 0_f64;
    let mut residual = 0_f64;
    let corner = |i: usize| curves[i].evaluate(if uses[i].reversed { 1. } else { 0. });
    for (i, curve) in curves.iter().enumerate() {
        let j = (i + 1) % curves.len();
        match *curve {
            TrimCurve::Harmonic {
                origin,
                cosine,
                sine,
                ..
            } => {
                if matches!(curves[j], TrimCurve::Harmonic { origin: next, .. } if origin == next) {
                    return None;
                }
                for k in 0..2 {
                    scale = scale.max(origin[k].abs() + cosine[k].abs() + sine[k].abs());
                }
            }
            TrimCurve::Nurbs { ref curve, range } => {
                let [lo, hi] = range.bounds();
                if curve.domain() != [lo, hi]
                    || curve.knots()[0] != lo
                    || *curve.knots().last()? != hi
                {
                    return None;
                }
            }
            TrimCurve::Line { .. } => {}
            _ => return None,
        }
        let end = curve.evaluate(if uses[i].reversed { 0. } else { 1. })?;
        let start = corner(j)?;
        for k in 0..2 {
            scale = scale.max(end[k].abs()).max(start[k].abs());
            residual = residual.max((end[k] - start[k]).abs());
        }
    }
    if residual == 0. || residual > 256. * f64::EPSILON * scale || !scale.is_normal() {
        return None;
    }
    // Put all corners on one binary grid so their midpoint and half
    // difference survive cancellation. For unit <= scale < 2*unit,
    // 6*unit + x stays in [4*unit, 8*unit]. Double the grid step on
    // failure, keeping the rounding within the arithmetic allowance.
    let unit = f64::from_bits((scale.to_bits() >> 52) << 52);
    let mut result = Vec::with_capacity(curves.len());
    for guard in [6., 12., 24., 48., 96., 192.] {
        let base = guard * unit;
        if !base.is_finite() {
            return None;
        }
        let rounded = |i| corner(i).map(|p| p.map(|x| (base + x) - base));
        let mut a = rounded(0)?;
        result.clear();
        for (i, curve) in curves.iter().enumerate() {
            let b = rounded((i + 1) % curves.len())?;
            let (start, end) = if uses[i].reversed { (b, a) } else { (a, b) };
            if start == end {
                break;
            }
            let piece = match curve {
                TrimCurve::Line { .. } => TrimCurve::Line { start, end },
                TrimCurve::Nurbs { curve, range } => {
                    // Only the ends of a clamped spline interpolate the
                    // junctions. Preserve all inner controls and weights.
                    let mut points = curve.points().to_vec();
                    points[0] = start;
                    *points.last_mut()? = end;
                    TrimCurve::Nurbs {
                        curve: exedra_analytic::geometry::NurbsCurve::new(
                            curve.order(),
                            curve.knots().to_vec(),
                            points,
                            curve.weights().map(<[f64]>::to_vec),
                        )
                        .ok()?,
                        range: *range,
                    }
                }
                _ => {
                    let Some(piece) = centered_arc(curve, start, end) else {
                        break;
                    };
                    piece
                }
            };
            result.push(piece);
            a = b;
        }
        if result.len() == curves.len() {
            return Some(result);
        }
    }
    None
}

// The direct similarity mapping one chord to another preserves conics
// and their angle parameter. Apply just its displacement about the fixed
// endpoint, avoiding cancellation when the correction is tiny.
fn fit_arc_end(curve: &mut TrimCurve, reversed: bool, target: [f64; 2]) {
    let (Some(a), Some(b)) = (
        curve.evaluate(if reversed { 1. } else { 0. }),
        curve.evaluate(if reversed { 0. } else { 1. }),
    ) else {
        return;
    };
    let TrimCurve::Harmonic {
        origin,
        cosine,
        sine,
        range,
        ..
    } = curve
    else {
        return;
    };
    if range.span() >= TAU || b == target {
        return;
    }
    let [x, y] = [b[0] - a[0], b[1] - a[1]];
    let [dx, dy] = [target[0] - b[0], target[1] - b[1]];
    let d = x * x + y * y;
    // Never collapse or reverse a chord to close a missing piece.
    if !d.is_finite() || dx * dx + dy * dy >= d {
        return;
    }
    let scale = (dx * x + dy * y) / d;
    let turn = (dy * x - dx * y) / d;
    let adjust = |p: &mut [f64; 2], base: [f64; 2]| {
        let [u, v] = [p[0] - base[0], p[1] - base[1]];
        p[0] += scale * u - turn * v;
        p[1] += turn * u + scale * v;
    };
    adjust(origin, a);
    adjust(cosine, [0.; 2]);
    adjust(sine, [0.; 2]);
}

// Intersect unbounded chart lines before fitting adjacent splines.
// A cylinder can mix linear and angular units, a torus has two angles.
// Restrict both adjustments to the same branch and keep traversal order.
pub(super) fn join_coordinate_lines(uses: &[Coedge], curves: &mut [TrimCurve]) {
    for i in 0..uses.len() {
        let j = (i + 1) % uses.len();

        // At a corner, one line fixes U and the other fixes V.
        // Do not change the branch or close a missing turn.
        let TrimCurve::Line { start: a, end: b } = curves[i] else {
            continue;
        };
        let TrimCurve::Line { start: c, end: d } = curves[j] else {
            continue;
        };
        let end_i = if uses[i].reversed { a } else { b };
        let start_j = if uses[j].reversed { d } else { c };
        for axis in 0..2 {
            if (end_i[axis] - start_j[axis]).abs() >= PI {
                continue;
            }
            let (k, fixed) = match (a[axis] == b[axis], c[axis] == d[axis]) {
                (true, false) => (j, a[axis]),
                (false, true) => (i, c[axis]),
                _ => continue,
            };
            if let TrimCurve::Line { start, end } = &mut curves[k] {
                let (corner, other) = if (k == j) != uses[k].reversed {
                    (start, end)
                } else {
                    (end, start)
                };
                if (fixed - other[axis]) * (corner[axis] - other[axis]) > 0. {
                    corner[axis] = fixed;
                }
            }
        }
    }
}

impl Reader {
    // Fitting a short arc to a spline can amplify a small endpoint
    // displacement. If that fit failed, try the converse on clamped
    // spline ends. Keep the whole basis and all interior controls.
    pub(super) fn join_planar_splines(
        &mut self,
        surface: &Surface,
        boundary: Entity<'_>,
        uses: &[Coedge],
        curves: &mut [TrimCurve],
    ) -> Result<()> {
        let n = uses.len();
        for (i, co) in uses.iter().enumerate() {
            let TrimCurve::Nurbs { curve, range } = &curves[i] else {
                continue;
            };
            let edge = &self.parts.edges[co.edge.index()];
            let Some((source @ Curve::Nurbs(_), domain)) = edge.regular() else {
                continue;
            };
            let knots = curve.knots();
            if range.bounds() != curve.domain()
                || [knots[0], knots[knots.len() - 1]] != curve.domain()
            {
                continue;
            }
            let points = curve.points();
            let ends = [points[0], points[points.len() - 1]];
            let mut targets = ends;
            for (side, j) in [(0, (i + n - 1) % n), (1, (i + 1) % n)] {
                if !matches!(curves[j], TrimCurve::Harmonic { .. }) {
                    continue;
                }
                let k = side ^ usize::from(co.reversed);
                let t = if (side == 0) != uses[j].reversed {
                    1.
                } else {
                    0.
                };
                // The arrangement needs one shared corner even when the
                // independently rounded projections differ by a single ulp.
                if let Some(q) = curves[j].evaluate(t) {
                    targets[k] = q;
                }
            }
            if targets == ends {
                continue;
            }
            spline::charge(boundary, &mut self.spline_work, points.len(), curve.order())?;
            let mut controls = points.to_vec();
            controls[0] = targets[0];
            controls[points.len() - 1] = targets[1];
            let Ok(curve) = exedra_analytic::geometry::NurbsCurve::new(
                curve.order(),
                knots.to_vec(),
                controls,
                curve.weights().map(<[_]>::to_vec),
            ) else {
                continue;
            };
            let candidate = TrimCurve::Nurbs {
                curve,
                range: *range,
            };
            if candidate
                .correspondence_bound(surface, source, domain)
                .is_some_and(|g| g <= self.max_gap)
            {
                curves[i] = candidate;
            }
        }
        Ok(())
    }

    // When two splines meet opposite copies of a meridian, fitting
    // each copy independently can tilt the seam in different directions.
    // Anchor both chart copies to the same spatial circle endpoint.
    fn join_meridian(
        &mut self,
        surface: &Surface,
        boundary: Entity<'_>,
        uses: &[Coedge],
        curves: &mut [TrimCurve],
    ) -> Result<()> {
        let mut cuts = curves.iter().enumerate().filter_map(|(i, c)| match c {
            TrimCurve::Line { start, end } if start[0] == end[0] => Some(i),
            _ => None,
        });
        let (Some(a), Some(b), None) = (cuts.next(), cuts.next(), cuts.next()) else {
            return Ok(());
        };
        if uses[a].edge != uses[b].edge || uses[a].reversed == uses[b].reversed {
            return Ok(());
        }
        let seam = &self.parts.edges[uses[a].edge.index()];
        let Some((circle @ Curve::Circle(_), range)) = seam.regular() else {
            return Ok(());
        };
        let n = uses.len();
        'endpoint: for (end, t) in range.bounds().into_iter().enumerate() {
            let [i, j] = [a, b].map(|k| {
                if (end == 1) != uses[k].reversed {
                    (k + 1) % n
                } else {
                    (k + n - 1) % n
                }
            });
            if i == j
                || ![i, j]
                    .into_iter()
                    .all(|k| matches!(curves[k], TrimCurve::ProjectedSpline { .. }))
            {
                continue;
            }
            let Some(point) = circle.evaluate(t) else {
                continue;
            };
            let vertex = [seam.start, seam.end][end];
            let mut replacements = [None, None];
            for (k, slot) in [i, j].into_iter().zip(&mut replacements) {
                let edge = &self.parts.edges[uses[k].edge.index()];
                let Some((source @ Curve::Nurbs(c), range)) = edge.regular() else {
                    continue 'endpoint;
                };
                if edge.start == edge.end || ![edge.start, edge.end].contains(&vertex) {
                    continue 'endpoint;
                }
                let controls = c.curve().points();
                let mut ends = [controls[0], controls[controls.len() - 1]];
                let anchor = &mut ends[usize::from(edge.end == vertex)];
                if *anchor == point.point {
                    continue;
                }
                *anchor = point.point;
                spline::charge(
                    boundary,
                    &mut self.spline_work,
                    controls.len(),
                    c.curve().order(),
                )?;
                let Some(trim) = TrimCurve::from_projected_nurbs_with_vertices(
                    surface,
                    source,
                    range,
                    ends,
                    self.max_gap,
                ) else {
                    continue 'endpoint;
                };
                *slot = Some(trim);
            }
            for (k, trim) in [i, j].into_iter().zip(replacements) {
                if let Some(trim) = trim {
                    curves[k] = trim;
                }
            }
        }
        Ok(())
    }

    // Adjacent projections have no free line endpoint to move. Rebuild
    // the inferred rim at shared vertices before unwrapping.
    pub(super) fn join_rims(
        &mut self,
        surface: &Surface,
        boundary: Entity<'_>,
        uses: &[Coedge],
        curves: &mut [TrimCurve],
    ) -> Result<()> {
        if matches!(surface, Surface::Torus(_)) {
            return self.join_meridian(surface, boundary, uses, curves);
        }
        let n = uses.len();
        for (i, co) in uses.iter().enumerate() {
            if !matches!(curves[i], TrimCurve::ProjectedRim { .. }) {
                continue;
            }
            let edge = &self.parts.edges[co.edge.index()];
            let Some((source @ Curve::Nurbs(c), range)) = edge.regular() else {
                continue;
            };
            let points = c.curve().points();
            let ends = [points[0], points[points.len() - 1]];
            let mut vertices = ends;
            for (side, j) in [(0, (i + n - 1) % n), (1, (i + 1) % n)] {
                let fixed = match curves[j] {
                    TrimCurve::ProjectedRim { .. } => false,
                    TrimCurve::ProjectedSpline { .. } => true,
                    _ => continue,
                };
                let other = &self.parts.edges[uses[j].edge.index()];
                let Some((Curve::Nurbs(neighbor), adjacent_range)) = other.regular() else {
                    continue;
                };
                let k = side ^ usize::from(co.reversed);
                let l = (1 - side) ^ usize::from(uses[j].reversed);
                let shared = [edge.start, edge.end][k];
                let c = neighbor.curve();
                let knots = c.knots();
                if adjacent_range.bounds() != [knots[0], knots[knots.len() - 1]] {
                    continue;
                }
                let adjacent = c.points();
                // Leave agreeing sources alone, even if the shared vertex
                // was stored at a slightly different precision.
                if shared == [other.start, other.end][l]
                    && ends[k] != adjacent[l * (adjacent.len() - 1)]
                {
                    // A general projection follows its source exactly.
                    // Only the ordered rim can adopt the other endpoint.
                    vertices[k] = if fixed {
                        adjacent[l * (adjacent.len() - 1)]
                    } else {
                        self.parts.vertices[shared.index()]
                    };
                }
            }
            if vertices == ends {
                continue;
            }
            spline::charge(
                boundary,
                &mut self.spline_work,
                points.len(),
                c.curve().order(),
            )?;
            if let Some(trim) = TrimCurve::from_revolved_nurbs_with_vertices(
                surface,
                source,
                range,
                vertices,
                self.max_gap,
            ) {
                curves[i] = trim;
            }
        }
        Ok(())
    }
}

// A large angular offset can swallow a one-ulp correction at a
// much smaller join. Put parameter zero at the shared end and rotate
// the height coefficients into that basis. The caller still checks
// the entire candidate against the original spatial conic.
fn anchored_section(trim: &TrimCurve, start: bool, target: [f64; 2]) -> Option<TrimCurve> {
    let TrimCurve::Harmonic {
        linear,
        cosine,
        sine,
        range,
        ..
    } = *trim
    else {
        return None;
    };
    if cosine[0] != 0. || sine[0] != 0. {
        return None;
    }
    let t = range.bounds()[usize::from(!start)];
    let (s, c) = exedra_math::Real::sin_cos(t);
    let height = cosine[1] * c + sine[1] * s;
    let derivative = sine[1] * c - cosine[1] * s;
    let span = range.span();
    Some(TrimCurve::Harmonic {
        origin: [target[0], target[1] - height],
        linear,
        cosine: [0., height],
        sine: [0., derivative],
        range: if start {
            ParameterRange::new(0., span)
        } else {
            ParameterRange::new(-span, 0.)
        }
        .ok()?,
    })
}

// First fit inferred conic ends to their spline neighbors. A generator
// can then use the resulting corner independently at either end.
fn join_conics_to_splines(
    surface: &Surface,
    edges: &[Edge<u64>],
    uses: &[Coedge],
    curves: &mut [TrimCurve],
    max_gap: f64,
) {
    let n = uses.len();
    for (i, co) in uses.iter().enumerate() {
        let Some((edge @ (Curve::Circle(_) | Curve::Ellipse(_)), range)) =
            edges[co.edge.index()].regular()
        else {
            continue;
        };
        if matches!(curves[i], TrimCurve::Line { .. }) {
            continue;
        }
        for (j, before) in [((i + n - 1) % n, true), ((i + 1) % n, false)] {
            if !matches!(
                edges[uses[j].edge.index()].regular(),
                Some((Curve::Nurbs(_), _))
            ) {
                continue;
            }
            let start = before != co.reversed;
            let (Some(p), Some(q)) = (
                curves[i].evaluate(if start { 0. } else { 1. }),
                curves[j].evaluate(if before == uses[j].reversed { 0. } else { 1. }),
            ) else {
                continue;
            };
            if p == q || (!matches!(surface, Surface::Plane(_)) && (p[0] - q[0]).abs() >= PI) {
                continue;
            }
            let candidate = match &curves[i] {
                TrimCurve::Harmonic { .. } if matches!(surface, Surface::Plane(_)) => {
                    let mut arc = curves[i].clone();
                    fit_arc_end(&mut arc, start, q);
                    arc
                }
                TrimCurve::Harmonic { .. } if matches!(surface, Surface::Cylinder(_)) => {
                    // Shifting the phase also shifts the other end. Only
                    // do this when a generator can follow that endpoint.
                    let other = if before { (i + 1) % n } else { (i + n - 1) % n };
                    if !matches!(
                        edges[uses[other].edge.index()].regular(),
                        Some((Curve::Line(_), _))
                    ) {
                        continue;
                    }
                    let Some(candidate) = anchored_section(&curves[i], start, q) else {
                        continue;
                    };
                    candidate
                }
                TrimCurve::Nurbs { curve, range }
                    if curve.order() == 2 && curve.weights().is_none() =>
                {
                    let mut points = curve.points().to_vec();
                    let k = if start { 0 } else { points.len() - 1 };
                    points[k] = q;
                    let Ok(curve) = exedra_analytic::geometry::NurbsCurve::new(
                        2,
                        curve.knots().to_vec(),
                        points,
                        None,
                    ) else {
                        continue;
                    };
                    TrimCurve::Nurbs {
                        curve,
                        range: *range,
                    }
                }
                _ => continue,
            };
            if candidate
                .correspondence_bound(surface, edge, range)
                .is_some_and(|g| g <= max_gap)
            {
                curves[i] = candidate;
            }
        }
    }
}

// A translation preserves the parameterization. If it rounds away
// the correction, try the same local basis as a spline join.
fn translated_section(
    curve: &TrimCurve,
    start: bool,
    from: [f64; 2],
    target: [f64; 2],
) -> Option<TrimCurve> {
    let translate = |p: &mut [f64; 2]| {
        for axis in 0..2 {
            p[axis] += target[axis] - from[axis];
        }
    };
    let mut candidate = curve.clone();
    match &mut candidate {
        TrimCurve::Line { start, end } => {
            translate(start);
            translate(end);
        }
        TrimCurve::Harmonic { origin, .. } => {
            translate(origin);
            if candidate.evaluate(if start { 0. } else { 1. }) != Some(target) {
                return anchored_section(curve, start, target);
            }
        }
        _ => return None,
    }
    Some(candidate)
}

// Independently fitted sections of a cylinder or arcs on a parallel
// can disagree at a common vertex. Walk each run in traversal order,
// including a run split by the loop origin. Translate the inferred
// chart only. The adjoining generators can then follow its endpoints.
fn join_sections(
    surface: &Surface,
    edges: &[Edge<u64>],
    uses: &[Coedge],
    curves: &mut [TrimCurve],
    max_gap: f64,
) {
    let n = uses.len();
    let follows = |j: usize, curves: &[TrimCurve]| {
        let i = (j + n - 1) % n;
        let source = |k: usize| edges[uses[k].edge.index()].regular().map(|(c, _)| c);
        match (&curves[i], &curves[j]) {
            (TrimCurve::Line { .. }, TrimCurve::Line { .. }) => matches!(
                (source(i), source(j)),
                (Some(Curve::Circle(_)), Some(Curve::Circle(_)))
            ),
            (TrimCurve::Harmonic { .. }, TrimCurve::Harmonic { .. }) => {
                matches!(surface, Surface::Cylinder(_))
            }
            _ => false,
        }
    };
    let first = (0..n).find(|&i| !follows(i, curves)).unwrap_or(0);
    for offset in 1..n {
        let j = (first + offset) % n;
        if !follows(j, curves) {
            continue;
        }
        let i = (j + n - 1) % n;
        let (Some(a), Some(b)) = (
            curves[i].evaluate(if uses[i].reversed { 0. } else { 1. }),
            curves[j].evaluate(if uses[j].reversed { 1. } else { 0. }),
        ) else {
            continue;
        };
        if a == b || (a[0] - b[0]).abs() >= PI {
            continue;
        }
        let Some(candidate) = translated_section(&curves[j], !uses[j].reversed, b, a) else {
            continue;
        };
        let (source, range) = edges[uses[j].edge.index()].regular().unwrap();
        if candidate
            .correspondence_bound(surface, source, range)
            .is_some_and(|g| g <= max_gap)
        {
            curves[j] = candidate;
        }
    }
}

// A vertex and its incident curves may have independently rounded coordinates.
// Derive a shared chart corner without changing either 3D curve. The body
// checks the full correspondence of both trims, including their endpoints.
pub(super) fn join_projected(
    surface: &Surface,
    edges: &[Edge<u64>],
    uses: &[Coedge],
    curves: &mut [TrimCurve],
    max_gap: f64,
) {
    let planar = matches!(surface, Surface::Plane(_));
    if planar {
        join_planar_arcs(uses, curves);
    }
    if matches!(surface, Surface::Cylinder(_) | Surface::Cone(_)) {
        join_sections(surface, edges, uses, curves, max_gap);
    }
    join_conics_to_splines(surface, edges, uses, curves, max_gap);
    if planar {
        // Replace the entire loop or none of it. Short chords can make
        // the basis solve ill-conditioned even with a tiny residual.
        if let Some(mut candidate) =
            split_circle(surface, edges, uses, curves).or_else(|| centered_outline(uses, curves))
            && candidate.iter().zip(uses).all(|(trim, co)| {
                let (edge, range) = edges[co.edge.index()].regular().unwrap();
                trim.correspondence_bound(surface, edge, range)
                    .is_some_and(|bound| bound <= max_gap)
            })
        {
            curves.swap_with_slice(&mut candidate);
            return;
        }
    }
    join_line_ends(surface, edges, uses, curves, max_gap);
}

// On planes this updates only projected lines. Their neighbors can
// supply exact corners even when their charts were authored.
pub(super) fn join_line_ends(
    surface: &Surface,
    edges: &[Edge<u64>],
    uses: &[Coedge],
    curves: &mut [TrimCurve],
    max_gap: f64,
) {
    let planar = matches!(surface, Surface::Plane(_));
    let geometry = |i: usize| edges[uses[i].edge.index()].regular().unwrap().0;
    let projected = |trim: &TrimCurve| {
        matches!(
            trim,
            TrimCurve::ProjectedRim { .. } | TrimCurve::ProjectedSpline { .. }
        ) || (matches!(surface, Surface::Cylinder(_))
            && matches!(trim, TrimCurve::Harmonic { .. } | TrimCurve::Nurbs { .. }))
    };
    let adjustable = |edge: &Curve| {
        matches!(edge, Curve::Circle(_))
            || matches!(
                (edge, surface),
                (Curve::Line(_), Surface::Cylinder(_) | Surface::Cone(_))
            )
    };
    for i in 0..uses.len() {
        let j = (i + 1) % uses.len();
        let (line, rim) = match (geometry(i), geometry(j)) {
            (Curve::Line(_), Curve::Ellipse(_) | Curve::Nurbs(_)) if planar => (i, j),
            (Curve::Ellipse(_) | Curve::Nurbs(_), Curve::Line(_)) if planar => (j, i),
            (Curve::Line(_), Curve::Line(_))
                if matches!(surface, Surface::Cylinder(_) | Surface::Cone(_)) =>
            {
                (i, j)
            }
            (edge, _) if adjustable(edge) && projected(&curves[j]) => (i, j),
            (_, edge) if adjustable(edge) && projected(&curves[i]) => (j, i),
            (Curve::Line(_), Curve::Circle(_)) => (i, j),
            (Curve::Circle(_), Curve::Line(_)) => (j, i),
            _ => continue,
        };
        // At a join we need the end of i and the start of j in traversal order.
        let at_start = |k: usize| (k == j) != uses[k].reversed;
        let Some(p) = curves[rim].evaluate(if at_start(rim) { 0. } else { 1. }) else {
            continue;
        };
        if projected(&curves[rim]) || matches!(geometry(rim), Curve::Line(_)) && !planar {
            // The projection follows the original spatial curve throughout.
            // Match its endpoint only when the adjusted chart follows
            // the original generator or circle on the same turn.
            let (edge, range) = edges[uses[line].edge.index()].regular().unwrap();
            let TrimCurve::Line { mut start, mut end } = curves[line] else {
                continue;
            };
            let torus = matches!(surface, Surface::Torus(_));
            let axis = usize::from(
                matches!(geometry(line), Curve::Line(_))
                    || torus && (end[1] - start[1]).abs() > (end[0] - start[0]).abs(),
            );
            let sweep = end[axis] - start[axis];
            let corner = if at_start(line) { &mut start } else { &mut end };
            if (corner[0] - p[0]).abs() >= PI || (torus && (corner[1] - p[1]).abs() >= PI) {
                continue;
            }
            *corner = p;
            let adjusted = TrimCurve::Line { start, end };
            if (end[axis] - start[axis]) * sweep > 0.
                && adjusted
                    .correspondence_bound(surface, edge, range)
                    .is_some_and(|gap| gap <= max_gap)
            {
                curves[line] = adjusted;
            }
            continue;
        }
        let TrimCurve::Line { start, end } = &mut curves[line] else {
            continue;
        };
        let corner = if at_start(line) { start } else { end };
        if planar {
            *corner = p;
        } else if (corner[0] - p[0]).abs() < PI {
            // On a surface of revolution the generator fixes the angle,
            // while the circle fixes the height. Keep the unwrapped turn.
            corner[1] = p[1];
            let angle = corner[0];
            if let TrimCurve::Line { start, end } = &mut curves[rim] {
                let u = if at_start(rim) { start } else { end };
                u[0] = angle;
            }
        }
    }
    if matches!(surface, Surface::Cylinder(_) | Surface::Cone(_)) {
        level_circles(surface, edges, uses, curves, max_gap);
        align_seams(surface, edges, uses, curves, max_gap);
    }
}

// A circle between a projected spline and a straight generator can
// take its height from the spline at both ends. Moving only one end
// would tilt the parallel and can introduce a second intersection
// at an almost tangent return. Check both changed trims together.
fn level_circles(
    surface: &Surface,
    edges: &[Edge<u64>],
    uses: &[Coedge],
    curves: &mut [TrimCurve],
    max_gap: f64,
) {
    let n = uses.len();
    let edge = |i: usize| edges[uses[i].edge.index()].regular();
    for i in 0..n {
        let TrimCurve::Line { start, end } = curves[i] else {
            continue;
        };
        if start[1] == end[1] {
            continue;
        }
        let prev = (i + n - 1) % n;
        let next = (i + 1) % n;
        let (rim, line) = match (&curves[prev], &curves[next]) {
            (TrimCurve::ProjectedRim { .. }, TrimCurve::Line { .. }) => (prev, next),
            (TrimCurve::Line { .. }, TrimCurve::ProjectedRim { .. }) => (next, prev),
            _ => continue,
        };
        let (Some((circle @ Curve::Circle(_), span)), Some((generator @ Curve::Line(_), range))) =
            (edge(i), edge(line))
        else {
            continue;
        };
        let TrimCurve::Line { start: a, end: b } = curves[line] else {
            continue;
        };
        // Work in canonical edge order. Only the circle-generator
        // corner moves, so neither neighboring join needs propagation.
        let mut arc = [start, end];
        let mut side = [a, b];
        let fixed = usize::from((rim == next) != uses[i].reversed);
        let moving = usize::from((line == prev) != uses[line].reversed);
        let t = if (rim == prev) != uses[rim].reversed {
            1.
        } else {
            0.
        };
        let z = arc[fixed][1];
        let other = side[1 - moving][1];
        if arc[1 - fixed] != side[moving]
            || (side[moving][1] - other) * (z - other) <= 0.
            || curves[rim].evaluate(t) != Some(arc[fixed])
        {
            continue;
        }
        arc[1 - fixed][1] = z;
        side[moving][1] = z;
        let segment = |[start, end]: [[f64; 2]; 2]| TrimCurve::Line { start, end };
        let level = segment(arc);
        let side = segment(side);
        if level
            .correspondence_bound(surface, circle, span)
            .is_some_and(|g| g <= max_gap)
            && side
                .correspondence_bound(surface, generator, range)
                .is_some_and(|g| g <= max_gap)
        {
            curves[i] = level;
            curves[line] = side;
        }
    }
}

// A full circle can take its phase from the far end of the seam.
// Otherwise independently rounded ends can tilt the two copies of
// a generator and make the chart wider than a turn. Check the entire
// circle and both seam uses before replacing any inferred trim.
fn align_seams(
    surface: &Surface,
    edges: &[Edge<u64>],
    uses: &[Coedge],
    curves: &mut [TrimCurve],
    max_gap: f64,
) {
    let n = uses.len();
    for (i, co) in uses.iter().enumerate() {
        let left = (i + n - 1) % n;
        let right = (i + 1) % n;
        let rim = &edges[co.edge.index()];
        let seam = &edges[uses[left].edge.index()];
        if uses[left].edge != uses[right].edge
            || uses[left].reversed == uses[right].reversed
            || rim.start != rim.end
            || !matches!(rim.regular(), Some((Curve::Circle(_), _)))
            || !matches!(seam.regular(), Some((Curve::Line(_), _)))
        {
            continue;
        }
        let TrimCurve::Line { mut start, mut end } = curves[i] else {
            continue;
        };
        let straighten = |j: usize| {
            let TrimCurve::Line { mut start, mut end } = curves[j] else {
                return None;
            };
            let u = if seam.start == rim.start {
                end[0]
            } else {
                start[0]
            };
            start[0] = u;
            end[0] = u;
            Some((u, TrimCurve::Line { start, end }))
        };
        let (Some((a, first)), Some((b, last))) = (straighten(left), straighten(right)) else {
            continue;
        };
        let [u, v] = if co.reversed { [b, a] } else { [a, b] };
        if (start[0] == u && end[0] == v)
            || (start[0] - u).abs() >= PI
            || (end[0] - v).abs() >= PI
            || ((v - u) - (end[0] - start[0])).abs() > 256. * f64::EPSILON * TAU
        {
            continue;
        }
        start[0] = u;
        end[0] = v;
        let proposal = [
            (left, first),
            (i, TrimCurve::Line { start, end }),
            (right, last),
        ];
        if proposal.iter().all(|(j, t)| {
            let (edge, range) = edges[uses[*j].edge.index()].regular().unwrap();
            t.correspondence_bound(surface, edge, range)
                .is_some_and(|g| g <= max_gap)
        }) {
            for (j, t) in proposal {
                curves[j] = t;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn perpendicular_chart_lines_share_one_corner_without_reversing_a_short_rim() {
        let uses = [
            Coedge {
                edge: EdgeId(0),
                reversed: true,
            },
            Coedge {
                edge: EdgeId(1),
                reversed: false,
            },
        ];
        let rim = TrimCurve::Line {
            start: [1., 0.],
            end: [0., 0.],
        };
        let mut curves = [
            rim.clone(),
            TrimCurve::Line {
                start: [1. + 3e-13, 1e-16],
                end: [1. + 3e-13, 1.],
            },
        ];
        join_coordinate_lines(&uses, &mut curves);
        assert_eq!(curves[0].evaluate(0.), Some([1. + 3e-13, 0.]));
        assert_eq!(curves[1].evaluate(0.), curves[0].evaluate(0.));
        assert_eq!(curves[0].evaluate(1.), rim.evaluate(1.));
    }

    #[test]
    fn section_phase_preserves_a_corner_smaller_than_the_angular_offset() {
        let trim = TrimCurve::Harmonic {
            origin: [8., 2.],
            linear: [-1., 0.],
            cosine: [0., 0.5],
            sine: [0., -0.25],
            range: ParameterRange::new(7.5, 7.875).unwrap(),
        };
        for start in [false, true] {
            let fraction = if start { 0. } else { 1. };
            let [angle, height] = trim.evaluate(fraction).unwrap();
            let target = [angle.next_up(), height];
            assert_eq!(8. + (target[0] - angle), 8.);
            let fitted = translated_section(&trim, start, [angle, height], target).unwrap();
            assert_eq!(fitted.evaluate(fraction), Some(target));
            for f in [0., 0.25, 0.5, 0.75, 1.] {
                let a = trim.evaluate(f).unwrap();
                let b = fitted.evaluate(f).unwrap();
                assert!((a[0] - b[0]).abs() < 1e-14 && (a[1] - b[1]).abs() < 1e-14);
            }
        }
    }

    #[test]
    fn a_split_parallel_can_straddle_the_loop_origin() {
        let surface = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap();
        let circle = Curve::circle(Placement3::IDENTITY, 1.).unwrap();
        let line = Curve::line([1., 0., 0.], [0., 0., 1.]).unwrap();
        let mut frame = Placement3::IDENTITY;
        frame.rows[2][3] = 1e-9;
        let upper = Curve::circle(frame, 1.).unwrap();
        let edges = [
            Edge::new(
                circle,
                ParameterRange::new(1., 2.).unwrap(),
                VertexId(1),
                VertexId(2),
                1,
            ),
            Edge::new(line, ParameterRange::UNIT, VertexId(2), VertexId(0), 2),
            Edge::new(upper, ParameterRange::UNIT, VertexId(0), VertexId(1), 3),
        ];
        let mut uses = [0, 1, 2].map(|i| Coedge {
            edge: EdgeId(i),
            reversed: false,
        });
        let mut trims = [
            TrimCurve::Line {
                start: [1., 0.],
                end: [2., 0.],
            },
            TrimCurve::Line {
                start: [2., 0.],
                end: [2., 1.],
            },
            TrimCurve::Line {
                start: [0., 1e-9],
                end: [1., 1e-9],
            },
        ];
        for reverse in [false, true] {
            if reverse {
                uses.reverse();
                trims.reverse();
                for co in &mut uses {
                    co.reversed = true;
                }
            }
            let mut candidate = trims.clone();
            join_sections(&surface, &edges, &uses, &mut candidate, 1e-12);
            assert_eq!(candidate, trims);
            join_sections(&surface, &edges, &uses, &mut candidate, 1e-8);
            let (a, b) = if reverse { (0, 2) } else { (2, 0) };
            assert_eq!(candidate[a].evaluate(1.), candidate[b].evaluate(0.));
            assert_eq!(candidate[1], trims[1]);
        }
    }

    #[test]
    fn a_full_rim_can_follow_the_seam_only_within_the_gap() {
        let surface = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap();
        let seam = Curve::line([1., 0., 0.], [0., 0., 1.]).unwrap();
        let circle = Curve::circle(Placement3::IDENTITY, 1.).unwrap();
        let edges = [
            Edge::new(seam, ParameterRange::UNIT, VertexId(0), VertexId(1), 1),
            Edge::new(
                circle,
                ParameterRange::new(0., TAU).unwrap(),
                VertexId(0),
                VertexId(0),
                2,
            ),
        ];
        let line = |start, end| TrimCurve::Line { start, end };
        let delta = 1e-9;
        for reversed in [false, true] {
            let mut uses = [0, 1, 0].map(|i| Coedge {
                edge: EdgeId(i),
                reversed,
            });
            uses[0].reversed = true;
            uses[2].reversed = false;
            let [a, b] = if reversed { [TAU, 0.] } else { [0., TAU] };
            let original = [
                line([a, 0.], [a + delta, 1.]),
                line([0., 0.], [TAU, 0.]),
                line([b, 0.], [b + delta, 1.]),
            ];
            let mut trims = original.clone();
            align_seams(&surface, &edges, &uses, &mut trims, 1e-12);
            assert_eq!(trims, original);
            align_seams(&surface, &edges, &uses, &mut trims, 1e-8);
            assert_eq!(
                trims,
                [
                    line([a + delta, 0.], [a + delta, 1.]),
                    line([delta, 0.], [TAU + delta, 0.]),
                    line([b + delta, 0.], [b + delta, 1.]),
                ]
            );
        }
    }

    #[test]
    fn a_torus_cut_anchors_both_projected_neighbors_or_neither() {
        use alloc::vec;
        use exedra_analytic::geometry::NurbsCurve;
        let text = crate::tests::file("#1=EDGE_LOOP('',());");
        let doc = crate::Document::parse(&text, &crate::Limits::default()).unwrap();
        let boundary = doc.entity(1).unwrap();
        let surface = Surface::torus(Placement3::IDENTITY, 3., 1.).unwrap();
        let frame = Placement3::from_axes([1., 0., 0.], [0., 0., 1.], [0., -1., 0.], [3., 0., 0.]);
        let seam = Curve::circle(frame, 1.).unwrap();
        let cut = TrimCurve::from_conic(&surface, &seam, ParameterRange::UNIT).unwrap();
        let mut reader = Reader {
            max_gap: 1e-6,
            ..Reader::default()
        };
        reader.parts.edges.push(Edge::new(
            seam,
            ParameterRange::UNIT,
            VertexId(0),
            VertexId(1),
            1,
        ));
        // Two quarters of the outer equator, both starting near the cut.
        let mut curves = vec![cut.clone()];
        for (id, y, drift) in [(2, 4., 1e-8), (3, -4., -2e-7)] {
            let edge = Curve::nurbs(
                NurbsCurve::new(
                    3,
                    vec![0., 0., 0., 1., 1., 1.],
                    vec![[4., drift, 0.], [4., y, 0.], [0., y, 0.]],
                    Some(vec![1., core::f64::consts::FRAC_1_SQRT_2, 1.]),
                )
                .unwrap(),
            )
            .unwrap();
            curves.push(
                TrimCurve::from_projected_nurbs(
                    &surface,
                    &edge,
                    ParameterRange::UNIT,
                    reader.max_gap,
                )
                .unwrap(),
            );
            reader.parts.edges.push(Edge::new(
                edge,
                ParameterRange::UNIT,
                VertexId(0),
                VertexId(id),
                u64::from(id),
            ));
        }
        curves.push(cut);
        let original = reader.parts.edges.clone();
        let mut uses =
            [(0, true), (1, false), (2, true), (0, false)].map(|(id, reversed)| Coedge {
                edge: EdgeId(id),
                reversed,
            });
        for _ in 0..2 {
            for gap in [1e-7, 1e-6] {
                let mut trial = curves.clone();
                reader.spline_work = 54;
                reader.max_gap = gap;
                reader
                    .join_rims(&surface, boundary, &uses, &mut trial)
                    .unwrap();
                if gap == 1e-7 {
                    assert_eq!(trial, curves);
                } else {
                    assert_eq!(reader.spline_work, 0);
                    for c in &trial[1..3] {
                        assert_eq!(c.evaluate(0.), Some([0., 0.]));
                    }
                    assert_eq!(reader.parts.edges, original);
                }
            }
            curves.reverse();
            uses.reverse();
            for co in &mut uses {
                co.reversed = !co.reversed;
            }
        }
    }

    #[test]
    fn reversed_projected_rims_share_only_the_mismatched_end() {
        use alloc::vec;
        use exedra_analytic::geometry::NurbsCurve;
        let text = crate::tests::file("#1=EDGE_LOOP('',());");
        let doc = crate::Document::parse(&text, &crate::Limits::default()).unwrap();
        let surface = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap();
        let mut reader = Reader {
            max_gap: 1e-7,
            spline_work: 100,
            ..Reader::default()
        };
        reader.parts.vertices = vec![[1., 0., 1e-9], [0.6, 0.8, 0.]];
        let mut trims = Vec::new();
        for h in [-1., 1.] {
            let edge = Curve::nurbs(
                NurbsCurve::new(
                    3,
                    vec![0., 0., 0., 1., 1., 1.],
                    vec![[1., 0., 0.], [1., 0.5, h], [0.6, 0.8, h * 1e-9]],
                    Some(vec![1., exedra_math::Real::sqrt(0.8_f64), 1.]),
                )
                .unwrap(),
            )
            .unwrap();
            trims.push(
                TrimCurve::from_revolved_nurbs(
                    &surface,
                    &edge,
                    ParameterRange::UNIT,
                    reader.max_gap,
                )
                .unwrap(),
            );
            reader.parts.edges.push(Edge::new(
                edge,
                ParameterRange::UNIT,
                VertexId(0),
                VertexId(1),
                1,
            ));
        }
        let uses = [0, 1].map(|i| Coedge {
            edge: EdgeId(i),
            reversed: i == 1,
        });
        assert_ne!(trims[0].evaluate(1.), trims[1].evaluate(1.));
        let original = reader.parts.edges.clone();
        reader
            .join_rims(&surface, doc.entity(1).unwrap(), &uses, &mut trims)
            .unwrap();
        assert_eq!(trims[0].evaluate(1.), trims[1].evaluate(1.));
        assert_eq!(trims[0].evaluate(0.), Some([0., 0.]));
        assert_eq!(reader.parts.edges, original);
        assert_eq!(reader.spline_work, 46);

        let (source, range) = reader.parts.edges[1].regular().unwrap();
        let projection =
            TrimCurve::from_projected_nurbs(&surface, source, range, reader.max_gap).unwrap();
        trims[1] = projection.clone();
        reader
            .join_rims(&surface, doc.entity(1).unwrap(), &uses, &mut trims)
            .unwrap();
        assert_eq!(trims[0].evaluate(1.), trims[1].evaluate(1.));
        assert_eq!(trims[1], projection);
        assert_eq!(reader.parts.edges, original);
        assert_eq!(reader.spline_work, 19);
    }

    #[test]
    fn cylinder_line_joins_an_ordered_rim_only_within_the_gap() {
        use alloc::vec;
        use exedra_analytic::geometry::NurbsCurve;
        let surface = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap();
        let spline = Curve::nurbs(
            NurbsCurve::new(
                3,
                vec![0., 0., 0., 1., 1., 1.],
                vec![[1., 0., 0.], [1., 1., 0.], [0., 1., 0.]],
                Some(vec![1., core::f64::consts::FRAC_1_SQRT_2, 1.]),
            )
            .unwrap(),
        )
        .unwrap();
        let rim =
            TrimCurve::from_revolved_nurbs(&surface, &spline, ParameterRange::UNIT, 1e-8).unwrap();
        let line = Curve::line([1., 0., 1.], [0., 0., -1.]).unwrap();
        let edges = [
            Edge::new(line, ParameterRange::UNIT, VertexId(0), VertexId(1), 1),
            Edge::new(spline, ParameterRange::UNIT, VertexId(1), VertexId(2), 2),
        ];
        for reversed in [false, true] {
            let uses = [0, 1].map(|id| Coedge {
                edge: EdgeId(id),
                reversed,
            });
            let segment = TrimCurve::Line {
                start: [1e-10, 1.],
                end: [1e-10, 0.],
            };
            let mut trims = [segment.clone(), rim.clone()];
            join_projected(&surface, &edges, &uses, &mut trims, 1e-13);
            assert_eq!(trims[0], segment);
            join_projected(&surface, &edges, &uses, &mut trims, 1e-8);
            assert_eq!(
                trims[0],
                TrimCurve::Line {
                    start: [1e-10, 1.],
                    end: [0., 0.]
                }
            );
            assert_eq!(trims[1], rim);
        }
    }

    #[test]
    fn projected_cone_join_preserves_the_spline_and_checks_the_whole_circle() {
        use alloc::vec;
        use exedra_analytic::geometry::NurbsCurve;
        let surface = Surface::cone(Placement3::IDENTITY, 1., 1.).unwrap();
        // A parabolic section: (1-t², 2t, t²) for t in [-1/2, 1/2].
        // Displace one endpoint slightly as in independently rounded data.
        let spline = Curve::nurbs(
            NurbsCurve::new(
                3,
                vec![0., 0., 0., 1., 1., 1.],
                vec![
                    [0.75, -1., 0.25],
                    [1.25, 0., -0.25],
                    [0.75, 1., 0.25 + 1e-11],
                ],
                None,
            )
            .unwrap(),
        )
        .unwrap();
        let rim =
            TrimCurve::from_revolved_nurbs(&surface, &spline, ParameterRange::UNIT, 1e-8).unwrap();
        let a = rim.evaluate(0.).unwrap();
        let b = rim.evaluate(1.).unwrap();
        let circle = Curve::circle(Placement3::translate(0., 0., 0.25), 1.25).unwrap();
        let range = ParameterRange::new(a[0], b[0]).unwrap();
        let edges = [
            Edge::new(spline, ParameterRange::UNIT, VertexId(0), VertexId(1), 1),
            Edge::new(circle, range, VertexId(0), VertexId(1), 2),
        ];
        for reversed in [false, true] {
            let uses = [
                Coedge {
                    edge: EdgeId(0),
                    reversed,
                },
                Coedge {
                    edge: EdgeId(1),
                    reversed: !reversed,
                },
            ];
            let line = TrimCurve::Line {
                start: a,
                end: [b[0] + 1e-10, 0.25],
            };
            let mut curves = [rim.clone(), line.clone()];
            join_projected(&surface, &edges, &uses, &mut curves, 1e-13);
            assert_eq!(curves[1], line);
            join_projected(&surface, &edges, &uses, &mut curves, 1e-8);
            assert_eq!(curves[0], rim);
            assert_eq!(curves[1], TrimCurve::Line { start: a, end: b });
        }
    }

    #[test]
    fn a_cone_parallel_takes_the_rim_height_at_both_ends_or_neither() {
        use alloc::vec;
        use exedra_analytic::geometry::NurbsCurve;
        let surface = Surface::cone(Placement3::IDENTITY, 1., 1.).unwrap();
        // The parabolic rim runs from (1,0,0) to (3/4,1,1/4).
        let spline = Curve::nurbs(
            NurbsCurve::new(
                3,
                vec![0., 0., 0., 1., 1., 1.],
                vec![[1., 0., 0.], [1., 0.5, 0.], [0.75, 1., 0.25]],
                None,
            )
            .unwrap(),
        )
        .unwrap();
        let rim =
            TrimCurve::from_revolved_nurbs(&surface, &spline, ParameterRange::UNIT, 1e-8).unwrap();
        let a = rim.evaluate(0.).unwrap();
        let b = rim.evaluate(1.).unwrap();
        let c = [b[0], 1e-10];
        let level = [b[0], a[1]];
        let circle = Curve::circle(Placement3::IDENTITY, 1.).unwrap();
        let line = Curve::line([0.6, 0.8, 0.], [0.15, 0.2, 0.25]).unwrap();
        let edges = [
            Edge::new(spline, ParameterRange::UNIT, VertexId(0), VertexId(1), 1),
            Edge::new(line, ParameterRange::UNIT, VertexId(2), VertexId(1), 2),
            Edge::new(
                circle,
                ParameterRange::new(a[0], b[0]).unwrap(),
                VertexId(0),
                VertexId(2),
                3,
            ),
        ];
        let mut uses = [0, 1, 2].map(|i| Coedge {
            edge: EdgeId(i),
            reversed: i != 0,
        });
        let mut trims = [
            rim,
            TrimCurve::Line { start: c, end: b },
            TrimCurve::Line { start: a, end: c },
        ];
        for reverse in [false, true] {
            let mut candidate = trims.clone();
            level_circles(&surface, &edges, &uses, &mut candidate, 1e-8);
            let mut expected = trims.clone();
            expected[1] = TrimCurve::Line {
                start: level,
                end: b,
            };
            expected[if reverse { 0 } else { 2 }] = TrimCurve::Line {
                start: a,
                end: level,
            };
            assert_eq!(candidate, expected);
            // The circle fits but the spatial generator now misses.
            let mut displaced = edges.clone();
            displaced[1] = Edge::new(
                Curve::line([0.6, 0.8, 0.01], [0.15, 0.2, 0.25]).unwrap(),
                ParameterRange::UNIT,
                VertexId(2),
                VertexId(1),
                2,
            );
            let mut candidate = trims.clone();
            level_circles(&surface, &displaced, &uses, &mut candidate, 1e-8);
            assert_eq!(candidate, trims);
            uses.reverse();
            trims.reverse();
            for co in &mut uses {
                co.reversed = !co.reversed;
            }
        }
    }

    #[test]
    fn planar_lines_follow_a_reversed_spline_at_both_corners() {
        use alloc::vec;
        use exedra_analytic::geometry::NurbsCurve;
        let surface = Surface::plane(Placement3::IDENTITY).unwrap();
        let Surface::Plane(plane) = &surface else {
            unreachable!()
        };
        let spline = Curve::nurbs(
            NurbsCurve::new(
                2,
                vec![0., 0., 1., 1.],
                vec![[1., 1e-11, 0.], [0., 1e-11, 0.]],
                None,
            )
            .unwrap(),
        )
        .unwrap();
        let Curve::Nurbs(n) = &spline else {
            unreachable!()
        };
        let mut trims = [
            TrimCurve::from_planar_nurbs(plane, n, ParameterRange::UNIT).unwrap(),
            TrimCurve::Line {
                start: [1., 0.],
                end: [0., 1.],
            },
            TrimCurve::Line {
                start: [0., 1.],
                end: [0., 0.],
            },
        ];
        let edges = [
            Edge::new(spline, ParameterRange::UNIT, VertexId(1), VertexId(0), 1),
            Edge::new(
                Curve::line([1., 0., 0.], [-1., 1., 0.]).unwrap(),
                ParameterRange::UNIT,
                VertexId(1),
                VertexId(2),
                2,
            ),
            Edge::new(
                Curve::line([0., 1., 0.], [0., -1., 0.]).unwrap(),
                ParameterRange::UNIT,
                VertexId(2),
                VertexId(0),
                3,
            ),
        ];
        let uses = [0, 1, 2].map(|i| Coedge {
            edge: EdgeId(i),
            reversed: i == 0,
        });
        join_projected(&surface, &edges, &uses, &mut trims, 1e-9);
        assert_eq!(trims[1].evaluate(0.), Some([1., 1e-11]));
        assert_eq!(trims[2].evaluate(1.), Some([0., 1e-11]));
    }

    #[test]
    fn inferred_arc_closes_against_a_reversed_spline_only_within_budget() {
        use alloc::vec;
        use exedra_analytic::geometry::NurbsCurve;
        let surface = Surface::plane(Placement3::IDENTITY).unwrap();
        let Surface::Plane(plane) = &surface else {
            unreachable!()
        };
        let circle = Curve::circle(Placement3::IDENTITY, 1.).unwrap();
        let range = ParameterRange::new(0., PI / 2.).unwrap();
        let spline = Curve::nurbs(
            NurbsCurve::new(
                2,
                vec![0., 0., 1., 1.],
                vec![[1. + 1e-7, 0., 0.], [0., 1., 0.]],
                None,
            )
            .unwrap(),
        )
        .unwrap();
        let Curve::Nurbs(n) = &spline else {
            unreachable!()
        };
        let trims = [
            TrimCurve::from_conic(&surface, &circle, range).unwrap(),
            TrimCurve::from_planar_nurbs(plane, n, ParameterRange::UNIT).unwrap(),
        ];
        let edges = [
            Edge::new(circle, range, VertexId(0), VertexId(1), 1),
            Edge::new(spline, ParameterRange::UNIT, VertexId(0), VertexId(1), 2),
        ];
        let text = crate::tests::file("#1=EDGE_LOOP('',());");
        let doc = crate::Document::parse(&text, &crate::Limits::default()).unwrap();
        let boundary = doc.entity(1).unwrap();
        let mut reader = Reader::default();
        reader.parts.edges = edges.to_vec();
        for reverse in [false, true] {
            let uses = [0, 1].map(|i| Coedge {
                edge: EdgeId(i),
                reversed: (i == 1) != reverse,
            });
            // If the arc must stay fixed, try the clamped spline instead.
            let mut fixed = trims.clone();
            reader.spline_work = 16;
            reader.max_gap = 1e-9;
            reader
                .join_planar_splines(&surface, boundary, &uses, &mut fixed)
                .unwrap();
            assert_eq!(fixed, trims);
            reader.max_gap = 1e-6;
            reader
                .join_planar_splines(&surface, boundary, &uses, &mut fixed)
                .unwrap();
            assert_eq!(fixed[0], trims[0]);
            assert_eq!(fixed[0].evaluate(0.), fixed[1].evaluate(0.));
            // Even the roundoff in cos(pi/2) matters at the other end.
            assert_ne!(trims[0].evaluate(1.), trims[1].evaluate(1.));
            assert_eq!(fixed[1].evaluate(1.), fixed[0].evaluate(1.));
            assert_eq!(reader.spline_work, 0);
            assert_eq!(reader.parts.edges, edges);

            let mut curves = trims.clone();
            join_projected(&surface, &edges, &uses, &mut curves, 1e-9);
            assert_ne!(curves[0].evaluate(0.), curves[1].evaluate(0.));
            join_projected(&surface, &edges, &uses, &mut curves, 1e-6);
            assert_eq!(curves[1], trims[1]);
            for f in [0., 1.] {
                let p = curves[0].evaluate(f).unwrap();
                let q = curves[1].evaluate(f).unwrap();
                assert!(p.into_iter().zip(q).all(|(x, y)| (x - y).abs() < 1e-14));
            }
        }
    }

    #[test]
    fn planar_arc_adjustment_preserves_the_edge_and_spends_the_gap_budget() {
        let surface = Surface::plane(Placement3::IDENTITY).unwrap();
        let range = ParameterRange::new(0., 1.).unwrap();
        let left = Curve::circle(Placement3::IDENTITY, 1.).unwrap();
        let right = Curve::circle(
            Placement3::from_axes(
                [-1., 0., 0.],
                [0., -1., 0.],
                [0., 0., 1.],
                [2. + 1e-10, 0., 0.],
            ),
            1.,
        )
        .unwrap();
        let project = |c| TrimCurve::from_conic(&surface, c, range).unwrap();
        let line = TrimCurve::Line {
            start: [0.; 2],
            end: [0.; 2],
        };
        let mut trims = [project(&left), project(&right), line];
        let uses = [0, 1, 2].map(|i| Coedge {
            edge: EdgeId(i),
            reversed: i == 0,
        });
        assert_ne!(trims[0].evaluate(0.), trims[1].evaluate(0.));
        join_planar_arcs(&uses, &mut trims);
        assert_eq!(trims[0].evaluate(0.), trims[1].evaluate(0.));
        assert_eq!(trims[0], project(&left));
        let gap = trims[1]
            .correspondence_bound(&surface, &right, range)
            .unwrap();
        assert!(gap > 1e-11 && gap < 1e-9);
    }

    #[test]
    fn split_circle_keeps_angles_and_checks_every_arc_before_replacing_any() {
        let plane = Surface::plane(Placement3::IDENTITY).unwrap();
        let ranges = [
            ParameterRange::new(0., PI).unwrap(),
            ParameterRange::new(PI, TAU).unwrap(),
        ];
        let circle = |r| Curve::circle(Placement3::IDENTITY, r).unwrap();
        let mut edges = [
            Edge::new(circle(1. - 1e-10), ranges[0], VertexId(0), VertexId(1), 0),
            Edge::new(circle(1. + 1e-10), ranges[1], VertexId(1), VertexId(0), 1),
        ];
        let original = [0, 1].map(|i| {
            TrimCurve::from_conic(&plane, edges[i].regular().unwrap().0, ranges[i]).unwrap()
        });
        let expected = ranges.map(|r| TrimCurve::from_conic(&plane, &circle(1.), r).unwrap());
        for reversed in [false, true] {
            let uses = [0, 1].map(|i| Coedge {
                edge: EdgeId(i),
                reversed,
            });
            let mut trims = original.clone();
            join_projected(&plane, &edges, &uses, &mut trims, 1e-12);
            assert_eq!(trims, original);
            join_projected(&plane, &edges, &uses, &mut trims, 3e-10);
            assert_eq!(trims, expected);
        }

        // Same centre, different parameter origin.
        let shifted = Curve::circle(
            Placement3::from_axes([0., 1., 0.], [-1., 0., 0.], [0., 0., 1.], [0.; 3]),
            1.,
        )
        .unwrap();
        edges[1] = Edge::new(shifted, ranges[1], VertexId(1), VertexId(0), 1);
        let uses = [0, 1].map(|i| Coedge {
            edge: EdgeId(i),
            reversed: false,
        });
        assert!(split_circle(&plane, &edges, &uses, &original).is_none());
    }

    #[test]
    fn a_two_arc_lens_shares_both_corners_after_rounding() {
        let arc = |x, d| TrimCurve::Harmonic {
            origin: [x, x],
            linear: [0.; 2],
            cosine: [d, 0.],
            sine: [0., d],
            range: ParameterRange::new(0., PI / 2.).unwrap(),
        };
        let arcs = [arc(0., 1.), arc(1., -1.)];
        assert_ne!(arcs[0].evaluate(1.), arcs[1].evaluate(0.));
        for reversed in [false, true] {
            let uses = [0, 1].map(|i| Coedge {
                edge: EdgeId(i),
                reversed,
            });
            let ring = centered_outline(&uses, &arcs).unwrap();
            for f in [0., 1.] {
                assert_eq!(ring[0].evaluate(f), ring[1].evaluate(1. - f));
            }
            assert!(centered_outline(&uses, &[arc(0., 1.), arc(1.001, -1.)]).is_none());
        }
    }

    #[test]
    fn inferred_arc_and_spline_share_exact_corners_after_rounding() {
        use alloc::vec;
        use exedra_analytic::geometry::NurbsCurve;
        let arc = TrimCurve::from_conic(
            &Surface::plane(Placement3::IDENTITY).unwrap(),
            &Curve::circle(Placement3::IDENTITY, 1.).unwrap(),
            ParameterRange::new(0., PI / 2.).unwrap(),
        )
        .unwrap();
        let spline = NurbsCurve::new(
            3,
            vec![0., 0., 0., 1., 1., 1.],
            vec![[0., 1.], [-0.2, 0.5], [0., 0.]],
            Some(vec![1., 2., 1.]),
        )
        .unwrap();
        let line = TrimCurve::Line {
            start: [0., 0.],
            end: [1., 0.],
        };
        let mut curves = [
            arc,
            TrimCurve::Nurbs {
                curve: spline.clone(),
                range: ParameterRange::UNIT,
            },
            line,
        ];
        assert_ne!(curves[0].evaluate(1.), curves[1].evaluate(0.));
        for reversed in [false, true] {
            let uses = [0, 1, 2].map(|i| Coedge {
                edge: EdgeId(i),
                reversed,
            });
            let ring = centered_outline(&uses, &curves).unwrap();
            let t = if reversed { 0. } else { 1. };
            for i in 0..3 {
                assert_eq!(ring[i].evaluate(t), ring[(i + 1) % 3].evaluate(1. - t));
            }
            let TrimCurve::Nurbs { curve, .. } = &ring[1] else {
                unreachable!()
            };
            assert_eq!(curve.points()[1], spline.points()[1]);
            assert_eq!(curve.weights(), spline.weights());
            assert_eq!(curve.knots(), spline.knots());
            curves.reverse();
        }
        curves[2] = TrimCurve::Line {
            start: [0., 0.],
            end: [1.000001, 0.],
        };
        let uses = [0, 1, 2].map(|i| Coedge {
            edge: EdgeId(i),
            reversed: false,
        });
        assert!(centered_outline(&uses, &curves).is_none());
    }

    #[test]
    fn a_ring_of_arcs_closes_without_moving_the_other_end() {
        let plane = Surface::plane(Placement3::IDENTITY).unwrap();
        let arcs = [0., 1e-10, -2e-10, 3e-10].map(|x| {
            Curve::circle(Placement3::rotate_y_then_translate(0., x, 0., 0.), 1.).unwrap()
        });
        let quarter = core::f64::consts::FRAC_PI_2;
        let ranges = [0, 1, 2, 3].map(|i| {
            ParameterRange::new(f64::from(i) * quarter, f64::from(i + 1) * quarter).unwrap()
        });
        for reversed in [false, true] {
            let order = if reversed { [3, 2, 1, 0] } else { [0, 1, 2, 3] };
            let uses = order.map(|i| Coedge {
                edge: EdgeId(i),
                reversed,
            });
            let mut curves = order.map(|i| {
                TrimCurve::from_conic(&plane, &arcs[i as usize], ranges[i as usize]).unwrap()
            });
            let start = if reversed { 1. } else { 0. };
            let fixed = curves.each_ref().map(|c| c.evaluate(start).unwrap());
            let edges = [0, 1, 2, 3].map(|i| {
                Edge::new(
                    arcs[i as usize].clone(),
                    ranges[i as usize],
                    VertexId(i),
                    VertexId((i + 1) % 4),
                    u64::from(i),
                )
            });
            let projected = curves.clone();
            join_planar_arcs(&uses, &mut curves);
            for (i, c) in curves.iter().enumerate() {
                for (t, target) in [(start, fixed[i]), (1. - start, fixed[(i + 1) % 4])] {
                    let p = c.evaluate(t).unwrap();
                    assert!((0..2).all(|k| (p[k] - target[k]).abs() < 1e-14));
                }
                let j = uses[i].edge.index();
                let gap = c.correspondence_bound(&plane, &arcs[j], ranges[j]).unwrap();
                assert!(gap > 1e-11 && gap < 2e-9);
            }

            // The fallback is atomic. An insufficient budget leaves even
            // the first arc in its original phase.
            let mut strict = projected.clone();
            join_projected(&plane, &edges, &uses, &mut strict, 1e-13);
            assert_eq!(strict, curves);
            let mut joined = projected;
            join_projected(&plane, &edges, &uses, &mut joined, 2e-9);
            for (i, c) in joined.iter().enumerate() {
                assert_eq!(c.evaluate(1. - start), joined[(i + 1) % 4].evaluate(start));
                let j = uses[i].edge.index();
                assert!(c.correspondence_bound(&plane, &arcs[j], ranges[j]).unwrap() <= 2e-9);
            }
        }
    }
}
