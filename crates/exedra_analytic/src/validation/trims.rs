// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

mod apertures;
mod band;
mod bezier;
mod hulls;
mod outlines;
mod polar;

use super::{
    BoundaryValidationError as Error, BoundaryValidationPolicy, TrimProof, TrimValidation,
    UnsupportedTrim,
};
use crate::body::{Body, Coedge, FaceId, LoopId, LoopTrims, TrimCurve};
use crate::geometry::{Curve, ParameterDomain, Surface};
use alloc::{borrow::Cow, vec, vec::Vec};
use exedra_curves::profile::{Loop, Profile, ProfilePolicy, Segment};

#[derive(Debug)]
pub(super) struct PlanarRegion {
    pub(super) edge_count: usize,
    pub(super) section_work: usize,
    pub(super) rings: Option<Vec<Shape>>,
    radius: Option<f64>,
}

fn center(domain: ParameterDomain) -> [f64; 2] {
    [domain.u, domain.v].map(|range| {
        let [lo, hi] = range.bounds();
        lo.midpoint(hi)
    })
}

// A disk enclosing the outer loop contains the entire planar face by
// convexity. Use all positive-weight controls, even for a subrange.
fn outer_radius(curves: &[TrimCurve], origin: [f64; 2]) -> Option<f64> {
    let distance = |p| norm(sub(p, origin));
    let mut radius = 0_f64;
    for curve in curves {
        let bound = match *curve {
            TrimCurve::Line { start, end } => distance(start).max(distance(end)),
            TrimCurve::Nurbs { ref curve, .. } => curve
                .points()
                .iter()
                .copied()
                .map(distance)
                .fold(0., f64::max),
            TrimCurve::Harmonic {
                origin,
                linear,
                cosine,
                sine,
                ..
            } if linear == [0.; 2] => {
                // Largest stretch of the 2D map [cosine sine] on a unit
                // circle, from its two complex rotation coefficients.
                let [a, c] = cosine;
                let [b, d] = sine;
                distance(origin) + libm::hypot(a + d, c - b).midpoint(libm::hypot(a - d, c + b))
            }
            _ => return None,
        };
        if !bound.is_finite() {
            return None;
        }
        radius = radius.max(bound);
    }
    Some(radius)
}

impl PlanarRegion {
    pub(super) fn prepare<F, E>(
        body: &Body<F, E>,
        id: FaceId,
        trims: &[Option<&LoopTrims>],
    ) -> Self {
        // A shared rim only needs edge identity on a certified plane.
        // General mixed outlines may lack a whole-section containment test.
        let face = &body.faces()[id.index()];
        let loops = &face.loops;
        let edge_count: usize = loops
            .iter()
            .map(|l| body.loops()[l.index()].coedges.len())
            .sum();
        let mut section_work = edge_count;
        let mut radius = None;
        // Charge every spline control even when the earlier shape
        // preparation stops on a mixed outline.
        for &l in loops {
            for (i, co) in body.loops()[l.index()].coedges.iter().enumerate() {
                let n = match trims[l.index()] {
                    Some(record) => match &record.curves[i] {
                        TrimCurve::Nurbs { curve, .. } => curve.points().len(),
                        _ => 0,
                    },
                    None => match body.edges()[co.edge.index()].regular() {
                        Some((Curve::Nurbs(n), _)) => n.curve().points().len(),
                        _ => 0,
                    },
                };
                section_work = section_work.saturating_add(n);
            }
        }
        // Collecting an iterator of optional shapes loses the exact
        // loop count and reserves four slots even for a single ring.
        let mut rings = Vec::new();
        let complete = loops.iter().try_for_each(|&loop_id| {
            let ring = &body.loops()[loop_id.index()];
            let curves = match trims[loop_id.index()] {
                Some(record) => Cow::Borrowed(record.curves.as_slice()),
                None => Cow::Owned(geometry_chart(body, id, loop_id)?),
            };
            if loop_id == loops[0] {
                radius = outer_radius(&curves, center(face.domain));
            }
            let shape = shape(&curves, &ring.coedges, true)?;
            if rings.is_empty() {
                rings.reserve_exact(loops.len());
            }
            rings.push(shape);
            Some(())
        });
        let rings = complete.map(|()| rings);
        Self {
            edge_count,
            section_work,
            rings,
            radius,
        }
    }

    pub(super) fn disk<F>(&self, face: &crate::body::Face<F>) -> Option<([f64; 3], f64)> {
        let radius = self.radius?;
        let [u, v] = center(face.domain);
        let frame = face.surface.frame();
        let point = frame.transform_point([u, v, 0.]);
        // Include center translation, the chart arithmetic and the
        // possible stretch of the near-orthonormal plane frame.
        let scale = frame
            .rows
            .map(|r| r[3])
            .into_iter()
            .chain([u, v, radius])
            .map(f64::abs)
            .fold(f64::MIN_POSITIVE, f64::max);
        let padded =
            radius * (1. + 4. * crate::geometry::FRAME_TOLERANCE) + 256. * f64::EPSILON * scale;
        (padded.is_finite() && point.iter().all(|x| x.is_finite())).then_some((point, padded))
    }
}

#[derive(Debug, Clone)]
pub(super) enum Shape {
    Polygon(Vec<[f64; 2]>),
    Ellipse {
        center: [f64; 2],
        cosine: [f64; 2],
        sine: [f64; 2],
        reversed: bool,
    },
}
impl Shape {
    fn boundary_point(&self) -> [f64; 2] {
        match self {
            Self::Polygon(p) => p[0],
            Self::Ellipse { center, cosine, .. } => [center[0] + cosine[0], center[1] + cosine[1]],
        }
    }
    fn area(&self) -> f64 {
        match self {
            Self::Polygon(points) => {
                points
                    .iter()
                    .zip(points.iter().cycle().skip(1))
                    .take(points.len())
                    .map(|(a, b)| cross(sub(*a, points[0]), sub(*b, points[0])))
                    .sum::<f64>()
                    * 0.5
            }
            Self::Ellipse {
                cosine,
                sine,
                reversed,
                ..
            } => core::f64::consts::PI * cross(*cosine, *sine) * if *reversed { -1.0 } else { 1.0 },
        }
    }
    pub(super) fn contains(&self, p: [f64; 2]) -> Option<bool> {
        match self {
            Self::Ellipse {
                center,
                cosine,
                sine,
                ..
            } => {
                let q = inverse(*cosine, *sine, sub(p, *center))?;
                Some(norm(q) < 1.0)
            }
            Self::Polygon(points) => {
                let query = polygon_loop(points, false).ok()?.query_point(p).ok()?;
                query.winding.map(|winding| winding != 0)
            }
        }
    }
}
fn sub(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] - b[0], a[1] - b[1]]
}
fn dot(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn cross(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn norm(a: [f64; 2]) -> f64 {
    libm::hypot(a[0], a[1])
}
fn minimum_scale(a: [f64; 2], b: [f64; 2]) -> f64 {
    // det/sigma_max is the smaller singular value; the Frobenius norm
    // upper-bounds sigma_max even for accepted slightly nonorthogonal frames.
    cross(a, b).abs() / libm::hypot(norm(a), norm(b))
}
fn inverse(a: [f64; 2], b: [f64; 2], p: [f64; 2]) -> Option<[f64; 2]> {
    let determinant = cross(a, b);
    let scale = norm(a) * norm(b);
    if !determinant.is_finite() || determinant.abs() <= 256.0 * f64::EPSILON * scale {
        return None;
    }
    let q = [cross(p, b) / determinant, cross(a, p) / determinant];
    q.into_iter().all(f64::is_finite).then_some(q)
}
fn polygon_loop(
    points: &[[f64; 2]],
    reverse: bool,
) -> Result<Loop, exedra_curves::profile::LoopError> {
    polygon_points(points.iter().copied(), reverse)
}
fn polygon_points(
    points: impl Iterator<Item = [f64; 2]>,
    reverse: bool,
) -> Result<Loop, exedra_curves::profile::LoopError> {
    let mut segments = points.map(Segment::line).collect::<Vec<_>>();
    if reverse {
        segments.reverse();
    }
    Loop::new(segments)
}
fn check_polygons(
    loops: impl Iterator<Item = Result<Loop, exedra_curves::profile::LoopError>>,
    face: FaceId,
    policy: &BoundaryValidationPolicy,
) -> Result<(), Error> {
    let mut loops = loops.map(|r| r.map_err(|error| Error::ChartLoop { face, error }));
    Profile::new(
        loops.next().expect("nonempty face")?,
        loops.collect::<Result<_, _>>()?,
        &profile_policy(policy),
    )
    .map_err(|error| Error::PolygonArrangement { face, error })?;
    Ok(())
}

fn profile_policy(policy: &BoundaryValidationPolicy) -> ProfilePolicy {
    ProfilePolicy {
        max_segments: u32::MAX,
        ..ProfilePolicy::new(policy.chart_separation)
    }
}
fn geometry_chart<F, E>(
    body: &Body<F, E>,
    face: FaceId,
    loop_id: LoopId,
) -> Option<Vec<TrimCurve>> {
    let surface = &body.faces()[face.index()].surface;
    body.loops()[loop_id.index()]
        .coedges
        .iter()
        .map(|co| inferred_planar_trim(surface, &body.edges()[co.edge.index()]))
        .collect()
}

pub(crate) fn inferred_planar_trim<E>(
    surface: &Surface,
    edge: &crate::body::Edge<E>,
) -> Option<TrimCurve> {
    let Surface::Plane(plane) = surface else {
        return None;
    };
    let (curve, range) = edge.regular()?;
    match curve {
        Curve::Line(_) => Some(TrimCurve::Line {
            start: surface.parameters(curve.evaluate(range.bounds()[0])?.point)?,
            end: surface.parameters(curve.evaluate(range.bounds()[1])?.point)?,
        }),
        Curve::Circle(_) | Curve::Ellipse(_) => TrimCurve::from_conic(surface, curve, range),
        Curve::Nurbs(n) => TrimCurve::from_planar_nurbs(plane, n, range).ok(),
    }
}
// A cycle of directed intervals on one basis must advance monotonically,
// with exactly one wrap. Check shared parameters, not sampled positions.
fn one_turn(curves: &[TrimCurve], uses: &[Coedge]) -> bool {
    let TrimCurve::Harmonic {
        origin,
        linear,
        cosine,
        sine,
        ..
    } = curves[0]
    else {
        return false;
    };
    let reversed = uses[0].reversed;
    let mut wrapped = false;
    let mut previous = None;
    for (curve, co) in curves
        .iter()
        .zip(uses)
        .chain(core::iter::once((&curves[0], &uses[0])))
    {
        let TrimCurve::Harmonic { range, .. } = *curve else {
            return false;
        };
        // Under t -> -t only the sine basis changes sign. Reversing
        // the edge as well preserves traversal around the ellipse.
        let reflected = co.reversed != reversed;
        if *curve
            != (TrimCurve::Harmonic {
                origin,
                linear,
                cosine,
                sine: if reflected { sine.map(|v| -v) } else { sine },
                range,
            })
        {
            return false;
        }
        let [lo, hi] = range.bounds();
        let (lo, hi) = if reflected { (-hi, -lo) } else { (lo, hi) };
        let (start, end) = if reversed { (hi, lo) } else { (lo, hi) };
        if let Some(last) = previous
            && last != start
        {
            let (a, b) = if reversed {
                (last, start)
            } else {
                (start, last)
            };
            // Reconstruct the outer endpoint to avoid cancellation
            // when the reference basis uses the negative period.
            let period = core::f64::consts::TAU;
            let full_turn = if b <= 0. {
                b - period == a
            } else {
                a + period == b
            };
            if wrapped || !full_turn {
                return false;
            }
            wrapped = true;
        }
        previous = Some(end);
    }
    wrapped
}

// A chart polygon can contain more segments than the native edge loop.
pub(super) fn chart_work(record: &LoopTrims) -> Option<usize> {
    record.curves.iter().try_fold(0_usize, |n, trim| {
        n.checked_add(match trim {
            TrimCurve::Nurbs { curve, .. } if curve.order() == 2 => curve.points().len() - 1,
            _ => 1,
        })
    })
}

fn shape(curves: &[TrimCurve], coedges: &[Coedge], planar: bool) -> Option<Shape> {
    if curves.iter().all(|c| c.straight_endpoints().is_some()) {
        if curves.len() < 3 {
            return None;
        }
        return Some(Shape::Polygon(
            curves
                .iter()
                .zip(coedges)
                .map(|(curve, coedge)| {
                    curve
                        .evaluate(if coedge.reversed { 1.0 } else { 0.0 })
                        .expect("validated curve")
                })
                .collect(),
        ));
    }
    if !planar {
        // A clamped linear spline is the exact polygonal chain of its
        // controls. Keep every knot, including on reversed coedges.
        let mut polygon = Vec::new();
        for (curve, co) in curves.iter().zip(coedges) {
            match curve {
                TrimCurve::Line { start, end } => {
                    polygon.push(if co.reversed { *end } else { *start });
                }
                TrimCurve::Nurbs { curve, range } if curve.order() == 2 => {
                    let n = bezier::pieces(curve, *range)?;
                    let points = curve.points();
                    if co.reversed {
                        polygon.extend(points[1..].iter().rev().copied());
                    } else {
                        polygon.extend_from_slice(&points[..n]);
                    }
                }
                _ => return None,
            }
        }
        return (polygon.len() >= 3).then_some(Shape::Polygon(polygon));
    }
    if curves.is_empty() {
        return None;
    }
    let TrimCurve::Harmonic {
        origin,
        linear,
        cosine,
        sine,
        range,
    } = curves[0]
    else {
        return None;
    };
    if linear != [0.0; 2] {
        return None;
    }
    if curves.len() == 1 {
        if range.span() != core::f64::consts::TAU {
            return None;
        }
    } else if !one_turn(curves, coedges) {
        let [_, second] = curves else {
            return None;
        };
        // A half turn negates both basis vectors. Reversing just the
        // second traversal substitutes pi - t, negating cosine again.
        // Require exact coefficients: endpoint proximity alone cannot
        // distinguish a full turn from a retraced half or a small overlap.
        let complementary = TrimCurve::Harmonic {
            origin,
            linear,
            cosine: if coedges[0].reversed == coedges[1].reversed {
                cosine.map(|c| -c)
            } else {
                cosine
            },
            sine: sine.map(|s| -s),
            range,
        };
        if range.bounds() != [0.0, core::f64::consts::PI] || *second != complementary {
            return None;
        }
    }
    inverse(cosine, sine, [1.0, 0.0])?;
    Some(Shape::Ellipse {
        center: origin,
        cosine,
        sine,
        reversed: coedges[0].reversed,
    })
}

// A mixed outline can need both spline spans and arc subdivisions.
// Count them together before building hulls. Inferred charts use the canonical edge interval.
pub(super) fn planar_work<F, E>(
    body: &Body<F, E>,
    id: LoopId,
    chart: Option<&LoopTrims>,
) -> Option<usize> {
    let uses = &body.loops()[id.index()].coedges;
    uses.iter().enumerate().try_fold(0_usize, |n, (i, co)| {
        let arc = |span| outlines::pieces(span, uses.len()) as usize;
        let count = if let Some(record) = chart {
            match &record.curves[i] {
                TrimCurve::Nurbs { curve, range } => bezier::pieces(curve, *range).unwrap_or(1),
                TrimCurve::Harmonic { range, .. } => arc(range.span()),
                _ => 1,
            }
        } else {
            match body.edges()[co.edge.index()].regular() {
                Some((Curve::Nurbs(n), range)) => bezier::pieces(n.curve(), range).unwrap_or(1),
                Some((Curve::Circle(_) | Curve::Ellipse(_), range)) => arc(range.span()),
                _ => 1,
            }
        };
        n.checked_add(count)
    })
}

pub(super) fn check<F, E>(
    body: &Body<F, E>,
    face: FaceId,
    policy: &BoundaryValidationPolicy,
    checks: &mut super::ArrangementChecks<'_>,
    patches: &[(FaceId, super::SplineCheck)],
) -> Result<TrimValidation, Error> {
    let f = &body.faces()[face.index()];
    if matches!(f.surface, Surface::Spline(_)) {
        // Local admission established correspondence. Projected paths still need arrangement checks.
        let mut separation = f.domain.u.span().min(f.domain.v.span());
        let proof = if let Ok(i) = patches.binary_search_by_key(&face, |&(id, _)| id) {
            match &patches[i].1 {
                super::SplineCheck::Polygon { rings, clearance } => {
                    if *clearance <= policy.chart_separation {
                        return Ok(TrimValidation::Unsupported(
                            UnsupportedTrim::SeparationUnresolved,
                        ));
                    }
                    let loops = rings.iter().map(|ring| {
                        let points = ring
                            .iter()
                            .flat_map(|trace| &trace.samples[..trace.samples.len() - 1])
                            .map(|s| s.uv);
                        polygon_points(points, f.sense.sign() < 0.)
                    });
                    check_polygons(loops, face, policy)?;
                    return Ok(TrimValidation::Certified(TrimProof::Polygon));
                }
                super::SplineCheck::Strip(width) => separation = separation.min(*width),
            }
            TrimProof::SplineStrip
        } else {
            TrimProof::SplineRectangle
        };
        return Ok(if separation > policy.chart_separation {
            TrimValidation::Certified(proof)
        } else {
            TrimValidation::Unsupported(UnsupportedTrim::SeparationUnresolved)
        });
    }
    let repeated = match f.surface {
        Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) => {
            f.domain.u.span() > core::f64::consts::TAU
        }
        Surface::Torus(_) => {
            f.domain.u.span() > core::f64::consts::TAU || f.domain.v.span() > core::f64::consts::TAU
        }
        _ => false,
    };
    let mut shapes = Vec::with_capacity(f.loops.len());
    let planar = matches!(f.surface, Surface::Plane(_));
    let mut charts: Vec<Cow<'_, [TrimCurve]>> = Vec::with_capacity(f.loops.len());
    for &loop_id in &f.loops {
        let curves = if let Some(record) = checks.trims[loop_id.index()] {
            Cow::Borrowed(record.curves.as_slice())
        } else if let Some(curves) = geometry_chart(body, face, loop_id) {
            // Model-space endpoint slack cannot establish chart topology. In
            // particular, fitting a stored vertex polygon can hide an actual
            // line crossing immediately beside a shared corner. Infer from
            // complete native curves and require the same arithmetic-scale
            // closure as explicit chart records, independently of max_gap.
            let ring = &body.loops()[loop_id.index()];
            for (i, curve) in curves.iter().enumerate() {
                let next = (i + 1) % curves.len();
                let Some(end) = curve.evaluate(if ring.coedges[i].reversed { 0.0 } else { 1.0 })
                else {
                    return Ok(TrimValidation::Unsupported(UnsupportedTrim::NumericLimit));
                };
                let Some(start) = curves[next].evaluate(if ring.coedges[next].reversed {
                    1.0
                } else {
                    0.0
                }) else {
                    return Ok(TrimValidation::Unsupported(UnsupportedTrim::NumericLimit));
                };
                if (0..2).any(|axis| {
                    (end[axis] - start[axis]).abs()
                        > 256.0 * f64::EPSILON * end[axis].abs().max(start[axis].abs()).max(1.0)
                }) {
                    return Ok(TrimValidation::Unsupported(UnsupportedTrim::NumericLimit));
                }
            }
            for curve in &curves {
                let Some(bounds) = curve.bounds() else {
                    return Ok(TrimValidation::Unsupported(UnsupportedTrim::NumericLimit));
                };
                for (bound, domain) in bounds.into_iter().zip([f.domain.u, f.domain.v]) {
                    let [lo, hi] = domain.bounds();
                    let roundoff = 256.0 * f64::EPSILON * lo.abs().max(hi.abs()).max(1.0);
                    if bound[0] < lo - roundoff || bound[1] > hi + roundoff {
                        return Err(Error::ChartDomain { face, loop_id });
                    }
                }
            }
            Cow::Owned(curves)
        } else {
            return Ok(TrimValidation::Unsupported(UnsupportedTrim::MissingChart));
        };
        charts.push(curves);
    }
    let coefficient_scale = charts
        .iter()
        .flat_map(|curves| curves.iter())
        .map(|curve| match *curve {
            TrimCurve::Line { start, end } => start
                .into_iter()
                .chain(end)
                .map(f64::abs)
                .fold(1.0, f64::max),
            TrimCurve::Harmonic {
                origin,
                linear,
                cosine,
                sine,
                range,
            } => {
                let t = range.bounds().into_iter().map(f64::abs).fold(1.0, f64::max);
                (0..2)
                    .map(|i| {
                        origin[i].abs() + linear[i].abs() * t + cosine[i].abs() + sine[i].abs()
                    })
                    .fold(t, f64::max)
            }
            TrimCurve::ProjectedRim { .. } | TrimCurve::ProjectedSpline { .. } => {
                curve.bounds().map_or(f64::INFINITY, |b| {
                    b.into_iter().flatten().map(f64::abs).fold(1., f64::max)
                })
            }
            TrimCurve::Nurbs { ref curve, .. } => curve
                .points()
                .iter()
                .flatten()
                .map(|v| v.abs())
                .fold(1.0, f64::max),
        })
        .fold(1.0, f64::max);
    if !coefficient_scale.is_finite()
        || 4096.0 * f64::EPSILON * coefficient_scale > 0.25 * policy.chart_separation
    {
        return Ok(TrimValidation::Unsupported(UnsupportedTrim::NumericLimit));
    }
    if let [ring] = f.loops.as_slice()
        && (repeated || !matches!(f.surface, Surface::Cylinder(_)))
        && let Some(winding) = band::winding(
            &f.surface,
            &charts[0],
            &body.loops()[ring.index()].coedges,
            policy.chart_separation,
        )
    {
        if winding != f.sense.sign() {
            return Err(Error::Winding {
                face,
                loop_id: *ring,
            });
        }
        return Ok(TrimValidation::Certified(TrimProof::PeriodicBand));
    }
    if !repeated
        && f.loops.len() == 1
        && matches!(f.surface, Surface::Cylinder(_) | Surface::Cone(_))
        && let Some(winding) = rim_segment(
            &charts[0],
            &body.loops()[f.loops[0].index()].coedges,
            policy.chart_separation,
        )
    {
        if winding != f.sense.sign() {
            return Err(Error::Winding {
                face,
                loop_id: f.loops[0],
            });
        }
        return Ok(TrimValidation::Certified(TrimProof::RimSegment));
    }
    if !repeated
        && matches!(f.surface, Surface::Cylinder(_))
        && f.loops.len() == 1
        && let Some(status) = cylinder_graphs(body, face, &charts[0], policy)?
    {
        return Ok(status);
    }
    if charts.len() == 1
        && hulls::applicable(
            &f.surface,
            f.domain,
            &body.loops()[f.loops[0].index()].coedges,
            &charts[0],
            policy.chart_separation,
        )
        && let Some(winding) = hulls::winding(
            &charts[0],
            &body.loops()[f.loops[0].index()].coedges,
            policy.chart_separation,
        )
    {
        if winding != f.sense.sign() {
            return Err(Error::Winding {
                face,
                loop_id: f.loops[0],
            });
        }
        return Ok(TrimValidation::Certified(TrimProof::SeparatedHulls));
    }
    if apertures::check(body, face, &charts, policy, &mut checks.pair_test_bound).is_some() {
        return Ok(TrimValidation::Certified(TrimProof::PeriodicBand));
    }
    if repeated {
        return Ok(TrimValidation::Unsupported(UnsupportedTrim::CurveFamily));
    }
    // Planar nesting alone cannot exclude contacts across a full
    // turn. Only the exterior may use the two copies of the cut.
    if charts.len() > 1
        && matches!(f.surface, Surface::Cylinder(_))
        && f.domain.u.span() >= core::f64::consts::TAU - policy.chart_separation
    {
        let [lo, hi] = f.domain.u.bounds();
        let gap = policy.chart_separation;
        let uses = &body.loops()[f.loops[0].index()].coedges;
        if !hulls::paired_cut([lo, hi], uses, &charts[0], gap)
            || !charts[1..].iter().flat_map(|cs| cs.iter()).all(|c| {
                c.bounds()
                    .is_some_and(|[[a, b], _]| lo + gap < a && b < hi - gap)
            })
        {
            return Ok(TrimValidation::Unsupported(
                UnsupportedTrim::SeparationUnresolved,
            ));
        }
    }
    if planar
        && charts.len() == 2
        && charts
            .iter()
            .flat_map(|cs| cs.iter())
            .any(|c| matches!(c, TrimCurve::Nurbs { .. }))
    {
        for i in 0..2 {
            let ring = |j: usize| &body.loops()[f.loops[j].index()].coedges;
            if charts[i]
                .iter()
                .all(|c| matches!(c, TrimCurve::Harmonic { .. }))
                && let Some(ellipse @ Shape::Ellipse { .. }) = shape(&charts[i], ring(i), true)
                && polar::nested(
                    &ellipse,
                    i == 0,
                    &charts[1 - i],
                    ring(1 - i),
                    policy.chart_separation,
                )
            {
                if ellipse.area().signum() != f.sense.sign() * if i == 0 { 1. } else { -1. } {
                    return Err(Error::Winding {
                        face,
                        loop_id: f.loops[i],
                    });
                }
                return Ok(TrimValidation::Certified(TrimProof::PolarNesting));
            }
        }
    }
    // Choose one arrangement for the entire face. An elliptic opening
    // needs the same straightening proof as its spline-only outline
    // (and vice versa). Keep line and spline profiles on the Bezier path.
    let elliptic = planar
        && charts
            .iter()
            .any(|ring| ring.iter().any(|c| matches!(c, TrimCurve::Harmonic { .. })));
    let mut curved = Vec::new();
    for (i, curves) in charts.iter().enumerate() {
        let ring = &body.loops()[f.loops[i].index()];
        let expected = f.sense.sign() * if i == 0 { 1.0 } else { -1.0 };
        if elliptic {
            let mut result = outlines::check(curves, &ring.coedges, policy.chart_separation);
            if charts.len() == 1
                && matches!(result, Err(UnsupportedTrim::SeparationUnresolved))
                && let Some(outline) = outlines::retry_outline(
                    curves,
                    &ring.coedges,
                    policy,
                    &mut checks.pair_test_bound,
                )
            {
                result = Ok(outline);
            }
            match result {
                Ok(outline) => {
                    if outline.winding != expected {
                        return Err(Error::Winding {
                            face,
                            loop_id: f.loops[i],
                        });
                    }
                    if charts.len() == 1 {
                        return Ok(TrimValidation::Certified(TrimProof::PlanarEllipses));
                    }
                    shapes.push(Shape::Polygon(outline.chords()));
                    curved.push((i, outline));
                    continue;
                }
                Err(UnsupportedTrim::CurveFamily) => {}
                Err(reason) => return Ok(TrimValidation::Unsupported(reason)),
            }
        }
        let Some(s) = shape(curves, &ring.coedges, planar) else {
            if planar && curves.iter().any(|c| matches!(c, TrimCurve::Nurbs { .. })) {
                return bezier::check(body, face, &charts, policy);
            }
            return Ok(TrimValidation::Unsupported(UnsupportedTrim::CurveFamily));
        };
        if !s.area().is_finite() {
            return Ok(TrimValidation::Unsupported(UnsupportedTrim::NumericLimit));
        }
        if s.area() * expected <= 0. {
            return Err(Error::Winding {
                face,
                loop_id: f.loops[i],
            });
        }
        shapes.push(s);
    }
    // No containment decision on chords until every straightening stays
    // clear of the other boundaries, including other moving arcs.
    let mut refinement = 1;
    while !outlines::clear(&curved, &shapes, policy.chart_separation) {
        let unresolved = TrimValidation::Unsupported(UnsupportedTrim::SeparationUnresolved);
        // A coarse chord can pass through a hole that the arc clears.
        // Reserve a complete new check before rebuilding any hulls.
        if refinement == 8 {
            return Ok(unresolved);
        }
        let Some(cost) = outlines::refinement_cost(&shapes, &curved)
            .and_then(|cost| checks.pair_test_bound.checked_add(cost))
            .filter(|&cost| cost <= policy.max_pair_tests)
        else {
            return Ok(unresolved);
        };
        checks.pair_test_bound = cost;
        refinement *= 2;
        for (i, outline) in &mut curved {
            let uses = &body.loops()[f.loops[*i].index()].coedges;
            let Some(next) =
                outline.refined(&charts[*i], uses, policy.chart_separation, refinement)
            else {
                return Ok(unresolved);
            };
            shapes[*i] = Shape::Polygon(next.chords());
            *outline = next;
        }
    }
    if shapes.iter().all(|s| matches!(s, Shape::Polygon(_))) {
        let loops = shapes.iter().map(|s| {
            let Shape::Polygon(p) = s else { unreachable!() };
            polygon_loop(p, f.sense.sign() < 0.0)
        });
        check_polygons(loops, face, policy)?;
        return Ok(TrimValidation::Certified(if !curved.is_empty() {
            TrimProof::PlanarEllipses
        } else {
            TrimProof::Polygon
        }));
    }
    // Every polygon must be simple even when the other loops are elliptic.
    for s in &shapes {
        if let Shape::Polygon(p) = s {
            let ring = polygon_loop(p, s.area() < 0.0)
                .map_err(|error| Error::ChartLoop { face, error })?;
            Profile::new(ring, vec![], &profile_policy(policy))
                .map_err(|error| Error::PolygonArrangement { face, error })?;
        }
    }
    let mut unresolved = false;
    for i in 0..shapes.len() {
        for j in i + 1..shapes.len() {
            if !separated(&shapes[i], &shapes[j], policy.chart_separation) {
                unresolved = true;
            }
        }
    }
    // Classification is used only after complete boundary separation, never to
    // turn a handful of boundary evaluations into a continuous certificate.
    if unresolved {
        return Ok(TrimValidation::Unsupported(
            UnsupportedTrim::SeparationUnresolved,
        ));
    }
    for (i, hole) in shapes.iter().enumerate().skip(1) {
        if shapes[0].contains(hole.boundary_point()) != Some(true) {
            return Err(Error::HoleContainment {
                face,
                loop_id: f.loops[i],
            });
        }
        for (j, other) in shapes.iter().enumerate().skip(1) {
            if i != j && other.contains(hole.boundary_point()) != Some(false) {
                return Err(Error::HoleContainment {
                    face,
                    loop_id: f.loops[i],
                });
            }
        }
    }
    Ok(TrimValidation::Certified(TrimProof::PlanarEllipses))
}

pub(super) fn separated(a: &Shape, b: &Shape, separation: f64) -> bool {
    match (a, b) {
        (Shape::Polygon(p), Shape::Polygon(q)) => {
            // Both orientations are normalized for this independent two-loop test.
            // An artificial surrounding rectangle would obscure containment, so
            // use complete segment distance directly.
            p.iter()
                .zip(p.iter().cycle().skip(1))
                .take(p.len())
                .all(|(a, b)| {
                    q.iter()
                        .zip(q.iter().cycle().skip(1))
                        .take(q.len())
                        .all(|(c, d)| segment_distance(*a, *b, *c, *d) > separation)
                })
        }
        (
            Shape::Polygon(p),
            ellipse @ Shape::Ellipse {
                center,
                cosine,
                sine,
                ..
            },
        )
        | (
            ellipse @ Shape::Ellipse {
                center,
                cosine,
                sine,
                ..
            },
            Shape::Polygon(p),
        ) => {
            let radius = minimum_scale(*cosine, *sine);
            let padding = separation / radius + 2048.0 * f64::EPSILON;
            if !padding.is_finite() {
                return false;
            }
            p.iter()
                .zip(p.iter().cycle().skip(1))
                .take(p.len())
                .all(|(a, b)| {
                    let (Some(a), Some(b)) = (
                        inverse(*cosine, *sine, sub(*a, *center)),
                        inverse(*cosine, *sine, sub(*b, *center)),
                    ) else {
                        return false;
                    };
                    (norm(a).max(norm(b)) < 1.0 - padding)
                        || (point_segment([0.0; 2], a, b) > 1.0 + padding)
                })
                && ellipse.area().is_finite()
        }
        (
            Shape::Ellipse {
                center: ca,
                cosine: ac,
                sine: as_,
                ..
            },
            Shape::Ellipse {
                center: cb,
                cosine: bc,
                sine: bs,
                ..
            },
        ) => {
            let delta = sub(*cb, *ca);
            let axes = [delta, [1.0, 0.0], [0.0, 1.0], *ac, *as_, *bc, *bs];
            if axes.into_iter().any(|axis| {
                let length = norm(axis);
                if length == 0.0 {
                    return false;
                }
                let distance = dot(delta, axis).abs();
                let radii = libm::hypot(dot(*ac, axis), dot(*as_, axis))
                    + libm::hypot(dot(*bc, axis), dot(*bs, axis));
                let error = 2048.0 * f64::EPSILON * (distance + radii + length * separation);
                distance - radii > length * separation + error
            }) {
                return true;
            }
            ellipse_inside(a, b, separation) || ellipse_inside(b, a, separation)
        }
    }
}
fn ellipse_inside(inner: &Shape, outer: &Shape, separation: f64) -> bool {
    let (
        Shape::Ellipse {
            center: ic,
            cosine: ia,
            sine: ib,
            ..
        },
        Shape::Ellipse {
            center: oc,
            cosine: oa,
            sine: ob,
            ..
        },
    ) = (inner, outer)
    else {
        return false;
    };
    let (Some(center), Some(a), Some(b)) = (
        inverse(*oa, *ob, sub(*ic, *oc)),
        inverse(*oa, *ob, *ia),
        inverse(*oa, *ob, *ib),
    ) else {
        return false;
    };
    let (aa, ab, bb) = (dot(a, a), dot(a, b), dot(b, b));
    let spectral = libm::sqrt(0.5 * (aa + bb + libm::hypot(aa - bb, 2.0 * ab)));
    let bound = norm(center) + spectral;
    let padding = separation / minimum_scale(*oa, *ob) + 4096.0 * f64::EPSILON * (1.0 + bound);
    bound.is_finite() && bound < 1.0 - padding
}
fn point_segment(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let d = sub(b, a);
    let length2 = dot(d, d);
    let t = if length2 == 0.0 {
        0.0
    } else {
        (dot(sub(p, a), d) / length2).clamp(0.0, 1.0)
    };
    norm(sub(p, [a[0] + t * d[0], a[1] + t * d[1]]))
}
fn segment_distance(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> f64 {
    let (ab, cd) = (sub(b, a), sub(d, c));
    let (x, y) = (cross(ab, sub(c, a)), cross(ab, sub(d, a)));
    let (u, v) = (cross(cd, sub(a, c)), cross(cd, sub(b, c)));
    let bounds_overlap =
        (0..2).all(|i| a[i].min(b[i]) <= c[i].max(d[i]) && c[i].min(d[i]) <= a[i].max(b[i]));
    if bounds_overlap && x * y <= 0.0 && u * v <= 0.0 {
        return 0.0;
    }
    point_segment(a, c, d)
        .min(point_segment(b, c, d))
        .min(point_segment(c, a, b))
        .min(point_segment(d, a, b))
}

// v(u)=constant+cosine*cos(u)+sine*sin(u); input chart correspondence
// supplies the angular phase exactly, including a reversed canonical rim.
#[derive(Copy, Clone)]
struct Graph {
    deviation: f64,
    start: f64,
    end: f64,
    constant: f64,
    cosine: f64,
    sine: f64,
    direction: f64,
}
fn graph(curve: &TrimCurve, reversed: bool) -> Option<Graph> {
    if let TrimCurve::ProjectedRim { .. } = curve {
        // The projection proves a single-valued height over the whole
        // angular interval. Enclose it by a constant graph plus a band.
        let [start, end] = if reversed { [1., 0.] } else { [0., 1.] };
        let start = curve.evaluate(start)?[0];
        let end = curve.evaluate(end)?[0];
        if start == end {
            return None;
        }
        let [lo, hi] = curve.bounds()?[1];
        let constant = 0.5 * lo + 0.5 * hi;
        return Some(Graph {
            deviation: (hi - constant).max(constant - lo).next_up(),
            start,
            end,
            constant,
            cosine: 0.,
            sine: 0.,
            direction: (end - start).signum(),
        });
    }
    if let TrimCurve::Line { start, end } = *curve {
        if start[1] != end[1] || start[0] == end[0] {
            return None;
        }
        let (start, end) = if reversed { (end, start) } else { (start, end) };
        return Some(Graph {
            deviation: 0.,
            start: start[0],
            end: end[0],
            constant: start[1],
            cosine: 0.0,
            sine: 0.0,
            direction: (end[0] - start[0]).signum(),
        });
    }
    let TrimCurve::Harmonic {
        origin,
        linear,
        cosine,
        sine,
        range,
    } = *curve
    else {
        return None;
    };
    if cosine[0] != 0.0 || sine[0] != 0.0 || linear[1] != 0.0 || linear[0].abs() != 1.0 {
        return None;
    }
    let phase = origin[0];
    let (s, c) = (libm::sin(phase), libm::cos(phase));
    let a = cosine[1] * c - linear[0] * sine[1] * s;
    let b = cosine[1] * s + linear[0] * sine[1] * c;
    let [lo, hi] = range.bounds();
    let start = origin[0] + linear[0] * if reversed { hi } else { lo };
    let end = origin[0] + linear[0] * if reversed { lo } else { hi };
    Some(Graph {
        deviation: 0.,
        start,
        end,
        constant: origin[1],
        cosine: a,
        sine: b,
        direction: (end - start).signum(),
    })
}
// Start just past a seam, so neither rim is split by the loop's
// arbitrary starting edge. Bound each piece's height relative to the
// first graph over the whole period, independent of subdivision density.
fn rim_graphs(curves: &[TrimCurve], uses: &[Coedge]) -> Option<[Graph; 2]> {
    let axial = |c: &TrimCurve| {
        c.straight_endpoints()
            .is_some_and(|[start, end]| start[0] == end[0])
    };
    let seam = curves.iter().position(axial)?;
    let mut edges = curves
        .iter()
        .zip(uses)
        .cycle()
        .skip(seam + 1)
        .take(curves.len());
    let mut rim = || {
        let (first, co) = edges.next()?;
        let mut result = graph(first, co.reversed)?;
        for (curve, co) in edges.by_ref() {
            if axial(curve) {
                return Some(result);
            }
            let next = graph(curve, co.reversed)?;
            if next.direction != result.direction || next.start != result.end {
                return None;
            }
            let difference = (next.constant - result.constant).abs()
                + libm::hypot(next.cosine - result.cosine, next.sine - result.sine);
            result.deviation = result.deviation.max(difference + next.deviation);
            result.end = next.end;
        }
        None
    };
    let rims = [rim()?, rim()?];
    edges.next().is_none().then_some(rims)
}

pub(crate) fn separate_turns<F, E>(
    body: &Body<F, E>,
    face: FaceId,
    pair_test_bound: &mut usize,
) -> bool {
    let f = &body.faces()[face.index()];
    let policy = BoundaryValidationPolicy::default();
    let gap = policy.chart_separation;
    let chart = |id: LoopId| {
        body.trims()
            .iter()
            .find(|t| t.loop_id == id)
            .map(|t| t.curves.as_slice())
    };
    if let [ring] = f.loops.as_slice()
        && let Some(curves) = chart(*ring)
        && ((matches!(f.surface, Surface::Cylinder(_) | Surface::Cone(_))
            && hulls::separate_turns(curves, gap))
            || band::winding(&f.surface, curves, &body.loops()[ring.index()].coedges, gap)
                == Some(f.sense.sign()))
    {
        return true;
    }
    // The two cuts of a perforated cylinder need not be collinear.
    // Only admit the wider chart after checking every opening again.
    if !matches!(f.surface, Surface::Cylinder(_)) {
        return false;
    }
    let Some(charts) = f
        .loops
        .iter()
        .map(|&id| chart(id).map(Cow::Borrowed))
        .collect::<Option<Vec<_>>>()
    else {
        return false;
    };
    apertures::check(body, face, &charts, &policy, pair_test_bound).is_some()
}

// A proven band has two monotone rims. The mesh planner can use
// their angular spacing even when neither rim is horizontal.
pub(crate) fn separated_cylinder_rims<F, E>(body: &Body<F, E>, face: FaceId) -> bool {
    let [ring] = body.faces()[face.index()].loops.as_slice() else {
        return false;
    };
    let Some(trims) = body.trims().iter().find(|t| t.loop_id == *ring) else {
        return false;
    };
    matches!(
        cylinder_graphs(
            body,
            face,
            &trims.curves,
            &BoundaryValidationPolicy::default()
        ),
        Ok(Some(TrimValidation::Certified(
            TrimProof::CylindricalGraphs
        )))
    )
}

// Two graphs over the same angular interval with no interior
// intersection bound a simple region. Traverse the upper graph toward
// decreasing U for positive winding.
fn rim_segment(curves: &[TrimCurve], uses: &[Coedge], gap: f64) -> Option<f64> {
    let chord = curves
        .iter()
        .position(|c| matches!(c, TrimCurve::Line { .. }))?;
    let ends = |k: usize| {
        let mut pair = [curves[k].evaluate(0.)?, curves[k].evaluate(1.)?];
        if uses[k].reversed {
            pair.reverse();
        }
        Some(pair)
    };
    let [a, b] = ends(chord)?;
    let span = b[0] - a[0];
    if !(gap < span.abs() && span.abs() < core::f64::consts::TAU - gap) {
        return None;
    }
    let direction = span.signum();
    if curves.len() == 2
        && let TrimCurve::Harmonic {
            linear,
            cosine,
            sine,
            range,
            ..
        } = curves[1 - chord]
    {
        if cosine[0] != 0.
            || sine[0] != 0.
            || linear[0] == 0.
            || ends(1 - chord)? != [b, a]
            || range.span() >= core::f64::consts::TAU - gap
        {
            return None;
        }
        // U is affine, so subtracting the chord from V leaves a
        // sinusoid plus a line, zero at both ends. Its derivative
        // has at most two roots in less than a turn. Strictly opposite
        // endpoint signs force just one sign change, hence no interior
        // return to the chord. Test derivatives in fraction units.
        let rise = if uses[1 - chord].reversed {
            b[1] - a[1]
        } else {
            a[1] - b[1]
        };
        let [first, last] = range.bounds().map(|t| {
            (linear[1] + sine[1] * libm::cos(t) - cosine[1] * libm::sin(t)) * range.span() - rise
        });
        let sign = first.signum();
        return (first.is_finite()
            && last.is_finite()
            && first.abs() > 4. * gap
            && sign * last < -4. * gap)
            .then_some(direction * sign);
    }
    let mut previous = b;
    let mut side = None;
    for step in 1..curves.len() {
        let i = (chord + step) % curves.len();
        let TrimCurve::ProjectedRim { rim, .. } = &curves[i] else {
            return None;
        };
        let [start, end] = ends(i)?;
        if start != previous || direction * (start[0] - end[0]) <= gap {
            return None;
        }
        let sign = if a[1] == b[1] {
            // A shared vertex inside the sweep must also clear the chord.
            if step > 1 && (start[1] - a[1]).abs() <= gap {
                return None;
            }
            rim.level_side(a[1], gap)?
        } else if curves.len() == 2 {
            rim.chord_side(gap)?
        } else {
            return None;
        };
        if side.is_some_and(|s| s != sign) {
            return None;
        }
        side = Some(sign);
        previous = end;
    }
    (previous == a).then_some(direction * side?)
}

fn cylinder_graphs<F, E>(
    body: &Body<F, E>,
    face: FaceId,
    curves: &[TrimCurve],
    policy: &BoundaryValidationPolicy,
) -> Result<Option<TrimValidation>, Error> {
    let f = &body.faces()[face.index()];
    let ring = &body.loops()[f.loops[0].index()];
    let Some(rims) = rim_graphs(curves, &ring.coedges) else {
        return Ok(None);
    };
    if rims[0].direction == rims[1].direction {
        return Err(Error::Winding {
            face,
            loop_id: f.loops[0],
        });
    }
    let extent = |g: Graph| [g.start.min(g.end), g.start.max(g.end)];
    let (a, b) = (extent(rims[0]), extent(rims[1]));
    let magnitude = curves
        .iter()
        .filter_map(TrimCurve::bounds)
        .flatten()
        .flatten()
        .map(f64::abs)
        .fold(1.0, f64::max);
    let error = 4096.0 * f64::EPSILON * magnitude;
    if (a[0] - b[0]).abs() > error
        || (a[1] - b[1]).abs() > error
        || (a[1] - a[0] - core::f64::consts::TAU).abs() > error
    {
        return Ok(None);
    }
    // A positive-sense chart follows the lower graph toward increasing U.
    let (lower, upper) = if rims[0].direction * f.sense.sign() > 0.0 {
        (rims[0], rims[1])
    } else {
        (rims[1], rims[0])
    };
    let error = error + lower.deviation + upper.deviation;
    if !error.is_finite() {
        return Ok(Some(TrimValidation::Unsupported(
            UnsupportedTrim::NumericLimit,
        )));
    }
    let minimum = upper.constant
        - lower.constant
        - libm::hypot(upper.cosine - lower.cosine, upper.sine - lower.sine)
        - error;
    if minimum <= policy.chart_separation {
        if minimum + 2.0 * error < 0.0 {
            return Err(Error::CylinderWidth { face, minimum });
        }
        return Ok(Some(TrimValidation::Unsupported(
            UnsupportedTrim::SeparationUnresolved,
        )));
    }
    Ok(Some(TrimValidation::Certified(
        TrimProof::CylindricalGraphs,
    )))
}

#[test]
fn enclosing_disk_includes_interior_controls_and_oblique_harmonic_extrema() {
    use crate::geometry::{NurbsCurve, ParameterRange};
    let spline = TrimCurve::Nurbs {
        curve: NurbsCurve::new(
            3,
            vec![0., 0., 0., 1., 1., 1.],
            vec![[1., 0.], [0., 4.], [-1., 0.]],
            Some(vec![1., 10., 1.]),
        )
        .unwrap(),
        range: ParameterRange::UNIT,
    };
    assert_eq!(outer_radius(&[spline], [0.; 2]), Some(4.));
    // At pi/4 the two columns reinforce. Neither column length alone
    // bounds the distance from the center.
    let arc = TrimCurve::Harmonic {
        origin: [1., 0.],
        linear: [0.; 2],
        cosine: [2., 1.],
        sine: [2., -1.],
        range: ParameterRange::UNIT,
    };
    let radius = outer_radius(&[arc], [0.; 2]).unwrap();
    assert!((radius - (1. + libm::sqrt(8.))).abs() < 1e-14);
}

#[test]
fn an_oblique_rim_can_clear_or_cross_its_sloping_chord() {
    use crate::{body::EdgeId, geometry::ParameterRange};
    let check = |lo, hi, reverse| {
        let rim = TrimCurve::Harmonic {
            origin: [0.; 2],
            linear: [-1., 0.5],
            cosine: [0., 1.],
            sine: [0.; 2],
            range: ParameterRange::new(lo, hi).unwrap(),
        };
        let chord = TrimCurve::Line {
            start: rim.evaluate(0.).unwrap(),
            end: rim.evaluate(1.).unwrap(),
        };
        let uses = [
            Coedge {
                edge: EdgeId(0),
                reversed: reverse,
            },
            Coedge {
                edge: EdgeId(1),
                reversed: !reverse,
            },
        ];
        rim_segment(&[chord, rim], &uses, 1e-8)
    };
    assert_eq!(check(-1., 1., false), Some(-1.));
    assert_eq!(check(-1., 1., true), Some(1.));
    assert_eq!(check(2., 4., false), Some(1.));
    // On [0, pi] the cosine meets its secant again at pi/2.
    assert_eq!(check(0., core::f64::consts::PI, false), None);
    assert_eq!(check(-1e-6, 1e-6, false), None);
}

#[test]
fn rim_segment_checks_the_open_interval_and_oriented_ends() {
    use crate::{
        body::EdgeId,
        geometry::{NurbsCurve, ParameterRange},
    };
    use exedra_math::Placement3;
    let surface = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap();
    let check = |z: f64, h: f64, clipped: bool, reversed: bool, offset: f64| {
        let c = Curve::nurbs(
            NurbsCurve::new(
                3,
                vec![0., 0., 0., 1., 1., 1.],
                vec![[1., 0., 0.], [1., 1., z], [0., 1., h]],
                Some(vec![1., core::f64::consts::FRAC_1_SQRT_2, 1.]),
            )
            .unwrap(),
        )
        .unwrap();
        let range = ParameterRange::new(if clipped { 0.25 } else { 0. }, 1.).unwrap();
        let trim = TrimCurve::from_revolved_nurbs(&surface, &c, range, 1e-9).unwrap();
        let mut start = trim.evaluate(0.).unwrap();
        start[1] += offset;
        let chord = TrimCurve::Line {
            start,
            end: trim.evaluate(1.).unwrap(),
        };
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
        rim_segment(&[trim, chord], &uses, 1e-8)
    };
    assert_eq!(check(1., 1e-10, false, false, 0.), Some(-1.));
    assert_eq!(check(1., 1e-10, false, true, 0.), Some(1.));
    assert_eq!(check(-1., 0., false, false, 0.), Some(1.));
    assert_eq!(check(1., 0., true, false, 0.), None);
    assert_eq!(check(1., 0., false, false, 1e-15), None);
    assert_eq!(check(0., 0., false, false, 0.), None);
    // A middle height halfway between the ends makes both graphs
    // meet at half the sweep. Endpoints alone cannot prove separation.
    assert_eq!(check(0.5, 1., false, false, 0.), None);
}

#[test]
fn split_rim_allows_tangent_ends_but_no_interior_contact() {
    use crate::{
        body::EdgeId,
        geometry::{NurbsCurve, ParameterRange},
    };
    use exedra_math::Placement3;
    let surface = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap();
    let quarter = |points| {
        let curve = Curve::nurbs(
            NurbsCurve::new(
                3,
                vec![0., 0., 0., 1., 1., 1.],
                points,
                Some(vec![1., core::f64::consts::FRAC_1_SQRT_2, 1.]),
            )
            .unwrap(),
        )
        .unwrap();
        TrimCurve::from_revolved_nurbs(&surface, &curve, ParameterRange::UNIT, 1e-9).unwrap()
    };
    let loop_at = |join: f64, control: f64| {
        let p = [0., 1., join];
        let first = quarter(vec![[1., 0., 0.], [1., 1., control], p]);
        let last = quarter(vec![p, [-1., 1., control], [-1., 0., 0.]]);
        let chord = TrimCurve::Line {
            start: last.evaluate(1.).unwrap(),
            end: first.evaluate(0.).unwrap(),
        };
        [first, last, chord]
    };
    let mut uses = [0, 1, 2].map(|i| Coedge {
        edge: EdgeId(i),
        reversed: false,
    });
    let mut curves = loop_at(1., 0.);
    assert_eq!(rim_segment(&curves, &uses, 1e-8), Some(-1.));
    assert_eq!(rim_segment(&loop_at(-1., 0.), &uses, 1e-8), Some(1.));
    assert_eq!(rim_segment(&loop_at(0., 1.), &uses, 1e-8), None);
    assert_eq!(rim_segment(&loop_at(1., -1.), &uses, 1e-8), None);
    assert_eq!(rim_segment(&loop_at(1., -1e-15), &uses, 1e-8), None);
    curves.reverse();
    uses.reverse();
    for co in &mut uses {
        co.reversed = true;
    }
    assert_eq!(rim_segment(&curves, &uses, 1e-8), Some(1.));
    uses[1].reversed = false;
    assert_eq!(rim_segment(&curves, &uses, 1e-8), None);
}

#[test]
fn split_ellipse_requires_complementary_halves() {
    use crate::{body::EdgeId, geometry::ParameterRange};
    use core::f64::consts::PI;
    let arc = |x, y, end| TrimCurve::Harmonic {
        origin: [2., 1.],
        linear: [0.; 2],
        cosine: [x, 0.],
        sine: [0., y],
        range: ParameterRange::new(0., end).unwrap(),
    };
    let pair = |first, second, next| {
        let coedges = [
            Coedge {
                edge: EdgeId(0),
                reversed: first,
            },
            Coedge {
                edge: EdgeId(1),
                reversed: second,
            },
        ];
        shape(&[arc(2., 1., PI), next], &coedges, true).map(|s| s.area())
    };
    for reversed in [false, true] {
        let area = if reversed { -2. * PI } else { 2. * PI };
        assert_eq!(pair(reversed, reversed, arc(-2., -1., PI)), Some(area));
        assert_eq!(pair(reversed, !reversed, arc(2., -1., PI)), Some(area));
    }
    assert_eq!(pair(false, false, arc(-2., 1., PI)), None);
    assert_eq!(pair(false, false, arc(-2., -1., PI.next_up())), None);
    assert_eq!(pair(false, false, arc(-2., -1.0000000000000002, PI)), None);
}

#[test]
fn one_turn_requires_an_exact_partition_in_traversal_order() {
    use crate::{body::EdgeId, geometry::ParameterRange};
    use core::f64::consts::TAU;
    let arc = |a, b| TrimCurve::Harmonic {
        origin: [0.; 2],
        linear: [0.; 2],
        cosine: [2., 0.],
        sine: [0., 1.],
        range: ParameterRange::new(a, b).unwrap(),
    };
    let mut arcs = [arc(2., 4.), arc(4., TAU + 1.), arc(1., 2.)];
    let mut uses = [Coedge {
        edge: EdgeId(0),
        reversed: false,
    }; 3];
    assert!(one_turn(&arcs, &uses));
    arcs.reverse();
    uses.fill(Coedge {
        edge: EdgeId(0),
        reversed: true,
    });
    assert!(one_turn(&arcs, &uses));
    arcs[0] = arc(1., 2.0_f64.next_up());
    assert!(!one_turn(&arcs, &uses));
    let turns = [arc(0., TAU), arc(0., TAU)];
    assert!(!one_turn(&turns, &uses[..2]));

    // Changing axis and traversal together preserves the directed arc.
    // Rotate the loop so both bases serve as the reference.
    let mut arcs = [arc(0., 1.), arc(-4., -1.), arc(4., TAU)];
    let TrimCurve::Harmonic { sine, .. } = &mut arcs[1] else {
        unreachable!()
    };
    sine[1] = -1.;
    for (i, co) in uses.iter_mut().enumerate() {
        co.reversed = i == 1;
    }
    for _ in 0..3 {
        assert!(one_turn(&arcs, &uses));
        arcs.rotate_left(1);
        uses.rotate_left(1);
    }
    uses[1].reversed = false;
    assert!(!one_turn(&arcs, &uses));
    uses[1].reversed = true;
    arcs[0] = arc(0., 1_f64.next_down());
    assert!(!one_turn(&arcs, &uses));
}

#[test]
fn split_wall_bounds_include_every_piece_and_refuse_backtracking() {
    use crate::{body::EdgeId, geometry::ParameterRange};
    use core::f64::consts::{PI, TAU};
    let line = |start, end| TrimCurve::Line { start, end };
    let mut curves = [
        line([0., 0.], [PI, 0.]),
        TrimCurve::Harmonic {
            origin: [0., 0.],
            linear: [1., 0.],
            cosine: [0., 0.],
            sine: [0., -2.],
            range: ParameterRange::new(PI, TAU).unwrap(),
        },
        line([TAU, 0.], [TAU, 1.]),
        line([TAU, 1.], [0., 1.]),
        line([0., 1.], [0., 0.]),
    ];
    let uses = [Coedge {
        edge: EdgeId(0),
        reversed: false,
    }; 5];
    let [upper, lower] = rim_graphs(&curves, &uses).unwrap();
    assert_eq!(upper.constant, 1.);
    assert_eq!(lower.deviation, 2.);
    curves[1] = line([PI, 0.], [0., 0.]);
    assert!(rim_graphs(&curves, &uses).is_none());
}

#[test]
fn straight_spline_proof_requires_monotone_controls_and_the_whole_clamped_interval() {
    use crate::geometry::{NurbsCurve, ParameterRange};
    let trim = |mid, range| TrimCurve::Nurbs {
        curve: NurbsCurve::new(
            3,
            vec![0., 0., 0., 0.3, 1., 1., 1.],
            vec![[0., 0.], mid, [2., 2.], [3., 3.]],
            Some(vec![1., 0.1, 4., 2.]),
        )
        .unwrap(),
        range,
    };
    assert!(
        trim([1., 1.], ParameterRange::UNIT)
            .straight_endpoints()
            .is_some()
    );
    assert!(
        trim([1., 1_f64.next_up()], ParameterRange::UNIT)
            .straight_endpoints()
            .is_none()
    );
    assert!(
        trim([2.5, 2.5], ParameterRange::UNIT)
            .straight_endpoints()
            .is_none()
    );
    assert!(
        trim([1., 1.], ParameterRange::new(0.2, 0.8).unwrap())
            .straight_endpoints()
            .is_none()
    );
}

#[test]
fn angular_polygon_keeps_and_charges_interior_knots_on_reversed_edges() {
    use crate::{
        body::EdgeId,
        geometry::{NurbsCurve, ParameterRange},
    };
    let a = [0., 0.];
    let b = [1., 0.];
    let c = [0.5, 1.];
    let chart = LoopTrims {
        loop_id: LoopId(0),
        curves: vec![
            TrimCurve::Line { start: a, end: b },
            TrimCurve::Nurbs {
                curve: NurbsCurve::new(2, vec![0., 0., 0.25, 1., 1.], vec![a, c, b], None).unwrap(),
                range: ParameterRange::UNIT,
            },
        ],
    };
    let uses = [
        Coedge {
            edge: EdgeId(0),
            reversed: false,
        },
        Coedge {
            edge: EdgeId(1),
            reversed: true,
        },
    ];
    assert_eq!(chart_work(&chart), Some(3));
    let Some(Shape::Polygon(points)) = shape(&chart.curves, &uses, false) else {
        panic!("expected a triangle")
    };
    assert_eq!(points, [a, b, c]);
}
