// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Whole-section evidence from a common native edge. Incidence supplies
//! the candidate. A geometric bound must exclude other branches.

use super::{Region, SectionContact};
use crate::{
    body::{Body, EdgeId, Face, FaceId, LoopTrims, TrimCurve},
    geometry::{Coverage, Curve, ParameterRange, Surface, section_stretch},
};
use alloc::{vec, vec::Vec};

#[derive(Debug)]
pub(super) struct Trace {
    pub pair: [FaceId; 2],
    pub contact: SectionContact,
}

pub(super) fn prepare<F, E>(
    body: &Body<F, E>,
    regions: &[Region],
    trims: &[Option<&LoopTrims>],
    gap: f64,
) -> Vec<Trace> {
    use Region::{ChartOnly, Cone, Cylinder, Plane};
    let wall = |i: usize| matches!(regions[i], Cone(_) | Cylinder(_) | ChartOnly);
    let plane_wall = regions.iter().any(|r| matches!(r, Plane(_))) && (0..regions.len()).any(wall);
    let cylinder_support = regions.iter().any(|r| matches!(r, Cone(_) | ChartOnly))
        && regions.iter().any(|r| matches!(r, Cylinder(_)));
    if !plane_wall && !cylinder_support {
        return Vec::new();
    }
    // Local validation guarantees exactly two uses per regular edge.
    // On the second use, retain the support opposite the wall and
    // count this candidate once, irrespective of face order.
    let mut supports = vec![None::<FaceId>; body.edges().len()];
    let mut candidates = 0;
    for (i, region) in regions.iter().enumerate() {
        let id = FaceId(crate::usize_to_u32(i));
        for l in &body.faces()[i].loops {
            for co in &body.loops()[l.index()].coedges {
                let owner = &mut supports[co.edge.index()];
                let Some(first) = *owner else {
                    *owner = Some(id);
                    continue;
                };
                *owner = match (&regions[first.index()], region) {
                    (Plane(_), _) if wall(i) => Some(first),
                    (_, Plane(_)) if wall(first.index()) => Some(id),
                    (Cylinder(_), ChartOnly) => Some(first),
                    (ChartOnly, Cylinder(_)) => Some(id),
                    (Cone(_), Cylinder(_)) => Some(first),
                    (Cylinder(_), Cone(_)) => Some(id),
                    _ => None,
                };
                candidates += usize::from(owner.is_some());
            }
        }
    }
    let mut traces = Vec::with_capacity(candidates);
    for i in (0..regions.len()).filter(|&i| wall(i)) {
        let wall = FaceId(crate::usize_to_u32(i));
        for l in &body.faces()[i].loops {
            let Some(record) = trims[l.index()] else {
                continue;
            };
            for (co, trim) in body.loops()[l.index()].coedges.iter().zip(&record.curves) {
                let Some(other) = supports[co.edge.index()] else {
                    continue;
                };
                if other == wall {
                    continue;
                }
                if let Some(contact) = trace(body, other, wall, co.edge, trim, trims, gap) {
                    traces.push(Trace {
                        pair: [other.min(wall), other.max(wall)],
                        contact,
                    });
                }
            }
        }
    }
    traces.sort_unstable_by_key(|t| t.pair);
    traces
}

// Called only after charging for both boundaries and all spline controls.
pub(super) fn shared_wall_edge<F, E>(
    body: &Body<F, E>,
    faces: [FaceId; 2],
    trims: &[Option<&LoopTrims>],
    edge: EdgeId,
    gap: f64,
) -> Option<SectionContact> {
    let [a, b] = faces.map(|id| &body.faces()[id.index()]);
    let wall_trim = |face: &'_ Face<F>| {
        face.loops.iter().find_map(|l| {
            let i = body.loops()[l.index()]
                .coedges
                .iter()
                .position(|co| co.edge == edge)?;
            trims[l.index()]?.curves.get(i)
        })
    };
    let (curve, range) = body.edge(edge)?.regular()?;
    if matches!(curve, Curve::Circle(_)) {
        let (patch, wall) = match (&a.surface, &b.surface) {
            (Surface::Spline(_), Surface::Cylinder(_) | Surface::Cone(_)) => (a, b),
            (Surface::Cylinder(_) | Surface::Cone(_), Surface::Spline(_)) => (b, a),
            _ => return None,
        };
        let trim @ TrimCurve::Line { start, end } = wall_trim(wall)? else {
            return None;
        };
        let error = trim.correspondence_bound(&wall.surface, curve, range)?;
        let travel = crate::geometry::rim_distance(
            (&patch.surface, patch.domain),
            (&wall.surface, wall.domain),
            [*start, *end],
        )?;
        return ((error + travel).next_up() <= gap).then_some(SectionContact::SharedRim(edge));
    }
    // Either chart can supply the generator. A chart need not have a
    // rectangular outline, but the shared use must cover its height range.
    let (Surface::Cylinder(x), Surface::Cylinder(y)) = (&a.surface, &b.surface) else {
        return None;
    };
    let Curve::Line(_) = curve else {
        return None;
    };
    let walls = [(x, a.domain.v), (y, b.domain.v)];
    for (slot, face) in [a, b].into_iter().enumerate() {
        let Some(trim @ TrimCurve::Line { start, end }) = wall_trim(face) else {
            continue;
        };
        if start[0] != end[0] || start[1] == end[1] {
            continue;
        }
        let [lo, hi] = face.domain.v.bounds();
        let pad = 256. * f64::EPSILON * lo.abs().max(hi.abs()).max(1.);
        let missing = (start[1].min(end[1]) - lo)
            .max(hi - start[1].max(end[1]))
            .max(0.);
        let travel = 2. * (missing.next_up() + pad).next_up();
        let error = trim.correspondence_bound(&face.surface, curve, range)?;
        let allowance = ((gap - error).next_down() - travel).next_down();
        if allowance > 0.
            && crate::geometry::cylinder_cap([walls[slot], walls[1 - slot]], start[0], allowance)
                .is_some()
        {
            return Some(SectionContact::SharedEdge(edge));
        }
    }
    None
}

// Endpoints prove coverage by continuity. Charge for any uncovered
// domain slack in physical units before applying the projection bound.
fn slack(x: f64, y: f64, range: ParameterRange) -> Option<f64> {
    let (lo, hi) = (x.min(y), x.max(y));
    let [a, b] = range.bounds();
    let slack = 256. * f64::EPSILON * a.abs().max(b.abs()).max(1.);
    (lo <= a + slack && hi >= b - slack && hi - lo > 2. * slack).then_some(2. * slack)
}

// At every common height the angular extrema of a bounded chart
// occur on its outline. Clip each trim to the possible height strip.
// A projected rim supplies bounds on *all* its secant slopes, so a
// strict pitch bounds travel from the low and high ends independently.
fn outline_slack(
    curves: &[TrimCurve],
    [a, b]: [[f64; 2]; 2],
    [low, high]: [f64; 2],
    uncertainty: f64,
) -> Option<f64> {
    let bottom = (low.min(a[1]).min(b[1]) - uncertainty).next_down();
    let top = (high.max(a[1]).max(b[1]) + uncertainty).next_up();
    let mut overrun = 0_f64;
    for curve in curves {
        // Keep the scan constant work per use. The rim bounds and
        // pitch were computed during source admission.
        if !matches!(
            curve,
            TrimCurve::Line { .. } | TrimCurve::ProjectedRim { .. }
        ) {
            return None;
        }
        let [[lo, hi], [z0, z1]] = curve.bounds()?;
        if z1 < bottom || z0 > top {
            continue;
        }
        let rate = match curve {
            TrimCurve::ProjectedRim { rim, .. } => {
                rim.pitch.map(|[min, max]| (min.max(-max), min > 0.))
            }
            TrimCurve::Line { start, end } if lo != hi => {
                let slope = ((z1 - z0).next_down() / (hi - lo).next_up()).next_down();
                Some((slope, (start[0] < end[0]) == (start[1] < end[1])))
            }
            _ => None,
        };
        let (lo, hi) = if let Some((rate, rising)) = rate
            && rate > 0.
        {
            let up = ((top - z0).next_up() / rate).next_up();
            let down = ((z1 - bottom).next_up() / rate).next_up();
            let [left, right] = if rising { [up, down] } else { [down, up] };
            (
                lo.max((hi - right).next_down()),
                hi.min((lo + left).next_up()),
            )
        } else {
            (lo, hi)
        };
        if lo > hi {
            return None;
        }
        let guard = 1024. * f64::EPSILON * lo.abs().max(hi.abs()).max(1.);
        overrun = overrun.max(((a[0].min(b[0]) - lo).max(hi - a[0].max(b[0])) + guard).next_up());
    }
    overrun.is_finite().then_some(overrun)
}

// A meridian and a parallel exchange the roles of the two angles.
// Compare at equal V or U respectively, charging uncovered angle in
// physical units. The cap tests need only the round trim's own gap.
fn round_rim<F>(
    face: &Face<F>,
    neighbor: &Face<F>,
    [a, b]: [[f64; 2]; 2],
    radius: f64,
    remaining: f64,
    accepts: impl Fn(f64, f64) -> bool,
) -> Option<()> {
    use crate::geometry::{cylinder_parallel, meridian_distance, parallel_cap};
    let wall = &face.surface;
    let domain = face.domain;
    if let Surface::Torus(t) = wall
        && a[0] == b[0]
    {
        let travel = slack(a[1], b[1], domain.v)? * t.minor_radius();
        return match &neighbor.surface {
            Surface::Plane(p) => {
                let stretch = section_stretch(
                    p,
                    wall,
                    domain,
                    Coverage::Height {
                        angles: [a[0]; 2],
                        plane_domain: neighbor.domain,
                    },
                )?;
                accepts(stretch, travel).then_some(())
            }
            Surface::Cylinder(_) => {
                let distance =
                    meridian_distance((wall, domain), (&neighbor.surface, neighbor.domain), a[0])?;
                (distance <= (remaining - 2. * travel).next_down()).then_some(())
            }
            _ => None,
        };
    }
    let travel = slack(a[0], b[0], domain.u)? * radius;
    let allowance = (remaining - 2. * travel).next_down();
    match &neighbor.surface {
        Surface::Plane(p) => {
            if section_stretch(p, wall, domain, Coverage::Latitude(a[1]))
                .is_some_and(|stretch| accepts(stretch, travel))
            {
                return Some(());
            }
            parallel_cap(p, wall, domain, a[1], allowance)
        }
        Surface::Cylinder(c) => {
            cylinder_parallel(wall, domain, c, neighbor.domain.v, a[1], allowance)
        }
        _ => None,
    }
}

fn trace<F, E>(
    body: &Body<F, E>,
    other: FaceId,
    w: FaceId,
    edge: EdgeId,
    trim: &TrimCurve,
    trims: &[Option<&LoopTrims>],
    gap: f64,
) -> Option<SectionContact> {
    let face = &body.faces()[w.index()];
    let neighbor = &body.faces()[other.index()];
    if !matches!(
        trim,
        TrimCurve::Line { .. } | TrimCurve::ProjectedRim { .. }
    ) {
        return None;
    }
    let (curve, range) = body.edge(edge)?.regular()?;
    let [a, b] = [trim.evaluate(0.)?, trim.evaluate(1.)?];
    let (radius, slope) = match &face.surface {
        Surface::Cylinder(c) => (c.radius(), 0.),
        Surface::Cone(c) => {
            let [lo, hi] = face.domain.v.bounds();
            let radius = |v| {
                if Some(v) == c.apex_parameter() {
                    Some(0.)
                } else {
                    c.radius_at(v)
                }
            };
            (radius(lo)?.max(radius(hi)?), c.slope().abs())
        }
        Surface::Sphere(s)
            if matches!(trim, TrimCurve::Line { .. })
                && matches!(curve, Curve::Circle(_))
                && a[1] == b[1] =>
        {
            (s.radius(), 0.)
        }
        Surface::Torus(t)
            if matches!(trim, TrimCurve::Line { .. })
                && matches!(curve, Curve::Circle(_))
                && (a[1] == b[1] || a[0] == b[0]) =>
        {
            ((t.major_radius() + t.minor_radius()).next_up(), 0.)
        }
        _ => return None,
    };
    let contact = if matches!(curve, Curve::Line(_)) {
        SectionContact::SharedEdge(edge)
    } else {
        SectionContact::SharedRim(edge)
    };
    let wall_gap = trim.correspondence_bound(&face.surface, curve, range)?;
    let support_gap = if matches!(neighbor.surface, Surface::Cone(_)) {
        // Both trims refer to the same parameter on the native edge.
        // Consult the actual cone use, including its correspondence error.
        let trim = neighbor.loops.iter().find_map(|l| {
            let i = body.loops()[l.index()]
                .coedges
                .iter()
                .position(|co| co.edge == edge)?;
            trims[l.index()]?.curves.get(i)
        })?;
        trim.correspondence_bound(&neighbor.surface, curve, range)?
    } else {
        crate::body::support_gap(curve, range, &neighbor.surface)
    };
    let scale = neighbor
        .surface
        .frame()
        .rows
        .into_iter()
        .chain(face.surface.frame().rows)
        .map(|r| r[3].abs())
        .chain(face.domain.v.bounds().map(f64::abs))
        .fold(radius.max(1.), f64::max);
    let roundoff = 1024. * f64::EPSILON * scale;
    // Project the wall point and its native edge point onto a common
    // section plane along the same chord or generator. The first lands on the section.
    // This oblique projection has operator norm 1 / |normal · direction|
    // for unit vectors. Moving the edge point to its projection costs at
    // most support_gap * stretch. Its offset from the wall is paid once.
    let residual = support_gap + wall_gap + roundoff;
    let accepts =
        |stretch: f64, travel: f64| ((residual + 2. * travel) * stretch <= gap).then_some(contact);
    if matches!(face.surface, Surface::Sphere(_) | Surface::Torus(_)) {
        return round_rim(
            face,
            neighbor,
            [a, b],
            radius,
            (gap - wall_gap).next_down(),
            |stretch, travel| accepts(stretch, travel).is_some(),
        )
        .map(|()| contact);
    }
    match &neighbor.surface {
        Surface::Cone(cone) => {
            let Surface::Cylinder(cylinder) = &face.surface else {
                return None;
            };
            let du = slack(a[0], b[0], face.domain.u)?;
            accepts(crate::geometry::cone_stretch(cone, cylinder)?, du * radius)
        }
        Surface::Plane(support) => {
            // At equal azimuth compare along a generator. If the trace
            // ends early, either the planar outline or the finite height
            // of the wall may exclude the remaining generators.
            let azimuth = || {
                if a[0] == b[0] {
                    return None;
                }
                let stretch =
                    section_stretch(support, &face.surface, face.domain, Coverage::Azimuth)?;
                if let Some(du) = slack(a[0], b[0], face.domain.u) {
                    return accepts(stretch, du * radius);
                }
                let angles = [a[0], b[0]];
                // For each incident circle scan at most the outer planar loop.
                // Together these scans fit the per-face n² arrangement bound.
                if matches!(curve, Curve::Circle(_))
                    && let Some(distance) = crate::geometry::angular_slack(
                        support,
                        &face.surface,
                        face.domain,
                        angles,
                        |projection| super::outline::minimum(body, other, trims, projection),
                    )
                    && let Some(hit) = accepts(stretch, distance)
                {
                    return Some(hit);
                }
                // The wall outline itself can exclude the overhang of
                // a slanted side. Include the original rim heights and
                // its entire discrepancy even for a nearly level cut.
                let [lo, hi] = face.domain.u.bounds();
                let [z0, z1] = face.domain.v.bounds();
                let guard = 1024. * f64::EPSILON * lo.abs().max(hi.abs()).max(1.);
                if hi - lo + guard < core::f64::consts::TAU.next_down()
                    && let [ring] = face.loops.as_slice()
                    && let Some(record) = trims[ring.index()]
                    && let Ok(v) = ParameterRange::new(z0 - residual, z1 + residual)
                    && let Some(heights) = crate::geometry::common_heights(
                        (&neighbor.surface, neighbor.domain),
                        (
                            &face.surface,
                            crate::geometry::ParameterDomain { v, ..face.domain },
                        ),
                        [a, b],
                    )
                    && let Some(du) = outline_slack(&record.curves, [a, b], heights, residual)
                    && let Some(hit) = accepts(stretch, du * radius + roundoff)
                {
                    return Some(hit);
                }
                // Use half of the remaining budget to propose the sectors.
                // Verify the actual travel, including rounding at both ends.
                let allowance = (gap / stretch - residual) * 0.25;
                if allowance <= 0. {
                    return None;
                }
                let travel = crate::geometry::sector_slack(
                    support,
                    &face.surface,
                    face.domain,
                    angles,
                    allowance,
                    residual,
                )
                .or_else(|| {
                    if !matches!(curve, Curve::Circle(_)) {
                        return None;
                    }
                    let (limit, travel) =
                        crate::geometry::RimLimit::new(support, &face.surface, angles, allowance)?;
                    super::outline::rim(body, other, trims, &limit)?;
                    Some(travel)
                })?;
                accepts(stretch, travel)
            };
            azimuth().or_else(|| {
                // A trace can stop short of a wall end when the other face
                // stops first. Account for any uncovered height on either end
                // before comparing chords at the same height.
                let dv = if let Some(dv) = slack(a[1], b[1], face.domain.v) {
                    dv
                } else {
                    if a[1] == b[1] {
                        return None;
                    }
                    let [lo, hi] = crate::geometry::common_heights(
                        (&neighbor.surface, neighbor.domain),
                        (&face.surface, face.domain),
                        [a, b],
                    )?;
                    let missing = (a[1].min(b[1]) - lo)
                        .max(hi - a[1].max(b[1]))
                        .max(0.)
                        .next_up();
                    if missing > gap {
                        return None;
                    }
                    missing
                };
                let angles = trim.bounds()?[0];
                let stretch = section_stretch(
                    support,
                    &face.surface,
                    face.domain,
                    Coverage::Height {
                        angles,
                        plane_domain: neighbor.domain,
                    },
                );
                if let Some(hit) = stretch.and_then(|s| accepts(s, dv * (1. + slope))) {
                    return Some(hit);
                }
                // A straight generator covers this height interval. Charge
                // for the uncovered ends and edge agreement independently.
                let Surface::Cylinder(cylinder) = &face.surface else {
                    return None;
                };
                if a[0] != b[0] || !matches!(trim, TrimCurve::Line { .. }) {
                    return None;
                }
                let allowance = ((gap - residual).next_down() - 2. * dv).next_down();
                crate::geometry::narrow_cap(support, cylinder, face.domain.v, a[0], allowance)?;
                Some(contact)
            })
        }
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2};
    use exedra_curves::NurbsCurve;
    use exedra_math::Placement3;

    #[test]
    fn a_tangent_generator_is_shared_only_within_the_distance_budget() {
        use crate::extrusion::Extrusion;
        use exedra_curves::profile::{Loop, Profile, ProfilePolicy, Segment};
        // Extrude a line ending tangentially at a major arc.
        let outline = Loop::new(vec![
            Segment::line([1., -1.]),
            Segment::line([1., 0.]),
            Segment::arc_centered([0., -1.], [0., 0.], false),
        ])
        .unwrap();
        let profile = Profile::new(outline, vec![], &ProfilePolicy::new(1e-9)).unwrap();
        let body = Extrusion::new(profile, Placement3::IDENTITY, 2.)
            .unwrap()
            .body()
            .clone()
            .map_roles(|_| (), |_| ());
        let wall = FaceId(4);
        let domain = body.faces()[wall.index()].domain;
        let u = domain.u.bounds()[0];
        let [lo, hi] = domain.v.bounds();
        let trim = TrimCurve::Line {
            start: [u, lo],
            end: [u, hi],
        };
        let edge = body.loops()[body.faces()[4].loops[0].index()].coedges[3].edge;
        let classify = |gap| trace(&body, FaceId(3), wall, edge, &trim, &[], gap);
        assert_eq!(classify(1e-5), Some(SectionContact::SharedEdge(edge)));
        assert_eq!(classify(1e-10), None);
    }

    #[test]
    fn height_strip_bounds_both_flanks_of_a_flared_wall() {
        let edge = [[0., 0.], [1., 0.]];
        let mut curves = [
            TrimCurve::Line {
                start: edge[0],
                end: edge[1],
            },
            TrimCurve::Line {
                start: [2., 1.],
                end: edge[1],
            },
            TrimCurve::Line {
                start: [2., 1.],
                end: [-2., 1.],
            },
            TrimCurve::Line {
                start: edge[0],
                end: [-2., 1.],
            },
        ];
        let check =
            |curves: &[TrimCurve], h, error| outline_slack(curves, edge, [0., h], error).unwrap();
        assert!(check(&curves, 0., 0.) < 1e-10);
        assert!(check(&curves, 0.1, 0.) >= 0.2);
        assert!(check(&curves, 0., 0.1) >= 0.2);
        // A level extension along the same section still counts in full.
        curves[3] = TrimCurve::Line {
            start: edge[0],
            end: [-2., 0.],
        };
        assert!(check(&curves, 0., 0.) >= 2.);
    }

    #[test]
    fn a_spline_flank_needs_strict_pitch_to_exclude_a_return() {
        let wall = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap();
        for reverse in [false, true] {
            for height in [1., -1., 0.] {
                let mut controls = vec![[1., 0., 0.], [1., 1., 0.5], [0., 1., height]];
                if reverse {
                    controls.reverse();
                }
                let curve = Curve::nurbs(
                    NurbsCurve::new(
                        3,
                        vec![0., 0., 0., 1., 1., 1.],
                        controls,
                        Some(vec![1., FRAC_1_SQRT_2, 1.]),
                    )
                    .unwrap(),
                )
                .unwrap();
                let trim =
                    TrimCurve::from_revolved_nurbs(&wall, &curve, ParameterRange::UNIT, 1e-9)
                        .unwrap();
                let du = outline_slack(&[trim], [[-1., 0.], [0., 0.]], [0., 0.], 1e-9).unwrap();
                if height > 0. {
                    assert!(du < 1e-7);
                } else {
                    // The curve reaches level zero again, at or before its end.
                    assert!(du >= FRAC_PI_2);
                }
            }
        }
    }
}
