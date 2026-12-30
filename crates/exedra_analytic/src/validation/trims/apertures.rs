// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Cylindrical openings bounded by two graphs over axial height.
//! Angles may reverse within either graph. Compare the original radial
//! vectors before projection, so the angular cut never enters the test.

use super::{Coedge, TrimCurve, band::close, bezier};
use crate::geometry::{Cylinder, NurbsCurve, ParameterRange};
use alloc::{borrow::Cow, vec::Vec};
use core::f64::consts::{PI, TAU};

type Point = [f64; 3];

// At equal heights, cross(A.xy,B.xy) > 0 orders two rays in a sector
// narrower than pi. Adding k*(A.z-B.z) leaves that sign unchanged. The
// sum is bilinear in the two sets of rational basis coefficients, so
// one k working on every control pair proves the entire span pair.
// Intersect the open half-lines of acceptable k, allowing uncertainty
// in both height and cross product. Only incident tips may coincide.
fn ordered(a: &[Point], b: &[Point], radius: f64, gap: f64, tips: &[Point]) -> bool {
    let mut lo = f64::NEG_INFINITY;
    let mut hi = f64::INFINITY;
    for (i, &[x, y, z]) in a.iter().enumerate() {
        for (j, &[u, v, w]) in b.iter().enumerate() {
            if (i == 0 || i + 1 == a.len())
                && (j == 0 || j + 1 == b.len())
                && a[i] == b[j]
                && tips.contains(&a[i])
            {
                continue;
            }
            let d = x * v - y * u;
            let rhs = 4. * radius * radius * gap - d;
            if !rhs.is_finite() {
                return false;
            }
            for dz in [(z - w) - gap, (z - w) + gap] {
                if dz > 0. {
                    lo = lo.max((rhs / dz).next_up());
                } else if dz < 0. {
                    hi = hi.min((rhs / dz).next_down());
                } else if rhs >= 0. {
                    return false;
                }
            }
        }
    }
    lo < hi
}

fn source(c: &TrimCurve) -> Option<(&NurbsCurve<3>, ParameterRange)> {
    match c {
        TrimCurve::ProjectedRim { rim, .. } => Some(rim.chart_source()),
        TrimCurve::ProjectedSpline { projection, .. } => Some(projection.chart_source()),
        _ => None,
    }
}

struct Path {
    points: Vec<Point>,
    degree: usize,
    rising: bool,
}

impl Path {
    fn new(edge: &Use<'_>, cylinder: &Cylinder, gap: f64) -> Option<Self> {
        let (curve, range) = source(edge.curve)?;
        let count = bezier::pieces(curve, range)?;
        let degree = curve.order() as usize - 1;
        let frame = cylinder.frame();
        let radius = cylinder.radius();
        let scale = frame
            .rows
            .iter()
            .map(|r| r[3])
            .chain(curve.points().iter().flatten().copied())
            .map(f64::abs)
            .fold(1., f64::max);
        if 4096. * f64::EPSILON * scale > 0.25 * gap * radius.min(1.) {
            return None;
        }
        // A single pair of spans sharing both tips would require
        // contradictory slopes for the two opposite endpoint pairs.
        // Give each half its own separator, without sampling the path.
        let mut points = if count == 1 {
            let [a, b] = curve.domain();
            curve
                .insert_knot(a.midpoint(b), curve.order() - 1)?
                .points()
                .to_vec()
        } else {
            bezier::Spans::new(curve, count)?.points.into_owned()
        };
        for p in &mut points {
            *p = crate::body::coordinates(frame, *p);
            if !p.iter().all(|x| x.is_finite()) || libm::hypot(p[0], p[1]) >= 2. * radius {
                return None;
            }
        }
        if edge.co.reversed {
            points.reverse();
        }
        let rising = edge.a[1] < edge.b[1];
        let sign = if rising { 1. } else { -1. };
        if !points.windows(2).all(|w| sign * (w[1][2] - w[0][2]) > gap) {
            return None;
        }
        Some(Self {
            points,
            degree,
            rising,
        })
    }

    fn spans(&self) -> impl Iterator<Item = &[Point]> {
        self.points.windows(self.degree + 1).step_by(self.degree)
    }
}

struct Use<'a> {
    curve: &'a TrimCurve,
    co: Coedge,
    a: [f64; 2],
    b: [f64; 2],
    angles: [f64; 2],
}

impl Use<'_> {
    fn shift(&mut self) {
        self.a[0] += TAU;
        self.b[0] += TAU;
        self.angles = self.angles.map(|u| u + TAU);
    }
}

fn ring<'a>(curves: &'a [TrimCurve], uses: &[Coedge], reverse: bool) -> Option<Vec<Use<'a>>> {
    let mut edges = Vec::with_capacity(curves.len());
    for (curve, &co) in curves.iter().zip(uses) {
        let co = Coedge {
            reversed: co.reversed != reverse,
            ..co
        };
        let mut ends = [curve.evaluate(0.)?, curve.evaluate(1.)?];
        if co.reversed {
            ends.reverse();
        }
        edges.push(Use {
            curve,
            co,
            a: ends[0],
            b: ends[1],
            angles: curve.bounds()?[0],
        });
    }
    if reverse {
        edges.reverse();
    }
    for (i, e) in edges.iter().enumerate() {
        let next = &edges[(i + 1) % edges.len()];
        if !close(e.b[0], next.a[0]) || !close(e.b[1], next.a[1]) {
            return None;
        }
    }
    Some(edges)
}

// The upward path must lie to the left of the downward path for a
// clockwise hole. The single rise and fall also rule out nested lobes.
fn aperture<'a>(
    edges: impl Iterator<Item = &'a Use<'a>>,
    cylinder: &Cylinder,
    heights: [f64; 2],
    cuts: &[usize],
    gap: f64,
) -> Option<[f64; 2]> {
    let radius = cylinder.radius();
    let mut paths = Vec::with_capacity(edges.size_hint().0);
    let mut angles = [f64::INFINITY, f64::NEG_INFINITY];
    for e in edges {
        if !(heights[0] + gap < e.a[1] && e.a[1] < heights[1] - gap) {
            return None;
        }
        angles[0] = angles[0].min(e.angles[0]);
        angles[1] = angles[1].max(e.angles[1]);
        paths.push(Path::new(e, cylinder, gap)?);
    }
    if angles[1] - angles[0] >= PI - gap {
        return None;
    }
    let mut tips = paths
        .iter()
        .enumerate()
        .filter(|(i, p)| p.rising != paths[(i + 1) % paths.len()].rising)
        .map(|(_, p)| p.points[p.points.len() - 1]);
    let tips = match (tips.next(), tips.next(), tips.next()) {
        (Some(a), Some(b), None) => [a, b],
        _ => return None,
    };
    for a in paths.iter().filter(|p| p.rising) {
        for b in paths.iter().filter(|p| !p.rising) {
            if !a
                .spans()
                .all(|x| b.spans().all(|y| ordered(x, y, radius, gap, &tips)))
            {
                return None;
            }
        }
    }
    // A cut ending at an opening must clear both paths throughout
    // its length. Its ray is the shared endpoint of the two copies.
    for (&i, &z) in cuts.iter().zip(&heights) {
        let [x, y, v] = paths[i].points[0];
        let cut = [[x, y, v], [x, y, z]];
        let clear = |before: bool| {
            paths.iter().enumerate().all(|(j, p)| {
                // A path that leaves this joint away from the cut has
                // no other point at any height on the cut.
                if (i == j || i == (j + 1) % paths.len())
                    && p.points
                        .iter()
                        .all(|q| if z < v { q[2] >= v } else { q[2] <= v })
                {
                    return true;
                }
                p.spans().all(|s| {
                    let (a, b) = if before { (&cut[..], s) } else { (s, &cut[..]) };
                    ordered(a, b, radius, gap, &cut[..1])
                })
            })
        };
        if !clear(true) && !clear(false) {
            return None;
        }
    }
    Some(angles)
}

fn paired(left: &Use<'_>, right: &Use<'_>) -> bool {
    left.co.edge == right.co.edge
        && left.co.reversed != right.co.reversed
        && matches!(left.curve, TrimCurve::Line { .. })
        && matches!(right.curve, TrimCurve::Line { .. })
        && left.a[0] == left.b[0]
        && right.a[0] == right.b[0]
        && close(left.a[0] + TAU, right.a[0])
        && close(left.a[1], right.b[1])
        && close(left.b[1], right.a[1])
}

// Put the increasing bottom rim first. After identifying opposite
// copies of each vertical cut, a gap between cuts is one more hole.
fn band(mut edges: Vec<Use<'_>>, cylinder: &Cylinder, gap: f64) -> Option<[[f64; 2]; 2]> {
    let full = |e: &Use<'_>| {
        matches!(e.curve, TrimCurve::Line { .. })
            && e.a[1] == e.b[1]
            && close((e.b[0] - e.a[0]).abs(), TAU)
    };
    let bottom = edges.iter().position(|e| full(e) && e.b[0] > e.a[0])?;
    edges.rotate_left(bottom);
    let (bottom, rest) = edges.split_first_mut()?;
    let top = rest.iter().position(full)?;
    let (right, rest) = rest.split_at_mut(top);
    let (top, left) = rest.split_first_mut()?;
    let heights = [bottom.a[1], top.a[1]];
    if top.b[0] >= top.a[0]
        || heights[1] - heights[0] <= gap
        || !paired(left.last()?, right.first()?)
        || !paired(left.first()?, right.last()?)
    {
        return None;
    }
    let mut interior = [bottom.a[0], bottom.b[0]];
    if left.len() == 1 && right.len() == 1 {
        return Some([heights, interior]);
    }
    if left.len() < 3 || right.len() < 3 || right[0].b[1] + gap >= right.last()?.a[1] {
        return None;
    }
    // The top and bottom seam pairs have opposite orientation.
    // Lift the intervening pieces into a single sector, retaining
    // both cut endpoints for the clearance check.
    let right = &right[1..right.len() - 1];
    let n = left.len();
    let left = &mut left[1..n - 1];
    for e in left.iter_mut() {
        e.shift();
    }
    let [lo, hi] = aperture(
        right.iter().chain(left.iter()),
        cylinder,
        heights,
        &[0, right.len()],
        gap,
    )?;
    interior[0] = interior[0].max(hi - TAU);
    interior[1] = interior[1].min(lo);
    Some([heights, interior])
}

pub(super) fn check<F, E>(
    body: &super::Body<F, E>,
    face: super::FaceId,
    charts: &[Cow<'_, [TrimCurve]>],
    policy: &super::BoundaryValidationPolicy,
    pair_test_bound: &mut usize,
) -> Option<()> {
    let f = &body.faces()[face.index()];
    let super::Surface::Cylinder(cylinder) = &f.surface else {
        return None;
    };
    check_rings(
        cylinder,
        charts,
        |i| &body.loops()[f.loops[i].index()].coedges,
        f.sense.sign() < 0.,
        policy,
        pair_test_bound,
    )
}

fn check_rings<'a>(
    cylinder: &Cylinder,
    charts: &[Cow<'_, [TrimCurve]>],
    uses: impl Fn(usize) -> &'a [Coedge],
    reverse: bool,
    policy: &super::BoundaryValidationPolicy,
    pair_test_bound: &mut usize,
) -> Option<()> {
    let gap = policy.chart_separation;
    if !charts.first()?.iter().any(|c| {
        matches!(c,TrimCurve::Line{start,end}
        if start[1]==end[1] && close((start[0]-end[0]).abs(),TAU))
    }) {
        return None;
    }
    if !charts
        .iter()
        .flat_map(|cs| cs.iter())
        .any(|c| source(c).is_some())
    {
        return None;
    }
    // Charge every pair of span controls, including both ends of
    // each vertical cut, before preparing any spline or testing a pair.
    let n = charts
        .iter()
        .flat_map(|cs| cs.iter())
        .try_fold(0_usize, |n, c| {
            let cost = if let Some((curve, range)) = source(c) {
                bezier::pieces(curve, range)?
                    .max(2)
                    .checked_mul(curve.order() as usize)?
            } else if matches!(c, TrimCurve::Line { .. }) {
                2
            } else {
                return None;
            };
            n.checked_add(cost)
        })?;
    let cost = pair_test_bound.checked_add(n.checked_mul(n)?)?;
    if cost > policy.max_pair_tests {
        return None;
    }
    *pair_test_bound = cost;
    let boundary = |i: usize| ring(&charts[i], uses(i), reverse);
    let [heights, [lo, hi]] = band(boundary(0)?, cylinder, gap)?;
    let mut sectors: Vec<[f64; 2]> = Vec::new();
    for i in 1..charts.len() {
        let [a, b] = aperture(boundary(i)?.iter(), cylinder, heights, &[], gap)?;
        if a <= lo + gap
            || b >= hi - gap
            || sectors.iter().any(|&[x, y]| a <= y + gap && b >= x - gap)
        {
            return None;
        }
        sectors.push([a, b]);
    }
    Some(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        body::EdgeId,
        geometry::{Curve, Surface},
    };
    use alloc::vec;
    use core::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2};
    use exedra_math::Placement3;

    const GAP: f64 = 1e-8;

    // Both curves project to the same quadrant. Their middle heights
    // determine their angular order on each horizontal section.
    fn side(height: f64) -> TrimCurve {
        let surface = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap();
        let curve = Curve::nurbs(
            NurbsCurve::new(
                3,
                vec![0., 0., 0., 1., 1., 1.],
                vec![[1., 0., 0.], [1., 1., height], [0., 1., 1.]],
                Some(vec![1., FRAC_1_SQRT_2, 1.]),
            )
            .unwrap(),
        )
        .unwrap();
        TrimCurve::from_revolved_nurbs(&surface, &curve, ParameterRange::UNIT, GAP).unwrap()
    }

    fn co(id: u32, reversed: bool) -> Coedge {
        Coedge {
            edge: EdgeId(id),
            reversed,
        }
    }

    #[test]
    fn coincident_reversed_or_folded_paths_are_not_holes() {
        let Surface::Cylinder(c) = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap() else {
            unreachable!()
        };
        let check = |a, b| {
            let curves = [side(a), side(b)];
            let edges = ring(&curves, &[co(0, false), co(1, true)], false).unwrap();
            aperture(edges.iter(), &c, [-1., 2.], &[], GAP).is_some()
        };
        assert!(check(0.8, 0.2));
        assert!(!check(0.2, 0.8));
        assert!(!check(0.8, 0.8));
        assert!(!check(1.5, 0.2));
    }

    #[test]
    fn a_shared_tip_does_not_excuse_a_second_contact() {
        let p = [1., 0., 0.];
        let q = [1., 0., 1.];
        let a = [p, [1., -0.1, 0.25], [1., 0.6, 0.75], q];
        let b = [p, [1., 0.1, 0.25], [1., -0.6, 0.75], q];
        assert!(!ordered(&a, &b, 1., GAP, &[p, q]));
        assert!(!ordered(&b, &a, 1., GAP, &[p, q]));
        assert!(!ordered(&[p, q], &[p, q], 1., GAP, &[p, q]));
    }

    #[test]
    fn the_other_openings_need_disjoint_sectors_between_the_rims() {
        let Surface::Cylinder(c) = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap() else {
            unreachable!()
        };
        let check = |seam: f64, ceiling: f64, copies: usize, reverse: bool| {
            let line = |start, end| TrimCurve::Line { start, end };
            let mut wall = [
                line([seam, -1.], [seam + TAU, -1.]),
                line([seam + TAU, -1.], [seam + TAU, ceiling]),
                line([seam + TAU, ceiling], [seam, ceiling]),
                line([seam, -1.], [seam, ceiling]),
            ];
            let mut uses = [co(0, false), co(1, false), co(2, false), co(1, true)];
            let mut hole = [side(0.8), side(0.2)];
            let mut inner = [co(3, false), co(4, true)];
            if reverse {
                wall.reverse();
                hole.reverse();
                uses.reverse();
                inner.reverse();
                for u in uses.iter_mut().chain(&mut inner) {
                    u.reversed = !u.reversed;
                }
            }
            let mut charts = vec![Cow::Borrowed(wall.as_slice())];
            charts.extend(core::iter::repeat_n(Cow::Borrowed(hole.as_slice()), copies));
            check_rings(
                &c,
                &charts,
                |i| if i == 0 { &uses } else { &inner },
                reverse,
                &super::super::BoundaryValidationPolicy::default(),
                &mut 0,
            )
            .is_some()
        };
        for rev in [false, true] {
            assert!(check(-1., 2., 1, rev));
            assert!(!check(-1., 2., 2, rev));
            assert!(!check(-1., 1., 1, rev));
            assert!(!check(0., 2., 1, rev));
        }
    }

    // A single open wall suffices to exercise chart admission for
    // realization. Its upper and lower cuts differ by a quarter turn.
    fn wall(curves: &[TrimCurve], uses: &[Coedge]) -> crate::body::Body {
        use crate::body::{
            Body, BodyParts, BoundaryLoop, Edge, Face, LoopId, LoopTrims, Sense, ValidationPolicy,
            VertexId,
        };
        use crate::geometry::ParameterDomain;
        let rim = |angle, z, id| {
            let mut frame = Placement3::IDENTITY;
            frame.rows[2][3] = z;
            Edge::new(
                Curve::circle(frame, 1.).unwrap(),
                ParameterRange::new(angle - TAU, angle).unwrap(),
                VertexId(id),
                VertexId(id),
                (),
            )
        };
        let cut = |p, id| {
            Edge::new(
                Curve::line(p, [0., 0., 1.]).unwrap(),
                ParameterRange::UNIT,
                VertexId(id),
                VertexId(id + 1),
                (),
            )
        };
        let side = |i: usize| {
            Edge::new(
                Curve::nurbs(source(&curves[i]).unwrap().0.clone()).unwrap(),
                ParameterRange::UNIT,
                VertexId(1),
                VertexId(2),
                (),
            )
        };
        let bottom = [1., 0., -1.];
        let top = [0., 1., 1.];
        let parts = BodyParts {
            vertices: vec![bottom, [1., 0., 0.], top, [0., 1., 2.]],
            edges: vec![
                rim(0., -1., 0),
                cut(bottom, 0),
                side(2),
                cut(top, 2),
                rim(FRAC_PI_2, 2., 3),
                side(6),
            ],
            loops: vec![BoundaryLoop {
                coedges: uses.to_vec(),
            }],
            trims: vec![LoopTrims {
                loop_id: LoopId(0),
                curves: curves.to_vec(),
            }],
            faces: vec![Face {
                surface: Surface::cylinder(Placement3::IDENTITY, 1.).unwrap(),
                sense: Sense::Forward,
                loops: vec![LoopId(0)],
                role: (),
                domain: ParameterDomain {
                    u: ParameterRange::new(-TAU, FRAC_PI_2).unwrap(),
                    v: ParameterRange::new(-1., 2.).unwrap(),
                },
            }],
        };
        Body::try_from_parts(parts, &ValidationPolicy { max_gap: GAP }).unwrap()
    }

    #[test]
    fn a_split_cut_needs_both_pairs_of_opposite_uses() {
        let Surface::Cylinder(c) = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap() else {
            unreachable!()
        };
        let line = |start, end| TrimCurve::Line { start, end };
        let u = FRAC_PI_2;
        let mut back = side(0.2);
        let TrimCurve::ProjectedRim { turns, .. } = &mut back else {
            unreachable!()
        };
        *turns = -1;
        let mut curves = [
            line([-TAU, -1.], [0., -1.]),
            line([0., -1.], [0., 0.]),
            side(0.8),
            line([u, 1.], [u, 2.]),
            line([u - TAU, 2.], [u, 2.]),
            line([u - TAU, 1.], [u - TAU, 2.]),
            back,
            line([-TAU, -1.], [-TAU, 0.]),
        ];
        let mut uses = [
            co(0, false),
            co(1, false),
            co(2, false),
            co(3, false),
            co(4, true),
            co(3, true),
            co(5, true),
            co(1, true),
        ];
        let body = wall(&curves, &uses);
        let mut work = 0;
        assert!(crate::validation::separate_turns(
            &body,
            crate::body::FaceId(0),
            &mut work
        ));
        assert_eq!(work, 24 * 24);
        let realized = body
            .realize(
                Placement3::IDENTITY,
                &crate::realize::RealizationPolicy {
                    geometry_gap: GAP,
                    tolerance: 0.02,
                    ..Default::default()
                },
            )
            .unwrap();
        assert!(realized.report.within_tolerance());
        assert!(realized.mesh.validate_deep().is_empty());
        // Two rims and one opening. Neither paired cut is a free edge.
        assert_eq!(realized.mesh.boundary_loops().unwrap().len(), 3);
        let check = |curves: &[TrimCurve], uses: &[Coedge], max_pair_tests| {
            let policy = super::super::BoundaryValidationPolicy {
                max_pair_tests,
                ..Default::default()
            };
            let mut used = 10;
            let proof = check_rings(
                &c,
                &[Cow::Borrowed(curves)],
                |_| uses,
                false,
                &policy,
                &mut used,
            );
            (proof, used)
        };
        // Six lines and two pairs of quadratic pieces. Never spend
        // work reserved for the other faces on this optional proof.
        let budget = 10 + 24 * 24;
        assert_eq!(check(&curves, &uses, budget - 1), (None, 10));
        assert_eq!(check(&curves, &uses, budget), (Some(()), budget));
        curves.rotate_left(3);
        uses.rotate_left(3);
        assert!(check(&curves, &uses, budget).0.is_some());
        uses[0].edge = EdgeId(6);
        assert!(check(&curves, &uses, budget).0.is_none());
    }
}
