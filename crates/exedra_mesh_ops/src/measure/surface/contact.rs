// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Contact topology uses only signs on input points. Rounded witness points
//! never decide whether a triangle touches, crosses or overlaps another.

use exedra_math::predicates::{Orientation, Orientation3d, orient2d, orient3d};

use super::{Point, Triangle, TriangleRelation, TriangleSupport as Support, normal};

fn sign2(axis: usize, a: Point, b: Point, c: Point) -> i8 {
    let project = |p: Point| [p[(axis + 1) % 3], p[(axis + 2) % 3]];
    let (a, b, c) = (project(a), project(b), project(c));
    if a == c || b == c {
        return 0;
    }
    match orient2d(a, b, c) {
        Orientation::Ccw => 1,
        Orientation::Collinear => 0,
        Orientation::Cw => -1,
    }
}

fn sign3(a: Point, b: Point, c: Point, d: Point) -> i8 {
    if d == a || d == b || d == c {
        return 0;
    }
    match orient3d(a, b, c, d) {
        Orientation3d::Above => 1,
        Orientation3d::Coplanar => 0,
        Orientation3d::Below => -1,
    }
}

fn projection(t: &Triangle) -> usize {
    let [x, y, z] = normal(t).map(f64::abs);
    if x >= y && x >= z {
        0
    } else if y >= z {
        1
    } else {
        2
    }
}

fn straddles(signs: [i8; 3]) -> bool {
    signs.contains(&1) && signs.contains(&-1)
}

// Signs against the three directed edges, evaluated either in the
// supporting plane or with the piercing line as the viewing direction.
fn inside(signs: [i8; 3]) -> Option<Support> {
    if straddles(signs) {
        return None;
    }
    for i in 0..3 {
        if signs[i] == 0 && signs[(i + 2) % 3] == 0 {
            return Some(Support::Vertex(i));
        }
    }
    Some(
        signs
            .iter()
            .position(|s| *s == 0)
            .map_or(Support::Face, Support::Edge),
    )
}

#[derive(Default)]
struct Hits {
    first: Option<(Support, Support)>,
    distinct: bool,
}

impl Hits {
    fn record(&mut self, a: Support, b: Support, swapped: bool) {
        let pair = if swapped { (b, a) } else { (a, b) };
        // A straddling edge meets the other plane at most once, so a
        // support pair identifies one endpoint, even for coincident cuts.
        self.distinct |= *self.first.get_or_insert(pair) != pair;
    }
}

// The index already checked closed boxes. Interior tests need no
// endpoint construction. One constant coordinate shared by all six
// vertices proves coplanarity and identifies a valid projection.
pub(super) fn interior_relation(
    a: &Triangle,
    b: &Triangle,
    diagonals: [u8; 2],
) -> Option<TriangleRelation> {
    for axis in 0..3 {
        if a.iter().chain(b).all(|p| p[axis] == a[0][axis]) {
            return (interior_overlap(a, b, axis) && interior_overlap(b, a, axis))
                .then_some(TriangleRelation::CoplanarOverlap);
        }
    }
    let (_, _, relation, _) = classify_with_diagonals(a, b, diagonals)?;
    (relation != TriangleRelation::Touching).then_some(relation)
}

pub(super) fn classify(a: &Triangle, b: &Triangle) -> Option<(Support, Support, TriangleRelation)> {
    classify_with_diagonals(a, b, [0; 2]).map(|(x, y, r, _)| (x, y, r))
}

// For convex triangles a shared vertex already accounts for one hit.
// A second point implies a shared segment, even for tangential contacts.
pub(super) fn extent(a: &Triangle, b: &Triangle) -> Option<(TriangleRelation, bool)> {
    // Long, thin triangles on caps often have overlapping boxes. A separating
    // edge in projection also proves separation in 3D, even off the cap.
    // Allow one exact 3D endpoint in common. With both remaining vertices
    // strictly outside, the endpoint is the entire intersection. Equality
    // of projections alone is insufficient for this exception.
    for (t, other) in [(a, b), (b, a)] {
        let axis = projection(t);
        let winding = sign2(axis, t[0], t[1], t[2]);
        for i in 0..3 {
            let (p, q) = (t[i], t[(i + 1) % 3]);
            let mut common = false;
            if other.iter().all(|&v| {
                if !common && (v == p || v == q) {
                    common = true;
                    true
                } else {
                    sign2(axis, p, q, v) * winding < 0
                }
            }) {
                return common.then_some((TriangleRelation::Touching, false));
            }
        }
    }
    classify_with_diagonals(a, b, [0; 2]).map(|(_, _, r, segment)| (r, segment))
}

// A noncoplanar segment may lie along a triangulation diagonal. Only
// the designated owner of that internal edge counts it as interior.
fn cuts_interior(sides: [i8; 3], diagonals: u8) -> bool {
    straddles(sides)
        || (diagonals != 0
            && (0..3)
                .any(|i| diagonals & (1 << i) != 0 && sides[i] == 0 && sides[(i + 1) % 3] == 0))
}

fn classify_with_diagonals(
    a: &Triangle,
    b: &Triangle,
    diagonals: [u8; 2],
) -> Option<(Support, Support, TriangleRelation, bool)> {
    if !crate::triangle::bounds_overlap(a, b) {
        return None;
    }
    let sides = |t: &Triangle, p: &Triangle| t.map(|v| sign3(p[0], p[1], p[2], v));
    let sa = sides(a, b);
    if !sa.contains(&0) && !straddles(sa) {
        return None;
    }
    let sb = sides(b, a);
    if !sb.contains(&0) && !straddles(sb) {
        return None;
    }
    let mut hits = Hits::default();
    for (t, other, signs, swapped) in [(a, b, sa, false), (b, a, sb, true)] {
        let axis = projection(other);
        for i in 0..3 {
            let p = t[i];
            if signs[i] == 0 {
                let edges = core::array::from_fn(|k| sign2(axis, other[k], other[(k + 1) % 3], p));
                if let Some(s) = inside(edges) {
                    hits.record(Support::Vertex(i), s, swapped);
                }
            }
            let j = (i + 1) % 3;
            if signs[i] * signs[j] < 0 {
                let edges = core::array::from_fn(|k| sign3(p, t[j], other[k], other[(k + 1) % 3]));
                if let Some(s) = inside(edges) {
                    hits.record(Support::Edge(i), s, swapped);
                }
            }
        }
    }

    let relation = if sa == [0; 3] {
        let axis = projection(a);
        if hits.first.is_none() {
            // No contained vertex. Only proper edge crossings remain.
            let (i, j) = coplanar_crossing(a, b, axis)?;
            hits.record(Support::Edge(i), Support::Edge(j), false);
        }
        if interior_overlap(a, b, axis) && interior_overlap(b, a, axis) {
            TriangleRelation::CoplanarOverlap
        } else {
            TriangleRelation::Touching
        }
    } else if hits.distinct && cuts_interior(sa, diagonals[0]) && cuts_interior(sb, diagonals[1]) {
        TriangleRelation::Crossing
    } else {
        TriangleRelation::Touching
    };
    let (x, y) = hits.first?;
    Some((x, y, relation, hits.distinct))
}

// Coplanar convex polygons have positive overlap iff no supporting edge
// separates their open interiors. Check the edges of both operands.
fn interior_overlap(a: &Triangle, b: &Triangle, axis: usize) -> bool {
    let winding = sign2(axis, a[0], a[1], a[2]);
    (0..3).all(|i| {
        b.iter()
            .any(|&p| sign2(axis, a[i], a[(i + 1) % 3], p) == winding)
    })
}

fn coplanar_crossing(a: &Triangle, b: &Triangle, axis: usize) -> Option<(usize, usize)> {
    let opposite = |x, y, p, q| sign2(axis, x, y, p) * sign2(axis, x, y, q) < 0;
    for i in 0..3 {
        for j in 0..3 {
            let (p, q) = (a[i], a[(i + 1) % 3]);
            let (r, s) = (b[j], b[(j + 1) % 3]);
            if opposite(p, q, r, s) && opposite(r, s, p, q) {
                return Some((i, j));
            }
        }
    }
    None
}

#[test]
fn projected_separation_preserves_contact_extent() {
    let a = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]];
    let step = f64::from(f32::EPSILON);
    for b in [
        // The two boxes overlap, with a gap or a sliver of overlap.
        [[1., step, 0.], [step, 1., 0.], [1., 1., 0.]],
        [[1., -step, 0.], [-step, 1., 0.], [1., 1., 0.]],
        // Identical projected endpoints, only one of them a 3D contact.
        [a[0], [-1., 1., 0.], [-1., 0., 1.]],
        [[0., 0., step], [-1., 1., 0.], [-1., 0., -1.]],
        // A second collinear point requires full segment classification.
        [a[0], [0., 0.5, 0.], [-1., 1., 0.]],
        // An edge-on projection through the interior.
        [[0.5, 0., -1.], [0.5, 0., 1.], [0.5, 1., 0.]],
    ] {
        for axis in 0..3 {
            let rotate = |mut p: Point| {
                p.rotate_left(axis);
                p
            };
            let (x, y) = (a.map(rotate), b.map(rotate));
            for (u, v) in [(&x, &y), (&y, &x)] {
                let full = classify_with_diagonals(u, v, [0; 2]);
                assert_eq!(extent(u, v), full.map(|(_, _, r, segment)| (r, segment)));
            }
        }
    }
}
