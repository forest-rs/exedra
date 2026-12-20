// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Floating-point construction of closest features, after contact classification.

use exedra_math::{add, distance_squared, lerp};

use super::{
    Point, SurfaceWitness as Witness, Triangle, TriangleRelation, TriangleSupport as Support,
    contact, cross, dot, normal, scale, sub,
};

fn vertex(t: &Triangle, i: usize) -> Witness {
    let mut barycentric = [0.0; 3];
    barycentric[i] = 1.0;
    Witness {
        triangle: 0,
        support: Support::Vertex(i),
        point: t[i],
        barycentric,
    }
}

fn edge(t: &Triangle, i: usize, u: f64) -> Option<Witness> {
    if !(0.0 < u && u < 1.0) {
        return None;
    }
    let j = (i + 1) % 3;
    let mut barycentric = [0.0; 3];
    barycentric[i] = 1.0 - u;
    barycentric[j] = u;
    Some(Witness {
        triangle: 0,
        support: Support::Edge(i),
        point: lerp(t[i], t[j], u),
        barycentric,
    })
}

fn parameter(t: &Triangle, i: usize, p: Point) -> f64 {
    let d = sub(t[(i + 1) % 3], t[i]);
    dot(sub(p, t[i]), d) / dot(d, d)
}

// Signed subareas of the orthogonal projection. Boundary candidates are
// handled explicitly by vertex/edge tests.
fn face(t: &Triangle, p: Point) -> Option<Witness> {
    let n = normal(t);
    let areas = [1, 2, 0].map(|i| dot(n, cross(sub(t[(i + 1) % 3], t[i]), sub(p, t[i]))));
    if areas.iter().any(|&x| x <= 0.0) {
        return None;
    }
    let sum = areas.iter().sum::<f64>();
    let barycentric = areas.map(|x| x / sum);
    let point = add(
        t[0],
        add(
            scale(sub(t[1], t[0]), barycentric[1]),
            scale(sub(t[2], t[0]), barycentric[2]),
        ),
    );
    Some(Witness {
        triangle: 0,
        point,
        barycentric,
        support: Support::Face,
    })
}

// Minimize between supporting lines and keep only open-edge minima.
// Parallel segments always have an endpoint attaining their minimum.
fn edge_pair(a: &Triangle, i: usize, b: &Triangle, j: usize) -> Option<(Witness, Witness)> {
    let u = sub(a[(i + 1) % 3], a[i]);
    let v = sub(b[(j + 1) % 3], b[j]);
    let n = cross(u, v);
    let denom = dot(n, n);
    if denom == 0.0 {
        return None;
    }
    let w = sub(b[j], a[i]);
    let s = dot(cross(w, v), n) / denom;
    let t = dot(cross(w, u), n) / denom;
    Some((edge(a, i, s)?, edge(b, j, t)?))
}

fn at(t: &Triangle, support: Support, p: Point) -> Option<Witness> {
    match support {
        Support::Vertex(i) => Some(vertex(t, i)),
        Support::Edge(i) => edge(t, i, parameter(t, i, p)),
        Support::Face => face(t, p),
    }
}

fn piercing(a: &Triangle, i: usize, b: &Triangle) -> Option<(Witness, Witness)> {
    let n = normal(b);
    let height = |p| dot(n, sub(p, b[0]));
    let h = height(a[i]);
    let k = height(a[(i + 1) % 3]);
    if !(h.min(k) < 0.0 && h.max(k) > 0.0) {
        return None;
    }
    let x = edge(a, i, h / (h - k))?;
    Some((x, face(b, x.point)?))
}

fn meeting(a: &Triangle, x: Support, b: &Triangle, y: Support) -> Option<(Witness, Witness)> {
    match (x, y) {
        (Support::Vertex(i), _) => Some((vertex(a, i), at(b, y, a[i])?)),
        (_, Support::Vertex(j)) => Some((at(a, x, b[j])?, vertex(b, j))),
        (Support::Edge(i), Support::Edge(j)) => edge_pair(a, i, b, j),
        (Support::Edge(i), Support::Face) => piercing(a, i, b),
        (Support::Face, Support::Edge(j)) => piercing(b, j, a).map(|(y, x)| (x, y)),
        (Support::Face, Support::Face) => None, // endpoints are on a boundary
    }
}

// Only a projection onto the face interior or a closed edge can
// minimize distance to a point. Keep feature order identical between
// triangle-pair and sampled measurements.
pub(super) fn projections(t: &Triangle, point: Point, mut visit: impl FnMut(Witness)) {
    for j in 0..3 {
        let u = parameter(t, j, point);
        if u <= 0.0 {
            visit(vertex(t, j));
        } else if u >= 1.0 {
            visit(vertex(t, (j + 1) % 3));
        } else if let Some(q) = edge(t, j, u) {
            visit(q);
        }
    }
    if let Some(q) = face(t, point) {
        visit(q);
    }
}

fn closest(
    a: &Triangle,
    b: &Triangle,
    accept: impl Fn(Point, Point) -> bool,
) -> Option<(Witness, Witness)> {
    let mut best = None;
    let mut minimum = f64::INFINITY;
    let mut consider = |x: Witness, y: Witness| {
        let d = distance_squared(x.point, y.point);
        if d < minimum && accept(x.point, y.point) {
            best = Some((x, y));
            minimum = d;
        }
    };
    // On disjoint convex triangles a minimum is attained either by a
    // vertex against the other triangle, or by two edge interiors.
    for (t, other, swapped) in [(a, b, false), (b, a, true)] {
        for i in 0..3 {
            let p = vertex(t, i);
            let mut visit = |q| {
                if swapped {
                    consider(q, p);
                } else {
                    consider(p, q);
                }
            };
            projections(other, p.point, &mut visit);
        }
    }
    for i in 0..3 {
        for j in 0..3 {
            if let Some((x, y)) = edge_pair(a, i, b, j) {
                consider(x, y);
            }
        }
    }
    best
}

pub(super) fn pair(
    a: &Triangle,
    b: &Triangle,
) -> Option<(Witness, Witness, TriangleRelation, f64)> {
    let magnitude = a
        .iter()
        .chain(b)
        .flatten()
        .fold(0.0_f64, |max, &v| max.max(v.abs()));
    let slack = 1024.0 * f64::EPSILON * magnitude;
    if let Some((s, t, relation)) = contact::classify(a, b) {
        let (mut x, mut y) = meeting(a, s, b, t)?;
        if distance_squared(x.point, y.point) > slack * slack {
            return None;
        }
        // Prefer an input vertex. Both constructions approximate this one
        // common point, and their weights reconstruct it up to rounding.
        if matches!(t, Support::Vertex(_)) {
            x.point = y.point;
        } else {
            y.point = x.point;
        }
        return Some((x, y, relation, 0.0));
    }
    let (x, y) = closest(a, b, |_, _| true)?;
    let squared = distance_squared(x.point, y.point);
    let resolution = 8.0 * f64::EPSILON * magnitude;
    if !squared.is_normal() || squared <= resolution * resolution {
        return None;
    }
    // A closest pair defines parallel supporting planes. Near a vertex
    // the improvement from projecting onto an incident edge is quadratic
    // in the displacement. It can vanish when squared distances round,
    // even though the endpoint fails the first-order plane check.
    let supports = |p, q| {
        let d = sub(q, p);
        a.iter().all(|&v| dot(sub(v, p), d) <= slack * magnitude)
            && b.iter().all(|&v| dot(sub(q, v), d) <= slack * magnitude)
    };
    let mut distance = libm::sqrt(squared);
    let (x, y) = if supports(x.point, y.point) {
        (x, y)
    } else {
        // Retry only inconsistent minima. Never accept a materially larger
        // gap or relax either the resolution or supporting-plane checks.
        let (x, y) = closest(a, b, supports)?;
        let retry = libm::sqrt(distance_squared(x.point, y.point));
        if retry > distance + slack {
            return None;
        }
        distance = retry;
        (x, y)
    };
    Some((x, y, TriangleRelation::Separated, distance))
}
