// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Recover a candidate parameter rectangle. The ordinary boundary proof
//! still has to accept every whole side against the original 3D edges.

use super::*;
use exedra_math::distance_squared;

type Point = [f64; 3];
const STEPS: usize = 12;

pub(super) fn propose(
    reader: &mut Reader,
    support: Entity<'_>,
    chain: Entity<'_>,
    list: crate::Value<'_>,
) -> core::result::Result<NurbsSurface, SplineFaceError> {
    let net = support.read_spline_surface(reader.unit, Some(&mut reader.spline_work))?;
    // An extreme control gives a corner only on a clamped support.
    if net
        .knots()
        .into_iter()
        .zip(net.domain())
        .any(|(k, [lo, hi])| k[0] != lo || k[k.len() - 1] != hi)
    {
        return Ok(net);
    }
    // Rotation, winding and the number of splits vary independently.
    // Choose a seed per corner without allocating a second loop.
    let corners = corners_of(&net);
    let mut seen = [false; 4];
    let mut closest = corners;
    let mut best = [f64::INFINITY; 4];
    for v in list.children() {
        let item = chain.resolve(v)?;
        let edge = item.follow("ORIENTED_EDGE", 3)?;
        let start = if item.flag("ORIENTED_EDGE", 4)? { 1 } else { 2 };
        let p = scale(
            edge.follow("EDGE_CURVE", start)?
                .follow("VERTEX_POINT", 1)?
                .coordinates("CARTESIAN_POINT")?,
            reader.unit,
        );
        for i in 0..4 {
            seen[i] |= (0..3).all(|k| (p[k] - corners[i][k]).abs() <= reader.max_gap);
            let d = distance_squared(p, corners[i]);
            if d < best[i] {
                best[i] = d;
                closest[i] = p;
            }
        }
        if best == [0.; 4] && closest == corners {
            return Ok(net);
        }
    }
    // Do not choose the full domain merely because all four endpoints
    // fit the supplied tolerance. The interior of a side may still fail.
    let original_gap = best.into_iter().fold(0., f64::max);
    if original_gap.is_finite()
        && let Some(cut) = candidate(&net, closest, support, &mut reader.spline_work)?
    {
        let gap = corners_of(&cut)
            .into_iter()
            .zip(closest)
            .map(|(a, b)| distance_squared(a, b))
            .fold(0., f64::max);
        if gap <= reader.max_gap * reader.max_gap && gap < original_gap {
            return Ok(cut);
        }
    }
    // Retain the original box screen on split loops. A box hit still
    // has to pass the Euclidean corner and whole-edge checks.
    if seen != [true; 4] && list.children().len() > 4 {
        return Err(SplineFaceError::Boundary {
            source: chain.number(),
            error: SplineBoundaryError::Layout,
        });
    }
    Ok(net)
}

fn corners_of(net: &NurbsSurface) -> [Point; 4] {
    let p = net.points();
    let m = net.dimensions()[1];
    [p[0], p[m - 1], p[p.len() - m], p[p.len() - 1]]
}

fn candidate(
    net: &NurbsSurface,
    points: [Point; 4],
    support: Entity<'_>,
    work: &mut usize,
) -> Result<Option<NurbsSurface>> {
    if points
        .iter()
        .enumerate()
        .any(|(i, p)| points[..i].contains(p))
    {
        return Ok(None);
    }
    let [u, v] = net.orders();
    // Each evaluation reduces u rows in v, then three columns in u.
    spline::charge(support, work, 4 * STEPS * 3, u)?;
    spline::charge(support, work, (4 * STEPS).saturating_mul(u as usize), v)?;
    let Some(domain) = fit(net, points) else {
        return Ok(None);
    };
    for order in [u, v] {
        spline::charge(support, work, net.points().len(), order)?;
    }
    Ok(net.restrict(domain))
}

fn fit(net: &NurbsSurface, points: [Point; 4]) -> Option<[[f64; 2]; 2]> {
    let [u, v] = net.domain();
    let mut uv = [[0.; 2]; 4];
    for i in 0..4 {
        uv[i] = project(net, [u[i / 2], v[i % 2]], points[i])?;
    }
    let a = uv.map(|p| p[0]);
    let b = uv.map(|p| p[1]);
    // Both ends must support moving a side. A lone displaced vertex
    // should not shorten two otherwise unchanged sides.
    let side = |end, x: f64, y: f64| {
        if x == end || y == end {
            end
        } else {
            x.midpoint(y)
        }
    };
    let mut domain = [
        [side(u[0], a[0], a[1]), side(u[1], a[2], a[3])],
        [side(v[0], b[0], b[2]), side(v[1], b[1], b[3])],
    ];
    for (range, knots) in domain.iter_mut().zip(net.knots()) {
        avoid_slivers(range, knots);
    }
    (domain != net.domain()).then_some(domain)
}

// A cut just outside a knot can leave coincident rounded controls
// and a zero tangent. If the retained fragment has no interior f64
// or is below the resolution of its parent span, propose the knot
// itself. Never remove the only span or change an explicit cut.
fn avoid_slivers([lo, hi]: &mut [f64; 2], knots: &[f64]) {
    for span in knots.windows(2) {
        let (a, b) = (span[0], span[1]);
        let resolution = (b - a) * f64::EPSILON;
        if a < *lo && *lo < b && b < *hi && (lo.next_up() == b || b - *lo <= resolution) {
            *lo = b;
        }
        if *lo < a && a < *hi && *hi < b && (hi.next_down() == a || *hi - a <= resolution) {
            *hi = a;
        }
    }
}

// Bounded Gauss-Newton steps from the corresponding support corner.
// Stay inside the knot domain and retain only improving iterates.
fn project(net: &NurbsSurface, mut uv: [f64; 2], p: Point) -> Option<[f64; 2]> {
    let domain = net.domain();
    let mut best = uv;
    let mut error = f64::INFINITY;
    for _ in 0..STEPS {
        let q = net.evaluation(uv)?;
        let r = sub(p, q.point);
        let d = dot(r, r);
        if d >= error {
            break;
        }
        best = uv;
        error = d;
        if d == 0. {
            break;
        }
        let a = dot(q.du, q.du);
        let b = dot(q.du, q.dv);
        let c = dot(q.dv, q.dv);
        let det = a * c - b * b;
        if det <= 0. || !det.is_finite() {
            return None;
        }
        let x = dot(r, q.du);
        let y = dot(r, q.dv);
        let delta = [(x * c - y * b) / det, (a * y - b * x) / det];
        for i in 0..2 {
            uv[i] = (uv[i] + delta[i]).clamp(domain[i][0], domain[i][1]);
        }
        if uv == best {
            break;
        }
    }
    Some(best)
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec;

    #[test]
    fn inferred_cuts_avoid_unresolvable_spans_in_both_directions() {
        let net = NurbsSurface::new(
            [2, 2],
            core::array::from_fn(|_| vec![0., 0., 1., 2., 2.]),
            (0..9)
                .map(|i| [f64::from(i / 3), f64::from(i % 3), 0.])
                .collect(),
            None,
        )
        .unwrap();
        let x = 1_f64.next_down();
        let y = 1_f64.next_up();
        let uv = fit(&net, [[x, 0., 0.], [x, y, 0.], [2., 0., 0.], [2., y, 0.]]).unwrap();
        assert_eq!(uv, [[1., 2.], [0., 1.]]);
        let cut = net.restrict(uv).unwrap();
        assert_eq!(cut.dimensions(), [2, 2]);
        let q = cut.evaluation([1., 1.]).unwrap();
        assert_eq!(q.du, [1., 0., 0.]);
        assert_eq!(q.dv, [0., 1., 0.]);
        let mut range = [1. - 1e-12, 1.5];
        avoid_slivers(&mut range, net.knots()[0]);
        assert_eq!(range, [1. - 1e-12, 1.5]);
    }
}
