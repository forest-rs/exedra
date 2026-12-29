// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Four-sided chart interiors with independently sampled boundary chains.

use super::{RealizationError, RealizationPolicy};
use crate::usize_to_u32;
use alloc::vec::Vec;

#[derive(Clone, Copy)]
pub(super) struct Layout {
    pub corners: [usize; 4],
    /// Axis on which opposite sides are graphs. None for a rectangle.
    pub across: Option<usize>,
}

/// Find the four corners in counterclockwise order, starting at the minimum.
/// Require four strictly monotone runs. Split edges and repeated seam vertices
/// are ordinary boundary samples in the unwrapped chart.
pub(super) fn corners(points: &[[f64; 2]]) -> Option<Layout> {
    let n = points.len();
    let mut at = (0..n).min_by(|&a, &b| points[a].partial_cmp(&points[b]).unwrap())?;
    let mut corners = [0; 4];
    let mut remaining = n;
    for (side, corner) in corners.iter_mut().enumerate() {
        *corner = at;
        let axis = side % 2;
        while remaining > 0 {
            let next = (at + 1) % n;
            let (a, b) = (points[at], points[next]);
            if a[1 - axis] != b[1 - axis] {
                break;
            }
            if a[axis] == b[axis] || (a[axis] < b[axis]) != (side < 2) {
                return None;
            }
            at = next;
            remaining -= 1;
        }
        if at == *corner {
            return None;
        }
    }
    (remaining == 0).then_some(Layout {
        corners,
        across: None,
    })
}

// Spline charts start at corner zero. Walk the sampled polyline, so
// the grid meets exactly the boundary used by the adjacent face. The
// last side wraps back to the first point.
fn graph(points: &[[f64; 2]], corners: [usize; 4], side: usize, k: usize, u: f64) -> f64 {
    let start = corners[side];
    let end = corners.get(side + 1).copied().unwrap_or(points.len());
    let i =
        start + points[start..end].partition_point(|p| if side < 2 { p[k] < u } else { p[k] > u });
    let b = points[i % points.len()];
    if i == start || b[k] == u {
        return b[1 - k];
    }
    let a = points[i - 1];
    let t = (u - a[k]) / (b[k] - a[k]);
    a[1 - k] + t * (b[1 - k] - a[1 - k])
}

#[expect(
    clippy::cast_possible_truncation,
    reason = "counts bounded by u32 policy before conversion"
)]
pub(super) fn fill(
    points: &mut Vec<[f64; 2]>,
    Layout { corners, across }: Layout,
    h: [f64; 3],
    policy: &RealizationPolicy,
    face: super::FaceId,
    existing: usize,
    mut insert: impl FnMut([f64; 2], &mut Vec<[f64; 2]>) -> Result<u32, RealizationError>,
) -> Result<Vec<[u32; 3]>, RealizationError> {
    let n = points.len();
    let [mut lo, mut hi] = [points[corners[0]], points[corners[2]]];
    if let Some(k) = across {
        for q in points.iter() {
            lo[1 - k] = lo[1 - k].min(q[1 - k]);
            hi[1 - k] = hi[1 - k].max(q[1 - k]);
        }
    }
    // Split the tolerance/4 target equally between the two profile
    // directions. With a mixed term, h_uv <= sqrt(h_uu h_vv) on a ring
    // torus, so halve both allowances again. The caller checks every
    // triangle, including the four transition strips.
    let factor = if h[1] == 0. { 1. } else { 2. };
    let mut steps = [0; 2];
    for axis in 0..2 {
        let count =
            libm::ceil((hi[axis] - lo[axis]) * libm::sqrt(factor * h[2 * axis] / policy.tolerance))
                .max(2.);
        steps[axis] = count as u32;
        if count > f64::from(policy.max_edge_segments) {
            return Err(RealizationError::SurfaceSampling {
                face,
                intervals: steps,
                maximum: policy.max_edge_segments,
            });
        }
    }
    let [width, height] = steps.map(|v| v as usize - 1);
    let interior = width.saturating_mul(height);
    let required = existing.saturating_add(interior);
    if required > policy.max_vertices as usize {
        return Err(RealizationError::Budget {
            storage: "vertices",
            required,
            maximum: policy.max_vertices,
        });
    }
    let count = (n - 2).saturating_add(interior.saturating_mul(2));
    if count > u32::MAX as usize {
        return Err(RealizationError::Budget {
            storage: "triangles",
            required: count,
            maximum: u32::MAX,
        });
    }
    super::super::check_table_capacity::<[u32; 3]>("triangles", count)?;
    super::super::check_table_capacity::<[f64; 2]>("face parameters", n.saturating_add(interior))?;
    points.reserve_exact(interior);
    let mut triangles = Vec::with_capacity(count);
    let index = |x, y| usize_to_u32(n + y * width + x);
    for y in 0..height {
        for x in 0..width {
            let mut uv = core::array::from_fn(|axis| {
                let t = f64::from(usize_to_u32([x, y][axis] + 1)) / f64::from(steps[axis]);
                lo[axis] + t * (hi[axis] - lo[axis])
            });
            if let Some(k) = across {
                let ordinate = |side| graph(&points[..n], corners, side, k, uv[k]);
                let side = if k == 0 { 0 } else { 3 };
                let (a, b) = (ordinate(side), ordinate(side ^ 2));
                let t = f64::from(usize_to_u32([x, y][1 - k] + 1)) / f64::from(steps[1 - k]);
                uv[1 - k] = a + t * (b - a);
            }
            let d = insert(uv, points)?;
            if x > 0 && y > 0 {
                let [a, b, c] = [index(x - 1, y - 1), index(x, y - 1), index(x - 1, y)];
                triangles.extend([[a, b, d], [a, d, c]]);
            }
        }
    }
    // Merge each boundary run with the facing interior row in parameter
    // order. Adjacent strips share the diagonal from their common corner.
    for (side, &start) in corners.iter().enumerate() {
        let axis = side % 2;
        let end = corners[(side + 1) % 4];
        let last = [width, height][axis] - 1;
        let inner = |i| match side {
            0 => index(i, 0),
            1 => index(width - 1, i),
            2 => index(width - 1 - i, height - 1),
            _ => index(0, height - 1 - i),
        };
        let (mut a, mut b) = (start, 0);
        while a != end || b != last {
            let next = (a + 1) % n;
            if b == last
                || (a != end
                    && (points[next][axis] < points[inner(b + 1) as usize][axis]) == (side < 2))
            {
                triangles.push([usize_to_u32(a), usize_to_u32(next), inner(b)]);
                a = next;
            } else {
                triangles.push([usize_to_u32(a), inner(b + 1), inner(b)]);
                b += 1;
            }
        }
    }
    debug_assert_eq!(triangles.len(), count, "every rectangular panel was filled");
    // A steep bend can fold a transition triangle. Refuse it before
    // using a positive chart cover as evidence for the surface bound.
    if across.is_some()
        && triangles.iter().any(|tri| {
            let [a, b, c] = tri.map(|i| points[i as usize]);
            exedra_math::predicates::orient2d(a, b, c) != exedra_math::predicates::Orientation::Ccw
        })
    {
        return Err(RealizationError::UnsupportedSurfaceTrim { face });
    }
    Ok(triangles)
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::collections::BTreeSet;

    #[test]
    fn unequal_sides_keep_every_boundary_edge_at_each_resolution() {
        let mut ring = [
            [0., 0.],
            [0.1, 0.],
            [0.7, 0.],
            [3., 0.],
            [3., 2.],
            [2., 2.],
            [0., 2.],
            [0., 1.],
        ];
        for _ in 0..ring.len() {
            ring.rotate_left(1);
            for tolerance in [100., 1., 0.15] {
                let policy = RealizationPolicy {
                    tolerance,
                    ..Default::default()
                };
                let mut points = ring.to_vec();
                let tris = fill(
                    &mut points,
                    corners(&ring).unwrap(),
                    [2., 1., 1.],
                    &policy,
                    super::super::FaceId(0),
                    ring.len(),
                    |p, out| {
                        out.push(p);
                        Ok(usize_to_u32(out.len() - 1))
                    },
                )
                .unwrap();
                let mut edges = BTreeSet::new();
                let mut area = 0.;
                for tri in tris {
                    let [a, b, c] = tri.map(|i| points[i as usize]);
                    let det = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
                    assert!(det > 0.);
                    area += 0.5 * det;
                    for j in 0..3 {
                        let (u, v) = (tri[j], tri[(j + 1) % 3]);
                        if !edges.remove(&(v, u)) {
                            assert!(edges.insert((u, v)));
                        }
                    }
                }
                assert!((area - 6.).abs() < 1e-12);
                for i in 0..ring.len() {
                    assert!(edges.remove(&(usize_to_u32(i), usize_to_u32((i + 1) % ring.len()))));
                }
                assert!(edges.is_empty());
            }
        }
    }

    #[test]
    fn grid_follows_both_graphs_and_retains_unequal_rails_in_either_direction() {
        let mut ring = [
            [0., 0.],
            [0.5, 0.1],
            [1., 0.15],
            [1., 0.5],
            [1., 0.8],
            [0.5, 1.],
            [0., 0.9],
            [0., 0.7],
            [0., 0.2],
        ];
        for k in 0..2 {
            let layout = Layout {
                corners: if k == 0 { [0, 2, 4, 6] } else { [0, 3, 5, 7] },
                across: Some(k),
            };
            let mut points = ring.to_vec();
            let tris = fill(
                &mut points,
                layout,
                [1., 0., 1.],
                &RealizationPolicy {
                    tolerance: 0.25,
                    ..Default::default()
                },
                super::super::FaceId(0),
                ring.len(),
                |uv, out| {
                    out.push(uv);
                    Ok(usize_to_u32(out.len() - 1))
                },
            )
            .unwrap();
            assert_eq!(points.len(), ring.len() + 1);
            assert_eq!(tris.len(), ring.len());
            let p = points[ring.len()];
            assert_eq!(p[k], 0.5);
            assert!((p[1 - k] - 0.55).abs() < 1e-15);
            for i in 0..ring.len() {
                assert!(tris.contains(&[
                    usize_to_u32(i),
                    usize_to_u32((i + 1) % ring.len()),
                    usize_to_u32(ring.len())
                ]));
            }
            ring[1..].reverse();
            for p in &mut ring {
                p.swap(0, 1);
            }
        }
    }

    #[test]
    fn reject_backtracking_skew_and_excess_work() {
        let mut ring = [[0., 0.], [2., 0.], [1., 0.], [1., 1.], [0., 1.]];
        assert!(corners(&ring).is_none());
        ring[1] = [0.5, 1e-14];
        assert!(corners(&ring).is_none());
        ring[1][1] = 0.;
        let policy = RealizationPolicy {
            max_vertices: 10,
            ..Default::default()
        };
        assert!(matches!(
            fill(
                &mut ring.to_vec(),
                corners(&ring).unwrap(),
                [2., 1., 1.],
                &policy,
                super::super::FaceId(0),
                5,
                |_, _| unreachable!()
            ),
            Err(RealizationError::Budget { .. })
        ));
    }
}
