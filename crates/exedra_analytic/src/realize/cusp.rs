// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Coordinate the two chord fans at an internal tangency.

use super::{Body, Coedge, Curve, RealizationPolicy, Surface, distance};
use crate::geometry::Circle;
use exedra_math::dot;

pub(super) fn prepare<F, E>(body: &Body<F, E>, counts: &mut [u32], policy: &RealizationPolicy) {
    for face in body.faces() {
        if !matches!(face.surface, Surface::Plane(_)) {
            continue;
        }
        for &id in &face.loops {
            let ring = &body.loops()[id.index()].coedges;
            for (a, b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
                let arc = |co: &Coedge| {
                    let (Curve::Circle(c), range) = body.edges()[co.edge.index()].regular()? else {
                        return None;
                    };
                    Some(Arc {
                        circle: c,
                        reversed: co.reversed,
                        span: range.span(),
                        index: co.edge.index(),
                    })
                };
                if let (Some(a), Some(b)) = (arc(a), arc(b)) {
                    if a.circle.radius() > b.circle.radius() {
                        coordinate(a, b, counts, policy);
                    } else if b.circle.radius() > a.circle.radius() {
                        coordinate(b, a, counts, policy);
                    }
                }
            }
        }
    }
}

struct Arc<'a> {
    circle: &'a Circle,
    reversed: bool,
    span: f64,
    index: usize,
}

fn coordinate(outer: Arc<'_>, inner: Arc<'_>, counts: &mut [u32], policy: &RealizationPolicy) {
    let step = |arc: &Arc<'_>| arc.span / f64::from(counts[arc.index]);
    if step(&outer) <= step(&inner) {
        return;
    }
    // Internally tangent circles share a radial direction at the join.
    // Only opposite traversal bends back into the same half of the tangent.
    let center = |arc: &Arc<'_>| arc.circle.frame().rows.map(|r| r[3]);
    let axis = |arc: &Arc<'_>| arc.circle.frame().rows.map(|r| r[2]);
    let (r, s) = (outer.circle.radius(), inner.circle.radius());
    if (dot(axis(&outer), axis(&inner)) > 0.) == (outer.reversed == inner.reversed)
        || (distance(center(&outer), center(&inner)) - (r - s)).abs() > policy.geometry_gap
    {
        return;
    }
    // An inscribed chord turns inward by half its angular step. A coarse
    // outer chord can therefore cut through a more finely sampled inner
    // arc. Match its physical spacing before synchronizing shared rims.
    // This is a scheduling hint. The final polygon still has to pass all
    // arrangement checks, including after narrowing to mesh coordinates.
    let count = libm::ceil(outer.span / step(&inner) * (r / s));
    if count <= f64::from(policy.max_edge_segments) {
        #[expect(
            clippy::cast_possible_truncation,
            reason = "rounded up and bounded by max_edge_segments"
        )]
        let count = count as u32;
        counts[outer.index] = count;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec::Vec;
    use exedra_math::Placement3;
    use exedra_triangulate::{PolygonInput, TriError, TriParams, triangulate_preserving_boundary};

    #[test]
    fn a_coarse_outer_chord_crosses_a_finely_sampled_tangent_arc() {
        let outer = Curve::circle(Placement3::IDENTITY, 2.).unwrap();
        let inner = Curve::circle(Placement3::translate(1., 0., 0.), 1.).unwrap();
        let polygon = |[n, m]: [u32; 2]| {
            let sample = |curve: &Curve, i: u32, total: u32| {
                let [x, y, _] = curve
                    .evaluate(0.5 * f64::from(i) / f64::from(total))
                    .unwrap()
                    .point;
                [x, y]
            };
            let points: Vec<_> = (0..=n)
                .map(|i| sample(&outer, i, n))
                .chain((1..=m).rev().map(|i| sample(&inner, i, m)))
                .collect();
            triangulate_preserving_boundary(
                &PolygonInput {
                    outer: &points,
                    holes: &[],
                },
                &TriParams::constrained_delaunay(),
            )
        };
        let mut counts = [4, 32];
        assert!(matches!(
            polygon(counts),
            Err(TriError::BoundaryContact { .. })
        ));
        let (Curve::Circle(a), Curve::Circle(b)) = (&outer, &inner) else {
            unreachable!()
        };
        let plan = |counts: &mut [u32], max_edge_segments| {
            coordinate(
                Arc {
                    circle: a,
                    index: 0,
                    span: 0.5,
                    reversed: false,
                },
                Arc {
                    circle: b,
                    index: 1,
                    span: 0.5,
                    reversed: true,
                },
                counts,
                &RealizationPolicy {
                    max_edge_segments,
                    ..Default::default()
                },
            );
        };
        plan(&mut counts, 32);
        assert_eq!(counts, [4, 32]);
        plan(&mut counts, 64);
        assert_eq!(counts, [64, 32]);
        polygon(counts).unwrap();
    }
}
