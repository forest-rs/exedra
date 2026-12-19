// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;
use SurfaceDistanceError as Error;
use TriangleRelation::*;
use TriangleSupport::*;

const FLAT: Triangle = [[0., 0., 0.], [4., 0., 0.], [0., 4., 0.]];

fn check(a: &[Triangle], b: &[Triangle], gap: f64, relation: TriangleRelation) -> SurfaceDistance {
    let budget = a.len() * b.len();
    let r = surface_distance(a, b, budget).unwrap();
    let back = surface_distance(b, a, budget).unwrap();
    assert_eq!(r.first, back.second);
    assert_eq!(r.second, back.first);
    assert_eq!(r.distance, back.distance);
    assert_eq!(r.pairs_examined, budget);
    assert_eq!(r.relation, relation);
    assert_eq!(back.relation, relation);
    assert!((gap - r.distance).abs() < 1e-13, "{r:?}");
    assert_eq!(r.distance == 0.0, relation != Separated);
    let mut squared = 0.;
    for axis in 0..3 {
        let d = r.first.point[axis] - r.second.point[axis];
        squared += d * d;
    }
    assert!((libm::sqrt(squared) - r.distance).abs() < 1e-13);
    for (rows, w) in [(a, r.first), (b, r.second)] {
        let t = rows[w.triangle];
        let weights = w.barycentric;
        assert!((weights.iter().sum::<f64>() - 1.).abs() < 1e-14);
        assert!(weights.iter().all(|&x| (0.0..=1.0).contains(&x)));
        for axis in 0..3 {
            let p: f64 = (0..3).map(|i| t[i][axis] * weights[i]).sum();
            assert!((p - w.point[axis]).abs() < 1e-13, "{w:?}");
        }
        match w.support {
            Vertex(i) => assert_eq!(weights[i], 1.),
            Edge(i) => {
                assert_eq!(weights[(i + 2) % 3], 0.);
                assert!(weights[i] > 0. && weights[(i + 1) % 3] > 0.);
            }
            Face => assert!(weights.iter().all(|&x| x > 0.)),
        }
    }
    r
}

#[test]
fn positive_minima_identify_local_supports() {
    let parallel = [[1., 1., 1e-6], [2., 1., 1e-6], [1., 2., 1e-6]];
    let r = check(&[FLAT], &[parallel], 1e-6, Separated);
    assert_eq!((r.first.support, r.second.support), (Face, Vertex(0)));
    let above = [[2., -1., 1.], [2., 1., 1.], [2., 0., 2.]];
    let below = [[0., 0., 0.], [4., 0., 0.], [2., 0., -1.]];
    let r = check(&[below], &[above], 1., Separated);
    assert_eq!((r.first.support, r.second.support), (Edge(0), Edge(0)));
    assert_eq!(r.first.point, [2., 0., 0.]);
    let corner = [[7., 0., 0.], [8., 1., 0.], [8., 0., 1.]];
    let r = check(&[FLAT], &[corner], 3., Separated);
    assert_eq!((r.first.support, r.second.support), (Vertex(1), Vertex(0)));
    let near_edge = [[2., -1., 0.], [3., -2., 0.], [1., -2., 0.]];
    let r = check(&[FLAT], &[near_edge], 1., Separated);
    assert_eq!((r.first.support, r.second.support), (Edge(0), Vertex(0)));
}

#[test]
fn nearly_parallel_edges_and_oblique_face_gaps() {
    let a = [[-1., 0., 0.], [1., 0., 0.], [0., 0., -1.]];
    let b = [[-1., -1e-8, 1e-6], [1., 1e-8, 1e-6], [0., 0., 1.]];
    let r = check(&[a], &[b], 1e-6, Separated);
    assert_eq!((r.first.support, r.second.support), (Edge(0), Edge(0)));
    let oblique = [[3., 0., 0.], [0., 3., 0.], [0., 0., 3.]];
    let point = [[2., 2., 2.], [4., 2., 2.], [2., 4., 2.]];
    let r = check(&[oblique], &[point], libm::sqrt(3.), Separated);
    assert_eq!(r.first.support, Face);
    assert_eq!(r.first.point, [1.; 3]);
}

#[test]
fn zero_ties_are_decided_by_pair_relation_before_row_order() {
    let touch = [[1., 1., 0.], [1., 2., 1.], [2., 1., 1.]];
    let crossing = [[1., 1., -1.], [1., 1., 1.], [1., 2., 1.]];
    let r = check(&[FLAT], &[touch, crossing], 0., Crossing);
    assert_eq!(r.second.triangle, 1);
    let r = check(&[FLAT], &[touch, crossing, FLAT], 0., CoplanarOverlap);
    assert_eq!(r.second.triangle, 2);
}

fn permutations(t: Triangle) -> [Triangle; 6] {
    let [x, y, z] = t;
    [
        [x, y, z],
        [y, z, x],
        [z, x, y],
        [x, z, y],
        [z, y, x],
        [y, x, z],
    ]
}

#[test]
fn contact_types_survive_winding_and_corner_order() {
    for (other, relation) in [
        (FLAT, CoplanarOverlap),
        ([[1., 1., 0.], [2., 1., 0.], [1., 2., 0.]], CoplanarOverlap),
        // No triangle contains a vertex of the other.
        (
            [[-1., 1., 0.], [4., 1., 0.], [2., -1., 0.]],
            CoplanarOverlap,
        ),
        ([[4., 0., 0.], [4., 4., 0.], [0., 4., 0.]], Touching),
        ([[0., 0., 0.], [0., 4., 0.], [0., 1., 1.]], Touching),
        ([[1., 1., 0.], [1., 2., 1.], [2., 1., 1.]], Touching),
        ([[1., 1., -1.], [1., 1., 1.], [1., 2., 1.]], Crossing),
        // Both planes are straddled but the intervals only share an endpoint.
        ([[2., -1., -1.], [2., 1., 1.], [2., -1., 1.]], Touching),
        // Coincident line cuts have two distinct edge/edge contacts.
        ([[2., -1., -1.], [2., 1., 1.], [2., 3., -1.]], Crossing),
    ] {
        for a in permutations(FLAT) {
            for b in permutations(other) {
                check(&[a], &[b], 0., relation);
            }
        }
    }
}

#[test]
fn disjoint_triangles_can_have_overlapping_boxes() {
    let other = [[3., 3., 0.], [4., 3., 0.], [3., 4., 0.]];
    let r = check(
        &[FLAT, FLAT],
        &[other, other],
        core::f64::consts::SQRT_2,
        Separated,
    );
    assert_eq!((r.first.triangle, r.second.triangle), (0, 0));
    let almost = FLAT.map(|[x, y, _]| [x, y, 1e-14]);
    let r = check(&[FLAT], &[almost], 1e-14, Separated);
    assert_eq!(r.distance, 1e-14);
    let unresolved = FLAT.map(|[x, y, _]| [x, y, 1e-16]);
    assert_eq!(
        surface_distance(&[FLAT], &[unresolved], 1),
        Err(Error::Unresolved {
            first: 0,
            second: 0
        })
    );
}

#[test]
fn invalid_or_unresolved_pairs_never_publish_a_partial_answer() {
    let run = |bad| surface_distance(&[FLAT], &[FLAT, bad], 2);
    let side = SurfaceSide::Second;
    let triangle = 1;
    assert_eq!(
        surface_distance(&[], &[FLAT], 1),
        Err(Error::Empty(SurfaceSide::First))
    );
    assert_eq!(
        surface_distance(&[FLAT; 3], &[FLAT; 4], 11),
        Err(Error::PairLimit { required: 12 })
    );
    for value in [f64::NAN, f64::INFINITY, -1e51] {
        let mut bad = FLAT;
        bad[2][0] = value;
        assert_eq!(
            run(bad),
            Err(Error::InvalidCorner {
                side,
                triangle,
                corner: 2
            })
        );
    }
    assert_eq!(
        run([[0.; 3], [1.; 3], [2.; 3]]),
        Err(Error::Degenerate { side, triangle })
    );
    assert_eq!(run([[0.; 3]; 3]), Err(Error::Degenerate { side, triangle }));
    assert_eq!(
        run([[0.; 3], [1., 0., 0.], [0., 1e-14, 0.]]),
        Err(Error::IllConditioned { side, triangle })
    );
    assert_eq!(
        run(FLAT.map(|[x, y, _]| [x, y, 1e-200])),
        Err(Error::Unresolved {
            first: 0,
            second: 1
        })
    );
}
