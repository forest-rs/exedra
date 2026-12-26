// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;
use crate::bounds::FaceIndex;
use PolygonContact as Contact;
use PolygonContactError as Error;

fn corners(body: &Body, id: FaceId) -> impl Iterator<Item = VertexId> + '_ {
    let ring = body.face(id).unwrap().loops[0];
    body.loops()[ring.index()]
        .coedges
        .iter()
        .map(|co| body.coedge_vertices(*co).unwrap()[0])
}

// Independent oracle for axis-aligned rectangles. Compare closed intervals
// for a touch and open intervals for intersection of relative interiors.
fn oracle(body: &Body, a: FaceId, b: FaceId) -> Contact {
    let ranges = |id| {
        [0, 1, 2].map(|k| {
            corners(body, id)
                .map(|v| body.vertices()[v.index()][k])
                .fold([f64::INFINITY, f64::NEG_INFINITY], |[lo, hi], x| {
                    [lo.min(x), hi.max(x)]
                })
        })
    };
    let mut interior = true;
    let mut same_plane = false;
    for ([lo, hi], [x, y]) in ranges(a).into_iter().zip(ranges(b)) {
        if lo > y || x > hi {
            return Contact::Separated;
        }
        if lo == hi && x == y {
            same_plane = true;
        } else if lo == y || x == hi {
            interior = false;
        }
    }
    if !interior {
        Contact::Touching
    } else if same_plane {
        Contact::Overlap
    } else {
        Contact::Crossing
    }
}

#[test]
fn both_orders_agree_with_rectangles_including_identical_sections_and_one_ulp_gaps() {
    for offset in [
        [0.; 3],
        [1.; 3],
        [1., 1., 0.],
        [2.; 3],
        [2., 2., 1.],
        [2., 0., 0.],
        [2_f64.next_down(), 0.5, 1.],
        [2_f64.next_up(), 0.5, 1.],
    ] {
        let body = join(cube([0.; 3], 2.), cube(offset, 2.), None);
        let mut query = PolygonContacts::new(&body, 10000);
        let mut candidates = Vec::new();
        FaceIndex::build(&body)
            .unwrap()
            .visit_pairs(0., 10000, |pair| candidates.push(pair))
            .unwrap();
        for a in (0..6).map(FaceId) {
            for b in (6..12).map(FaceId) {
                let expected = oracle(&body, a, b);
                if expected != Contact::Separated {
                    assert!(candidates.contains(&[a, b]));
                }
                assert_eq!(
                    query.classify([a, b]),
                    Ok(expected),
                    "{offset:?} {a:?} {b:?}"
                );
                assert_eq!(query.classify([b, a]), Ok(expected));
            }
        }
    }
}

#[test]
fn shared_ids_are_required_and_pair_work_is_bounded() {
    let body = cube([0.; 3], 2.);
    let mut query = PolygonContacts::new(&body, 6 * 16 + 15 * 16);
    let mut shared = 0;
    for a in (0..6).map(FaceId) {
        for b in (a.0 + 1..6).map(FaceId) {
            match query.classify([a, b]).unwrap() {
                Contact::SharedEdge(id) => {
                    for f in [a, b] {
                        let ring = body.face(f).unwrap().loops[0];
                        assert!(
                            body.loops()[ring.index()]
                                .coedges
                                .iter()
                                .any(|co| co.edge == id)
                        );
                    }
                    shared += 1;
                }
                Contact::Separated => {}
                other => panic!("unexpected {other:?}"),
            }
        }
    }
    assert_eq!(shared, 12);
    assert_eq!(query.remaining(), 0);
    assert_eq!(
        query.classify([FaceId(0), FaceId(1)]),
        Err(Error::WorkLimit)
    );
    for pair in [[FaceId(0); 2], [FaceId(0), FaceId(6)]] {
        assert_eq!(query.classify(pair), Err(Error::InvalidPair(pair)));
    }

    let a = cube([0.; 3], 2.);
    let b = cube([2.; 3], 2.);
    let at = |body: &Body| body.vertices().iter().position(|p| *p == [2.; 3]).unwrap();
    let (av, bv) = (at(&a), at(&b));
    let body = join(a, b, Some((av, bv)));
    let mut query = PolygonContacts::new(&body, 10000);
    let mut shared = 0;
    for a in (0..6).map(FaceId) {
        for b in (6..12).map(FaceId) {
            if oracle(&body, a, b) == Contact::Touching {
                assert_eq!(
                    query.classify([a, b]),
                    Ok(Contact::SharedVertex(VertexId(crate::usize_to_u32(av))))
                );
                shared += 1;
            }
        }
    }
    assert_eq!(shared, 9);
}

#[test]
fn a_model_gap_cannot_flatten_a_warped_quad() {
    let mut parts = cube([0.; 3], 2.).into_parts();
    let face = FaceId(0);
    let plane = parts.faces[0].surface.frame();
    let co = parts.loops[parts.faces[0].loops[0].index()].coedges[0];
    let v = parts.edges[co.edge.index()].start;
    for (x, row) in parts.vertices[v.index()].iter_mut().zip(plane.rows) {
        *x += row[2] * 1e-7;
    }
    let body = Body::try_from_parts(parts, &ValidationPolicy { max_gap: 1e-6 }).unwrap();
    let mut query = PolygonContacts::new(&body, 16);
    for _ in 0..2 {
        assert_eq!(
            query.classify([face, FaceId(1)]),
            Err(Error::Unsupported(face))
        );
    }
    assert_eq!(query.remaining(), 0);
}

#[test]
fn oblique_planes_preserve_crossings_without_rounded_intersection_points() {
    // The rotated edge vectors of a six-unit cube are integral.
    let rotated = |origin| {
        let frame = Placement3::from_axes(
            [1. / 3., 2. / 3., 2. / 3.],
            [2. / 3., 1. / 3., -2. / 3.],
            [-2. / 3., 2. / 3., -1. / 3.],
            origin,
        );
        let mut parts = cube([0.; 3], 6.).into_parts();
        for vertex in &mut parts.vertices {
            *vertex = frame.transform_point(*vertex);
        }
        for edge in &mut parts.edges {
            let (c, _) = edge.regular_mut().unwrap();
            *c = c.transformed(frame).unwrap();
        }
        for face in &mut parts.faces {
            face.surface = Surface::plane(frame * face.surface.frame()).unwrap();
        }
        Body::try_from_parts(parts, &ValidationPolicy { max_gap: 1e-9 }).unwrap()
    };
    let body = join(rotated([0.; 3]), rotated([1., 5., -1.]), None);
    let mut query = PolygonContacts::new(&body, 10000);
    let reference = join(cube([0.; 3], 6.), cube([3.; 3], 6.), None);
    for a in (0..6).map(FaceId) {
        for b in (6..12).map(FaceId) {
            assert_eq!(query.classify([a, b]), Ok(oracle(&reference, a, b)));
        }
    }
}

#[test]
fn duplicate_face_overlaps_even_when_every_edge_is_shared() {
    let mut body = cube([0.; 3], 2.);
    body.parts.faces.push(body.parts.faces[0].clone());
    let mut query = PolygonContacts::new(&body, 100);
    assert_eq!(query.classify([FaceId(0), FaceId(6)]), Ok(Contact::Overlap));
}
