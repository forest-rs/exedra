// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;
use crate::body::{BodyParts, BoundaryLoop, Coedge, Edge, Face, Sense};
use crate::extrusion::Extrusion;
use crate::geometry::{Curve, ParameterDomain, ParameterRange, Surface};
use crate::machining::{CylinderTool, MachiningPolicy, subtract_through_cylinder};
use crate::measure::MassPropertiesError;
use alloc::{vec, vec::Vec};
use exedra_curves::profile::{Loop, Profile, ProfilePolicy, Segment};
use exedra_math::Placement3;

fn cube(origin: [f64; 3], length: f64) -> Body {
    let ring = Loop::new(vec![
        Segment::line([0.0, 0.0]),
        Segment::line([length, 0.0]),
        Segment::line([length, length]),
        Segment::line([0.0, length]),
    ])
    .unwrap();
    let profile = Profile::new(ring, vec![], &ProfilePolicy::new(1e-9)).unwrap();
    let mut body = Extrusion::new(profile, Placement3::IDENTITY, length)
        .unwrap()
        .body()
        .clone()
        .map_roles(|_| (), |_| ());
    for p in &mut body.parts.vertices {
        *p = exedra_math::add(*p, origin);
    }
    for edge in &mut body.parts.edges {
        let (curve, _) = edge.regular_mut().unwrap();
        let Curve::Line(line) = curve else {
            unreachable!()
        };
        *curve = Curve::line(exedra_math::add(line.origin(), origin), line.direction()).unwrap();
    }
    for face in &mut body.parts.faces {
        let mut frame = face.surface.frame();
        for (i, offset) in origin.into_iter().enumerate() {
            frame.rows[i][3] += offset;
        }
        face.surface = Surface::plane(frame).unwrap();
    }
    body
}
fn explicit(mut body: Body) -> Body {
    crate::operation_trims::append_all_planar(&mut body.parts).unwrap();
    body
}
#[test]
fn cube_gets_complete_boundary_and_convex_solid_evidence() {
    for body in [cube([0.0; 3], 4.0), explicit(cube([0.0; 3], 4.0))] {
        let report = body
            .validate_convex_solid(&BoundaryValidationPolicy::default())
            .unwrap();
        assert!(report.boundary.all_trims_checked());
        assert_eq!(report.boundary.shells.len(), 1);
        assert_eq!(report.boundary.shells[0].euler_characteristic, 2);
        assert_eq!(report.boundary.shells[0].vertices, 8);
        assert_eq!(report.boundary.shells[0].regular_edges, 12);
        assert_eq!(report.interior, [2.0; 3]);
        assert!((report.volume - 64.0).abs() < 1e-12);
        assert!(report.interior_clearance > 1.99);
    }
}
#[test]
fn oblique_bore_checks_full_ellipses_and_cylinder_graphs() {
    let stock = cube([-10.0, -10.0, 0.0], 20.0);
    let cut = subtract_through_cylinder(
        &stock,
        &CylinderTool::new([0.0, 0.0, 0.0], [0.1, 0.0, 1.0], 1.0).unwrap(),
        &MachiningPolicy::default(),
    )
    .unwrap();
    let report = cut
        .body
        .validate_boundary(&BoundaryValidationPolicy::default())
        .unwrap();
    assert!(report.all_trims_checked(), "{:?}", report.face_trims);
    assert_eq!(report.shells[0].euler_characteristic, 0);
    assert_eq!(
        cut.body
            .mass_properties(&BoundaryValidationPolicy::default()),
        Err(MassPropertiesError::UnsupportedFace {
            face: cut.report.wall
        })
    );
    assert_eq!(
        report.face_trims[cut.report.wall.index()],
        TrimValidation::Certified(TrimProof::CylindricalGraphs)
    );
    for face in cut.report.trimmed_faces {
        assert_eq!(
            report.face_trims[face.index()],
            TrimValidation::Certified(TrimProof::PlanarEllipses)
        );
    }
    assert!(matches!(
        cut.body
            .validate_convex_solid(&BoundaryValidationPolicy::default()),
        Err(ConvexSolidError::EulerCharacteristic { found: 0 })
    ));
}
fn join(mut a: Body, b: Body, merge: Option<(usize, usize)>) -> Body {
    let b = b.into_parts();
    let (vo, eo, lo) = (
        a.parts.vertices.len(),
        a.parts.edges.len(),
        a.parts.loops.len(),
    );
    a.parts.vertices.extend(b.vertices);
    a.parts.edges.extend(b.edges.into_iter().map(|mut e| {
        let vertex = |v: VertexId| {
            if let Some((av, bv)) = merge
                && v.index() == bv
            {
                return VertexId(crate::usize_to_u32(av));
            }
            VertexId(crate::usize_to_u32(v.index() + vo))
        };
        e.start = vertex(e.start);
        e.end = vertex(e.end);
        e
    }));
    a.parts.loops.extend(b.loops.into_iter().map(|mut l| {
        for co in &mut l.coedges {
            co.edge.0 += u32::try_from(eo).unwrap();
        }
        l
    }));
    a.parts.trims.extend(b.trims.into_iter().map(|mut t| {
        t.loop_id.0 += u32::try_from(lo).unwrap();
        t
    }));
    a.parts.faces.extend(b.faces.into_iter().map(|mut f| {
        for id in &mut f.loops {
            id.0 += u32::try_from(lo).unwrap();
        }
        f
    }));
    a
}
#[test]
fn touching_vertex_shells_pass_incidence_but_fail_connected_link() {
    let a = cube([0.0; 3], 2.0);
    let b = cube([2.0; 3], 2.0);
    let av = a.vertices().iter().position(|p| *p == [2.0; 3]).unwrap();
    let bv = b.vertices().iter().position(|p| *p == [2.0; 3]).unwrap();
    let body = join(a, b, Some((av, bv)));
    body.validate(&ValidationPolicy { max_gap: 1e-9 }).unwrap();
    assert!(body.is_closed());
    assert!(
        matches!(body.validate_boundary(&BoundaryValidationPolicy::default()),Err(BoundaryValidationError::DisconnectedVertexLink{vertex}) if vertex.index()==av)
    );
}
#[test]
fn disjoint_shells_are_reported_and_convex_material_claim_is_refused() {
    let body = join(cube([0.0; 3], 2.0), cube([4.0; 3], 2.0), None);
    let report = body
        .validate_boundary(&BoundaryValidationPolicy::default())
        .unwrap();
    assert_eq!(report.shells.len(), 2);
    assert_eq!(
        body.mass_properties(&BoundaryValidationPolicy::default()),
        Err(MassPropertiesError::ShellCount { found: 2 })
    );
    assert!(report.shells.iter().all(|s| s.euler_characteristic == 2));
    assert!(matches!(
        body.validate_convex_solid(&BoundaryValidationPolicy::default()),
        Err(ConvexSolidError::ShellCount { found: 2 })
    ));
}
#[test]
fn inward_shell_has_valid_arrangements_but_no_convex_material_certificate() {
    let mut body = cube([0.0; 3], 4.0);
    for f in &mut body.parts.faces {
        f.sense = match f.sense {
            Sense::Forward => Sense::Reverse,
            Sense::Reverse => Sense::Forward,
        };
    }
    for l in &mut body.parts.loops {
        l.coedges.reverse();
        for co in &mut l.coedges {
            co.reversed = !co.reversed;
        }
    }
    assert!(
        body.validate_boundary(&BoundaryValidationPolicy::default())
            .unwrap()
            .all_trims_checked()
    );
    assert_eq!(
        body.mass_properties(&BoundaryValidationPolicy::default()),
        Err(MassPropertiesError::Unresolved)
    );
    assert!(matches!(
        body.validate_convex_solid(&BoundaryValidationPolicy::default()),
        Err(ConvexSolidError::Halfspace { .. }) | Err(ConvexSolidError::NoInterior)
    ));
}
#[test]
fn budget_refusal_precedes_expensive_arrangements() {
    let body = cube([0.0; 3], 4.0);
    assert!(matches!(
        body.mass_properties(&BoundaryValidationPolicy {
            max_pair_tests: 1,
            ..Default::default()
        }),
        Err(MassPropertiesError::Boundary(
            BoundaryValidationError::WorkLimit { maximum: 1, .. }
        ))
    ));
    assert!(matches!(
        body.validate_boundary(&BoundaryValidationPolicy {
            max_pair_tests: 1,
            ..Default::default()
        }),
        Err(BoundaryValidationError::WorkLimit { maximum: 1, .. })
    ));
    assert!(matches!(
        body.validate_boundary(&BoundaryValidationPolicy {
            max_coedges: 1,
            ..Default::default()
        }),
        Err(BoundaryValidationError::WorkLimit { maximum: 1, .. })
    ));
}

// Two plane faces share a complete polygon boundary. This is intentionally not
// a volume: it isolates arrangement checks from constructor profile validation.
fn double_face(points: Vec<[f64; 2]>, holes: Vec<Vec<[f64; 2]>>) -> Body {
    let mut parts = BodyParts::default();
    let mut loops = Vec::new();
    for points in core::iter::once(points).chain(holes) {
        let vo = parts.vertices.len();
        let eo = parts.edges.len();
        parts
            .vertices
            .extend(points.iter().map(|p| [p[0], p[1], 0.0]));
        for i in 0..points.len() {
            let a = [points[i][0], points[i][1], 0.0];
            let b = [
                points[(i + 1) % points.len()][0],
                points[(i + 1) % points.len()][1],
                0.0,
            ];
            parts.edges.push(Edge::new(
                Curve::line(a, exedra_math::sub(b, a)).unwrap(),
                ParameterRange::UNIT,
                VertexId(crate::usize_to_u32(vo + i)),
                VertexId(crate::usize_to_u32(vo + (i + 1) % points.len())),
                (),
            ));
        }
        let coedges = (0..points.len())
            .map(|i| Coedge {
                edge: EdgeId(crate::usize_to_u32(eo + i)),
                reversed: false,
            })
            .collect::<Vec<_>>();
        loops.push(coedges);
    }
    let mut face_loops = [Vec::new(), Vec::new()];
    for (f, ids) in face_loops.iter_mut().enumerate() {
        for coedges in &loops {
            let mut coedges = coedges.clone();
            if f == 1 {
                coedges.reverse();
                for co in &mut coedges {
                    co.reversed = true;
                }
            }
            ids.push(LoopId(crate::usize_to_u32(parts.loops.len())));
            parts.loops.push(BoundaryLoop { coedges });
        }
    }
    for (f, loops) in face_loops.into_iter().enumerate() {
        parts.faces.push(Face {
            surface: Surface::plane(Placement3::IDENTITY).unwrap(),
            domain: ParameterDomain {
                u: ParameterRange::new(-20.0, 20.0).unwrap(),
                v: ParameterRange::new(-20.0, 20.0).unwrap(),
            },
            sense: if f == 0 {
                Sense::Forward
            } else {
                Sense::Reverse
            },
            loops,
            role: (),
        });
    }
    Body::try_from_parts(parts, &ValidationPolicy { max_gap: 1e-9 }).unwrap()
}

#[test]
fn all_arc_outlines_charge_every_piece_and_require_exact_joins() {
    // Four two-radian arcs around a square. Each needs two hulls. The
    // second face follows the same arcs in the opposite direction.
    let r = libm::sin(1.);
    let d = r - libm::cos(1.);
    let mut body = double_face(vec![[r, -r], [r, r], [-r, r], [-r, -r]], vec![]);
    let normals = [[1., 0.], [0., 1.], [-1., 0.], [0., -1.]];
    for (edge, [x, y]) in body.parts.edges.iter_mut().zip(normals) {
        let frame =
            Placement3::from_axes([x, y, 0.], [-y, x, 0.], [0., 0., 1.], [d * x, d * y, 0.]);
        let (curve, range) = edge.regular_mut().unwrap();
        *curve = Curve::circle(frame, 1.).unwrap();
        *range = ParameterRange::new(-1., 1.).unwrap();
    }
    let mut policy = BoundaryValidationPolicy {
        max_pair_tests: 127,
        ..Default::default()
    };
    assert!(matches!(
        body.validate_boundary(&policy),
        Err(BoundaryValidationError::WorkLimit { .. })
    ));
    policy.max_pair_tests = 128;
    assert_eq!(
        body.validate_boundary(&policy).unwrap().face_trims,
        [TrimValidation::Certified(TrimProof::PlanarEllipses); 2]
    );

    // Closure within arithmetic precision is insufficient to prove
    // that these two independent arcs meet only at one point.
    *body.parts.edges[0].regular_mut().unwrap().1 = ParameterRange::new(-1., 1. + 1e-14).unwrap();
    assert_eq!(
        body.validate_boundary(&policy).unwrap().face_trims,
        [TrimValidation::Unsupported(UnsupportedTrim::SeparationUnresolved); 2]
    );
    let mut q = SectionContacts::prepare_refined(&body, &policy, 1).unwrap();
    assert_eq!(
        q.classify([FaceId(0), FaceId(1)]),
        Ok(SectionContact::Unresolved)
    );
    assert_eq!(q.remaining(), 0);
}

#[test]
fn a_thin_sector_with_a_hole_can_refine_its_outer_ring() {
    // The inner and outer arcs belong to the same loop. Their coarse
    // chords overlap even when the hole is well clear of both arcs.
    let sector = |x| {
        let at = |r| [r * libm::cos(5.), r * libm::sin(5.)];
        let hole = vec![[x, -0.01], [x, 0.01], [x + 0.02, 0.01], [x + 0.02, -0.01]];
        let mut body = double_face(vec![[1.1, 0.], at(1.1), at(1.), [1., 0.]], vec![hole]);
        for (index, radius) in [(0, 1.1), (2, 1.)] {
            let (curve, range) = body.parts.edges[index].regular_mut().unwrap();
            *curve = Curve::circle(Placement3::IDENTITY, radius).unwrap();
            *range = ParameterRange::new(0., 5.).unwrap();
        }
        let edge = &mut body.parts.edges[2];
        core::mem::swap(&mut edge.start, &mut edge.end);
        for ring in &mut body.parts.loops {
            for co in &mut ring.coedges {
                if co.edge == EdgeId(2) {
                    co.reversed = !co.reversed;
                }
            }
        }
        body
    };
    let check = |x, max_pair_tests| {
        sector(x)
            .validate_boundary(&BoundaryValidationPolicy {
                max_pair_tests,
                ..Default::default()
            })
            .unwrap()
    };
    let valid = TrimValidation::Certified(TrimProof::PlanarEllipses);
    let unknown = TrimValidation::Unsupported(UnsupportedTrim::SeparationUnresolved);
    let report = check(-1.06, 100_000);
    assert_eq!(report.face_trims, [valid; 2]);
    let cost = report.pair_test_bound;
    assert!(cost > 2 * 14 * 14);
    assert_eq!(check(-1.06, cost).face_trims, [valid; 2]);
    assert_eq!(check(-1.06, cost - 1).face_trims, [valid, unknown]);
    // The hole now cuts across the actual inner arc.
    assert_eq!(check(-1.01, 100_000).face_trims, [unknown; 2]);
}

#[test]
fn polygon_holes_must_clear_the_arc_as_well_as_its_chord() {
    let quarter = core::f64::consts::FRAC_PI_2;
    let sector = |x: f64, max_pair_tests| {
        let hole = vec![[x, 0.8], [x, 1.2], [x + 0.4, 1.2], [x + 0.4, 0.8]];
        let mut body = double_face(
            vec![[2., 0.], [2. * libm::cos(quarter), 2.], [0., 0.]],
            vec![hole],
        );
        let (curve, range) = body.parts.edges[0].regular_mut().unwrap();
        *curve = Curve::circle(Placement3::IDENTITY, 2.).unwrap();
        *range = ParameterRange::new(0., quarter).unwrap();
        body.validate_boundary(&BoundaryValidationPolicy {
            max_pair_tests,
            ..Default::default()
        })
    };
    let report = sector(0.2, 128).unwrap();
    assert_eq!(
        report.face_trims,
        [TrimValidation::Certified(TrimProof::PlanarEllipses); 2]
    );
    // The far corner clears the arc but the coarse chord cuts the hole.
    let refined = sector(1.05, 10_000).unwrap();
    assert_eq!(refined.face_trims, report.face_trims);
    assert!(refined.pair_test_bound > report.pair_test_bound);
    assert_eq!(
        sector(1.05, refined.pair_test_bound).unwrap().face_trims,
        report.face_trims
    );
    let tight = sector(1.05, refined.pair_test_bound - 1).unwrap();
    assert_eq!(tight.face_trims[0], report.face_trims[0]);
    assert_eq!(
        tight.face_trims[1],
        TrimValidation::Unsupported(UnsupportedTrim::SeparationUnresolved)
    );
    assert!(tight.pair_test_bound < refined.pair_test_bound);
    // This square lies entirely beyond the chord but crosses the circle.
    assert_eq!(
        sector(1.6, 10_000).unwrap().face_trims,
        [TrimValidation::Unsupported(UnsupportedTrim::SeparationUnresolved); 2]
    );
    assert!(matches!(
        sector(3., 128),
        Err(BoundaryValidationError::PolygonArrangement { .. })
    ));
}

#[test]
fn a_spline_hole_and_an_elliptic_outline_share_one_arrangement() {
    use crate::geometry::NurbsCurve;
    let sector = |x| {
        let quarter = core::f64::consts::FRAC_PI_2;
        let hole = vec![[0.25, 0.5], [0.25, 1.], [0.75, 1.], [0.75, 0.5]];
        let mut body = double_face(
            vec![[2., 0.], [2. * libm::cos(quarter), 2.], [0., 0.]],
            vec![hole],
        );
        let (arc, range) = body.parts.edges[0].regular_mut().unwrap();
        *arc = Curve::circle(Placement3::IDENTITY, 2.).unwrap();
        *range = ParameterRange::new(0., quarter).unwrap();
        let spline = NurbsCurve::new(
            3,
            vec![0., 0., 0., 1., 1., 1.],
            vec![[0.75, 1., 0.], [x, 0.75, 0.], [0.75, 0.5, 0.]],
            None,
        )
        .unwrap();
        *body.parts.edges[5].regular_mut().unwrap().0 = Curve::nurbs(spline).unwrap();
        body.validate_boundary(&BoundaryValidationPolicy::default())
            .unwrap()
            .face_trims
    };
    assert_eq!(
        sector(1.),
        [TrimValidation::Certified(TrimProof::PlanarEllipses); 2]
    );
    // The endpoints stay inside the sector but the middle of the
    // quadratic reaches x = 2.375, beyond the radius.
    assert_eq!(
        sector(4.),
        [TrimValidation::Unsupported(UnsupportedTrim::SeparationUnresolved); 2]
    );
}

#[test]
fn a_composite_hole_must_clear_the_outer_loop_during_straightening() {
    let arc = Curve::circle(
        Placement3::from_axes([0., 1., 0.], [1., 0., 0.], [0., 0., -1.], [0.; 3]),
        2.,
    )
    .unwrap();
    let end = arc.evaluate(2.).unwrap().point;
    let sector = |cut: f64| {
        let mut body = double_face(
            vec![[-2., -2.], [cut + 2., -2.], [-2., cut + 2.]],
            vec![vec![[end[0], end[1]], [0., 0.], [0., 2.]]],
        );
        let (curve, range) = body.parts.edges[5].regular_mut().unwrap();
        *curve = arc.clone();
        *range = ParameterRange::new(0., 2.).unwrap();
        body
    };
    let policy = BoundaryValidationPolicy::default();
    let clear = sector(4.);
    assert_eq!(
        clear.validate_boundary(&policy).unwrap().face_trims,
        [TrimValidation::Certified(TrimProof::PlanarEllipses); 2]
    );
    // The two-radian hole arc needs two hulls. Even when both endpoints
    // clear x+y=2.5, the arc crosses that line twice.
    assert_eq!(
        sector(2.5).validate_boundary(&policy).unwrap().face_trims,
        [TrimValidation::Unsupported(UnsupportedTrim::SeparationUnresolved); 2]
    );
}

#[test]
fn self_crossing_polygon_is_rejected_independently_of_incidence() {
    let body = double_face(vec![[0.0, 0.0], [5.0, 0.0], [0.0, 4.0], [4.0, 4.0]], vec![]);
    assert!(body.is_closed());
    assert!(matches!(
        body.validate_boundary(&BoundaryValidationPolicy::default()),
        Err(BoundaryValidationError::PolygonArrangement { .. })
            | Err(BoundaryValidationError::Winding { .. })
    ));
}
#[test]
fn nested_and_outside_holes_are_not_certified() {
    let outer = vec![[-10.0, -10.0], [10.0, -10.0], [10.0, 10.0], [-10.0, 10.0]];
    let hole = vec![[-4.0, -4.0], [-4.0, 4.0], [4.0, 4.0], [4.0, -4.0]];
    let nested = vec![[-1.0, -1.0], [-1.0, 1.0], [1.0, 1.0], [1.0, -1.0]];
    let body = double_face(outer.clone(), vec![hole, nested]);
    assert!(matches!(
        body.validate_boundary(&BoundaryValidationPolicy::default()),
        Err(BoundaryValidationError::PolygonArrangement {
            error: exedra_curves::profile::ProfileError::NestedHole { .. },
            ..
        })
    ));
    let outside = vec![[12.0, -1.0], [12.0, 1.0], [14.0, 1.0], [14.0, -1.0]];
    let body = double_face(outer, vec![outside]);
    assert!(matches!(
        body.validate_boundary(&BoundaryValidationPolicy::default()),
        Err(BoundaryValidationError::PolygonArrangement {
            error: exedra_curves::profile::ProfileError::HoleOutside { .. },
            ..
        })
    ));
}
#[test]
fn duplicate_loop_ownership_is_rejected() {
    let mut body = cube([0.0; 3], 4.0);
    body.parts.faces.push(body.parts.faces[0].clone());
    assert!(matches!(
        body.validate_boundary(&BoundaryValidationPolicy::default()),
        Err(BoundaryValidationError::LoopOwnership { owners: 2, .. })
    ));
    let report = body
        .inspect_boundary(&BoundaryValidationPolicy::default())
        .unwrap();
    assert!(matches!(
        report.violations.as_slice(),
        [BoundaryValidationError::LoopOwnership { .. }]
    ));
    assert_eq!(report.face_trims.len(), 7);
}

fn elliptic_double_face(ellipses: &[([f64; 2], [f64; 2])]) -> Body {
    let mut parts = BodyParts::default();
    for (i, (center, radii)) in ellipses.iter().enumerate() {
        let frame = Placement3::translate(center[0], center[1], 0.0);
        let curve = Curve::ellipse(frame, radii[0], radii[1]).unwrap();
        parts.vertices.push(curve.evaluate(0.0).unwrap().point);
        let vertex = VertexId(crate::usize_to_u32(i));
        parts.edges.push(Edge::new(
            curve,
            ParameterRange::new(0.0, core::f64::consts::TAU).unwrap(),
            vertex,
            vertex,
            (),
        ));
    }
    for f in 0..2 {
        let mut loops = Vec::new();
        for i in 0..ellipses.len() {
            loops.push(LoopId(crate::usize_to_u32(parts.loops.len())));
            parts.loops.push(BoundaryLoop {
                coedges: vec![Coedge {
                    edge: EdgeId(crate::usize_to_u32(i)),
                    reversed: (f == 1) != (i > 0),
                }],
            });
        }
        parts.faces.push(Face {
            surface: Surface::plane(Placement3::IDENTITY).unwrap(),
            domain: ParameterDomain {
                u: ParameterRange::new(-20.0, 20.0).unwrap(),
                v: ParameterRange::new(-20.0, 20.0).unwrap(),
            },
            sense: if f == 0 {
                Sense::Forward
            } else {
                Sense::Reverse
            },
            loops,
            role: (),
        });
    }
    let mut body = Body::try_from_parts(parts, &ValidationPolicy { max_gap: 1e-9 }).unwrap();
    crate::operation_trims::append_all_planar(&mut body.parts).unwrap();
    body
}
#[test]
fn elliptic_annulus_checks_containment_using_the_boundary_not_its_center() {
    let body = elliptic_double_face(&[([0.0; 2], [8.0, 4.0]), ([0.5, 0.0], [2.0, 1.0])]);
    assert!(
        body.validate_boundary(&BoundaryValidationPolicy::default())
            .unwrap()
            .all_trims_checked()
    );
    // Both centers are inside the outer ellipse, but the hole encloses the
    // supposed outer boundary. A center-only classifier would accept this.
    let wrong = elliptic_double_face(&[([0.0; 2], [2.0, 1.0]), ([0.0; 2], [8.0, 4.0])]);
    assert!(matches!(
        wrong.validate_boundary(&BoundaryValidationPolicy::default()),
        Err(BoundaryValidationError::HoleContainment { .. })
    ));
}
#[test]
fn nested_elliptic_holes_and_crossing_ellipse_bounds_remain_distinct() {
    let nested = elliptic_double_face(&[
        ([0.0; 2], [10.0, 8.0]),
        ([0.0; 2], [5.0, 4.0]),
        ([0.0; 2], [2.0, 1.0]),
    ]);
    assert!(matches!(
        nested.validate_boundary(&BoundaryValidationPolicy::default()),
        Err(BoundaryValidationError::HoleContainment { .. })
    ));
    let crossing = elliptic_double_face(&[
        ([0.0; 2], [10.0, 8.0]),
        ([-2.0, 0.0], [3.0, 2.0]),
        ([2.0, 0.0], [3.0, 2.0]),
    ]);
    let report = crossing
        .validate_boundary(&BoundaryValidationPolicy::default())
        .unwrap();
    assert!(!report.all_trims_checked());
    assert!(report.face_trims.iter().all(
        |status| *status == TrimValidation::Unsupported(UnsupportedTrim::SeparationUnresolved)
    ));
}

#[test]
fn stepped_bore_shoulders_and_floors_receive_independent_arrangement_proofs() {
    use crate::machining::{BoreDepth, BoreStep, BoreTool, subtract_bore};
    let stock = cube([-10.0, -10.0, 0.0], 20.0);
    let wedge = crate::halfspace::intersect_half_space(
        &stock,
        &crate::halfspace::HalfSpace::new([0.0, 0.0, 14.0], [0.15, -0.1, 1.0]).unwrap(),
        &crate::halfspace::ClipPolicy::default(),
    )
    .unwrap()
    .body;
    for reverse in [false, true] {
        for through in [false, true] {
            let entry = if reverse { [0.0, 0.0, 14.0] } else { [0.0; 3] };
            let direction = if reverse {
                [-0.1, 0.0, -1.0]
            } else {
                [0.1, 0.0, 1.0]
            };
            let steps = [
                BoreStep {
                    radius: 3.0,
                    end: BoreDepth::ToDepth(4.0),
                },
                BoreStep {
                    radius: 1.5,
                    end: if through {
                        BoreDepth::Through
                    } else {
                        BoreDepth::ToDepth(10.0)
                    },
                },
            ];
            let result = subtract_bore(
                &wedge,
                &BoreTool::new(entry, direction, &steps).unwrap(),
                &MachiningPolicy::default(),
            )
            .unwrap();
            let report = result
                .body
                .validate_boundary(&BoundaryValidationPolicy::default())
                .unwrap();
            assert!(report.all_trims_checked(), "{:?}", report.face_trims);
            assert_eq!(report.shells.len(), 1);
            assert_eq!(
                report.shells[0].euler_characteristic,
                if through { 0 } else { 2 }
            );
            for face in &result.report.walls {
                assert_eq!(
                    report.face_trims[face.index()],
                    TrimValidation::Certified(TrimProof::CylindricalGraphs)
                );
            }
            for face in result
                .report
                .shoulders
                .iter()
                .chain(result.report.floor.iter())
            {
                assert_eq!(
                    report.face_trims[face.index()],
                    TrimValidation::Certified(TrimProof::PlanarEllipses)
                );
            }
        }
    }
}

fn sphere_with_poles() -> Body {
    use crate::body::{LoopTrims, TrimCurve};
    use core::f64::consts::{FRAC_PI_2, PI, TAU};
    let line = |start, end| TrimCurve::Line { start, end };
    let parts = BodyParts {
        vertices: vec![[0.0, 0.0, -2.0], [0.0, 0.0, 2.0]],
        edges: vec![
            Edge::collapsed(VertexId(0), ()),
            Edge::collapsed(VertexId(1), ()),
            Edge::new(
                Curve::circle(
                    Placement3::from_axes(
                        [0.0, 0.0, -1.0],
                        [1.0, 0.0, 0.0],
                        [0.0, -1.0, 0.0],
                        [0.0; 3],
                    ),
                    2.0,
                )
                .unwrap(),
                ParameterRange::new(0.0, PI).unwrap(),
                VertexId(0),
                VertexId(1),
                (),
            ),
        ],
        loops: vec![BoundaryLoop {
            coedges: vec![
                Coedge {
                    edge: EdgeId(0),
                    reversed: false,
                },
                Coedge {
                    edge: EdgeId(2),
                    reversed: false,
                },
                Coedge {
                    edge: EdgeId(1),
                    reversed: true,
                },
                Coedge {
                    edge: EdgeId(2),
                    reversed: true,
                },
            ],
        }],
        faces: vec![Face {
            surface: Surface::sphere(Placement3::IDENTITY, 2.0).unwrap(),
            domain: ParameterDomain {
                u: ParameterRange::new(0.0, TAU).unwrap(),
                v: ParameterRange::new(-FRAC_PI_2, FRAC_PI_2).unwrap(),
            },
            sense: Sense::Forward,
            loops: vec![LoopId(0)],
            role: (),
        }],
        trims: vec![LoopTrims {
            loop_id: LoopId(0),
            curves: vec![
                line([0.0, -FRAC_PI_2], [TAU, -FRAC_PI_2]),
                line([TAU, -FRAC_PI_2], [TAU, FRAC_PI_2]),
                line([0.0, FRAC_PI_2], [TAU, FRAC_PI_2]),
                line([0.0, -FRAC_PI_2], [0.0, FRAC_PI_2]),
            ],
        }],
    };
    Body::try_from_parts(parts, &ValidationPolicy { max_gap: 1e-9 }).unwrap()
}

#[test]
fn collapsed_spherical_poles_do_not_create_extra_link_cycles_or_edges() {
    let body = sphere_with_poles();
    let report = body
        .validate_boundary(&BoundaryValidationPolicy::default())
        .unwrap();
    assert!(report.all_trims_checked());
    assert_eq!(report.shells[0].vertices, 2);
    assert_eq!(report.shells[0].regular_edges, 1);
    assert_eq!(report.shells[0].euler_characteristic, 2);
    assert!(matches!(
        body.validate_convex_solid(&BoundaryValidationPolicy::default()),
        Err(ConvexSolidError::UnsupportedFace { .. })
    ));
}

#[test]
fn legacy_domain_and_finite_chart_precision_are_checked_explicitly() {
    let mut body = cube([0.0; 3], 4.0);
    body.parts.faces[0].domain.u = ParameterRange::new(0.25, 0.75).unwrap();
    body.validate(&ValidationPolicy { max_gap: 1e-9 }).unwrap();
    assert!(matches!(
        body.validate_boundary(&BoundaryValidationPolicy::default()),
        Err(BoundaryValidationError::ChartDomain { .. })
    ));
    let body = cube([0.0; 3], 4.0);
    let report = body
        .validate_boundary(&BoundaryValidationPolicy {
            chart_separation: 1e-15,
            ..Default::default()
        })
        .unwrap();
    assert!(!report.all_trims_checked());
    assert!(
        report
            .face_trims
            .iter()
            .all(|status| *status == TrimValidation::Unsupported(UnsupportedTrim::NumericLimit))
    );
}

#[test]
fn overlapping_passages_preserve_manifold_links_under_permutation_and_later_edits() {
    use crate::machining::{
        BoreDepth, BoreStep, BoreTool, subtract_bore, subtract_parallel_passages,
    };
    let source = cube([-10.0, -10.0, 0.0], 20.0);
    let specs = [
        ([-2.0, 0.0, 0.0], 3.0),
        ([2.0, 0.0, 0.0], 3.0),
        ([7.0, 7.0, 0.0], 1.0),
        ([-2.0, 0.0, 0.0], 0.5),
    ];
    let overlap = 18.0 * libm::acos(2.0 / 3.0) - 2.0 * libm::sqrt(20.0);
    let expected = 19.0 * core::f64::consts::PI - overlap;
    for order in [[0, 1, 2, 3], [3, 2, 1, 0], [1, 3, 0, 2]] {
        for sign in [-1.0, 1.0] {
            let tools =
                order.map(|i| CylinderTool::new(specs[i].0, [0.0, 0.0, sign], specs[i].1).unwrap());
            let result =
                subtract_parallel_passages(&source, &tools, &MachiningPolicy::default()).unwrap();
            assert!((result.report.removed_section_area - expected).abs() < 1e-10);
            assert_eq!(result.report.opening_components, 2);
            let report = result
                .body
                .validate_boundary(&BoundaryValidationPolicy::default())
                .unwrap();
            assert_eq!(report.shells.len(), 1);
            assert_eq!(report.shells[0].euler_characteristic, -2);
            for face in &result.report.walls {
                assert!(matches!(
                    report.face_trims[face.index()],
                    TrimValidation::Certified(_)
                ));
            }
            // Independent arc parameterizations can round their shared
            // endpoint differently. Only certify the exact joins.
            for face in result.report.trimmed_faces {
                let body = &result.body;
                let cap = &body.faces()[face.index()];
                let id = *cap
                    .loops
                    .iter()
                    .find(|id| body.loops()[id.index()].coedges.len() == 2)
                    .unwrap();
                let ends = [0, 1].map(|i| {
                    let co = body.loops()[id.index()].coedges[i];
                    let arc = body
                        .trim_curve(id, i)
                        .cloned()
                        .or_else(|| {
                            inferred_planar_trim(&cap.surface, &body.edges()[co.edge.index()])
                        })
                        .unwrap();
                    [0., 1.].map(|t| arc.evaluate(if co.reversed { 1. - t } else { t }).unwrap())
                });
                let [[a, b], [c, d]] = ends;
                let expected = if a == d && b == c {
                    TrimValidation::Certified(TrimProof::PlanarEllipses)
                } else {
                    TrimValidation::Unsupported(UnsupportedTrim::SeparationUnresolved)
                };
                assert_eq!(report.face_trims[face.index()], expected, "{ends:?}");
            }
            let blind = BoreTool::new(
                [-7.0, -7.0, 0.0],
                [0.0, 0.0, 1.0],
                &[BoreStep {
                    radius: 1.0,
                    end: BoreDepth::ToDepth(5.0),
                }],
            )
            .unwrap();
            let next = subtract_bore(&result.body, &blind, &MachiningPolicy::default()).unwrap();
            assert_eq!(
                next.body
                    .validate_boundary(&BoundaryValidationPolicy::default())
                    .unwrap()
                    .shells[0]
                    .euler_characteristic,
                -2
            );
        }
    }
}

#[test]
fn legacy_native_line_crossing_near_a_corner_is_not_hidden_by_vertex_gap_slack() {
    let mut body = cube([0.0; 3], 1.0);
    let edge = body
        .edges()
        .iter()
        .position(|edge| {
            body.vertices()[edge.start.index()] == [0.0; 3]
                && body.vertices()[edge.end.index()] == [1.0, 0.0, 0.0]
        })
        .unwrap();
    let (curve, _) = body.parts.edges[edge].regular_mut().unwrap();
    *curve = Curve::line([-2e-10, 2e-10, 0.0], [1.0 + 2e-10, -2e-10, 0.0]).unwrap();
    let geometry = body.validate(&ValidationPolicy { max_gap: 1e-9 }).unwrap();
    assert!(geometry.max_gap > 2e-10);
    let report = body
        .validate_boundary(&BoundaryValidationPolicy::default())
        .unwrap();
    assert!(!report.all_trims_checked());
    assert!(
        report
            .face_trims
            .contains(&TrimValidation::Unsupported(UnsupportedTrim::NumericLimit))
    );
    assert!(matches!(
        body.validate_convex_solid(&BoundaryValidationPolicy::default()),
        Err(ConvexSolidError::UnsupportedFace { .. })
    ));
}

// Two cylinders meet along a wavy ring. Both walls share each
// authoritative 3D half-rim, traversed in opposite directions.
fn wavy_ring(peak: f64) -> Body {
    use crate::body::{LoopTrims, TrimCurve, VertexId};
    use core::f64::consts::{FRAC_1_SQRT_2, TAU};
    use exedra_curves::NurbsCurve;
    let mut p = crate::body::trims::tests::cylinder_parts();
    let u = ParameterRange::UNIT;
    let seam = |z, a, b| {
        Edge::new(
            Curve::line([2., 0., z], [0., 0., 1.5]).unwrap(),
            u,
            VertexId(a),
            VertexId(b),
            (),
        )
    };
    p.vertices.extend([[2., 0., 1.5], [-2., 0., 1.5]]);
    p.edges[2] = seam(0., 0, 2);
    p.edges.push(seam(1.5, 2, 1));
    let mut half = |sign: f64, h, a, b| {
        let points = [
            [1., 0., 1.5],
            [1., 1., h],
            [0., 1., 1.5],
            [-1., 1., h],
            [-1., 0., 1.5],
        ]
        .map(|[x, y, z]| [sign * 2. * x, sign * 2. * y, z]);
        let curve = Curve::nurbs(
            NurbsCurve::new(
                3,
                vec![0., 0., 0., 0.5, 0.5, 1., 1., 1.],
                points.to_vec(),
                Some(vec![1., FRAC_1_SQRT_2, 1., FRAC_1_SQRT_2, 1.]),
            )
            .unwrap(),
        )
        .unwrap();
        let trim = TrimCurve::from_revolved_nurbs(&p.faces[0].surface, &curve, u, 1e-9).unwrap();
        p.edges
            .push(Edge::new(curve, u, VertexId(a), VertexId(b), ()));
        trim
    };
    let first = half(1., 1.75, 2, 3);
    let second = half(-1., peak, 3, 2);
    let co = |edge, reversed| Coedge {
        edge: EdgeId(edge),
        reversed,
    };
    let line = |start, end| TrimCurve::Line { start, end };
    p.loops[0].coedges = vec![
        co(0, false),
        co(2, false),
        co(5, true),
        co(4, true),
        co(2, true),
    ];
    p.trims[0].curves = vec![
        line([0., 0.], [TAU, 0.]),
        line([TAU, 0.], [TAU, 1.5]),
        second.clone(),
        first.clone(),
        line([0., 0.], [0., 1.5]),
    ];
    p.loops.push(BoundaryLoop {
        coedges: vec![
            co(4, false),
            co(5, false),
            co(3, false),
            co(1, true),
            co(3, true),
        ],
    });
    p.trims.push(LoopTrims {
        loop_id: LoopId(3),
        curves: vec![
            first,
            second,
            line([TAU, 1.5], [TAU, 3.]),
            line([0., 3.], [TAU, 3.]),
            line([0., 1.5], [0., 3.]),
        ],
    });
    p.faces[0].domain.v = ParameterRange::new(0., peak.max(3.)).unwrap();
    p.faces.push(Face {
        loops: vec![LoopId(3)],
        ..p.faces[0].clone()
    });
    Body::try_from_parts(p, &ValidationPolicy { max_gap: 1e-9 }).unwrap()
}

#[test]
fn whole_height_bounds_check_both_uses_and_refuse_a_crossing_between_knots() {
    let report = wavy_ring(2.)
        .validate_boundary(&BoundaryValidationPolicy::default())
        .unwrap();
    assert!(report.all_trims_checked(), "{:?}", report.face_trims);
    assert_eq!(report.shells[0].euler_characteristic, 2);
    for i in [0, 3] {
        assert_eq!(
            report.face_trims[i],
            TrimValidation::Certified(TrimProof::CylindricalGraphs)
        );
    }
    // Identical knot heights, but one intermediate point rises above
    // the upper cap. A separation proof cannot use only knot values.
    let crossing = wavy_ring(6.)
        .validate_boundary(&BoundaryValidationPolicy::default())
        .unwrap();
    assert_eq!(
        crossing.face_trims[3],
        TrimValidation::Unsupported(UnsupportedTrim::SeparationUnresolved)
    );
}

#[test]
fn wavy_rim_samples_are_shared_and_stay_on_the_source_curve() {
    use crate::realize::RealizationPolicy;
    let body = wavy_ring(2.);
    let mut previous = 0;
    for tolerance in [0.05, 0.005] {
        let result = body
            .realize(
                Placement3::IDENTITY,
                &RealizationPolicy {
                    tolerance,
                    ..RealizationPolicy::default()
                },
            )
            .unwrap();
        assert!(result.report.within_tolerance(), "{:?}", result.report);
        assert!(result.mesh.boundary_loops().unwrap().is_empty());
        assert_eq!(result.report.work.trim_refinement_batches, 0);
        let mut owners = alloc::collections::BTreeMap::new();
        for &(triangle, owner) in &result.mesh_faces {
            for h in result.mesh.face_loop(triangle) {
                let pair = (
                    result.mesh.from_vertex(h).unwrap(),
                    result.mesh.to_vertex(h).unwrap(),
                );
                owners.insert(pair, owner);
            }
        }
        let mut samples = 0;
        for edge in [EdgeId(4), EdgeId(5)] {
            let chain = result.edge_chains.get(edge).unwrap();
            let (curve, range) = body.edges()[edge.index()].regular().unwrap();
            samples += chain.len() - 1;
            assert_eq!((chain.len() - 1) % 2, 0);
            for pair in chain.windows(2) {
                assert_eq!(owners[&(pair[0], pair[1])], FaceId(3));
                assert_eq!(owners[&(pair[1], pair[0])], FaceId(0));
            }
            for (i, &vertex) in chain.iter().enumerate() {
                let p = result.mesh.vertex_position(vertex).unwrap().map(f64::from);
                let t = range.at(i as f64 / (chain.len() - 1) as f64).unwrap();
                let q = curve.evaluate(t).unwrap().point;
                assert!(
                    exedra_math::norm(exedra_math::sub(p, q))
                        <= result.report.max_vertex_displacement + 1e-12
                );
            }
        }
        assert!(samples < 400);
        assert!(samples > previous);
        previous = samples;
    }
}

#[test]
fn inspection_keeps_independent_faults_in_native_order() {
    let mut body = cube([0.; 3], 4.);
    body.parts.faces.pop();
    for i in [0, 3] {
        body.parts.faces[i].domain.u = ParameterRange::new(0.25, 0.75).unwrap();
    }
    let policy = BoundaryValidationPolicy::default();
    let before = body.clone();
    let report = body.inspect_boundary(&policy).unwrap();
    assert_eq!(report.status(), BoundaryStatus::Invalid);
    assert!(report.shells.is_empty());
    assert_eq!(report.violations.len(), 6);
    assert_eq!(
        body.validate_boundary(&policy),
        Err(report.violations[0].clone())
    );
    let mut previous = None;
    for issue in &report.violations[..4] {
        let BoundaryValidationError::EdgeIncidence { edge, uses } = issue else {
            panic!("{issue}")
        };
        assert_eq!(uses[0] + uses[1], 1);
        assert!(previous.is_none_or(|i| edge.index() > i));
        previous = Some(edge.index());
    }
    for (issue, i) in report.violations[4..].iter().zip([0, 3]) {
        assert!(
            matches!(issue, BoundaryValidationError::ChartDomain { face, .. } if face.index() == i)
        );
    }
    let polygon = Some(TrimValidation::Certified(TrimProof::Polygon));
    assert_eq!(report.face_trims, [None, polygon, polygon, None, polygon]);
    assert_eq!(body, before);
    assert_eq!(body.inspect_boundary(&policy).unwrap(), report);
    let unresolved = body
        .inspect_boundary(&BoundaryValidationPolicy {
            chart_separation: 1e-15,
            ..policy
        })
        .unwrap();
    assert_eq!(unresolved.status(), BoundaryStatus::Invalid);
    assert!(
        unresolved
            .face_trims
            .contains(&Some(TrimValidation::Unsupported(
                UnsupportedTrim::NumericLimit
            )))
    );
}

#[test]
fn inspection_distinguishes_unknown_arrangements_and_work_refusals() {
    let body = cube([0.; 3], 4.);
    let policy = BoundaryValidationPolicy::default();
    let checked = body.validate_boundary(&policy).unwrap();
    let report = body.inspect_boundary(&policy).unwrap();
    assert_eq!(report.status(), BoundaryStatus::Verified);
    assert_eq!(report.geometry, checked.geometry);
    assert_eq!(report.shells, checked.shells);
    assert_eq!(report.pair_test_bound, checked.pair_test_bound);
    assert!(
        report
            .face_trims
            .into_iter()
            .eq(checked.face_trims.into_iter().map(Some))
    );
    let strict = BoundaryValidationPolicy {
        chart_separation: 1e-15,
        ..policy
    };
    let report = body.inspect_boundary(&strict).unwrap();
    assert_eq!(report.status(), BoundaryStatus::Unverified);
    assert!(report.violations.is_empty());
    assert!(
        report
            .face_trims
            .iter()
            .all(|t| *t == Some(TrimValidation::Unsupported(UnsupportedTrim::NumericLimit)))
    );
    for policy in [
        BoundaryValidationPolicy {
            max_pair_tests: 1,
            ..policy
        },
        BoundaryValidationPolicy {
            max_coedges: 1,
            ..policy
        },
        BoundaryValidationPolicy {
            max_gap: -1.,
            ..policy
        },
    ] {
        assert_eq!(
            body.inspect_boundary(&policy).unwrap_err(),
            body.validate_boundary(&policy).unwrap_err()
        );
    }
    assert_eq!(
        Body::<(), ()>::default()
            .inspect_boundary(&policy)
            .unwrap()
            .status(),
        BoundaryStatus::Invalid
    );
}

mod contacts;
mod sections;

#[test]
fn a_smooth_spline_can_cross_a_line_between_its_knots() {
    use crate::geometry::NurbsCurve;
    let mut body = double_face(vec![[0., 0.], [2., 0.], [2., 1.], [0., 1.]], vec![]);
    let (curve, _) = body.parts.edges[0].regular_mut().unwrap();
    *curve = Curve::nurbs(
        NurbsCurve::new(
            3,
            vec![0., 0., 0., 0.5, 1., 1., 1.],
            vec![[0., 0., 0.], [0.5, 1.5, 0.], [1.5, 1.5, 0.], [2., 0., 0.]],
            None,
        )
        .unwrap(),
    )
    .unwrap();
    // Both spans cross the top edge on their way to the shared peak.
    let inspect = |limit| {
        body.validate_boundary(&BoundaryValidationPolicy {
            max_pair_tests: limit,
            ..Default::default()
        })
    };
    assert!(matches!(
        inspect(49),
        Err(BoundaryValidationError::WorkLimit {
            required: Some(50),
            ..
        })
    ));
    assert!(matches!(
        inspect(50),
        Err(BoundaryValidationError::PolygonArrangement {
            error: exedra_curves::profile::ProfileError::Contact { .. },
            ..
        })
    ));
}

#[test]
fn whole_hull_separation_precedes_bezier_subdivision_without_hiding_crossings() {
    use crate::geometry::NurbsCurve;
    let inspect = |height| {
        let mut b = double_face(vec![[0., 0.], [2., 0.], [2., 1.], [0., 1.]], vec![]);
        let (curve, _) = b.parts.edges[0].regular_mut().unwrap();
        *curve = Curve::nurbs(
            NurbsCurve::new(
                3,
                vec![0., 0., 0., 1., 1., 1.],
                vec![[0., 0., 0.], [1., height, 0.], [2., 0., 0.]],
                None,
            )
            .unwrap(),
        )
        .unwrap();
        b.validate_boundary(&BoundaryValidationPolicy::default())
    };
    // The control triangle clears the opposite side.
    assert_eq!(
        inspect(0.25).unwrap().face_trims,
        [TrimValidation::Certified(TrimProof::SeparatedHulls); 2]
    );
    // The hull reaches through y=1, but the curve peaks at y=0.75.
    assert_eq!(
        inspect(1.5).unwrap().face_trims,
        [TrimValidation::Certified(TrimProof::PlanarBezier); 2]
    );
    // A peak of 1.5 crosses the opposite edge twice.
    assert!(matches!(
        inspect(3.),
        Err(BoundaryValidationError::PolygonArrangement {
            error: exedra_curves::profile::ProfileError::Contact { .. },
            ..
        })
    ));
    // A tangent has no isolated transverse root.
    assert_eq!(
        inspect(2.).unwrap().face_trims,
        [TrimValidation::Unsupported(UnsupportedTrim::SeparationUnresolved); 2]
    );
}
