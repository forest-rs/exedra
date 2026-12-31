// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;
use crate::geometry::{NurbsCurve, ParameterRange};
use alloc::vec;
use core::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, TAU};
use exedra_math::Placement3;

#[test]
fn diagonal_rails_can_exclude_a_vertex_before_sampling() {
    let rail = |middle| {
        Curve::nurbs(
            NurbsCurve::new(
                3,
                vec![0., 0., 0., 1., 1., 1.],
                vec![[0.; 3], middle, [1., 1., 0.]],
                None,
            )
            .unwrap(),
        )
        .unwrap()
    };
    // Inside the bounding box, well off the straight diagonal. The
    // allowance covers the hull tests but cannot buy a curve evaluation.
    let p = [0.25, 0.75, 0.];
    let straight = rail([0.5, 0.5, 0.]);
    let project = |curve, tol, limit| {
        split::project(
            curve,
            p,
            tol,
            &mut Work::new(&mut SourceBudget::new(16, limit)),
        )
    };
    assert_eq!(project(&straight, 0.01, 16), Ok(None));
    assert_eq!(project(&straight, 0.4, 16), Err(Error::Limit));

    // The same chord can bound a bowed curve through the vertex. All
    // active controls must lie beyond the separating plane to skip it.
    let bowed = rail([0., 1., 0.]);
    assert_eq!(project(&bowed, 0.01, 10_000), Ok(Some(0.5)));
}

fn rim(i: u32, reversed: bool) -> BoundaryLoop {
    BoundaryLoop {
        coedges: vec![Coedge {
            edge: EdgeId(i),
            reversed,
        }],
    }
}

// A periodic strip with a triangular cross-section. The middle row
// changes the interior of the seam without changing either rim.
fn strip(seam: f64, top: f64) -> NurbsSurface {
    let mut points = vec![];
    for (i, [x, y]) in [[1., 0.], [0., 1.], [-1., -1.], [1., 0.]]
        .into_iter()
        .enumerate()
    {
        points.extend([
            [x, y, 0.],
            [x, y, if i == 3 { seam } else { 1. }],
            [x * top, y * top, 2.],
        ]);
    }
    NurbsSurface::new(
        [2, 3],
        [vec![0., 0., 1., 2., 3., 3.], vec![0., 0., 0., 1., 1., 1.]],
        points,
        None,
    )
    .unwrap()
}

fn closed(c: NurbsCurve, i: u32) -> Edge {
    let [a, b] = c.domain();
    Edge::new(
        Curve::nurbs(c).unwrap(),
        ParameterRange::new(a, b).unwrap(),
        VertexId(i),
        VertexId(i),
        (),
    )
}

#[test]
fn closed_rims_require_opposite_traversals_and_an_entire_matching_seam() {
    let net = strip(1., 1.);
    let edges = [
        closed(net.iso_v(0.).unwrap(), 0),
        closed(net.iso_v(1.).unwrap(), 1),
    ];
    let check = |s: &NurbsSurface, loops: &[BoundaryLoop]| {
        validate_spline_boundary(
            s,
            Sense::Forward,
            &[[1., 0., 0.], [1., 0., 2.]],
            &edges,
            loops,
            &BoundaryValidationPolicy::default(),
        )
    };
    let rims = [rim(1, true), rim(0, false)];
    let report = check(&net, &rims).unwrap();
    use SplineSide::{Edge as Use, Seam};
    assert_eq!(
        report.sides,
        [Use(rims[1].coedges[0]), Seam, Use(rims[0].coedges[0]), Seam]
    );
    assert_eq!(check(&strip(1.1, 1.), &rims), Err(Error::Closure));
    assert_eq!(
        check(&net, &[rim(1, false), rim(0, false)]),
        Err(Error::Correspondence(EdgeId(1)))
    );
    assert_eq!(
        check(&net, &[rim(0, false), rim(0, false)]),
        Err(Error::Edge(EdgeId(0)))
    );
    assert_eq!(check(&net, &[rim(0, false)]), Err(Error::Closure));
}

#[test]
fn a_pole_requires_the_interior_controls_to_collapse_too() {
    let net = strip(1., 0.);
    let edges = [closed(net.iso_v(0.).unwrap(), 0)];
    let check = |s: &NurbsSurface| {
        validate_spline_boundary(
            s,
            Sense::Reverse,
            &[[1., 0., 0.]],
            &edges,
            &[rim(0, true)],
            &BoundaryValidationPolicy::default(),
        )
    };
    assert_eq!(check(&net).unwrap().sides[2], SplineSide::Pole);
    let mut points = net.points().to_vec();
    points[5][1] = 0.1;
    let bad =
        NurbsSurface::new(net.orders(), net.knots().map(<[f64]>::to_vec), points, None).unwrap();
    assert_eq!(check(&bad), Err(Error::Closure));
}

#[test]
fn same_endpoints_do_not_prove_the_plane_radius_or_direction_of_an_arc() {
    for minor in [1., 2.] {
        let side = |y, z| {
            Curve::nurbs(
                NurbsCurve::new(
                    3,
                    vec![0., 0., 0., 1., 1., 1.],
                    vec![[2., 0., 0.], [2., y, z], [0., minor, 0.]],
                    Some(vec![1., FRAC_1_SQRT_2, 1.]),
                )
                .unwrap(),
            )
            .unwrap()
        };
        let edge = if minor == 2. {
            Curve::circle(Placement3::IDENTITY, 2.)
        } else {
            Curve::ellipse(Placement3::IDENTITY, 2., minor)
        }
        .unwrap();
        let check = |s: &Curve, reverse| {
            gap::edge(
                s,
                reverse,
                &edge,
                ParameterRange::new(0., FRAC_PI_2).unwrap(),
                [[2., 0., 0.], [0., minor, 0.]],
                1e-9,
                &mut Work::new(&mut SourceBudget::new(1_000_000, 1_000_000)),
            )
            .unwrap()
            .is_some_and(|g| g <= 1e-9)
        };
        assert!(check(&side(minor, 0.), false));
        assert!(!check(&side(minor, 0.1), false));
        assert!(!check(&side(minor * 1.1, 0.), false));
        assert!(!check(&side(minor, 0.), true));
    }
}

#[test]
fn arc_across_the_angle_cut_keeps_the_bounded_branch() {
    let side = Curve::nurbs(
        NurbsCurve::new(
            3,
            vec![0., 0., 0., 1., 1., 1.],
            vec![[0., -1., 0.], [1., -1., 0.], [1., 0., 0.]],
            Some(vec![1., FRAC_1_SQRT_2, 1.]),
        )
        .unwrap(),
    )
    .unwrap();
    let circle = Curve::circle(Placement3::IDENTITY, 1.).unwrap();
    let check = |end| {
        gap::edge(
            &side,
            false,
            &circle,
            ParameterRange::new(TAU - FRAC_PI_2, end).unwrap(),
            ends(&side),
            1e-9,
            &mut Work::new(&mut SourceBudget::new(1_000_000, 1_000_000)),
        )
        .unwrap()
    };
    assert!(check(TAU).unwrap() < 1e-9);
    assert!(check(2. * TAU).is_none());
}

#[test]
fn a_different_parameter_speed_can_match_without_moving_an_endpoint() {
    let side = Curve::nurbs(
        NurbsCurve::new(
            2,
            vec![0., 0., 0.25, 1., 1.],
            vec![[0.; 3], [1.; 3], [2.; 3]],
            None,
        )
        .unwrap(),
    )
    .unwrap();
    let edge = Curve::nurbs(
        NurbsCurve::new(2, vec![0., 0., 1., 1.], vec![[0.; 3], [2.; 3]], None).unwrap(),
    )
    .unwrap();
    let check = |work: &mut Work<'_>| {
        gap::edge(
            &side,
            false,
            &edge,
            ParameterRange::UNIT,
            ends(&side),
            1e-9,
            work,
        )
    };
    assert!(
        check(&mut Work::new(&mut SourceBudget::new(1_000_000, 1_000_000)))
            .unwrap()
            .unwrap()
            < 1e-9
    );
    assert_eq!(
        check(&mut Work::new(&mut SourceBudget::new(1, 1))),
        Err(Error::Limit)
    );
}

#[test]
fn multiple_cuts_require_monotone_coverage_and_distinct_vertices() {
    let net = NurbsSurface::new(
        [2, 2],
        [vec![0., 0., 3., 3.], vec![0., 0., 1., 1.]],
        vec![[0., 0., 0.], [0., 1., 0.], [3., 0., 0.], [3., 1., 0.]],
        None,
    )
    .unwrap();
    let check = |a, b, policy: &BoundaryValidationPolicy| {
        let points = [[0., 0., 0.], a, b, [3., 0., 0.], [3., 1., 0.], [0., 1., 0.]];
        let mut edges = vec![];
        let mut coedges = vec![];
        for i in 0..6 {
            let j = (i + 1) % 6;
            let line = Curve::line(points[i], exedra_math::sub(points[j], points[i])).unwrap();
            let id = crate::usize_to_u32(i);
            edges.push(Edge::new(
                line,
                ParameterRange::UNIT,
                VertexId(id),
                VertexId(crate::usize_to_u32(j)),
                (),
            ));
            coedges.push(Coedge {
                edge: EdgeId(id),
                reversed: false,
            });
        }
        validate_spline_boundary(
            &net,
            Sense::Forward,
            &points,
            &edges,
            &[BoundaryLoop { coedges }],
            policy,
        )
    };
    let policy = BoundaryValidationPolicy::default();
    let a = [1., 0., 0.];
    let b = [2., 0., 0.];
    let boundary = check(a, b, &policy).unwrap();
    let SplineSide::Split(parts) = &boundary.sides[0] else {
        panic!()
    };
    assert_eq!(parts.len(), 3);
    for (part, expected) in parts.iter().zip([[0., 1.], [1., 2.], [2., 3.]]) {
        assert_eq!(part.parameters, expected);
    }
    assert_eq!(check(b, a, &policy), Err(Error::Corners(EdgeId(1))));
    assert_eq!(
        check([1., 0.1, 0.], b, &policy),
        Err(Error::Corners(EdgeId(0)))
    );
    assert_eq!(
        check([1e-11, 0., 0.], b, &policy),
        Err(Error::Corners(EdgeId(1)))
    );
    assert_eq!(
        check(
            a,
            b,
            &BoundaryValidationPolicy {
                max_coedges: 5,
                ..policy
            }
        ),
        Err(Error::Limit)
    );
    assert_eq!(
        check(
            a,
            b,
            &BoundaryValidationPolicy {
                max_pair_tests: 1000,
                ..policy
            }
        ),
        Err(Error::Limit)
    );
}

#[test]
fn circle_gap_accounts_for_radial_axial_and_angular_offsets() {
    let circle = Curve::circle(Placement3::IDENTITY, 1.).unwrap();
    let range = ParameterRange::new(0.003, FRAC_PI_2).unwrap();
    let check = |z| {
        let r = 1.006;
        let side = Curve::nurbs(
            NurbsCurve::new(
                3,
                vec![0., 0., 0., 1., 1., 1.],
                vec![[r, 0., z], [r, r, z], [0., r, z]],
                Some(vec![1., FRAC_1_SQRT_2, 1.]),
            )
            .unwrap(),
        )
        .unwrap();
        let vertices = range.bounds().map(|t| circle.evaluate(t).unwrap().point);
        gap::edge(
            &side,
            false,
            &circle,
            range,
            vertices,
            0.01,
            &mut Work::new(&mut SourceBudget::new(1_000_000, 1_000_000)),
        )
        .unwrap()
        .unwrap()
    };
    // At the start, the entire angular offset contributes to the distance.
    let start = circle.evaluate(0.003).unwrap().point;
    let actual = libm::sqrt(exedra_math::distance_squared(start, [1.006, 0., 0.006]));
    let bound = check(0.006);
    assert!(actual <= bound && bound < 0.01, "{actual} vs {bound}");
    assert!(check(0.009) > 0.01);
}

fn quadrilateral(net: NurbsSurface, vertices: Vec<Point>) -> crate::body::BodyParts {
    use crate::{
        body::{BodyParts, Face, LoopId},
        geometry::{ParameterDomain, Surface},
    };
    let [u, v] = net
        .domain()
        .map(|[a, b]| ParameterRange::new(a, b).unwrap());
    let edges = (0..4)
        .map(|i| {
            let j = (i + 1) % 4;
            let a = vertices[i as usize];
            let b = vertices[j as usize];
            Edge::new(
                Curve::line(a, core::array::from_fn(|k| b[k] - a[k])).unwrap(),
                ParameterRange::UNIT,
                VertexId(i),
                VertexId(j),
                (),
            )
        })
        .collect();
    BodyParts {
        vertices,
        edges,
        loops: vec![BoundaryLoop {
            coedges: (0..4)
                .map(|i| Coedge {
                    edge: EdgeId(i),
                    reversed: false,
                })
                .collect(),
        }],
        faces: vec![Face {
            surface: Surface::spline(net),
            domain: ParameterDomain { u, v },
            sense: Sense::Forward,
            loops: vec![LoopId(0)],
            role: (),
        }],
        ..BodyParts::default()
    }
}

#[test]
fn matching_corners_do_not_require_the_edge_to_follow_a_rail() {
    use crate::{
        body::{Body, ValidationPolicy},
        validation::{TrimProof, TrimValidation},
    };
    let net = NurbsSurface::new(
        [2, 2],
        core::array::from_fn(|_| vec![0., 0., 1., 1.]),
        vec![[0., 0., 0.], [0., 1., 0.], [1., 0., 0.], [1., 1., 0.]],
        None,
    )
    .unwrap();
    let mut parts = quadrilateral(
        net,
        vec![[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.]],
    );
    let max_gap = 1e-3;
    let mut build = |mid| {
        let curve = NurbsCurve::new(
            3,
            vec![0., 0., 0., 1., 1., 1.],
            vec![parts.vertices[0], mid, parts.vertices[1]],
            None,
        )
        .unwrap();
        parts.edges[0] = Edge::new(
            Curve::nurbs(curve).unwrap(),
            ParameterRange::UNIT,
            VertexId(0),
            VertexId(1),
            (),
        );
        Body::try_from_parts(parts.clone(), &ValidationPolicy { max_gap })
    };
    let body = build([0.5, 0.25, 0.]).unwrap();
    assert_eq!(
        body.inspect_boundary(&BoundaryValidationPolicy {
            max_gap,
            ..Default::default()
        })
        .unwrap()
        .face_trims,
        [Some(TrimValidation::Certified(TrimProof::Polygon))]
    );
    assert!(build([0.5, -0.25, 0.]).is_err());
    assert!(build([0.5, 0.25, 0.25]).is_err());
}

#[test]
fn body_requires_a_regular_interior_and_the_full_domain() {
    use crate::{
        body::{Body, BodyError, FaceId, ValidationPolicy},
        geometry::Surface,
    };
    let make = |middle: f64| {
        let mut points = vec![];
        for x in [0., 0.5, 1.] {
            for y in [0., 0.5, 1.] {
                points.push([if x == 0.5 && y == 0.5 { middle } else { x }, y, 0.]);
            }
        }
        NurbsSurface::new(
            [3, 3],
            core::array::from_fn(|_| vec![0., 0., 0., 1., 1., 1.]),
            points,
            None,
        )
        .unwrap()
    };
    let net = make(0.5);
    let vertices = vec![[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.]];
    let mut parts = quadrilateral(net, vertices);
    let policy = ValidationPolicy { max_gap: 1e-9 };
    let body = Body::try_from_parts(parts.clone(), &policy).unwrap();
    let e = body.faces()[0].surface.evaluate([0.25, 0.75]).unwrap();
    assert_eq!(e.normal, [0., 0., 1.]);
    assert_eq!(e.point, [0.25, 0.75, 0.]);
    assert_eq!(body.validate(&policy).unwrap().coedges, 4);
    let limit = Body::try_from_parts_with_source_work(parts.clone(), &policy, 0).unwrap_err();
    assert!(matches!(
        limit,
        BodyError::SourceBudget {
            face: FaceId(0),
            edge: None,
            resource: "source proof work",
            required: 1..,
            maximum: 0,
        }
    ));
    let limited = BoundaryValidationPolicy {
        max_source_work: 0,
        ..Default::default()
    };
    assert_eq!(
        body.inspect_boundary(&limited).unwrap_err(),
        crate::validation::BoundaryValidationError::Geometry(limit)
    );
    assert_eq!(
        body.validate_boundary(&limited).unwrap_err(),
        crate::validation::BoundaryValidationError::Geometry(limit)
    );
    let display = crate::realize::RealizationPolicy {
        max_source_work: 0,
        ..Default::default()
    };
    assert!(
        matches!(body.realize(Placement3::IDENTITY,&display),Err(crate::realize::RealizationError::Boundary(e)) if e==limit)
    );
    let mut budget = SourceBudget::new(8, 1_000_000);
    assert!(matches!(
        body.validate_with_source_budget(&policy, &mut budget),
        Err(BodyError::SourceBudget {
            face: FaceId(0),
            edge: None,
            resource: "source controls",
            maximum: 8,
            ..
        })
    ));
    parts.faces[0].domain.u = ParameterRange::new(0., 0.5).unwrap();
    assert!(matches!(
        Body::try_from_parts(parts.clone(), &policy),
        Err(BodyError::SplineBoundary {
            error: Error::Input,
            ..
        })
    ));
    parts.faces[0].domain.u = ParameterRange::UNIT;
    // The outline still agrees, but the U derivative changes sign.
    parts.faces[0].surface = Surface::spline(make(3.));
    assert!(matches!(
        Body::try_from_parts(parts, &policy),
        Err(BodyError::NonRegularSurface { face: FaceId(0) })
    ));
}

#[test]
fn relaxing_the_gap_keeps_the_same_parameter_correspondence() {
    // Same unit segment, traversed as x = 0.1t + 0.9t² and x = t.
    // Stopping a projection at the first acceptable point made the
    // looser tolerance choose a worse split and exhaust the depth limit.
    let side = Curve::nurbs(
        NurbsCurve::new(
            3,
            vec![0., 0., 0., 1., 1., 1.],
            vec![[0.; 3], [0.05, 0., 0.], [1., 0., 0.]],
            None,
        )
        .unwrap(),
    )
    .unwrap();
    let edge = Curve::nurbs(
        NurbsCurve::new(2, vec![0., 0., 1., 1.], vec![[0.; 3], [1., 0., 0.]], None).unwrap(),
    )
    .unwrap();
    for tol in [0.00091, 0.00092] {
        let bound = gap::edge(
            &side,
            false,
            &edge,
            ParameterRange::UNIT,
            ends(&side),
            tol,
            &mut Work::new(&mut SourceBudget::new(1_000_000, 1_000_000)),
        )
        .unwrap()
        .unwrap();
        assert!(bound <= tol, "{bound} exceeds {tol}");
    }
}

// The bottom cut follows the natural boundary for one edge, then curves
// across the interior. The top is a single oblique cut. Transposing the
// chart flips face sense without changing the source cycle.
#[test]
fn transverse_graphs_retain_each_use_and_check_between_vertices() {
    use crate::body::{Body, BodyParts, Face, LoopId, ValidationPolicy};
    use crate::geometry::{ParameterDomain, Surface};
    use crate::validation::{TrimProof, TrimValidation, UnsupportedTrim};
    let vertices = vec![
        [0., 0., 0.],
        [0.25, 0., 0.],
        [1., 0.2, 0.],
        [1., 0.9, 0.],
        [0., 0.8, 0.],
    ];
    let make = |transpose: bool, control: Point| {
        let positions = [[0.; 3], [0., 1., 0.], [1., 0., 0.], [1., 1., 0.]];
        let net = NurbsSurface::new(
            [2, 2],
            [vec![0., 0., 1., 1.], vec![0., 0., 1., 1.]],
            positions
                .map(|[x, y, z]| if transpose { [y, x, z] } else { [x, y, z] })
                .to_vec(),
            None,
        )
        .unwrap();
        let mut edges = vec![];
        let mut coedges = vec![];
        for i in 0..5_u32 {
            let j = (i + 1) % 5;
            let (a, b) = if i == 1 { (j, i) } else { (i, j) };
            let (p, q) = (vertices[a as usize], vertices[b as usize]);
            let curve = if i == 1 {
                Curve::nurbs(
                    NurbsCurve::new(3, vec![0., 0., 0., 1., 1., 1.], vec![p, control, q], None)
                        .unwrap(),
                )
                .unwrap()
            } else {
                Curve::line(p, exedra_math::sub(q, p)).unwrap()
            };
            edges.push(Edge::new(
                curve,
                ParameterRange::UNIT,
                VertexId(a),
                VertexId(b),
                (),
            ));
            coedges.push(Coedge {
                edge: EdgeId(i),
                reversed: i == 1,
            });
        }
        coedges.rotate_left(3);
        BodyParts {
            vertices: vertices.clone(),
            edges,
            loops: vec![BoundaryLoop { coedges }],
            faces: vec![Face {
                surface: Surface::spline(net),
                domain: ParameterDomain {
                    u: ParameterRange::UNIT,
                    v: ParameterRange::UNIT,
                },
                sense: if transpose {
                    Sense::Reverse
                } else {
                    Sense::Forward
                },
                loops: vec![LoopId(0)],
                role: (),
            }],
            ..BodyParts::default()
        }
    };
    let policy = BoundaryValidationPolicy {
        max_gap: 1e-4,
        ..Default::default()
    };
    let check = |parts: &BodyParts<(), ()>| {
        let Surface::Spline(net) = &parts.faces[0].surface else {
            unreachable!()
        };
        validate_spline_boundary(
            net,
            parts.faces[0].sense,
            &parts.vertices,
            &parts.edges,
            &parts.loops,
            &policy,
        )
    };
    for transpose in [false, true] {
        let parts = make(transpose, [0.625, 0., 0.]);
        let boundary = check(&parts).unwrap();
        let low = if transpose { 3 } else { 0 };
        let SplineSide::Graph(traces) = &boundary.sides[low] else {
            panic!()
        };
        assert_eq!(traces.len(), 2);
        assert_eq!(traces[0].coedge.edge, EdgeId(0));
        assert!(traces[1].coedge.reversed);
        let samples = &traces[1].samples;
        assert!(samples.len() > 2);
        assert_eq!(samples[0].uv, traces[0].samples.last().unwrap().uv);
        assert_eq!(samples[0].fraction, 0.);
        assert_eq!(samples.last().unwrap().fraction, 1.);
        assert!(samples.windows(2).all(|s| s[0].fraction < s[1].fraction
            && s[0].uv[usize::from(transpose)] < s[1].uv[usize::from(transpose)]));
        // Both transverse graphs can extend beyond a rail. On the left
        // the straight top rises by 0.1. On the right the curved bottom
        // departs faster than its endpoint chord suggests.
        let Surface::Spline(net) = &parts.faces[0].surface else {
            unreachable!()
        };
        let factor = |net: &NurbsSurface, i: usize| {
            let SplineSide::Split(spans) = &boundary.sides[i] else {
                panic!()
            };
            assert_eq!(spans.len(), 1);
            boundary.rail_factor(net, i, spans[0].parameters).unwrap()
        };
        let left = if transpose { 0 } else { 3 };
        assert!((factor(net, left) - 1.2).abs() < 1e-12);
        assert!(factor(net, left ^ 2) > 1. + 2. * 0.2 / 0.75);
        // Weight variation affects both the transverse parameter
        // bound and the speed along the rail.
        let weighted = NurbsSurface::new(
            net.orders(),
            net.knots().map(<[f64]>::to_vec),
            net.points().to_vec(),
            Some(vec![1., 2., 1., 1.]),
        )
        .unwrap();
        assert!((factor(&weighted, left) - 1.8).abs() < 1e-12);

        let body = Body::try_from_parts(
            parts,
            &ValidationPolicy {
                max_gap: policy.max_gap,
            },
        )
        .unwrap();
        let inspect = |chart_separation| {
            body.inspect_boundary(&BoundaryValidationPolicy {
                chart_separation,
                ..policy
            })
            .unwrap()
            .face_trims[0]
        };
        assert_eq!(
            inspect(0.5),
            Some(TrimValidation::Certified(TrimProof::SplineStrip))
        );
        assert_eq!(
            inspect(0.61),
            Some(TrimValidation::Unsupported(
                UnsupportedTrim::SeparationUnresolved
            ))
        );
        assert_eq!(
            check(&make(transpose, [0.625, 0., 0.01])),
            Err(Error::Correspondence(EdgeId(1)))
        );
        // Both ends are ordered, but this edge bulges through the opposite graph.
        assert_eq!(
            check(&make(transpose, [0.625, 1.7, 0.])),
            Err(Error::Layout)
        );
    }
}

#[test]
fn transverse_conics_pay_for_the_whole_arc_in_both_directions() {
    let net = NurbsSurface::new(
        [2, 2],
        [vec![0., 0., 1., 1.], vec![0., 0., 1., 1.]],
        vec![[0., 0., 0.], [0., 1., 0.], [2., 0., 0.], [2., 1., 0.]],
        None,
    )
    .unwrap();
    let vertices = [[2., 0., 0.], [0., 1., 0.]];
    let check = |reversed, end, work| {
        let edge = Edge::new(
            Curve::ellipse(Placement3::IDENTITY, 2., 1.).unwrap(),
            ParameterRange::new(0., end).unwrap(),
            VertexId(0),
            VertexId(1),
            (),
        );
        let mut uv = [[1., 0.], [0., 1.]];
        if reversed {
            uv.reverse();
        }
        trace::trace(
            &net,
            Coedge {
                edge: EdgeId(0),
                reversed,
            },
            &edge,
            &vertices,
            uv,
            Some(0),
            0.001,
            &mut Work::new(&mut SourceBudget::new(4096, work)),
        )
    };
    for reversed in [true, false] {
        let (trace, bound) = check(reversed, FRAC_PI_2, 1_000_000).unwrap();
        assert!(bound <= 0.001);
        assert!(trace.samples.len() > 8);
        for w in trace.samples.windows(2) {
            let t = w[0].fraction.midpoint(w[1].fraction);
            let angle = if reversed { 1. - t } else { t } * FRAC_PI_2;
            let uv = core::array::from_fn(|k| w[0].uv[k].midpoint(w[1].uv[k]));
            assert!(
                distance(
                    net.evaluation(uv).unwrap().point,
                    [2. * libm::cos(angle), libm::sin(angle), 0.]
                )
                .unwrap()
                    <= bound
            );
        }
        assert!(check(reversed, FRAC_PI_2 + TAU, 1_000_000).is_err());
        assert_eq!(check(reversed, FRAC_PI_2, 100), Err(Error::Limit));
    }
}

// On z = xy each straight chart segment lifts to a quadratic.
// Neither loop follows the rectangle or a pair of natural rails.
#[test]
fn interior_loops_on_a_saddle_keep_their_shared_chains_and_winding() {
    use crate::{
        body::{Body, BodyParts, Face, LoopId, ValidationPolicy},
        geometry::{ParameterDomain, Surface},
        validation::{BoundaryValidationError, TrimProof, TrimValidation},
    };
    let mut parts = BodyParts::default();
    for (index, ring) in [
        [[0.1, 0.1], [0.9, 0.2], [0.8, 0.9], [0.2, 0.8]],
        [[0.4, 0.4], [0.4, 0.6], [0.6, 0.6], [0.6, 0.4]],
    ]
    .iter()
    .enumerate()
    {
        let mut coedges = vec![];
        for i in 0..4 {
            let id = |j| crate::usize_to_u32(4 * index + j);
            let j = (i + 1) % 4;
            let [x, y] = ring[i];
            let [u, v] = ring[j];
            let p = [x, y, x * y];
            let q = [u, v, u * v];
            parts.vertices.push(p);
            let mid = [(x + u) * 0.5, (y + v) * 0.5, (x * v + y * u) * 0.5];
            let curve =
                NurbsCurve::new(3, vec![0., 0., 0., 1., 1., 1.], vec![p, mid, q], None).unwrap();
            parts.edges.push(Edge::new(
                Curve::nurbs(curve).unwrap(),
                ParameterRange::UNIT,
                VertexId(id(i)),
                VertexId(id(j)),
                (),
            ));
            coedges.push(Coedge {
                edge: EdgeId(id(i)),
                reversed: false,
            });
        }
        parts.loops.push(BoundaryLoop { coedges });
    }
    parts.faces.push(Face {
        surface: Surface::spline(
            NurbsSurface::new(
                [2, 2],
                [vec![0., 0., 1., 1.], vec![0., 0., 1., 1.]],
                vec![[0., 0., 0.], [0., 1., 0.], [1., 0., 0.], [1., 1., 1.]],
                None,
            )
            .unwrap(),
        ),
        domain: ParameterDomain {
            u: ParameterRange::UNIT,
            v: ParameterRange::UNIT,
        },
        sense: Sense::Forward,
        loops: vec![LoopId(0), LoopId(1)],
        role: (),
    });
    let policy = ValidationPolicy { max_gap: 1e-9 };
    let reverse = |ring: &mut BoundaryLoop| {
        ring.coedges.reverse();
        for co in &mut ring.coedges {
            co.reversed = !co.reversed;
        }
    };
    for sense in [Sense::Forward, Sense::Reverse] {
        parts.faces[0].sense = sense;
        let body = Body::try_from_parts(parts.clone(), &policy).unwrap();
        let inspect = |max_pair_tests| {
            body.inspect_boundary(&BoundaryValidationPolicy {
                max_pair_tests,
                ..Default::default()
            })
        };
        assert_eq!(
            inspect(64).unwrap().face_trims,
            [Some(TrimValidation::Certified(TrimProof::Polygon))]
        );
        assert!(matches!(
            inspect(63),
            Err(BoundaryValidationError::WorkLimit { .. })
        ));
        let out = body
            .realize(
                Placement3::IDENTITY,
                &crate::realize::RealizationPolicy::default(),
            )
            .unwrap();
        assert!(out.report.within_tolerance(), "{:?}", out.report);
        assert_eq!(out.mesh.boundary_loops().unwrap().len(), 2);
        assert_eq!(out.edge_chains.len(), 8);
        reverse(&mut parts.loops[1]);
        assert!(Body::try_from_parts(parts.clone(), &policy).is_err());
        reverse(&mut parts.loops[0]);
    }
}

#[test]
fn transverse_cuts_use_distinct_chart_corners_at_a_shared_pole() {
    // S(u,v) = (u(1-v), v, 0). The two cuts start inside the
    // bottom rail and approach the same spatial point at v = 1.
    let vertices = [[0.25, 0., 0.], [0.75, 0., 0.], [0., 1., 0.]];
    let edges = [0, 1, 2].map(|i| {
        let j = (i + 1) % 3;
        Edge::new(
            Curve::line(vertices[i], exedra_math::sub(vertices[j], vertices[i])).unwrap(),
            ParameterRange::UNIT,
            VertexId(crate::usize_to_u32(i)),
            VertexId(crate::usize_to_u32(j)),
            (),
        )
    });
    let check = |reverse, offset| {
        let net = NurbsSurface::new(
            [3, 2],
            [vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.]],
            vec![
                [0.; 3],
                vertices[2],
                [0.5, 0., 0.],
                [0., 1., offset],
                [1., 0., 0.],
                vertices[2],
            ],
            None,
        )
        .unwrap();
        let mut coedges = [1, 2, 0].map(|i| Coedge {
            edge: EdgeId(i),
            reversed: reverse,
        });
        if reverse {
            coedges.reverse();
        }
        validate_spline_boundary(
            &net,
            if reverse {
                Sense::Reverse
            } else {
                Sense::Forward
            },
            &vertices,
            &edges,
            &[BoundaryLoop {
                coedges: coedges.to_vec(),
            }],
            &BoundaryValidationPolicy {
                max_gap: 1e-3,
                ..Default::default()
            },
        )
    };
    for reverse in [false, true] {
        let boundary = check(reverse, 0.).unwrap();
        assert!(matches!(boundary.sides[0], SplineSide::Split(_)));
        assert_eq!(boundary.sides[2], SplineSide::Pole);
        for (side, corner) in [(1, [1., 1.]), (3, [0., 1.])] {
            let SplineSide::Graph(traces) = &boundary.sides[side] else {
                panic!()
            };
            let samples = &traces[0].samples;
            assert!(samples.len() > 2);
            let pole = if (side == 1) != reverse {
                samples.last().unwrap()
            } else {
                &samples[0]
            };
            assert_eq!(pole.uv, corner);
        }
        // Even a tiny bulge between coincident ends is not a pole.
        assert_eq!(check(reverse, 1e-14), Err(Error::Closure));
    }
}

#[test]
fn a_slow_span_can_send_the_midpoint_solve_to_the_wrong_end() {
    // The chart midpoint lies on a slow span. Its tangent takes the
    // next iterate to the upper clamp, whose tangent points back past
    // the lower clamp. The true midpoint lies in the steep fifth span.
    let net = NurbsSurface::new(
        [2, 2],
        [
            vec![0., 0., 1., 2., 3., 4., 5., 6., 6.],
            vec![0., 0., 1., 1.],
        ],
        [0., 1., 2., 3., 4., 62., 64.]
            .into_iter()
            .flat_map(|x| [[x, 0., 0.], [x, 1., 0.]])
            .collect(),
        None,
    )
    .unwrap();
    let ends = [[0., 0.5, 0.], [64., 0.5, 0.]];
    let edge = Edge::new(
        Curve::line(ends[0], [64., 0., 0.]).unwrap(),
        ParameterRange::UNIT,
        VertexId(0),
        VertexId(1),
        (),
    );
    let (path, gap) = trace::trace(
        &net,
        Coedge {
            edge: EdgeId(0),
            reversed: false,
        },
        &edge,
        &ends,
        [[0., 0.5], [6., 0.5]],
        None,
        1e-6,
        &mut Work::new(&mut SourceBudget::default()),
    )
    .unwrap();
    assert!(gap <= 1e-6);
    let mid = path.samples.iter().find(|s| s.fraction == 0.5).unwrap();
    assert!((mid.uv[0] - (4. + 28. / 58.)).abs() < 1e-12);
}

#[test]
fn trimmed_patches_can_use_either_copy_of_a_closed_seam() {
    use crate::{
        body::{Body, ValidationPolicy},
        validation::{TrimProof, TrimValidation},
    };
    let section = [
        [3., 0.],
        [2., 2.],
        [0., 3.],
        [-2., 2.],
        [-3., 0.],
        [-2., -2.],
        [0., -3.],
        [2., -2.],
        [3., 0.],
    ];
    let net = NurbsSurface::new(
        [2, 2],
        [
            vec![0., 0., 1., 2., 3., 4., 5., 6., 7., 8., 8.],
            vec![0., 0., 1., 1.],
        ],
        section
            .into_iter()
            .flat_map(|[x, y]| [[x, y, 0.], [x, y, 1.]])
            .collect(),
        None,
    )
    .unwrap();
    for [lo, hi] in [[0., 0.75], [7.25, 8.], [7.25, 7.9]] {
        let vertices =
            [[lo, 0.25], [hi, 0.25], [hi, 0.75], [lo, 0.75]].map(|uv| net.evaluate(uv).unwrap());
        let parts = quadrilateral(net.clone(), vertices.to_vec());
        let body = Body::try_from_parts(parts, &ValidationPolicy { max_gap: 1e-9 }).unwrap();
        assert_eq!(
            body.inspect_boundary(&BoundaryValidationPolicy::default())
                .unwrap()
                .face_trims,
            [Some(TrimValidation::Certified(TrimProof::Polygon))]
        );
    }
    let axis =
        |net: &NurbsSurface| trace::closed_axis(net, &mut Work::new(&mut SourceBudget::default()));
    assert_eq!(axis(&strip(1., 1.)), Ok(Some(0)));
    assert_eq!(axis(&strip(1.1, 1.)), Err(Error::Closure));
    let pole = strip(1., 0.);
    let vertices =
        [[0., 0.25], [0.5, 0.25], [0.5, 0.75], [0., 0.75]].map(|uv| pole.evaluate(uv).unwrap());
    assert!(
        Body::try_from_parts(
            quadrilateral(pole, vertices.to_vec()),
            &ValidationPolicy { max_gap: 1e-9 }
        )
        .is_err()
    );
}

#[test]
fn a_closed_conic_side_must_traverse_the_rim_once_in_order() {
    let profile = NurbsCurve::line([1., 0., 0.], [1., 0., 2.]).unwrap();
    let net = NurbsSurface::revolution(&profile, [0.; 3], [0., 0., 1.]).unwrap();
    let rim = net.iso_v(0.).unwrap();
    let check = |side, reverse, phase| {
        gap::edge(
            &Curve::nurbs(side).unwrap(),
            reverse,
            &Curve::circle(Placement3::IDENTITY, 1.).unwrap(),
            ParameterRange::new(phase, phase + TAU).unwrap(),
            [[1., 0., 0.]; 2],
            1e-6,
            &mut Work::new(&mut SourceBudget::default()),
        )
        .unwrap()
        .is_some_and(|gap| gap <= 1e-6)
    };
    assert!(check(rim.clone(), false, 0.));
    assert!(!check(rim.clone(), true, 0.));
    assert!(!check(rim.clone(), false, FRAC_PI_2));
    let mut points = rim.points().to_vec();
    points.extend_from_slice(&rim.points()[1..]);
    let weights = rim.weights().unwrap();
    let mut twice = weights.to_vec();
    twice.extend_from_slice(&weights[1..]);
    let mut knots = vec![0.; 3];
    for i in 1..8 {
        knots.extend([f64::from(i); 2]);
    }
    knots.extend([8.; 3]);
    assert!(!check(
        NurbsCurve::new(3, knots, points, Some(twice)).unwrap(),
        false,
        0.
    ));
}

#[test]
fn a_named_strip_seam_matches_both_sides_in_either_loop_rotation() {
    let net = strip(1., 1.);
    let edges = [
        closed(net.iso_v(0.).unwrap(), 0),
        closed(net.iso_v(1.).unwrap(), 1),
        Edge::new(
            Curve::nurbs(net.iso_u(0.).unwrap()).unwrap(),
            ParameterRange::UNIT,
            VertexId(0),
            VertexId(1),
            (),
        ),
    ];
    let mut ring = BoundaryLoop {
        coedges: [(0, false), (2, false), (1, true), (2, true)]
            .map(|(i, reversed)| Coedge {
                edge: EdgeId(i),
                reversed,
            })
            .to_vec(),
    };
    let check = |s: &NurbsSurface, l: &BoundaryLoop| {
        validate_spline_boundary(
            s,
            Sense::Forward,
            &[[1., 0., 0.], [1., 0., 2.]],
            &edges,
            core::slice::from_ref(l),
            &BoundaryValidationPolicy::default(),
        )
    };
    for _ in 0..4 {
        let proof = check(&net, &ring).unwrap();
        assert!(
            proof
                .sides
                .iter()
                .all(|side| matches!(side, SplineSide::Edge(_)))
        );
        ring.coedges.rotate_left(1);
    }
    assert!(check(&strip(1.1, 1.), &ring).is_err());
    ring.coedges[3].reversed = false;
    assert!(check(&net, &ring).is_err());
}
