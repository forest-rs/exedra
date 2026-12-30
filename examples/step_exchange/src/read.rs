// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;
use exedra_analytic::{
    body::BodyError,
    validation::{BoundaryValidationError, BoundaryValidationPolicy, ConvexSolidError},
};
use exedra_step_read::{
    Document, Entity, Limits,
    solid::{ConvexSolid, SolidError},
};

fn block(frame: Placement3) -> String {
    let block = solid(rectangle(10., 8.), vec![], 6.);
    export_body(
        block.body(),
        frame,
        &StepOptions {
            units: LengthUnit::Millimetre,
            ..Default::default()
        },
    )
    .unwrap()
    .text
}

fn first<'a>(doc: &'a Document<'_>, kind: &str) -> Entity<'a> {
    doc.entities()
        .find(|e| e.components().any(|v| v.name() == Some(kind)))
        .unwrap()
}

fn import(text: &str, policy: &BoundaryValidationPolicy) -> Result<ConvexSolid, SolidError> {
    let doc = Document::parse(text, &Limits::default()).unwrap();
    let rep = first(&doc, "ADVANCED_BREP_SHAPE_REPRESENTATION");
    rep.convex_solid(first(&doc, "MANIFOLD_SOLID_BREP").number(), policy)
}

#[test]
fn planar_block_retains_source_topology_and_physical_size() {
    let frame = Placement3::rotate_z_then_translate(0.6, 100., 20., 5.);
    for placement in [Placement3::IDENTITY, frame] {
        let text = block(placement);
        let doc = Document::parse(&text, &Limits::default()).unwrap();
        let solid = import(&text, &BoundaryValidationPolicy::default()).unwrap();
        assert_eq!(solid.vertex_sources.len(), 8);
        assert_eq!(solid.body.edges().len(), 12);
        assert_eq!(solid.body.faces().len(), 6);
        assert_eq!(solid.report.boundary.geometry.trimmed_coedges, 24);
        assert!((solid.report.volume * 1e9 - 1920.).abs() < 1e-8);
        let check = |n, kind| {
            assert_eq!(
                doc.entity(n).unwrap().components().next().unwrap().name(),
                Some(kind)
            );
        };
        for id in solid.vertex_sources {
            check(id, "VERTEX_POINT");
        }
        for edge in solid.body.edges() {
            check(edge.role, "EDGE_CURVE");
        }
        for face in solid.body.faces() {
            check(face.role, "ADVANCED_FACE");
        }
        for (v, t) in solid
            .report
            .interior
            .into_iter()
            .zip(placement.transform_point([0., 0., 3.]))
        {
            assert!((v * 1000. - t).abs() < 1e-9);
        }
    }
}

fn change(kind: &str, field: usize, value: impl FnOnce(&str) -> String) -> (u64, String) {
    edit(block(Placement3::IDENTITY), kind, field, value)
}

fn edit(
    mut text: String,
    kind: &str,
    field: usize,
    value: impl FnOnce(&str) -> String,
) -> (u64, String) {
    let doc = Document::parse(&text, &Limits::default()).unwrap();
    let entity = first(&doc, kind);
    let n = entity.number();
    let arg = entity
        .components()
        .next()
        .unwrap()
        .children()
        .nth(field)
        .unwrap();
    let change = value(arg.text());
    text.replace_range(arg.span(), &change);
    (n, text)
}

#[test]
fn broken_boundaries_fail_with_source_ids() {
    let read = |s: &str| import(s, &BoundaryValidationPolicy::default()).unwrap_err();
    let (face, absent) = change("ADVANCED_FACE", 1, |_| "()".into());
    assert!(matches!(read(&absent),SolidError::Data(e) if e.source==face));
    let (_, reversed) = change("ORIENTED_EDGE", 4, |flag| {
        if flag == ".T." { ".F." } else { ".T." }.into()
    });
    assert!(
        matches!(read(&reversed),SolidError::Geometry{source,error:BodyError::DisconnectedLoop{..}} if source==face)
    );
    let (_, gap) = change("CARTESIAN_POINT", 1, |_| "(10.,-8.,2.)".into());
    assert!(matches!(
        read(&gap),
        SolidError::Geometry {
            error: BodyError::EndpointGap { .. },
            ..
        }
    ));
    let (_, open) = change("CLOSED_SHELL", 1, |ids| {
        format!("({}", ids.split_once(',').unwrap().1)
    });
    assert!(matches!(
        read(&open),
        SolidError::Validation {
            error: ConvexSolidError::Boundary(BoundaryValidationError::EdgeIncidence { .. }),
            ..
        }
    ));
    let policy = BoundaryValidationPolicy {
        max_coedges: 23,
        ..Default::default()
    };
    assert!(matches!(
        import(&block(Placement3::IDENTITY), &policy),
        Err(SolidError::Data(_))
    ));
}

#[test]
fn surface_curve_checks_both_face_local_lines() {
    // The first edge on the bottom runs along +X, shared with the front.
    let (_, mut text) = change("EDGE_CURVE", 3, |_| "#900".into());
    let doc = Document::parse(&text, &Limits::default()).unwrap();
    let planes = doc
        .entities()
        .filter(|e| e.components().any(|v| v.name() == Some("PLANE")))
        .map(Entity::number)
        .collect::<Vec<_>>();
    let faces = doc
        .entities()
        .filter(|e| e.components().any(|v| v.name() == Some("ADVANCED_FACE")))
        .map(Entity::number)
        .collect::<Vec<_>>();
    let (bottom, front, line) = (planes[0], planes[2], first(&doc, "LINE").number());
    let extra = format!(
        "
#900=SURFACE_CURVE('',#{line},(#901,#902),.PCURVE_S1.);
#901=PCURVE('',#{bottom},#903);
#902=PCURVE('',#{front},#904);
#903=DEFINITIONAL_REPRESENTATION('',(#905),#911);
#904=DEFINITIONAL_REPRESENTATION('',(#906),#911);
#905=LINE('',#907,#909);
#906=LINE('',#908,#909);
#907=CARTESIAN_POINT('',(0.,-8.));
#908=CARTESIAN_POINT('',(0.,0.));
#909=VECTOR('',#910,1.);
#910=DIRECTION('',(1.,0.));
#911=(GEOMETRIC_REPRESENTATION_CONTEXT(2) PARAMETRIC_REPRESENTATION_CONTEXT() REPRESENTATION_CONTEXT('',''));
"
    );
    text.insert_str(text.rfind("ENDSEC;").unwrap(), &extra);
    let read = |s: &str| import(s, &BoundaryValidationPolicy::default());
    read(&text).unwrap();
    for (point, y, face) in [(907, "-8.", faces[0]), (908, "0.", faces[2])] {
        // Move only the 2D support off the edge. The 3D line still agrees.
        let bad = text.replace(
            &format!("#{point}=CARTESIAN_POINT('',(0.,{y}))"),
            &format!("#{point}=CARTESIAN_POINT('',(0.,1.))"),
        );
        assert!(matches!(
            read(&bad),
            Err(SolidError::Geometry {
                error: BodyError::TrimCorrespondence { .. } | BodyError::TrimClosure { .. },
                source
            }) if source == face
        ));
    }
}

fn boundary(text: &str) -> Result<exedra_step_read::solid::Boundary, SolidError> {
    let doc = Document::parse(text, &Limits::default()).unwrap();
    first(&doc, "ADVANCED_BREP_SHAPE_REPRESENTATION").boundary(
        first(&doc, "MANIFOLD_SOLID_BREP").number(),
        &BoundaryValidationPolicy::default(),
    )
}

fn cylinder() -> String {
    export_body(
        &periodic::cylinder(),
        Placement3::IDENTITY,
        &StepOptions::default(),
    )
    .unwrap()
    .text
}

#[test]
fn periodic_wall_reuses_one_seam_at_two_chart_positions() {
    use exedra_analytic::body::TrimCurve;
    let text = cylinder();
    let b = boundary(&text).unwrap();
    assert_eq!(b.vertex_sources.len(), 2);
    assert_eq!(b.body.edges().len(), 3);
    assert!(b.report.all_trims_checked());
    let wall = &b.body.loops()[0].coedges;
    assert_eq!(wall[1].edge, wall[3].edge);
    assert_ne!(wall[1].reversed, wall[3].reversed);
    let angle = |i: usize| {
        let TrimCurve::Line { start, .. } = b.body.trims()[0].curves[i] else {
            panic!()
        };
        start[0]
    };
    assert_eq!((angle(1) - angle(3)).abs(), std::f64::consts::TAU);
    // Start on the reversed rim instead. The loop's starting edge is arbitrary.
    let (_, rotated) = edit(text, "EDGE_LOOP", 1, |ids| {
        let mut edges = ids[1..ids.len() - 1].split(',').collect::<Vec<_>>();
        edges.rotate_left(2);
        format!("({})", edges.join(","))
    });
    assert!(boundary(&rotated).unwrap().report.all_trims_checked());
}

fn bored_volume(
    b: &exedra_step_read::solid::Boundary,
    tolerance: f64,
    project: impl Fn([f64; 3]) -> [f64; 3],
) -> f64 {
    use exedra_analytic::realize::RealizationPolicy;
    use exedra_math::{cross, dot};
    let output = b
        .body
        .realize(
            Placement3::IDENTITY,
            &RealizationPolicy {
                tolerance,
                ..Default::default()
            },
        )
        .unwrap();
    assert!(
        output.report.within_tolerance(),
        "display deviation exceeded"
    );
    let mesh = &output.mesh;
    assert!(
        mesh.boundary_loops().unwrap().is_empty(),
        "open display mesh"
    );
    let mut seen = vec![false; b.body.faces().len()];
    let mut volume = 0.;
    for (face, source) in output.mesh_faces {
        seen[source.index()] = true;
        let mut points = mesh.face_loop(face).map(|e| {
            mesh.vertex_position(mesh.to_vertex(e).unwrap())
                .unwrap()
                .map(f64::from)
        });
        let [a, b, c] = core::array::from_fn(|_| points.next().unwrap());
        assert!(points.next().is_none(), "expected a triangle");
        // Project along the bore axis. Its image must be outside
        // every triangle, including the walls of the bore.
        let [x, y, z] = [a, b, c].map(&project);
        let side = [cross(x, y)[2], cross(y, z)[2], cross(z, x)[2]];
        assert!(
            side.iter().any(|&x| x < 0.) && side.iter().any(|&x| x > 0.),
            "triangle covers the bore axis"
        );
        volume += dot(a, cross(b, c)) / 6.;
    }
    assert!(seen.into_iter().all(|s| s), "missing source face");
    volume
}

#[test]
fn split_rims_retain_the_bore_at_two_display_tolerances() {
    let ring = solid(disk(0., 0., 5.), vec![disk(0., 0., 2.).reversed()], 6.);
    let text = export_body(ring.body(), Placement3::IDENTITY, &StepOptions::default())
        .unwrap()
        .text;
    let b = boundary(&text).unwrap();
    assert_eq!(b.body.edges().len(), 12);
    assert_eq!(b.report.shells[0].euler_characteristic, 0);
    assert!(b.report.all_trims_checked());
    let exact = std::f64::consts::PI * (25. - 4.) * 6. * 1e-9;
    let error = |tol| (bored_volume(&b, tol, |p| p) / exact - 1.).abs();
    let coarse = error(1e-4);
    let fine = error(1e-5);
    assert!(fine < coarse && fine < 0.005, "{fine} vs {coarse}");
    assert!(import(&text, &BoundaryValidationPolicy::default()).is_err());
    let (_, reordered) = edit(text, "ADVANCED_FACE", 1, |ids| {
        let (outer, hole) = ids[1..ids.len() - 1].split_once(',').unwrap();
        format!("({hole},{outer})")
    });
    assert!(boundary(&reordered).unwrap().report.all_trims_checked());
}

#[test]
fn circular_geometry_errors_retain_source_ids() {
    let (id, bad) = edit(cylinder(), "CIRCLE", 2, |_| "0.".into());
    assert!(matches!(boundary(&bad),Err(SolidError::Data(e)) if e.source==id));
    let (_, bad) = edit(cylinder(), "CYLINDRICAL_SURFACE", 2, |_| "3.".into());
    let doc = Document::parse(&bad, &Limits::default()).unwrap();
    let face = first(&doc, "ADVANCED_FACE").number();
    assert!(matches!(boundary(&bad),Err(SolidError::Geometry{source,..}) if source==face));
    let (_, bad) = edit(cylinder(), "ADVANCED_FACE", 3, |_| ".F.".into());
    assert!(matches!(boundary(&bad),Err(SolidError::Boundary{source,..}) if source==face));
}

#[test]
fn major_arc_retains_its_sweep_with_checked_mixed_caps() {
    let sweep = 1.5 * std::f64::consts::PI;
    let outline = Loop::new(vec![
        Segment::arc([0., -5.], (sweep * 0.25).tan()),
        Segment::line([0., 0.]),
        Segment::line([5., 0.]),
    ])
    .unwrap();
    let sector = solid(outline, vec![], 6.);
    let text = export_body(sector.body(), Placement3::IDENTITY, &StepOptions::default())
        .unwrap()
        .text;
    let b = boundary(&text).unwrap();
    assert!(b.report.all_trims_checked());
    // Each cap uses four arc pieces and two sides. Three rectangular
    // walls contribute four segments each. Charge the expanded pairs.
    let required = 2 * 6 * 6 + 3 * 4 * 4;
    assert_eq!(b.report.pair_test_bound, required);
    assert!(matches!(b.body.validate_boundary(&BoundaryValidationPolicy{
        max_pair_tests:required-1,..Default::default()
    }),Err(BoundaryValidationError::WorkLimit{required:Some(n),..}) if n==required));
    let mut arcs = 0;
    for edge in b.body.edges() {
        let (curve, range) = edge.regular().unwrap();
        if matches!(curve, exedra_analytic::geometry::Curve::Circle(_)) {
            assert!((range.span() - sweep).abs() < 1e-12, "{range:?}");
            arcs += 1;
        }
    }
    assert_eq!(arcs, 2);
}

#[test]
fn unmarked_polygon_bounds_use_winding_even_with_the_hole_first() {
    let plate = solid(rectangle(10., 8.), vec![rectangle(2., 2.).reversed()], 6.);
    let text = export_body(plate.body(), Placement3::IDENTITY, &StepOptions::default())
        .unwrap()
        .text;
    let (_, text) = edit(
        text.replace("FACE_OUTER_BOUND", "FACE_BOUND"),
        "ADVANCED_FACE",
        1,
        |ids| {
            let (outer, hole) = ids[1..ids.len() - 1].split_once(',').unwrap();
            format!("({hole},{outer})")
        },
    );
    let plate = boundary(&text).unwrap();
    assert_eq!(plate.report.shells[0].euler_characteristic, 0);
    assert!(plate.report.all_trims_checked());
}

#[test]
fn oblique_bores_keep_split_ellipses_and_a_clear_axis() {
    use exedra_analytic::{
        bore::{Bore, BorePolicy},
        geometry::Curve,
        validation::{TrimProof, TrimValidation},
    };
    let plate = solid(rectangle(20., 15.), vec![], 10.);
    let bored = plate
        .with_through_bore(
            Bore::new([0.; 3], [0.5, 0.25, 1.], 2.).unwrap(),
            &BorePolicy {
                separation: 1e-6,
                geometry_gap: 1e-9,
                min_axis_dot: 0.1,
            },
        )
        .unwrap();
    for (units, frame, scale) in [
        (LengthUnit::Millimetre, Placement3::IDENTITY, 0.001),
        (
            LengthUnit::Metre,
            Placement3::from_axes([0., 0., -1.], [0., 1., 0.], [1., 0., 0.], [100., -30., 7.]),
            1.,
        ),
    ] {
        let text = export_body(
            bored.body(),
            frame,
            &StepOptions {
                units,
                ..Default::default()
            },
        )
        .unwrap()
        .text;
        let b = boundary(&text).unwrap();
        assert!(b.report.all_trims_checked(), "{:?}", b.report.face_trims);
        assert!(
            b.report
                .face_trims
                .contains(&TrimValidation::Certified(TrimProof::CylindricalGraphs))
        );
        assert_eq!(b.report.shells[0].euler_characteristic, 0);
        let doc = Document::parse(&text, &Limits::default()).unwrap();
        let count = |kind: &str| {
            doc.entities()
                .filter(|e| e.components().any(|v| v.name() == Some(kind)))
                .count()
        };
        assert_eq!(b.body.edges().len(), count("EDGE_CURVE"));
        assert!(
            b.body
                .edges()
                .iter()
                .filter(|edge| matches!(edge.regular(), Some((Curve::Ellipse(_), _))))
                .count()
                > 2
        );
        let volume = bored_volume(&b, 0.01 * scale, |point| {
            let local = exedra_math::sub(point, frame.rows.map(|r| r[3] * scale));
            let [x, y, z] =
                core::array::from_fn(|i| exedra_math::dot(local, frame.rows.map(|r| r[i])));
            [x - 0.5 * z, y - 0.25 * z, 0.]
        });
        let relative = volume / (bored.volume() * scale.powi(3)) - 1.;
        assert!(relative.abs() < 1e-4, "volume error {relative}");
        let (id, bad) = edit(text, "ELLIPSE", 3, |_| "42.".into());
        assert!(matches!(boundary(&bad),Err(SolidError::Data(e)) if e.source==id));
    }
}

#[test]
fn hollow_frusta_keep_the_taper_and_axial_height_in_metres() {
    use exedra_analytic::geometry::Surface;
    for decreasing in [false, true] {
        let source = supports::frustum(std::f64::consts::TAU, decreasing);
        let text = export_body(
            source.body(),
            Placement3::IDENTITY,
            &StepOptions {
                units: LengthUnit::Millimetre,
                ..Default::default()
            },
        )
        .unwrap()
        .text;
        let b = boundary(&text).unwrap();
        assert!(b.report.all_trims_checked());
        let mut radii = Vec::new();
        for face in b.body.faces() {
            if let Surface::Cone(c) = &face.surface {
                assert!((face.domain.v.span() - 0.005).abs() < 1e-12);
                let [a, b] = face.domain.v.bounds().map(|v| c.radius_at(v).unwrap());
                assert!(b > a);
                radii.push([a, b]);
            }
        }
        radii.sort_by(|a, b| a[0].total_cmp(&b[0]));
        assert_eq!(radii.len(), 2);
        for (r, mm) in radii.iter().flatten().zip([5., 6., 8., 12.]) {
            assert!((r * 1000. - mm).abs() < 1e-9);
        }
        let volume = bored_volume(&b, 0.00002, |[x, y, z]| [x, z, y]);
        let expected = std::f64::consts::PI * 5. * (304. - 91.) / 3.;
        assert!((volume * 1e9 / expected - 1.).abs() < 0.005);
        for invalid in ["0.", "-0.2", "1.5707963267948966", "1.E400"] {
            let (id, bad) = edit(text.clone(), "CONICAL_SURFACE", 3, |_| invalid.into());
            assert!(matches!(boundary(&bad), Err(SolidError::Data(e)) if e.source == id));
        }
        assert!(boundary(&text.replace(".RADIAN.", ".DEGREE.")).is_err());
    }
}

#[test]
fn projected_line_arc_joins_respect_the_original_geometry_gap() {
    let outline = Loop::new(vec![
        Segment::arc([0., 5.], (std::f64::consts::FRAC_PI_8).tan()),
        Segment::line([0., 0.]),
        Segment::line([5., 0.]),
    ])
    .unwrap();
    let sector = solid(outline, vec![], 6.);
    let text = export_body(
        sector.body(),
        Placement3::IDENTITY,
        &StepOptions {
            units: LengthUnit::Millimetre,
            ..Default::default()
        },
    )
    .unwrap()
    .text;
    let rounded = |radius: &str| edit(text.clone(), "CIRCLE", 2, |_| radius.into()).1;
    // The independently rounded radius differs by 0.1 nm from the vertices.
    let b = boundary(&rounded("5.0000001")).unwrap();
    assert!(b.report.all_trims_checked());
    assert!(b.report.geometry.max_trim_gap > 9e-11);
    assert!(b.report.geometry.max_trim_gap <= BoundaryValidationPolicy::default().max_gap);
    assert!(matches!(
        boundary(&rounded("5.00001")),
        Err(SolidError::Geometry { .. })
    ));
}

#[test]
fn holes_in_a_rounded_outline_need_clearance_from_the_entire_arc() {
    let plate = |center: [f64; 2]| {
        let outline = Loop::new(vec![
            Segment::arc([0., 5.], std::f64::consts::FRAC_PI_8.tan()),
            Segment::line([0., 0.]),
            Segment::line([5., 0.]),
        ])
        .unwrap();
        let hole = disk(center[0], center[1], 0.2).reversed();
        let part = solid(outline, vec![hole], 2.);
        let text = export_body(part.body(), Placement3::IDENTITY, &StepOptions::default())
            .unwrap()
            .text;
        boundary(&text).unwrap()
    };
    assert!(plate([1., 1.]).report.all_trims_checked());
    // The first chord excludes the hole. Finer chords can enclose it.
    assert!(plate([3., 3.]).report.all_trims_checked());
    // A nearly tangent hole still intersects the finest chord polygon.
    let near = plate([3.394, 3.394]);
    use exedra_analytic::validation::{TrimValidation, UnsupportedTrim};
    assert!(
        near.report
            .face_trims
            .contains(&TrimValidation::Unsupported(
                UnsupportedTrim::SeparationUnresolved
            ))
    );
}

#[test]
fn a_reversed_weighted_spline_survives_two_planar_trims_and_meshing() {
    use exedra_analytic::{body::TrimCurve, geometry::Curve, realize::RealizationPolicy};
    let (edge, mut text) = change("EDGE_CURVE", 4, |_| ".F.".into());
    let doc = Document::parse(&text, &Limits::default()).unwrap();
    let reference = |entity: Entity<'_>, i| {
        entity
            .components()
            .next()
            .unwrap()
            .children()
            .nth(i)
            .unwrap()
            .reference()
            .unwrap()
    };
    let record = doc.entity(edge).unwrap();
    let [a, b, line] = [1, 2, 3].map(|i| reference(record, i));
    let [a, b] = [a, b].map(|n| reference(doc.entity(n).unwrap(), 1));
    let span = doc
        .entity(line)
        .unwrap()
        .components()
        .next()
        .unwrap()
        .span();
    text.replace_range(
        span,
        &format!(
            "(BOUNDED_CURVE()
 B_SPLINE_CURVE(2,(#{b},#10000,#{a}),.UNSPECIFIED.,.F.,.F.)
 B_SPLINE_CURVE_WITH_KNOTS((3,3),(4.,8.),.UNSPECIFIED.)
 CURVE() GEOMETRIC_REPRESENTATION_ITEM()
 RATIONAL_B_SPLINE_CURVE((1.,2.,3.)) REPRESENTATION_ITEM(''));
#10000=CARTESIAN_POINT('',(2.,-8.,0.))"
        ),
    );
    let boundary_body = boundary(&text).unwrap();
    assert!(boundary_body.report.all_trims_checked());
    let body = boundary_body.body;
    let e = body.edges().iter().find(|e| e.role == edge).unwrap();
    let Some((Curve::Nurbs(spline), range)) = e.regular() else {
        panic!("lost spline")
    };
    assert_eq!(range.bounds(), [-8., -4.]);
    assert_eq!(spline.curve().weights().unwrap(), [3., 2., 1.]);
    assert_eq!(spline.curve().points()[1], [0.002, -0.008, 0.]);
    assert_eq!(
        body.trims()
            .iter()
            .flat_map(|t| &t.curves)
            .filter(|c| matches!(c, TrimCurve::Nurbs { .. }))
            .count(),
        2
    );
    let output = body
        .realize(Placement3::IDENTITY, &RealizationPolicy::default())
        .unwrap();
    assert!(output.report.within_tolerance());
    assert!(output.mesh.boundary_loops().unwrap().is_empty());

    // The endpoints still fit when the middle control leaves one plane.
    let off = text.replace("(2.,-8.,0.)", "(2.,-8.,1.)");
    assert!(matches!(boundary(&off), Err(SolidError::Geometry { .. })));
    let doc = Document::parse(&text, &Limits::default()).unwrap();
    let limited = first(&doc, "ADVANCED_BREP_SHAPE_REPRESENTATION").boundary(
        first(&doc, "MANIFOLD_SOLID_BREP").number(),
        &BoundaryValidationPolicy {
            max_pair_tests: 26,
            ..Default::default()
        },
    );
    assert!(matches!(limited,Err(SolidError::Data(e)) if e.source==line));
}
