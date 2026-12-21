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
    let mut text = block(Placement3::IDENTITY);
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
