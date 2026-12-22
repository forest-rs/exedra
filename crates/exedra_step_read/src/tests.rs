// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;
use alloc::{format, string::String, vec};

fn file(data: &str) -> String {
    format!(
        "ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('inventory; test'),'2;1');
FILE_NAME('it''s a test','',(''),(''),'','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN','OTHER'));
ENDSEC;
DATA;
{data}
ENDSEC;
END-ISO-10303-21; /* EOF */"
    )
}

#[test]
fn records_keep_raw_spelling_and_direct_children() {
    let record = "#9000000000 = ( FIRST /* name */ ( 'a;''b/*,*/', (1, 2., -3.E+02), #7 ) SECOND($,*,.T., LENGTH_MEASURE( 4.5 )) );";
    let source = file(&format!("/* #1=FAKE(); */ {record} #7=OTHER(#9000000000);"));
    let doc = Document::parse(&source, &Limits::default()).unwrap();
    assert_eq!(doc.schemas(), ["AUTOMOTIVE_DESIGN", "OTHER"]);
    assert_eq!(
        doc.entities().map(Entity::number).collect::<Vec<_>>(),
        [9_000_000_000, 7]
    );
    let entity = doc.entity(9_000_000_000).unwrap();
    assert_eq!(&source[entity.span()], record);
    let components = entity.components().collect::<Vec<_>>();
    assert_eq!(components.len(), 2);
    assert_eq!(components[0].name(), Some("FIRST"));
    let args = components[0].children().collect::<Vec<_>>();
    assert_eq!(args.len(), 3);
    assert_eq!(args[0].text(), "'a;''b/*,*/'");
    assert_eq!(args[1].kind(), Kind::List);
    assert_eq!(
        args[1].children().map(Value::text).collect::<Vec<_>>(),
        ["1", "2.", "-3.E+02"]
    );
    assert_eq!(args[2].reference(), Some(7));
    let other = components[1].children().collect::<Vec<_>>();
    assert_eq!(
        other.iter().map(|v| v.kind()).collect::<Vec<_>>(),
        [Kind::Omitted, Kind::Derived, Kind::Enumeration, Kind::Typed]
    );
    assert_eq!(other[3].name(), Some("LENGTH_MEASURE"));
    assert_eq!(other[3].children().next().unwrap().text(), "4.5");
    assert_eq!(doc.unresolved().count(), 0);
}

#[test]
fn absent_targets_keep_each_source_use_and_do_not_hide_valid_siblings() {
    let source = file("#8=OPEN(#42,(#1,#42));#1=CLOSED();");
    let doc = Document::parse(&source, &Limits::default()).unwrap();
    let missing = doc
        .unresolved()
        .map(|(entity, value)| (entity.number(), value.reference(), value.span().start))
        .collect::<Vec<_>>();
    assert_eq!(
        missing,
        vec![
            (8, Some(42), source.find("#42").unwrap()),
            (8, Some(42), source.rfind("#42").unwrap())
        ]
    );
    assert_eq!(
        doc.entity(1).unwrap().components().next().unwrap().name(),
        Some("CLOSED")
    );
    assert!(doc.entity(42).is_none());
}

#[test]
fn numeric_identity_and_overflow_have_original_offsets() {
    let src = file("#02=A(); #2=B(); #2=C();");
    assert_eq!(
        Document::parse(&src, &Limits::default()).unwrap_err(),
        ReadError::Duplicate {
            number: 2,
            first: src.find("#02").unwrap(),
            second: src.find("#2=").unwrap()
        }
    );
    let id = "#18446744073709551616";
    for body in [format!("{id}=A();"), format!("#1=A({id});")] {
        let src = file(&body);
        let start = src.find(id).unwrap();
        assert_eq!(
            Document::parse(&src, &Limits::default()).unwrap_err(),
            ReadError::NumberOverflow {
                span: start..start + id.len()
            }
        );
    }
}

#[test]
fn rejects_damaged_or_extra_sections() {
    for src in [
        file("#1=A(1,);"),
        file("#2=BAD('missing);"),
        file("/*"),
        file("ENDSEC;DATA;"),
        file("#1=();"),
        file("#2=A();") + "extra",
        file("").replace("FILE_NAME", "FILE_X"),
        file("").replace("END-ISO-10303-21;", ""),
    ] {
        assert!(
            matches!(
                Document::parse(&src, &Limits::default()),
                Err(ReadError::Syntax { .. })
            ),
            "accepted {src}"
        );
    }
}

#[test]
fn bounds_work_before_large_or_deep_records() {
    let src = file(&format!("#1=A('{}');", ";()".repeat(40)));
    let defaults = Limits::default();
    let exact = src.find("#1=").unwrap() - 1;
    let len = src[exact..].find("');").unwrap() + 3;
    let limits = Limits {
        statement_bytes: len,
        bytes: src.len(),
        depth: 2,
        entities: 1,
        values: 2,
    };
    assert_eq!(Document::parse(&src, &limits).unwrap().entities().len(), 1);
    for (limits, limit) in [
        (
            Limits {
                bytes: src.len() - 1,
                ..limits
            },
            Limit::Bytes,
        ),
        (
            Limits {
                statement_bytes: len - 1,
                ..limits
            },
            Limit::StatementBytes,
        ),
        (Limits { depth: 1, ..limits }, Limit::Depth),
        (
            Limits {
                entities: 0,
                ..limits
            },
            Limit::Entities,
        ),
        (
            Limits {
                values: 1,
                ..limits
            },
            Limit::Values,
        ),
    ] {
        let e = Document::parse(&src, &limits).unwrap_err();
        assert!(
            matches!(e,ReadError::Limit{limit:l,..} if l==limit),
            "{e:?}"
        );
    }
    let deep = file(&format!("#1=A({}0{});", "(".repeat(1024), ")".repeat(1024)));
    assert!(
        matches!(
            Document::parse(&deep, &defaults),
            Err(ReadError::Limit {
                limit: Limit::Depth,
                ..
            })
        ),
        "default nesting must be bounded"
    );
    let doc = Document::parse(
        &deep,
        &Limits {
            depth: 1025,
            ..defaults
        },
    )
    .unwrap();
    let mut v = doc.entity(1).unwrap().components().next().unwrap();
    for _ in 0..1025 {
        v = v.children().next().unwrap();
    }
    assert_eq!(v.text(), "0");
}

#[test]
fn shared_product_usages_remain_distinct_and_do_not_expand_paths() {
    let src = file(
        "
        #81=NEXT_ASSEMBLY_USAGE_OCCURRENCE('a','Pad','',#1,#2,$);
        #72=NEXT_ASSEMBLY_USAGE_OCCURRENCE('b','Pad','',#1,#2,$);
        #2=PRODUCT_DEFINITION('detail','',#3,#4);
        #1=PRODUCT_DEFINITION('carrier','',#3,#4);
        #92=NEXT_ASSEMBLY_USAGE_OCCURRENCE('c','Carrier','',#2,#1,$);",
    );
    let doc = Document::parse(&src, &Limits::default()).unwrap();
    let links = doc
        .assembly_uses()
        .map(|result| {
            let u = result.unwrap();
            (
                u.source.number(),
                u.name,
                u.parent.number(),
                u.child.number(),
            )
        })
        .collect::<Vec<_>>();
    assert_eq!(
        links,
        [(81, "Pad", 1, 2), (72, "Pad", 1, 2), (92, "Carrier", 2, 1)]
    );
}

#[test]
fn malformed_links_report_the_source_field_and_leave_the_next_link_available() {
    use crate::assembly::{UseField, UseProblem};
    let src = file(
        "
        #1=PRODUCT_DEFINITION('a','',#3,#4);
        #2=PRODUCT_DEFINITION('b','',#3,#4);
        #3=PRODUCT_DEFINITION_FORMATION('x','',#5);
        #10=NEXT_ASSEMBLY_USAGE_OCCURRENCE('a','x','',#1,#99,$);
        #11=NEXT_ASSEMBLY_USAGE_OCCURRENCE('b','x','',#3,#2,$);
        #12=NEXT_ASSEMBLY_USAGE_OCCURRENCE('c','x','',#1);
        #13=(OTHER()NEXT_ASSEMBLY_USAGE_OCCURRENCE());
        #14=NEXT_ASSEMBLY_USAGE_OCCURRENCE('d','a''b','',#1,#2,$);",
    );
    let doc = Document::parse(&src, &Limits::default()).unwrap();
    let mut links = doc.assembly_uses();
    for (number, field, problem, token) in [
        (10, UseField::Child, UseProblem::Missing(99), Some("#99")),
        (
            11,
            UseField::Parent,
            UseProblem::UnsupportedTarget(3),
            Some("#3"),
        ),
        (12, UseField::Child, UseProblem::Parameter, None),
        (13, UseField::Layout, UseProblem::Complex, None),
    ] {
        let e = links.next().unwrap().unwrap_err();
        assert_eq!((e.source, e.field, e.problem), (number, field, problem));
        assert_eq!(
            &src[e.span],
            token.unwrap_or_else(|| &src[doc.entity(number).unwrap().span()])
        );
    }
    assert_eq!(links.next().unwrap().unwrap().name, "a''b");
    assert!(links.next().is_none(), "only five uses");
}

#[test]
fn shared_subassembly_has_distinct_paths_and_one_source_definition() {
    let source = file(
        "
        #7=PRODUCT_DEFINITION('pad','',#100,#101);
        #6=PRODUCT_DEFINITION('carrier','',#100,#101);
        #9=PRODUCT_DEFINITION('rig','',#100,#101);
        #3=PRODUCT_DEFINITION('loose','',#100,#101);
        #15=NEXT_ASSEMBLY_USAGE_OCCURRENCE('a','Pad','',#6,#7,$);
        #11=NEXT_ASSEMBLY_USAGE_OCCURRENCE('b','Upper','',#9,#6,$);
        #12=NEXT_ASSEMBLY_USAGE_OCCURRENCE('c','Pad','',#6,#7,$);
        #10=NEXT_ASSEMBLY_USAGE_OCCURRENCE('d','Lower','',#9,#6,$);",
    );
    let doc = Document::parse(&source, &Limits::default()).unwrap();
    let graph = doc.product_graph().unwrap();
    assert_eq!(
        graph.roots().map(Entity::number).collect::<Vec<_>>(),
        [9, 3]
    );
    assert_eq!(graph.occurrence_count(), Some(8));
    assert_eq!(graph.occurrences(7).err().unwrap().required, Some(8));
    let all = graph.occurrences(8).unwrap();
    assert_eq!(all.len(), 8);
    assert_eq!(
        all.map(|o| (o.definition.number(), o.usage.map(Entity::number), o.parent))
            .collect::<Vec<_>>(),
        [
            (9, None, None),
            (6, Some(11), Some(0)),
            (7, Some(15), Some(1)),
            (7, Some(12), Some(1)),
            (6, Some(10), Some(0)),
            (7, Some(15), Some(4)),
            (7, Some(12), Some(4)),
            (3, None, None)
        ]
    );
}

#[test]
fn cycles_in_rootless_components_and_broken_uses_are_explicit() {
    use crate::assembly::GraphError;
    let src = file(
        "
        #1=PRODUCT_DEFINITION('ok','',#7,#8);
        #2=PRODUCT_DEFINITION('a','',#7,#8);
        #3=PRODUCT_DEFINITION('b','',#7,#8);
        #4=NEXT_ASSEMBLY_USAGE_OCCURRENCE('a','x','',#2,#3,$);
        #5=NEXT_ASSEMBLY_USAGE_OCCURRENCE('b','x','',#3,#2,$);",
    );
    let doc = Document::parse(&src, &Limits::default()).unwrap();
    assert_eq!(
        doc.product_graph().unwrap_err(),
        GraphError::Cycle(vec![4, 5])
    );
    let broken = src.replace("#3,#2", "#999,#2");
    let doc = Document::parse(&broken, &Limits::default()).unwrap();
    assert!(
        matches!(doc.product_graph(),Err(GraphError::Use(e)) if e.source==5),
        "missing parent must not create a root"
    );
}

#[test]
fn exponential_use_counts_are_rejected_without_expansion() {
    use core::fmt::Write;
    let mut data = String::new();
    for i in 1..=70 {
        writeln!(&mut data, "#{i}=PRODUCT_DEFINITION('','',#900,#901);").unwrap();
        if i > 1 {
            for id in [2 * i + 100, 2 * i + 101] {
                writeln!(
                    &mut data,
                    "#{id}=NEXT_ASSEMBLY_USAGE_OCCURRENCE('','','',#{},#{i},$);",
                    i - 1
                )
                .unwrap();
            }
        }
    }
    let src = file(&data);
    let doc = Document::parse(&src, &Limits::default()).unwrap();
    let graph = doc.product_graph().unwrap();
    assert_eq!(graph.occurrence_count(), None);
    assert_eq!(graph.occurrences(usize::MAX).err().unwrap().required, None);
}

// A metre-valued child frame whose X points along +Y, placed on a
// millimetre-valued parent frame. The two origins must coincide physically.
const FRAMES: &str = "
#1=PRODUCT_DEFINITION('parent','',#90,#91);
#2=PRODUCT_DEFINITION('child','',#90,#91);
#3=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','pin','',#1,#2,$);
#4=PRODUCT_DEFINITION_SHAPE('','',#1);
#5=PRODUCT_DEFINITION_SHAPE('','',#2);
#6=PRODUCT_DEFINITION_SHAPE('','',#3);
#7=SHAPE_DEFINITION_REPRESENTATION(#4,#10);
#8=SHAPE_DEFINITION_REPRESENTATION(#5,#11);
#9=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#12,#6);
#10=SHAPE_REPRESENTATION('',(#20),#30);
#11=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#21),#31);
#12=(REPRESENTATION_RELATIONSHIP('','',#11,#10)
    REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#13)
    SHAPE_REPRESENTATION_RELATIONSHIP());
#13=ITEM_DEFINED_TRANSFORMATION('','',#21,#20);
#20=AXIS2_PLACEMENT_3D('',#22,#24,#25);
#21=AXIS2_PLACEMENT_3D('',#23,#24,#26);
#22=CARTESIAN_POINT('',(100.,200.,300.));
#23=CARTESIAN_POINT('',(1.,2.,3.));
#24=DIRECTION('',(0.,0.,2.));
#25=DIRECTION('',(1.,0.,0.));
#26=DIRECTION('',(0.,3.,1.));
#30=(GLOBAL_UNIT_ASSIGNED_CONTEXT((#32)) REPRESENTATION_CONTEXT('',''));
#31=(GLOBAL_UNIT_ASSIGNED_CONTEXT((#33)) REPRESENTATION_CONTEXT('',''));
#32=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
#33=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT($,.METRE.));";

#[test]
fn both_attachment_frames_use_their_own_length_unit() {
    let source = file(FRAMES);
    let doc = Document::parse(&source, &Limits::default()).unwrap();
    let graph = doc.product_graph().unwrap();
    let parts = graph.placements(2).unwrap();
    assert_eq!(parts[0].metres_per_unit, 0.001);
    assert_eq!(parts[1].metres_per_unit, 1.);
    assert_eq!(parts[1].representation.number(), 11);
    for (local, expected) in [
        ([1., 2., 3.], [0.1, 0.2, 0.3]),
        ([1., 3., 3.], [1.1, 0.2, 0.3]),
        ([2., 2., 3.], [0.1, -0.8, 0.3]),
    ] {
        let world = parts[1].world.transform_point(local);
        assert!(
            exedra_math::distance_squared(world, expected) < 1e-24,
            "{world:?}"
        );
    }
    assert!(
        matches!(
            graph.placements(1),
            Err(assembly::PlacementError::Expansion(_))
        ),
        "respect budget before materializing"
    );
}

#[test]
fn bad_frames_leave_the_product_paths_available() {
    use crate::assembly::{PlacementError, PlacementProblem as P};
    for (before, after, id, why) in [
        ("(0.,3.,1.)", "(0.,0.,1.)", 21, P::Axes),
        ("100.,200.", "1.E999,200.", 22, P::NonFinite),
        ("#11,#10", "#10,#11", 12, P::Relationship),
        ("(#21),#31", "(#20),#31", 12, P::Relationship),
        ("#21,#20", "#21,#77", 13, P::Missing(77)),
        (".MILLI.", ".KILO.", 32, P::LengthUnit),
        ("((#32))", "((#32,#33))", 30, P::Ambiguous("LENGTH_UNIT")),
    ] {
        let src = file(&FRAMES.replace(before, after));
        let doc = Document::parse(&src, &Limits::default()).unwrap();
        let graph = doc.product_graph().unwrap();
        assert_eq!(graph.occurrence_count(), Some(2));
        assert_eq!(
            graph.placements(2).unwrap_err(),
            PlacementError::Data {
                source: id,
                problem: why
            }
        );
    }
}

#[test]
fn nested_product_placements_apply_each_parent_once() {
    let nested = format!(
        "{FRAMES}
#40=PRODUCT_DEFINITION('root','',#90,#91);
#41=NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','upper','',#40,#1,$);
#42=PRODUCT_DEFINITION_SHAPE('','',#40);
#43=PRODUCT_DEFINITION_SHAPE('','',#41);
#44=SHAPE_DEFINITION_REPRESENTATION(#42,#45);
#45=SHAPE_REPRESENTATION('',(#46),#30);
#46=AXIS2_PLACEMENT_3D('',#47,#24,#26);
#47=CARTESIAN_POINT('',(0.,0.,1000.));
#48=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#49,#43);
#49=(REPRESENTATION_RELATIONSHIP('','',#10,#45)
    REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#50)
    SHAPE_REPRESENTATION_RELATIONSHIP());
#50=ITEM_DEFINED_TRANSFORMATION('','',#20,#46);"
    );
    let source = file(&nested);
    let doc = Document::parse(&source, &Limits::default()).unwrap();
    let graph = doc.product_graph().unwrap();
    let parts = graph.placements(3).unwrap();
    assert_eq!(parts[2].occurrence.parent, Some(1));
    let world = parts[2].world.transform_point([1., 3., 3.]);
    assert!(
        exedra_math::distance_squared(world, [0., 1., 1.]) < 1e-24,
        "{world:?}"
    );
}

const STYLES: &str = "
#1=MANIFOLD_SOLID_BREP('',#99);
#2=STYLED_ITEM('',(#3),#1);
#3=PRESENTATION_STYLE_ASSIGNMENT((#4));
#4=SURFACE_STYLE_USAGE(.BOTH.,#5);
#5=SURFACE_SIDE_STYLE('',(#6));
#6=SURFACE_STYLE_FILL_AREA(#7);
#7=FILL_AREA_STYLE('',(#8));
#8=FILL_AREA_STYLE_COLOUR('',#9);
#9=DRAUGHTING_PRE_DEFINED_COLOUR('blue');
#11=OVER_RIDING_STYLED_ITEM('',(#12),#1,#2);
#12=PRESENTATION_STYLE_BY_CONTEXT((#13),#20);
#13=SURFACE_STYLE_USAGE(.BOTH.,#14);
#14=SURFACE_SIDE_STYLE('',(#15));
#15=SURFACE_STYLE_FILL_AREA(#16);
#16=FILL_AREA_STYLE('',(#17));
#17=FILL_AREA_STYLE_COLOUR('',#18);
#18=COLOUR_RGB('',1.,0.25,0.);
#20=SHAPE_REPRESENTATION('',(#30),#50);
#21=SHAPE_DEFINITION_REPRESENTATION(#22,#20);
#22=PRODUCT_DEFINITION_SHAPE('','',#23);
#23=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','copy','',#41,#42,$);
#24=OVER_RIDING_STYLED_ITEM('',(#12),#1,#2);
#25=STYLED_ITEM('',(#3),#30);
#30=ADVANCED_FACE('',(),#51,.T.);";

#[test]
fn direct_overrides_keep_both_sources_and_leave_other_items_alone() {
    use appearance::Color;
    let src = file(STYLES);
    let doc = Document::parse(&src, &Limits::default()).unwrap();
    let colors = doc.surface_colors().unwrap();
    assert_eq!(
        colors
            .assignments()
            .iter()
            .map(|a| a.source)
            .collect::<Vec<_>>(),
        [2, 11, 24, 25]
    );
    assert_eq!(colors.get(1, None).unwrap().color, Color::Named("blue"));
    assert_eq!(colors.get(1, Some(50)), colors.get(1, None));
    let paint = colors.get(1, Some(23)).unwrap();
    assert_eq!(
        (paint.source, paint.color_source, paint.color),
        (11, 18, Color::Rgb([1., 0.25, 0.]))
    );
    assert_eq!(colors.get(30, Some(23)).unwrap().source, 25);
    assert!(colors.get(99, None).is_none());
}

#[test]
fn ambiguous_or_malformed_fills_retain_the_source_number() {
    for (old, new, source, expected) in [
        (
            "#24=OVER_RIDING_STYLED_ITEM('',(#12),#1,#2);",
            "#24=OVER_RIDING_STYLED_ITEM('',(#26),#1,#2); #26=PRESENTATION_STYLE_BY_CONTEXT((#4),#20);",
            24,
            DataProblem::Ambiguous("surface color"),
        ),
        (
            "0.25",
            "1.2",
            18,
            DataProblem::Expected("RGB channel in [0,1]"),
        ),
        ("(#13),#20", "(#13),#999", 12, DataProblem::Missing(999)),
        (
            "#22,#20",
            "#22,#50",
            20,
            DataProblem::Expected("style usage"),
        ),
        ("#1,#2", "#30,#2", 11, DataProblem::Relationship),
        (
            ".BOTH.",
            ".POSITIVE.",
            4,
            DataProblem::Expected("two-sided surface style"),
        ),
    ] {
        let src = file(&STYLES.replace(old, new));
        let doc = Document::parse(&src, &Limits::default()).unwrap();
        assert_eq!(
            doc.surface_colors().unwrap_err(),
            DataError {
                source,
                problem: expected
            }
        );
        assert_eq!(doc.assembly_uses().count(), 1);
    }
}

#[cfg(feature = "analytic")]
#[test]
fn washer_checks_both_seam_lines_and_each_rim_chart() {
    use exedra_analytic::validation::BoundaryValidationPolicy;
    // Hole first, no explicit outer bounds. The inner wall reverses
    // its bound and its surface. Both walls reuse a single axial edge.
    let text=file("
#1=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#2),#3);
#2=MANIFOLD_SOLID_BREP('',#6);
#3=(GLOBAL_UNIT_ASSIGNED_CONTEXT((#4,#5)) REPRESENTATION_CONTEXT('',''));
#4=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
#5=(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.));
#6=CLOSED_SHELL('',(#40,#41,#42,#43));
#7=DIRECTION('',(0.,0.,1.)); #8=DIRECTION('',(1.,0.,0.));
#9=VECTOR('',#7,1.);
#10=CARTESIAN_POINT('',(0.,0.,0.)); #11=CARTESIAN_POINT('',(0.,0.,6.));
#12=AXIS2_PLACEMENT_3D('',#10,#7,#8); #13=AXIS2_PLACEMENT_3D('',#11,#7,#8);
#14=PLANE('',#12); #15=PLANE('',#13);
#16=CYLINDRICAL_SURFACE('',#12,5.); #17=CYLINDRICAL_SURFACE('',#12,2.);
#20=CARTESIAN_POINT('',(5.,0.,0.)); #21=CARTESIAN_POINT('',(5.,0.,6.));
#22=VERTEX_POINT('',#20); #23=VERTEX_POINT('',#21);
#24=CIRCLE('',#12,5.); #25=CIRCLE('',#13,5.); #26=LINE('',#20,#9);
#27=EDGE_CURVE('',#22,#22,#24,.T.); #28=EDGE_CURVE('',#23,#23,#80,.T.);
#29=EDGE_CURVE('',#22,#23,#81,.T.);
#30=CARTESIAN_POINT('',(2.,0.,0.)); #31=CARTESIAN_POINT('',(2.,0.,6.));
#32=VERTEX_POINT('',#30); #33=VERTEX_POINT('',#31);
#34=CIRCLE('',#12,2.); #35=CIRCLE('',#13,2.); #36=LINE('',#30,#9);
#37=EDGE_CURVE('',#32,#32,#34,.T.); #38=EDGE_CURVE('',#33,#33,#35,.T.);
#39=EDGE_CURVE('',#32,#33,#36,.T.);
#40=ADVANCED_FACE('',(#44,#45),#14,.F.); #41=ADVANCED_FACE('',(#46,#47),#15,.T.);
#42=ADVANCED_FACE('',(#48),#16,.T.); #43=ADVANCED_FACE('',(#49),#17,.F.);
#44=FACE_BOUND('',#50,.T.); #45=FACE_BOUND('',#51,.F.);
#46=FACE_BOUND('',#52,.F.); #47=FACE_BOUND('',#53,.T.);
#48=FACE_BOUND('',#54,.T.); #49=FACE_BOUND('',#55,.F.);
#50=EDGE_LOOP('',(#60)); #51=EDGE_LOOP('',(#61));
#52=EDGE_LOOP('',(#62)); #53=EDGE_LOOP('',(#63));
#54=EDGE_LOOP('',(#64,#65,#66,#67)); #55=EDGE_LOOP('',(#68,#69,#70,#71));
#60=ORIENTED_EDGE('',*,*,#37,.T.); #61=ORIENTED_EDGE('',*,*,#27,.T.);
#62=ORIENTED_EDGE('',*,*,#38,.T.); #63=ORIENTED_EDGE('',*,*,#28,.T.);
#64=ORIENTED_EDGE('',*,*,#27,.T.); #65=ORIENTED_EDGE('',*,*,#29,.T.);
#66=ORIENTED_EDGE('',*,*,#28,.F.); #67=ORIENTED_EDGE('',*,*,#29,.F.);
#68=ORIENTED_EDGE('',*,*,#37,.T.); #69=ORIENTED_EDGE('',*,*,#39,.T.);
#70=ORIENTED_EDGE('',*,*,#38,.F.); #71=ORIENTED_EDGE('',*,*,#39,.F.);
#80=SURFACE_CURVE('',#25,(#82,#83),.PCURVE_S1.);
#81=SEAM_CURVE('',#26,(#84,#85),.PCURVE_S1.);
#82=PCURVE('',#15,#86); #83=PCURVE('',#16,#87);
#84=PCURVE('',#16,#88); #85=PCURVE('',#16,#89);
#86=DEFINITIONAL_REPRESENTATION('',(#90),#94);
#87=DEFINITIONAL_REPRESENTATION('',(#91),#94);
#88=DEFINITIONAL_REPRESENTATION('',(#92),#94);
#89=DEFINITIONAL_REPRESENTATION('',(#93),#94);
#90=CIRCLE('',#95,5.); #91=LINE('',#96,#97);
#92=LINE('',#98,#99); #93=LINE('',#100,#99);
#94=(GEOMETRIC_REPRESENTATION_CONTEXT(2) PARAMETRIC_REPRESENTATION_CONTEXT() REPRESENTATION_CONTEXT('',''));
#95=AXIS2_PLACEMENT_2D('',#100,#101);
#96=CARTESIAN_POINT('',(0.,6.)); #97=VECTOR('',#101,1.);
#98=CARTESIAN_POINT('',(6.28318530718,0.)); #99=VECTOR('',#102,1.);
#100=CARTESIAN_POINT('',(0.,0.)); #101=DIRECTION('',(1.,0.)); #102=DIRECTION('',(0.,1.));
");
    let read = |s: &str| {
        let doc = Document::parse(s, &Limits::default()).unwrap();
        doc.entity(1)
            .unwrap()
            .boundary(2, &BoundaryValidationPolicy::default())
    };
    let washer = read(&text).unwrap();
    assert!(washer.report.all_trims_checked());
    assert_eq!(washer.report.shells[0].euler_characteristic, 0);
    for (from, to) in [
        ("6.28318530718", "0."),
        ("#93=LINE('',#100", "#93=LINE('',#98"),
        ("#95,5.", "#95,4."),
        ("(0.,6.)", "(0.,5.)"),
        ("#101,1.", "#102,1."),
        (".RADIAN.", ".DEGREE."),
        ("#44=FACE_BOUND('',#50,.T.", "#44=FACE_BOUND('',#50,.F."),
    ] {
        assert!(read(&text.replace(from, to)).is_err(), "accepted {to}");
    }
}

#[test]
fn linked_breps_leave_assembly_frames_intact_and_diagnose_competing_geometry() {
    let read = |extra: &str| {
        let data = FRAMES.replace(
            "#11=ADVANCED_BREP_SHAPE_REPRESENTATION",
            "#11=SHAPE_REPRESENTATION",
        );
        let input = file(&format!(
            "{data}
#41=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#44),#31);
#42=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#45),#31);
#43=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#45),#30);
#44=MANIFOLD_SOLID_BREP('',#46);
#45=MANIFOLD_SOLID_BREP('',#47);
{extra}"
        ));
        let doc = Document::parse(&input, &Limits::default()).unwrap();
        let links = doc.shape_links().unwrap();
        let placed = doc.product_graph().unwrap().placements(2).unwrap();
        assert_eq!(placed[1].representation.number(), 11);
        assert_eq!(
            links.geometry(placed[0].representation).unwrap().number(),
            10
        );
        links.geometry(placed[1].representation).map(Entity::number)
    };
    assert_eq!(read(""), Ok(11));
    for pair in ["#41,#11", "#11,#41"] {
        assert_eq!(
            read(&format!(
                "#50=SHAPE_REPRESENTATION_RELATIONSHIP('','',{pair});"
            )),
            Ok(41)
        );
    }
    assert_eq!(
        read("#50=SHAPE_REPRESENTATION_RELATIONSHIP('','',#43,#11);")
            .unwrap_err()
            .source,
        50
    );
    assert_eq!(
        read(
            "#50=SHAPE_REPRESENTATION_RELATIONSHIP('','',#41,#11);
#51=SHAPE_REPRESENTATION_RELATIONSHIP('','',#11,#42);"
        )
        .unwrap_err()
        .source,
        11
    );
}
