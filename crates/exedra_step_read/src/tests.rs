// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;
use alloc::{format, string::String, vec};

pub(crate) fn file(data: &str) -> String {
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
    assert_eq!(
        entity.find("FIRST").unwrap().unwrap().span(),
        components[0].span()
    );
    assert_eq!(
        entity.find("SECOND").unwrap().unwrap().span(),
        components[1].span()
    );
    assert!(entity.find("SEC").unwrap().is_none());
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
fn record_boundaries_preserve_trivia_offsets_across_prefix_windows() {
    let first = "#1=A('a;''b',/* ; */'β');";
    let second = "#2=B(#1);";
    let source = file(&format!("/* ; */ {first} /* ; */ {second}"));
    let at = source.find("DATA;").unwrap() + "DATA;".len();
    let end = source.find(first).unwrap() + first.len();
    for depth in 2..=end - at + 1 {
        let limits = Limits {
            depth,
            ..Limits::default()
        };
        let doc = Document::parse(&source, &limits).unwrap();
        assert_eq!(&source[doc.entity(1).unwrap().span()], first);
        assert_eq!(&source[doc.entity(2).unwrap().span()], second);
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
fn washer_file() -> String {
    // Hole first, no explicit outer bounds. The inner wall reverses
    // its bound and its surface. Both walls reuse a single axial edge.
    file("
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
")
}

#[cfg(feature = "analytic")]
#[test]
fn open_trim_joins_preserve_both_edge_roles_on_a_reversed_rim() {
    use exedra_analytic::validation::BoundaryValidationPolicy;
    let policy = BoundaryValidationPolicy {
        max_gap: 1e-5,
        ..Default::default()
    };
    let source = washer_file();
    let doc = Document::parse(&source, &Limits::default()).unwrap();
    doc.entity(1)
        .unwrap()
        .visit_trim_gaps(2, &policy, |_| panic!())
        .unwrap();

    // Displace the cylindrical chart of the top rim by one micrometre.
    let shifted = source.replace(
        "#91=LINE('',#96,#97);",
        "
#91=B_SPLINE_CURVE_WITH_KNOTS('',1,(#103,#104),.UNSPECIFIED.,.F.,.F.,(2,2),(0.,1.),.UNSPECIFIED.);
#103=CARTESIAN_POINT('',(0.,6.001)); #104=CARTESIAN_POINT('',(6.28318530718,6.001));",
    );
    let doc = Document::parse(&shifted, &Limits::default()).unwrap();
    let rep = doc.entity(1).unwrap();
    let mut gaps = Vec::new();
    rep.visit_trim_gaps(2, &policy, |gap| gaps.push(gap))
        .unwrap();
    assert_eq!(gaps.len(), 2, "{gaps:?}");
    for gap in &gaps {
        assert_eq!((gap.face, gap.loop_index), (42, 0));
        assert!((gap.distance_m.unwrap() - 1e-6).abs() < 1e-14);
    }
    assert_eq!((gaps[0].coedge, gaps[0].edges), (1, [29, 28]));
    assert_eq!((gaps[1].coedge, gaps[1].edges), (2, [28, 29]));
    assert!(matches!(
        rep.inspect_boundary(2, &policy),
        Err(solid::SolidError::Geometry {
            source: 42,
            error: exedra_analytic::body::BodyError::TrimClosure { .. }
        })
    ));
}

#[cfg(feature = "analytic")]
fn two_rim_washer() -> String {
    // No seam edges. The inner wall has opposite sense, and the two
    // bounds of the outer wall are listed top first.
    washer_file()
        .replace("(#48),#16", "(#110,#48),#16")
        .replace("(#49),#17", "(#49,#111),#17")
        .replace("#64,#65,#66,#67", "#64")
        .replace("#68,#69,#70,#71", "#68")
        .replace(
            "#54=EDGE_LOOP",
            "
#110=FACE_BOUND('',#112,.T.); #111=FACE_BOUND('',#113,.F.);
#112=EDGE_LOOP('',(#66)); #113=EDGE_LOOP('',(#70));
#54=EDGE_LOOP",
        )
}

#[cfg(feature = "analytic")]
#[test]
fn cylindrical_hole_uses_the_exterior_turn_even_when_listed_first() {
    use exedra_analytic::validation::{BoundaryValidationPolicy, TrimProof, TrimValidation};
    // The cylinder seam is at zero. The inner loop starts at -pi/2.
    // Omit the neighboring faces to keep the four incidence faults visible.
    let text = washer_file()
        .replace("(#48),#16", "(#110,#48),#16")
        .replace("#48=FACE_BOUND", "#48=FACE_OUTER_BOUND")
        .replace(
            "#54=EDGE_LOOP",
            "
#110=FACE_BOUND('',#111,.F.);
#111=EDGE_LOOP('',(#112,#113,#114,#115));
#112=ORIENTED_EDGE('',*,*,#116,.T.); #113=ORIENTED_EDGE('',*,*,#117,.T.);
#114=ORIENTED_EDGE('',*,*,#118,.F.); #115=ORIENTED_EDGE('',*,*,#119,.F.);
#116=EDGE_CURVE('',#120,#121,#126,.T.); #117=EDGE_CURVE('',#121,#123,#128,.T.);
#118=EDGE_CURVE('',#122,#123,#127,.T.); #119=EDGE_CURVE('',#120,#122,#129,.T.);
#120=VERTEX_POINT('',#130); #121=VERTEX_POINT('',#131);
#122=VERTEX_POINT('',#132); #123=VERTEX_POINT('',#133);
#124=AXIS2_PLACEMENT_3D('',#134,#7,#8); #125=AXIS2_PLACEMENT_3D('',#135,#7,#8);
#126=CIRCLE('',#124,5.); #127=CIRCLE('',#125,5.);
#128=LINE('',#131,#9); #129=LINE('',#130,#9);
#130=CARTESIAN_POINT('',(0.,-5.,2.)); #131=CARTESIAN_POINT('',(3.,-4.,2.));
#132=CARTESIAN_POINT('',(0.,-5.,4.)); #133=CARTESIAN_POINT('',(3.,-4.,4.));
#134=CARTESIAN_POINT('',(0.,0.,2.)); #135=CARTESIAN_POINT('',(0.,0.,4.));
#54=EDGE_LOOP",
        );
    let doc = Document::parse(&text, &Limits::default()).unwrap();
    let b = doc
        .entity(1)
        .unwrap()
        .inspect_boundary(2, &BoundaryValidationPolicy::default())
        .unwrap();
    let wall = &b.body.faces()[2];
    assert_eq!(wall.loops.len(), 2);
    assert!(wall.loops[0].index() > wall.loops[1].index());
    let hole = b.body.trim_curve(wall.loops[1], 0).unwrap();
    assert!(hole.bounds().unwrap()[0][0] > core::f64::consts::PI);
    assert_eq!(
        b.report.face_trims[2],
        Some(TrimValidation::Certified(TrimProof::Polygon))
    );
    assert_eq!(
        b.violations().map(|(id, _)| id).collect::<Vec<_>>(),
        [116, 117, 118, 119]
    );

    // Coincident lines with different identities cannot prove a seam.
    let detached = text.replace("#22,#23,#81", "#22,#23,#26").replace(
        "#67=ORIENTED_EDGE('',*,*,#29,.F.);",
        "#67=ORIENTED_EDGE('',*,*,#136,.F.); #136=EDGE_CURVE('',#22,#23,#26,.T.);",
    );
    let doc = Document::parse(&detached, &Limits::default()).unwrap();
    let open = doc
        .entity(1)
        .unwrap()
        .inspect_boundary(2, &BoundaryValidationPolicy::default())
        .unwrap();
    assert!(matches!(
        open.report.face_trims[2],
        Some(TrimValidation::Unsupported(_))
    ));
}

#[cfg(feature = "analytic")]
#[test]
fn exact_height_washers_keep_all_four_source_rims() {
    use exedra_analytic::{
        body::FaceId,
        validation::{BoundaryValidationPolicy, SectionContact, SectionContacts},
    };
    let policy = BoundaryValidationPolicy::default();
    for text in [washer_file(), two_rim_washer()] {
        let doc = Document::parse(&text, &Limits::default()).unwrap();
        let b = doc.entity(1).unwrap().boundary(2, &policy).unwrap();
        let mut query = SectionContacts::prepare(&b.body, &policy, 13).unwrap();
        for (cap, wall, source) in [(0, 2, 27), (1, 2, 28), (0, 3, 37), (1, 3, 38)] {
            let pair = [FaceId(cap), FaceId(wall)];
            let SectionContact::SharedRim(rim) = query.classify(pair).unwrap() else {
                panic!("missing shared rim for {pair:?}");
            };
            assert_eq!(b.body.edge(rim).unwrap().role, source);
        }
        assert_eq!(
            query.classify([FaceId(2), FaceId(3)]),
            Ok(SectionContact::Separated)
        );
    }
}

#[cfg(feature = "analytic")]
#[test]
fn two_rims_keep_the_source_vertices_and_supply_one_seam_per_wall() {
    use exedra_analytic::validation::BoundaryValidationPolicy;
    let text = two_rim_washer();
    let doc = Document::parse(&text, &Limits::default()).unwrap();
    let rep = doc.entity(1).unwrap();
    let policy = BoundaryValidationPolicy {
        max_coedges: 12,
        ..Default::default()
    };
    let b = rep.boundary(2, &policy).unwrap();
    assert!(b.report.all_trims_checked());
    assert_eq!(b.report.shells[0].euler_characteristic, 0);
    assert_eq!(b.body.vertices().len(), 4);
    assert_eq!(b.body.edges().len(), 6);
    assert_eq!(
        b.inferred_seams().map(|(_, role)| role).collect::<Vec<_>>(),
        [42, 43]
    );
    for (edge, role) in b.inferred_seams() {
        assert_eq!(b.body.edge(edge).unwrap().role, role);
    }
    let mut sources = b.body.edges().iter().map(|e| e.role).collect::<Vec<_>>();
    sources.sort_unstable();
    assert_eq!(sources, [27, 28, 37, 38, 42, 43]);
    let result = b
        .body
        .realize(
            exedra_math::Placement3::IDENTITY,
            &exedra_analytic::realize::RealizationPolicy::default(),
        )
        .unwrap();
    assert!(result.mesh.boundary_loops().unwrap().is_empty());
    assert!(
        rep.boundary(
            2,
            &BoundaryValidationPolicy {
                max_coedges: 11,
                ..policy
            }
        )
        .is_err()
    );
}

#[cfg(feature = "analytic")]
#[test]
fn staggered_rims_keep_both_starts_and_split_the_neighbor_in_either_face_order() {
    use exedra_analytic::validation::BoundaryValidationPolicy;
    let text = two_rim_washer().replace("(2.,0.,6.)", "(0.,2.,6.)");
    for text in [
        text.clone(),
        text.replace("#40,#41,#42,#43", "#43,#42,#41,#40"),
        text.replace("#33,#33,#35,.T.", "#33,#33,#35,.F.")
            .replace(
                "#70=ORIENTED_EDGE('',*,*,#38,.F.",
                "#70=ORIENTED_EDGE('',*,*,#38,.T.",
            )
            .replace(
                "#62=ORIENTED_EDGE('',*,*,#38,.T.",
                "#62=ORIENTED_EDGE('',*,*,#38,.F.",
            ),
    ] {
        let doc = Document::parse(&text, &Limits::default()).unwrap();
        let rep = doc.entity(1).unwrap();
        let policy = BoundaryValidationPolicy {
            max_coedges: 14,
            ..Default::default()
        };
        let b = rep.boundary(2, &policy).unwrap();
        assert!(b.report.all_trims_checked(), "{:?}", b.report.face_trims);
        assert_eq!(b.report.coedges, 14);
        assert_eq!(b.report.shells[0].euler_characteristic, 0);
        assert_eq!(b.inferred_seams().count(), 2);
        let vertex =
            |source| b.body.vertices()[b.vertex_sources.iter().position(|&s| s == source).unwrap()];
        assert_eq!(vertex(33), [0., 0.002, 0.006]);
        let split = vertex(38);
        assert!((split[0] - 0.002).abs() < 1e-15 && split[1].abs() < 1e-15);
        let mut ranges = b
            .body
            .edges()
            .iter()
            .filter(|e| e.role == 38)
            .map(|e| e.regular().unwrap().1.bounds());
        let [start, cut] = ranges.next().unwrap();
        let [next, end] = ranges.next().unwrap();
        assert_eq!([start, end], [0., core::f64::consts::TAU]);
        assert_eq!(cut, next);
        assert!(ranges.next().is_none());
        let realized = b
            .body
            .realize(
                exedra_math::Placement3::IDENTITY,
                &exedra_analytic::realize::RealizationPolicy::default(),
            )
            .unwrap();
        assert!(realized.mesh.boundary_loops().unwrap().is_empty());
        let short = BoundaryValidationPolicy {
            max_coedges: 13,
            ..policy
        };
        assert!(matches!(
            rep.boundary(2, &short),
            Err(solid::SolidError::Data(DataError {
                problem: DataProblem::Expected("coedge budget"),
                ..
            }))
        ));
    }
}

#[cfg(feature = "analytic")]
#[test]
fn circular_rims_keep_orientation_and_check_the_whole_support() {
    use exedra_analytic::validation::BoundaryValidationPolicy;
    let text = two_rim_washer();
    let read = |s: &str| {
        let doc = Document::parse(s, &Limits::default()).unwrap();
        doc.entity(1)
            .unwrap()
            .boundary(2, &BoundaryValidationPolicy::default())
    };
    // The same physical rims may begin away from the surface reference
    // direction. Rotate both starts and reverse one circle's geometry.
    let rotated = text
        .replace("(2.,0.,0.)", "(0.,2.,0.)")
        .replace("(2.,0.,6.)", "(0.,2.,6.)")
        .replace("#32,#32,#34,.T.", "#32,#32,#34,.F.")
        .replace("#37,.T.", "#37,.F.");
    assert!(read(&rotated).unwrap().report.all_trims_checked());
    // An inner spherical zone of radius sqrt(13) meets the two
    // radius-2 rims at heights ±3. Its authored axis is transverse.
    let zone = text.replace(
        "#17=CYLINDRICAL_SURFACE('',#12,2.);",
        "#17=SPHERICAL_SURFACE('',#120,3.605551275463989);
         #120=AXIS2_PLACEMENT_3D('',#121,#8,#7);
         #121=CARTESIAN_POINT('',(0.,0.,3.));",
    );
    let band = read(&zone).unwrap();
    assert!(band.report.all_trims_checked());
    let mass = band
        .body
        .mass_properties(&BoundaryValidationPolicy::default())
        .unwrap();
    assert!((mass.volume * 1e9 - 90. * core::f64::consts::PI).abs() < 1e-10);
    let shifted = zone.replace("(2.,0.,6.)", "(0.,2.,6.)");
    let b = read(&shifted).unwrap();
    assert!(b.report.all_trims_checked());
    let realized = b
        .body
        .realize(
            exedra_math::Placement3::IDENTITY,
            &exedra_analytic::realize::RealizationPolicy::default(),
        )
        .unwrap();
    assert!(realized.mesh.boundary_loops().unwrap().is_empty());
    assert!(read(&shifted.replace("3.605551275463989", "3.6")).is_err());
    assert!(read(&zone.replace("3.605551275463989", "3.6")).is_err());
    for (from, to, source) in [
        (
            "#110=FACE_BOUND('',#112,.T.",
            "#110=FACE_BOUND('',#112,.F.",
            28,
        ),
        (
            "#96=CARTESIAN_POINT('',(0.,6.))",
            "#96=CARTESIAN_POINT('',(0.,7.))",
            28,
        ),
        (
            "#112=EDGE_LOOP('',(#66))",
            "#112=EDGE_LOOP('',(#66,#66))",
            112,
        ),
        ("#49,#111", "#49,#49", 43),
    ] {
        let err = read(&text.replace(from, to)).unwrap_err();
        assert!(
            matches!(err,solid::SolidError::Data(DataError{source:id,..}) if id==source),
            "{from}: {err}"
        );
    }
}

#[cfg(feature = "analytic")]
fn cap_file() -> String {
    file(
        "
#1=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#2),#3);
#2=MANIFOLD_SOLID_BREP('',#6);
#3=(GLOBAL_UNIT_ASSIGNED_CONTEXT((#4,#5)) REPRESENTATION_CONTEXT('',''));
#4=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
#5=(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.));
#6=CLOSED_SHELL('',(#7,#8));
#7=ADVANCED_FACE('',(#9),#10,.T.);
#8=ADVANCED_FACE('',(#11,#12),#13,.T.);
#9=FACE_OUTER_BOUND('',#14,.T.); #10=PLANE('',#15);
#11=FACE_BOUND('',#16,.T.); #12=FACE_OUTER_BOUND('',#17,.T.);
#13=CONICAL_SURFACE('',#15,4.,0.7853981633974483);
#14=EDGE_LOOP('',(#18)); #16=VERTEX_LOOP('',#19); #17=EDGE_LOOP('',(#20));
#18=ORIENTED_EDGE('',*,*,#21,.T.); #20=ORIENTED_EDGE('',*,*,#21,.F.);
#21=EDGE_CURVE('',#22,#22,#23,.T.); #23=CIRCLE('',#15,4.);
#22=VERTEX_POINT('',#24); #24=CARTESIAN_POINT('',(4.,0.,0.));
#19=VERTEX_POINT('',#25); #25=CARTESIAN_POINT('',(0.,0.,-4.));
#15=AXIS2_PLACEMENT_3D('',#26,#27,#28);
#26=CARTESIAN_POINT('',(0.,0.,0.)); #27=DIRECTION('',(0.,0.,1.)); #28=DIRECTION('',(1.,0.,0.));
",
    )
}

#[cfg(feature = "analytic")]
fn assert_cap_contact(b: &solid::Boundary) {
    use exedra_analytic::{
        body::FaceId,
        validation::{BoundaryValidationPolicy, SectionContact, SectionContacts},
    };
    let mut contacts =
        SectionContacts::prepare(&b.body, &BoundaryValidationPolicy::default(), 100).unwrap();
    let pair = [0, 1].map(FaceId::from_index);
    let hit = contacts.classify(pair).unwrap();
    let SectionContact::SharedRim(edge) = hit else {
        panic!("{hit:?}")
    };
    assert_eq!(b.body.edges()[edge.index()].role, 21);
    assert_eq!(contacts.classify([pair[1], pair[0]]).unwrap(), hit);
}

#[cfg(feature = "analytic")]
#[test]
fn spherical_rim_winding_selects_complementary_caps() {
    use core::f64::consts::PI;
    use exedra_analytic::{realize::RealizationPolicy, validation::BoundaryValidationPolicy};

    // Cut a 5 mm sphere 3 mm above its center. The larger cap has
    // height 8 mm and the smaller one has height 2 mm.
    let south = cap_file()
        .replace(
            "CONICAL_SURFACE('',#15,4.,0.7853981633974483);",
            "SPHERICAL_SURFACE('',#30,5.);
             #30=AXIS2_PLACEMENT_3D('',#31,#27,#28);
             #31=CARTESIAN_POINT('',(0.,0.,-3.));",
        )
        .replace("-4.", "-8.");
    let north = south
        .replace("#11,#12", "#12")
        .replace("#10,.T.", "#10,.F.")
        .replace("#14,.T.", "#14,.F.")
        .replace("#17,.T.", "#17,.F.");
    let policy = BoundaryValidationPolicy::default();
    // Rotating the polar axis through a right angle preserves both caps.
    let transverse = |s: &str| s.replace("#31,#27,#28", "#31,#28,#27");
    for (s, volume, area, z) in [
        (&south, 448. / 3., 96., -3. - 3. / 7.),
        (&north, 52. / 3., 36., -3. + 48. / 13.),
        (&transverse(&south), 448. / 3., 96., -3. - 3. / 7.),
        (&transverse(&north), 52. / 3., 36., -3. + 48. / 13.),
    ] {
        let doc = Document::parse(s, &Limits::default()).unwrap();
        let b = doc.entity(1).unwrap().boundary(2, &policy).unwrap();
        assert_cap_contact(&b);
        assert!(b.report.all_trims_checked());
        assert_eq!(b.inferred_seams().count(), 1);
        let m = b.body.mass_properties(&policy).unwrap();
        assert!((m.volume * 1e9 - volume * PI).abs() < 1e-10);
        assert!((m.surface_area * 1e6 - area * PI).abs() < 1e-10);
        assert!((m.centroid[2] * 1000. - z).abs() < 1e-12);
        let result = b
            .body
            .realize(
                exedra_math::Placement3::IDENTITY,
                &RealizationPolicy::default(),
            )
            .unwrap();
        assert!(result.mesh.boundary_loops().unwrap().is_empty());
    }
    // The vertex at the other pole cannot override the oriented circle.
    let wrong = south.replace("-8.", "2.");
    let doc = Document::parse(&wrong, &Limits::default()).unwrap();
    assert!(matches!(
        doc.entity(1).unwrap().boundary(2, &policy),
        Err(solid::SolidError::Data(DataError { source: 19, .. }))
    ));
}

#[cfg(feature = "analytic")]
#[test]
fn pole_to_pole_arcs_keep_their_identities_and_select_complementary_lunes() {
    use core::f64::consts::{FRAC_PI_2, TAU};
    use exedra_analytic::validation::BoundaryValidationPolicy;

    let text = file(
        "
#1=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#2),#3);
#2=MANIFOLD_SOLID_BREP('',#6);
#3=(GLOBAL_UNIT_ASSIGNED_CONTEXT((#4)) REPRESENTATION_CONTEXT('',''));
#4=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
#6=CLOSED_SHELL('',(#7,#8));
#7=ADVANCED_FACE('',(#9),#11,.T.);
#8=ADVANCED_FACE('',(#10),#11,.T.);
#9=FACE_BOUND('',#12,.T.); #10=FACE_BOUND('',#13,.F.);
#11=SPHERICAL_SURFACE('',#14,2.);
#12=EDGE_LOOP('',(#16,#17)); #13=EDGE_LOOP('',(#16,#17));
#14=AXIS2_PLACEMENT_3D('',#30,#31,#32);
#16=ORIENTED_EDGE('',*,*,#18,.T.);
#17=ORIENTED_EDGE('',*,*,#19,.F.);
#18=EDGE_CURVE('',#20,#21,#22,.T.);
#19=EDGE_CURVE('',#20,#21,#23,.T.);
#20=VERTEX_POINT('',#24); #21=VERTEX_POINT('',#25);
#22=CIRCLE('',#26,2.); #23=CIRCLE('',#27,2.);
#24=CARTESIAN_POINT('',(0.,0.,-2.)); #25=CARTESIAN_POINT('',(0.,0.,2.));
#26=AXIS2_PLACEMENT_3D('',#30,#32,#31);
#27=AXIS2_PLACEMENT_3D('',#30,#33,#31);
#30=CARTESIAN_POINT('',(0.,0.,0.));
#31=DIRECTION('',(0.,0.,1.)); #32=DIRECTION('',(1.,0.,0.)); #33=DIRECTION('',(0.,-1.,0.));
",
    );
    let read = |s: &str, max_coedges| {
        let doc = Document::parse(s, &Limits::default()).unwrap();
        doc.entity(1).unwrap().boundary(
            2,
            &BoundaryValidationPolicy {
                max_coedges,
                ..Default::default()
            },
        )
    };
    let pair = read(&text, 8).unwrap();
    assert!(pair.report.all_trims_checked());
    assert_eq!(pair.vertex_sources, [20, 21]);
    assert_eq!(pair.inferred_seams().count(), 0);
    for (face, width) in pair.body.faces().iter().zip([FRAC_PI_2, 3. * FRAC_PI_2]) {
        assert!((face.domain.u.span() - width).abs() < 1e-14);
    }
    let mesh = pair
        .body
        .realize(
            exedra_math::Placement3::IDENTITY,
            &exedra_analytic::realize::RealizationPolicy::default(),
        )
        .unwrap();
    assert!(mesh.report.within_tolerance());
    assert!(mesh.mesh.validate_deep().is_empty());
    assert!(mesh.mesh.boundary_loops().unwrap().is_empty());
    assert!(!mesh.pole_corners.is_empty());
    assert!(read(&text, 7).is_err());
    let single = text
        .replace("#7,#8", "#7")
        .replace("*,*,#19,.F.", "*,*,#18,.F.");
    let sphere = read(&single, 4).unwrap();
    assert_eq!(sphere.body.faces()[0].domain.u.span(), TAU);
    assert_eq!(sphere.inferred_seams().count(), 0);
    assert_eq!(sphere.body.edges()[0].role, 18);
    assert!(
        sphere
            .body
            .realize(
                exedra_math::Placement3::IDENTITY,
                &exedra_analytic::realize::RealizationPolicy::default()
            )
            .unwrap()
            .mesh
            .boundary_loops()
            .unwrap()
            .is_empty()
    );
    assert!(read(&single.replace("*,*,#18,.F.", "*,*,#18,.T."), 4).is_err());
}

#[cfg(feature = "analytic")]
#[test]
fn a_single_torus_vertex_anchors_two_periodic_seams() {
    use exedra_analytic::{realize::RealizationPolicy, validation::BoundaryValidationPolicy};
    let text = cap_file()
        .replace("#7,#8", "#8")
        .replace("#11,#12", "#11")
        .replace(
            "CONICAL_SURFACE('',#15,4.,0.7853981633974483)",
            "TOROIDAL_SURFACE('',#15,5.,2.)",
        );
    let read = |s: &str, max_coedges| {
        let doc = Document::parse(s, &Limits::default()).unwrap();
        doc.entity(1).unwrap().boundary(
            2,
            &BoundaryValidationPolicy {
                max_coedges,
                ..Default::default()
            },
        )
    };
    for point in ["7.,0.,0.", "0.,-3.,0.", "3.,4.,2.", "0.,6.2,-1.6"] {
        let part = text.replace("0.,0.,-4.", point);
        for s in [part.clone(), part.replace("#13,.T.", "#13,.F.")] {
            let b = read(&s, 4).unwrap();
            assert_eq!(b.vertex_sources, [19]);
            assert_eq!(
                b.inferred_seams().map(|(_, id)| id).collect::<Vec<_>>(),
                [8, 8]
            );
            assert!(b.report.all_trims_checked());
            assert_eq!(b.report.shells[0].euler_characteristic, 0);
            let mesh = b
                .body
                .realize(
                    exedra_math::Placement3::IDENTITY,
                    &RealizationPolicy {
                        tolerance: 1e-4,
                        ..Default::default()
                    },
                )
                .unwrap();
            assert!(mesh.report.within_tolerance());
        }
        assert!(read(&part, 3).is_err());
    }
    assert!(matches!(
        read(&text.replace("0.,0.,-4.", "5.,0.,1."), 4),
        Err(solid::SolidError::Data(DataError { source: 19, .. }))
    ));
}

#[cfg(feature = "analytic")]
#[test]
fn a_single_vertex_selects_the_polar_axis_of_a_full_sphere() {
    use exedra_analytic::validation::BoundaryValidationPolicy;
    let text = cap_file()
        .replace("#7,#8", "#8")
        .replace("#11,#12", "#11")
        .replace(
            "CONICAL_SURFACE('',#15,4.,0.7853981633974483)",
            "SPHERICAL_SURFACE('',#15,5.)",
        )
        .replace("0.,0.,-4.", "3.,4.,0.");
    let read = |s: &str, max_coedges| {
        let doc = Document::parse(s, &Limits::default()).unwrap();
        doc.entity(1).unwrap().boundary(
            2,
            &BoundaryValidationPolicy {
                max_coedges,
                ..Default::default()
            },
        )
    };
    let b = read(&text, 4).unwrap();
    assert_eq!(b.vertex_sources, [19, 8]);
    assert_eq!(b.inferred_seams().count(), 1);
    assert_eq!(b.report.shells[0].euler_characteristic, 2);
    assert!(b.report.all_trims_checked());
    let m = b
        .body
        .mass_properties(&BoundaryValidationPolicy::default())
        .unwrap();
    assert!((m.volume * 1e9 - 500. * core::f64::consts::PI / 3.).abs() < 1e-10);
    assert!(read(&text, 3).is_err());
    assert!(matches!(
        read(&text.replace("3.,4.,0.", "3.,3.,0."), 4),
        Err(solid::SolidError::Data(DataError { source: 19, .. }))
    ));
}

#[cfg(feature = "analytic")]
#[test]
fn a_seamed_cap_restores_only_the_missing_pole_side() {
    use exedra_analytic::{realize::RealizationPolicy, validation::BoundaryValidationPolicy};
    let cone = cap_file()
        .replace("#11,#12", "#12")
        .replace("EDGE_LOOP('',(#20))", "EDGE_LOOP('',(#20,#30,#31))")
        .replace(
            "#15=AXIS2_PLACEMENT_3D",
            "
        #30=ORIENTED_EDGE('',*,*,#32,.T.);
        #31=ORIENTED_EDGE('',*,*,#32,.F.);
        #32=EDGE_CURVE('',#22,#19,#33,.T.);
        #33=LINE('',#24,#34); #34=VECTOR('',#35,1.);
        #35=DIRECTION('',(-1.,0.,-1.));
        #15=AXIS2_PLACEMENT_3D",
        );
    let cap = cone.replace("CONICAL_SURFACE('',#15,4.,0.7853981633974483)", "SPHERICAL_SURFACE('',#15,4.)")
        .replace("LINE('',#24,#34)", "CIRCLE('',#36,4.); #36=AXIS2_PLACEMENT_3D('',#26,#37,#28); #37=DIRECTION('',(0.,1.,0.))");
    let read = |s: &str, max_coedges| {
        let doc = Document::parse(s, &Limits::default()).unwrap();
        doc.entity(1).unwrap().boundary(
            2,
            &BoundaryValidationPolicy {
                max_coedges,
                ..Default::default()
            },
        )
    };
    for text in [&cone, &cap] {
        for order in ["#20,#30,#31", "#31,#20,#30", "#30,#31,#20"] {
            let text = text.replace("#20,#30,#31", order);
            let b = read(&text, 5).unwrap();
            assert_eq!(b.inferred_seams().count(), 0);
            assert_eq!(b.vertex_sources, [22, 19]);
            assert_eq!(b.body.edges().len(), 3);
            assert_eq!(b.body.edges()[1].role, 32);
            assert!(b.body.edges()[2].is_collapsed());
            assert_eq!(b.body.edges()[2].role, 8);
            assert!(b.report.all_trims_checked());
            let mesh = b
                .body
                .realize(
                    exedra_math::Placement3::IDENTITY,
                    &RealizationPolicy::default(),
                )
                .unwrap();
            assert!(mesh.mesh.boundary_loops().unwrap().is_empty());
            assert!(mesh.report.within_tolerance());
            assert!(read(&text, 4).is_err());
        }
        assert!(read(&text.replace("-4.", "-3.9"), 5).is_err());
        assert!(read(&text.replace("#32,.F.", "#32,.T."), 5).is_err());
    }
}

#[cfg(feature = "analytic")]
#[test]
fn cone_tips_preserve_vertex_loops_and_identify_generated_geometry() {
    use exedra_analytic::validation::BoundaryValidationPolicy;
    // Radius and height are both 4 mm. The reference axis points
    // from the rim away from the tip, so the apex has negative height.
    let text = cap_file();
    let read = |s: &str, max_coedges| {
        let doc = Document::parse(s, &Limits::default()).unwrap();
        doc.entity(1).unwrap().boundary(
            2,
            &BoundaryValidationPolicy {
                max_coedges,
                ..Default::default()
            },
        )
    };
    for (src, tip) in [(&text, 19), (&text.replace("#11,#12", "#12"), 8)] {
        let b = read(src, 5).unwrap();
        assert_cap_contact(&b);
        assert!(b.report.all_trims_checked());
        assert_eq!(b.report.shells[0].euler_characteristic, 2);
        let apex = b.body.edges().iter().find(|e| e.is_collapsed()).unwrap();
        assert_eq!(apex.role, 8);
        assert_eq!(b.vertex_sources[apex.start.index()], tip);
        assert_eq!(
            b.inferred_seams().map(|(_, face)| face).collect::<Vec<_>>(),
            [8]
        );
        let m = b
            .body
            .mass_properties(&BoundaryValidationPolicy::default())
            .unwrap();
        assert!((m.centroid[2] + 0.001).abs() < 1e-14);
        assert!((m.volume - core::f64::consts::PI * 64e-9 / 3.).abs() < 1e-18);
        let mesh = b
            .body
            .realize(
                exedra_math::Placement3::IDENTITY,
                &exedra_analytic::realize::RealizationPolicy::default(),
            )
            .unwrap();
        assert!(mesh.mesh.boundary_loops().unwrap().is_empty());
        assert!(read(src, 4).is_err());
    }
    let bad = text.replace("-4.", "-3.9");
    assert!(matches!(
        read(&bad, 5),
        Err(solid::SolidError::Data(DataError { source: 19, .. }))
    ));
}

#[cfg(feature = "analytic")]
#[test]
fn washer_checks_both_seam_lines_and_each_rim_chart() {
    use exedra_analytic::validation::BoundaryValidationPolicy;
    let text = washer_file();
    let read = |s: &str| {
        let doc = Document::parse(s, &Limits::default()).unwrap();
        doc.entity(1)
            .unwrap()
            .boundary(2, &BoundaryValidationPolicy::default())
    };
    let washer = read(&text).unwrap();
    assert_eq!(washer.inferred_seams().count(), 0);
    assert!(washer.report.all_trims_checked());
    assert_eq!(washer.report.shells[0].euler_characteristic, 0);
    // The inside wall traverses the same nonlinear generator twice.
    // Reverse the authored spline and its edge orientation together.
    let curved_speed = text
        .replace(
            "#36=LINE('',#30,#9);",
            "#110=CARTESIAN_POINT('',(2.,0.,1.));
         #36=B_SPLINE_CURVE_WITH_KNOTS('',2,(#31,#110,#30),.UNSPECIFIED.,.F.,.U.,
           (3,3),(-4.,0.),.UNSPECIFIED.);",
        )
        .replace("#32,#33,#36,.T.", "#32,#33,#36,.F.");
    let spline = read(&curved_speed).unwrap();
    assert!(spline.report.all_trims_checked());
    let mut copies = spline
        .body
        .trims()
        .iter()
        .flat_map(|ring| &ring.curves)
        .filter(|trim| matches!(trim, exedra_analytic::body::TrimCurve::Nurbs { .. }))
        .map(|trim| trim.evaluate(0.5).unwrap());
    let [a, b] = [copies.next().unwrap(), copies.next().unwrap()];
    assert!(copies.next().is_none());
    assert_eq!((a[0] - b[0]).abs(), core::f64::consts::TAU);
    assert!((a[1] - 0.002).abs() < 1e-14 && a[1] == b[1]);
    assert!(matches!(
        read(&curved_speed.replace("(2.,0.,1.)", "(2.,1.,1.)")),
        Err(solid::SolidError::Data(DataError { source: 39, .. }))
    ));
    assert!(read(&curved_speed.replace("#32,#33,#36,.F.", "#32,#33,#36,.T.")).is_err());

    // Declaring a 0.01 mm uncertainty does not authorize a 0.001 mm gap
    // between the upper circle and its parameter curve on the cap.
    let offset = text.replace("#95,5.", "#95,4.999").replace(
        "#3=(GLOBAL_UNIT_ASSIGNED_CONTEXT",
        "#110=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.01),#4,'distance',$);
         #3=(GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#110)) GLOBAL_UNIT_ASSIGNED_CONTEXT",
    );
    let doc = Document::parse(&offset, &Limits::default()).unwrap();
    let rep = doc.entity(1).unwrap();
    let declared = rep.length_uncertainty().unwrap().unwrap();
    let mut policy = BoundaryValidationPolicy::default();
    assert!(rep.boundary(2, &policy).is_err());
    policy.max_gap = declared.metres;
    rep.boundary(2, &policy).unwrap();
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

#[cfg(feature = "analytic")]
#[test]
fn two_reversed_walls_share_a_nonplanar_spline_ring() {
    // Split the inner wall at two rational half-circles with varying
    // height. The second arc is authored against its edge direction.
    let text = washer_file()
        .replace("#42,#43)", "#42,#43,#130)")
        .replace("#39=EDGE_CURVE('',#32,#33,", "#39=EDGE_CURVE('',#32,#112,")
        .replace("#68,#69,#70,#71", "#68,#69,#122,#121,#71")
        .replace("#40=ADVANCED_FACE", "
#110=CARTESIAN_POINT('',(2.,0.,3.)); #111=CARTESIAN_POINT('',(-2.,0.,3.));
#112=VERTEX_POINT('',#110); #113=VERTEX_POINT('',#111);
#114=CARTESIAN_POINT('',(2.,2.,4.)); #115=CARTESIAN_POINT('',(0.,2.,3.));
#116=CARTESIAN_POINT('',(-2.,2.,4.)); #117=CARTESIAN_POINT('',(2.,-2.,2.));
#118=CARTESIAN_POINT('',(0.,-2.,3.)); #119=CARTESIAN_POINT('',(-2.,-2.,2.));
#120=EDGE_CURVE('',#112,#33,#36,.T.);
#121=ORIENTED_EDGE('',*,*,#127,.F.); #122=ORIENTED_EDGE('',*,*,#128,.F.);
#123=ORIENTED_EDGE('',*,*,#127,.T.); #124=ORIENTED_EDGE('',*,*,#128,.T.);
#125=ORIENTED_EDGE('',*,*,#120,.T.); #126=ORIENTED_EDGE('',*,*,#120,.F.);
#127=EDGE_CURVE('',#112,#113,#133,.T.); #128=EDGE_CURVE('',#113,#112,#134,.F.);
#130=ADVANCED_FACE('',(#131),#17,.F.);
#131=FACE_BOUND('',#132,.F.); #132=EDGE_LOOP('',(#123,#124,#125,#70,#126));
#133=(BOUNDED_CURVE() B_SPLINE_CURVE(2,(#110,#114,#115,#116,#111),.UNSPECIFIED.,.F.,.U.)
 B_SPLINE_CURVE_WITH_KNOTS((3,2,3),(0.,0.5,1.),.UNSPECIFIED.) CURVE()
 GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_CURVE((1.,0.7071067811865476,1.,0.7071067811865476,1.)) REPRESENTATION_ITEM(''));
#134=(BOUNDED_CURVE() B_SPLINE_CURVE(2,(#110,#117,#118,#119,#111),.UNSPECIFIED.,.F.,.U.)
 B_SPLINE_CURVE_WITH_KNOTS((3,2,3),(0.,0.5,1.),.UNSPECIFIED.) CURVE()
 GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_CURVE((1.,0.7071067811865476,1.,0.7071067811865476,1.)) REPRESENTATION_ITEM(''));
#40=ADVANCED_FACE");
    let read = |s: &str| {
        Document::parse(s, &Limits::default())
            .unwrap()
            .entity(1)
            .unwrap()
            .boundary(
                2,
                &exedra_analytic::validation::BoundaryValidationPolicy::default(),
            )
    };
    let shell = read(&text).unwrap();
    assert!(
        shell.report.all_trims_checked(),
        "{:?}",
        shell.report.face_trims
    );
    assert_eq!(shell.report.shells[0].euler_characteristic, 0);
    assert_eq!(
        shell
            .body
            .trims()
            .iter()
            .flat_map(|t| &t.curves)
            .filter(|c| matches!(c, exedra_analytic::body::TrimCurve::ProjectedRim { .. }))
            .count(),
        4
    );
    let result = shell
        .body
        .realize(
            exedra_math::Placement3::IDENTITY,
            &exedra_analytic::realize::RealizationPolicy {
                tolerance: 1e-5,
                ..exedra_analytic::realize::RealizationPolicy::default()
            },
        )
        .unwrap();
    assert!(result.report.within_tolerance());
    assert!(result.mesh.boundary_loops().unwrap().is_empty());
    assert!(read(&text.replace("#112,#134,.F.", "#112,#134,.T.")).is_err());
    assert!(read(&text.replace("(2.,-2.,2.)", "(2.,-2.01,2.)")).is_err());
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

#[cfg(feature = "analytic")]
#[test]
fn ring_torus_checks_both_periods_and_keeps_the_seam_edges() {
    use exedra_analytic::realize::RealizationPolicy;
    use exedra_math::Placement3;
    let text = file(
        "
#1=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#2),#3);
#2=MANIFOLD_SOLID_BREP('',#6);
#3=(GLOBAL_UNIT_ASSIGNED_CONTEXT((#4,#5)) REPRESENTATION_CONTEXT('',''));
#4=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
#5=(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.));
#6=CLOSED_SHELL('',(#7));
#7=ADVANCED_FACE('',(#8),#9,.T.);
#8=FACE_OUTER_BOUND('',#10,.T.);
#9=TOROIDAL_SURFACE('',#11,6.,2.);
#10=EDGE_LOOP('',(#21,#22,#23,#24));
#11=AXIS2_PLACEMENT_3D('',#12,#13,#14);
#12=CARTESIAN_POINT('',(0.,0.,0.)); #13=DIRECTION('',(0.,0.,1.));
#14=DIRECTION('',(1.,0.,0.)); #15=CARTESIAN_POINT('',(6.,0.,0.));
#16=AXIS2_PLACEMENT_3D('',#15,#17,#14); #17=DIRECTION('',(0.,-1.,0.));
#18=CARTESIAN_POINT('',(8.,0.,0.)); #19=VERTEX_POINT('',#18);
#21=ORIENTED_EDGE('',*,*,#25,.T.); #22=ORIENTED_EDGE('',*,*,#26,.T.);
#23=ORIENTED_EDGE('',*,*,#25,.F.); #24=ORIENTED_EDGE('',*,*,#26,.F.);
#25=EDGE_CURVE('',#19,#19,#29,.T.); #26=EDGE_CURVE('',#19,#19,#30,.T.);
#27=CIRCLE('',#11,8.); #28=CIRCLE('',#16,2.);
#29=SEAM_CURVE('',#27,(#31,#32),.PCURVE_S1.);
#30=SEAM_CURVE('',#28,(#33,#34),.PCURVE_S2.);
#31=PCURVE('',#9,#35); #32=PCURVE('',#9,#36);
#33=PCURVE('',#9,#37); #34=PCURVE('',#9,#38);
#35=DEFINITIONAL_REPRESENTATION('',(#39),#3);
#36=DEFINITIONAL_REPRESENTATION('',(#40),#3);
#37=DEFINITIONAL_REPRESENTATION('',(#41),#3);
#38=DEFINITIONAL_REPRESENTATION('',(#42),#3);
#39=LINE('',#43,#46); #40=LINE('',#44,#46);
#41=LINE('',#45,#47); #42=LINE('',#43,#47);
#43=CARTESIAN_POINT('',(0.,0.));
#44=CARTESIAN_POINT('',(0.,6.28318530718));
#45=CARTESIAN_POINT('',(6.28318530718,0.));
#46=VECTOR('',#48,1.); #47=VECTOR('',#49,1.);
#48=DIRECTION('',(1.,0.)); #49=DIRECTION('',(0.,1.));",
    );
    let read = |s: &str| {
        Document::parse(s, &Limits::default())
            .unwrap()
            .entity(1)
            .unwrap()
            .boundary(
                2,
                &exedra_analytic::validation::BoundaryValidationPolicy::default(),
            )
    };
    let direct = text
        .replace("#19,#29,", "#19,#27,")
        .replace("#19,#30,", "#19,#28,");
    // Split the parallel into a quarter turn and its complementary major
    // arc. Both occurrences must still share every sample across the seam.
    let split = direct
        .replace("#21,#22,#23,#24", "#21,#53,#22,#54,#23,#24")
        .replace(
            "#19,#19,#27,.T.);",
            "#19,#51,#27,.T.);
#50=CARTESIAN_POINT('',(0.,8.,0.)); #51=VERTEX_POINT('',#50);
#52=EDGE_CURVE('',#51,#19,#27,.T.);
#53=ORIENTED_EDGE('',*,*,#52,.T.); #54=ORIENTED_EDGE('',*,*,#52,.F.);",
        );
    // A rational spline on both copies of the parallel must retain the
    // same canonical parameter, even on the reversed seam occurrence.
    let spline = split.replace("#19,#51,#27,.T.);", "#19,#51,#56,.T.);
#55=CARTESIAN_POINT('',(8.,8.,0.));
#56=(BOUNDED_CURVE() B_SPLINE_CURVE(2,(#18,#55,#50),.UNSPECIFIED.,.F.,.U.)
 B_SPLINE_CURVE_WITH_KNOTS((3,3),(2.,5.),.UNSPECIFIED.) CURVE()
 GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_CURVE((1.,0.7071067811865476,1.)) REPRESENTATION_ITEM(''));");
    let b = read(&spline).unwrap();
    let copies = b.body.trims()[0]
        .curves
        .iter()
        .filter_map(|curve| {
            if let exedra_analytic::body::TrimCurve::ProjectedSpline { turns, .. } = curve {
                Some(*turns)
            } else {
                None
            }
        })
        .collect::<Vec<_>>();
    assert_eq!(copies, [[0, 0], [0, 1]]);
    assert!(!b.report.all_trims_checked());
    assert!(matches!(
        read(&spline.replace("(8.,8.,0.)", "(8.,8.,1.)")),
        Err(solid::SolidError::Data(DataError { source: 25, .. }))
    ));
    for (src, vertices, edges) in [
        (&text, &[19][..], &[25, 26][..]),
        (&direct, &[19][..], &[25, 26][..]),
        (&split, &[19, 51][..], &[25, 52, 26][..]),
    ] {
        let b = read(src).unwrap();
        assert!(b.report.all_trims_checked());
        assert_eq!(b.report.shells[0].euler_characteristic, 0);
        assert_eq!(b.vertex_sources, vertices);
        assert_eq!(
            b.body.edges().iter().map(|e| e.role).collect::<Vec<_>>(),
            edges
        );
        let f = &b.body.faces()[0];
        assert_eq!(f.role, 7);
        for interval in [f.domain.u, f.domain.v] {
            assert_eq!(interval.span(), core::f64::consts::TAU);
        }
        let policy = RealizationPolicy {
            max_edge_segments: 200,
            tolerance: 1e-5,
            ..Default::default()
        };
        let result = b.body.realize(Placement3::IDENTITY, &policy).unwrap();
        assert!(result.report.within_tolerance());
        if src == &split {
            // The split parallel takes the chart path. Check its geometric
            // bound independently at edge midpoints and triangle centers.
            assert!(result.report.work.trim_generated_vertices > 0);
            let bound = result.report.max_surface_deviation
                + result.report.max_vertex_displacement
                + result.report.geometry_gap;
            for &(face, _) in &result.mesh_faces {
                let mut corners = result.mesh.face_loop(face).map(|edge| {
                    result
                        .mesh
                        .vertex_position(result.mesh.to_vertex(edge).unwrap())
                        .unwrap()
                        .map(f64::from)
                });
                let p: [_; 3] = core::array::from_fn(|_| corners.next().unwrap());
                for weights in [[1., 1., 0.], [1., 0., 1.], [0., 1., 1.], [1., 1., 1.]] {
                    let [x, y, z] = core::array::from_fn(|axis| {
                        exedra_math::dot(p.map(|v| v[axis]), weights) / weights.iter().sum::<f64>()
                    });
                    let radius = exedra_math::norm([x, y, 0.]);
                    let error = (exedra_math::norm([radius - 0.006, z, 0.]) - 0.002).abs();
                    assert!(error <= bound, "{error} > {bound}");
                }
            }
        }
        assert!(result.mesh.boundary_loops().unwrap().is_empty());
    }
    for (old, new) in [
        ("#11,6.,2.", "#11,2.,2."),
        ("#11,6.,2.", "#11,6.,-2."),
        ("#11,6.,2.", "#11,6.,1.9"),
        ("6.28318530718,0.", "0.,0."),
        ("0.,6.28318530718", "0.,0."),
        ("#43,#46", "#43,#47"),
        ("#45,#47", "#45,#46"),
        ("(0.,1.)", "(0.,-1.)"),
        (".RADIAN.", ".DEGREE."),
        ("#25,.F.", "#25,.T."),
        ("#10,.T.", "#10,.F."),
    ] {
        let changed = text.replace(old, new);
        assert_ne!(changed, text);
        assert!(read(&changed).is_err(), "accepted {new}");
    }
}

#[cfg(feature = "analytic")]
const SPLINES: &str = "
#1=CARTESIAN_POINT('',(1.,0.,0.)); #2=CARTESIAN_POINT('',(1.,1.,0.));
#3=CARTESIAN_POINT('',(0.,1.,0.)); #4=CARTESIAN_POINT('',(-1.,1.,0.));
#5=B_SPLINE_CURVE_WITH_KNOTS('',2,(#1,#2,#3,#4),.UNSPECIFIED.,.F.,.U.,
 (3,1,3),(-3.,-1.,4.),.UNSPECIFIED.);
#6=(BOUNDED_CURVE() B_SPLINE_CURVE(2,(#1,#2,#3),.CIRCULAR_ARC.,.F.,.F.)
 B_SPLINE_CURVE_WITH_KNOTS((3,3),(4.,8.),.PIECEWISE_BEZIER_KNOTS.)
 CURVE() GEOMETRIC_REPRESENTATION_ITEM()
 RATIONAL_B_SPLINE_CURVE((1.,0.7071067811865476,1.)) REPRESENTATION_ITEM(''));
#7=CARTESIAN_POINT('',(2.,3.)); #8=CARTESIAN_POINT('',(5.,7.));
#9=B_SPLINE_CURVE_WITH_KNOTS('',1,(#7,#8),.POLYLINE_FORM.,.F.,.F.,
 (1,1,1,1),(-1.,0.,1.,2.),.UNIFORM_KNOTS.);";

#[cfg(feature = "analytic")]
#[test]
fn spline_curves_preserve_source_coordinates_knots_and_rational_weights() {
    let text = file(SPLINES);
    let doc = Document::parse(&text, &Limits::default()).unwrap();
    let c = doc.entity(5).unwrap().spline_curve::<3>().unwrap();
    assert_eq!(c.order(), 3);
    assert_eq!(c.knots(), [-3., -3., -3., -1., 4., 4., 4.]);
    assert_eq!(c.domain(), [-3., 4.]);
    assert!(c.weights().is_none());
    assert_eq!(c.view().evaluate(4.), [-1., 1., 0.]);
    let arc = doc.entity(6).unwrap().spline_curve::<3>().unwrap();
    assert_eq!(arc.domain(), [4., 8.]);
    let [x, y, z] = arc.view().evaluate(6.);
    assert!((x - core::f64::consts::FRAC_1_SQRT_2).abs() < 1e-14 && x == y && z == 0.);
    let line = doc.entity(9).unwrap().spline_curve::<2>().unwrap();
    assert_eq!(line.domain(), [0., 1.]);
    assert_eq!(line.view().evaluate(0.5), [3.5, 5.]);
    assert_eq!(
        doc.entity(9)
            .unwrap()
            .spline_curve::<3>()
            .unwrap_err()
            .source,
        7
    );
}

#[cfg(feature = "analytic")]
#[test]
fn malformed_splines_keep_their_source_and_cannot_expand_arbitrary_knot_runs() {
    for (entity, from, to) in [
        (5, "(3,1,3)", "(3,2,3)"),
        (5, "(3,1,3)", "(3,1)"),
        (5, "(3,1,3)", "(2,3,2)"),
        (5, "(3,1,3)", "(3,0,3)"),
        (5, "(3,1,3)", "(3,18446744073709551615,3)"),
        (5, "-1.,4.", "-3.,4."),
        (5, "-1.,4.", "-4.,4."),
        (5, "-1.,4.", "-1.,1.E999"),
        (5, "'',2,(#1", "'',0,(#1"),
        (5, "'',2,(#1", "'',4294967295,(#1"),
        (5, ".F.,.U.", ".F.,.X."),
        (5, "#3,#4", "#3,#40"),
        (6, "0.7071067811865476", "0."),
        (6, "0.7071067811865476", "1.E999"),
        (6, "0.7071067811865476,", ""),
        (6, "RATIONAL_B_SPLINE_CURVE", "UNKNOWN"),
        (6, "CURVE() GEOMETRIC", "CURVE() CURVE() GEOMETRIC"),
    ] {
        let text = file(&SPLINES.replace(from, to));
        let doc = Document::parse(&text, &Limits::default()).unwrap();
        let err = doc.entity(entity).unwrap().spline_curve::<3>().unwrap_err();
        assert_eq!(err.source, entity, "{to}");
        assert!(doc.entity(9).unwrap().spline_curve::<2>().is_ok());
    }
}

#[test]
fn empty_and_nested_values_keep_siblings_in_their_own_component() {
    let source = file("#1=(A((),T(()),1.) B((),U(2.),())); #2=C();");
    let doc = Document::parse(&source, &Limits::default()).unwrap();
    let mut components = doc.entity(1).unwrap().components();
    let a = components.next().unwrap();
    let b = components.next().unwrap();
    assert_eq!(
        a.children().map(Value::text).collect::<Vec<_>>(),
        ["()", "T(())", "1."]
    );
    assert_eq!(
        b.children().map(Value::text).collect::<Vec<_>>(),
        ["()", "U(2.)", "()"]
    );
    let typed = a.children().nth(1).unwrap();
    assert_eq!(typed.children().next().unwrap().text(), "()");
    let empty = doc.entity(2).unwrap().components().next().unwrap();
    assert_eq!(empty.children().count(), 0);
}

#[test]
fn malformed_record_keeps_absolute_grammar_diagnostic_before_value_errors() {
    let record = "#1=A(#18446744073709551616,);";
    let src = file(&format!("#3=B('µ'); /* next */ {record}"));
    let offset = src.find(record).unwrap();
    let grammar = arbeto::Grammar::compile(include_str!("part21.arbeto")).unwrap();
    let error = grammar
        .parser()
        .parse("record", record, offset)
        .err()
        .unwrap();
    assert_eq!(
        Document::parse(&src, &Limits::default()).unwrap_err(),
        ReadError::Syntax {
            span: error.span.start..error.span.end
        }
    );
}

#[test]
fn ordered_sparse_ids_need_no_permutation_or_sentinel_value() {
    let source = file("#0=(A(1,2) B()); #18446744073709551615=C((),(1,(2)),A());");
    let doc = Document::parse(&source, &Limits::default()).unwrap();
    assert!(doc.by_number.is_empty());
    assert_eq!(doc.entity(0).unwrap().components().len(), 2);
    assert!(doc.entity(1).is_none());
    let c = doc.entity(u64::MAX).unwrap().components().next().unwrap();
    assert_eq!(
        c.children().map(|v| v.children().len()).collect::<Vec<_>>(),
        [0, 2, 0]
    );
    let middle = c.children().nth(1).unwrap();
    let nested = middle.children().nth(1).unwrap();
    assert_eq!(nested.children().next().unwrap().text(), "2");
}

#[cfg(feature = "analytic")]
#[test]
fn inspection_preserves_source_edges_when_a_washer_loses_its_base() {
    use exedra_analytic::validation::{
        BoundaryStatus, BoundaryValidationError, BoundaryValidationPolicy,
    };
    let policy = BoundaryValidationPolicy::default();
    let text = two_rim_washer();
    let doc = Document::parse(&text, &Limits::default()).unwrap();
    let rep = doc.entity(1).unwrap();
    let closed = rep.inspect_boundary(2, &policy).unwrap();
    assert_eq!(closed.status(), BoundaryStatus::Verified);
    assert_eq!(closed.body, rep.boundary(2, &policy).unwrap().body);

    let open = text.replace("#40,#41,#42,#43", "#41,#42,#43");
    let doc = Document::parse(&open, &Limits::default()).unwrap();
    let rep = doc.entity(1).unwrap();
    let inspected = rep.inspect_boundary(2, &policy).unwrap();
    assert_eq!(inspected.status(), BoundaryStatus::Invalid);
    let edges = inspected
        .violations()
        .map(|(source, error)| {
            assert!(matches!(
                error,
                BoundaryValidationError::EdgeIncidence { .. }
            ));
            source
        })
        .collect::<Vec<_>>();
    assert_eq!(edges, [27, 37]);
    assert_eq!(inspected.report.face_trims.len(), 3);
    assert!(matches!(
        rep.boundary(2, &policy),
        Err(solid::SolidError::Boundary { source: 27, .. })
    ));
}

#[cfg(feature = "analytic")]
#[test]
fn a_spherical_octant_can_be_cut_obliquely_to_both_chart_axes() {
    use exedra_analytic::{realize::RealizationPolicy, validation::BoundaryValidationPolicy};
    // The three coordinate planes cut out a spherical triangle. Orient the
    // polar axis away from its interior so none of the arcs is a parallel.
    let source = file(
        "
#1=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#2),#3);
#2=MANIFOLD_SOLID_BREP('',#6);
#3=(GLOBAL_UNIT_ASSIGNED_CONTEXT((#4,#5)) REPRESENTATION_CONTEXT('',''));
#4=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
#5=(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.));
#6=CLOSED_SHELL('',(#7,#8,#9,#10));
#7=ADVANCED_FACE('',(#11),#15,.T.);
#8=ADVANCED_FACE('',(#12),#16,.F.);
#9=ADVANCED_FACE('',(#13),#17,.F.);
#10=ADVANCED_FACE('',(#14),#18,.F.);
#11=FACE_OUTER_BOUND('',#21,.T.); #12=FACE_OUTER_BOUND('',#22,.T.);
#13=FACE_OUTER_BOUND('',#23,.T.); #14=FACE_OUTER_BOUND('',#24,.T.);
#15=SPHERICAL_SURFACE('',#25,1.); #16=PLANE('',#26); #17=PLANE('',#27); #18=PLANE('',#28);
#21=EDGE_LOOP('',(#31,#32,#33)); #22=EDGE_LOOP('',(#34,#37,#41));
#23=EDGE_LOOP('',(#35,#38,#42)); #24=EDGE_LOOP('',(#36,#39,#40));
#25=AXIS2_PLACEMENT_3D('',#70,#74,#75);
#26=AXIS2_PLACEMENT_3D('',#70,#73,#71);
#27=AXIS2_PLACEMENT_3D('',#70,#71,#72);
#28=AXIS2_PLACEMENT_3D('',#70,#72,#73);
#31=ORIENTED_EDGE('',*,*,#51,.T.); #32=ORIENTED_EDGE('',*,*,#52,.T.);
#33=ORIENTED_EDGE('',*,*,#53,.T.); #34=ORIENTED_EDGE('',*,*,#51,.F.);
#35=ORIENTED_EDGE('',*,*,#52,.F.); #36=ORIENTED_EDGE('',*,*,#53,.F.);
#37=ORIENTED_EDGE('',*,*,#54,.F.); #38=ORIENTED_EDGE('',*,*,#55,.F.);
#39=ORIENTED_EDGE('',*,*,#56,.F.); #40=ORIENTED_EDGE('',*,*,#54,.T.);
#41=ORIENTED_EDGE('',*,*,#55,.T.); #42=ORIENTED_EDGE('',*,*,#56,.T.);
#51=EDGE_CURVE('',#61,#62,#81,.T.); #52=EDGE_CURVE('',#62,#63,#82,.T.);
#53=EDGE_CURVE('',#63,#61,#83,.T.); #54=EDGE_CURVE('',#60,#61,#84,.T.);
#55=EDGE_CURVE('',#60,#62,#85,.T.); #56=EDGE_CURVE('',#60,#63,#86,.T.);
#60=VERTEX_POINT('',#70); #61=VERTEX_POINT('',#76);
#62=VERTEX_POINT('',#77); #63=VERTEX_POINT('',#78);
#70=CARTESIAN_POINT('',(0.,0.,0.)); #71=DIRECTION('',(1.,0.,0.));
#72=DIRECTION('',(0.,1.,0.)); #73=DIRECTION('',(0.,0.,1.));
#74=DIRECTION('',(1.,-1.,0.)); #75=DIRECTION('',(1.,1.,1.));
#76=CARTESIAN_POINT('',(1.,0.,0.)); #77=CARTESIAN_POINT('',(0.,1.,0.));
#78=CARTESIAN_POINT('',(0.,0.,1.));
#81=CIRCLE('',#26,1.); #82=CIRCLE('',#27,1.); #83=CIRCLE('',#28,1.);
#84=LINE('',#70,#87); #85=LINE('',#70,#88); #86=LINE('',#70,#89);
#87=VECTOR('',#71,1.); #88=VECTOR('',#72,1.); #89=VECTOR('',#73,1.);
",
    );
    // The ordinary XYZ frame puts a corner exactly on the north pole.
    // Its two incident edges have no common longitude in that chart.
    let polar = source.replace("#70,#74,#75", "#70,#73,#71");
    // The three authored curves pin the chart. The two meridians reach
    // the same vertex at distinct longitudes, so we need one pole edge.
    let explicit = polar
        .replace("#81,.T.", "#101,.T.")
        .replace("#82,.T.", "#102,.T.")
        .replace("#83,.T.", "#103,.T.")
        .replace("DATA;", "DATA;
#101=SURFACE_CURVE('',#81,(#111,#121),.PCURVE_S1.);
#102=SURFACE_CURVE('',#82,(#112,#122),.PCURVE_S1.);
#103=SURFACE_CURVE('',#83,(#113,#123),.PCURVE_S1.);
#111=PCURVE('',#15,#131); #112=PCURVE('',#15,#132); #113=PCURVE('',#15,#133);
#121=PCURVE('',#16,#134); #122=PCURVE('',#17,#134); #123=PCURVE('',#18,#134);
#131=DEFINITIONAL_REPRESENTATION('',(#141),#150);
#132=DEFINITIONAL_REPRESENTATION('',(#142),#150);
#133=DEFINITIONAL_REPRESENTATION('',(#143),#150);
#134=DEFINITIONAL_REPRESENTATION('',(#144),#150);
#141=LINE('',#151,#156);
#142=B_SPLINE_CURVE_WITH_KNOTS('',1,(#152,#153),.UNSPECIFIED.,.F.,.F.,(2,2),(0.,1.),.UNSPECIFIED.);
#143=B_SPLINE_CURVE_WITH_KNOTS('',1,(#154,#151),.UNSPECIFIED.,.F.,.F.,(2,2),(0.,1.),.UNSPECIFIED.);
#144=CIRCLE('',#157,1.);
#150=(GEOMETRIC_REPRESENTATION_CONTEXT(2) PARAMETRIC_REPRESENTATION_CONTEXT() REPRESENTATION_CONTEXT('',''));
#151=CARTESIAN_POINT('',(0.,0.)); #152=CARTESIAN_POINT('',(1.570796326795,0.));
#153=CARTESIAN_POINT('',(1.570796326795,1.570796326795));
#154=CARTESIAN_POINT('',(0.,1.570796326795));
#155=DIRECTION('',(1.,0.)); #156=VECTOR('',#155,1.);
#157=AXIS2_PLACEMENT_2D('',#151,#155);
");
    let doc = Document::parse(&explicit, &Limits::default()).unwrap();
    let policy = BoundaryValidationPolicy::default();
    let b = doc.entity(1).unwrap().boundary(2, &policy).unwrap();
    assert_eq!(b.body.edges().len(), 7);
    assert!(b.report.all_trims_checked(), "{:?}", b.report.face_trims);
    let result = b
        .body
        .realize(
            exedra_math::Placement3::IDENTITY,
            &RealizationPolicy {
                tolerance: 1e-5,
                ..Default::default()
            },
        )
        .unwrap();
    assert!(result.report.within_tolerance());
    assert!(result.mesh.boundary_loops().unwrap().is_empty());
    assert!(!result.pole_corners.is_empty());
    let tilted_side = explicit.replace("(0.,1.570796326795)", "(0.1,1.570796326795)");
    let doc = Document::parse(&tilted_side, &Limits::default()).unwrap();
    assert!(doc.entity(1).unwrap().boundary(2, &policy).is_err());

    // A loose model-space gap can admit a constant-longitude approximation
    // of an oblique circle. Its chart endpoints would miss both neighbors.
    let tilted = source.replace("(1.,-1.,0.)", "(1.,2.,-5.)");
    let doc = Document::parse(&tilted, &Limits::default()).unwrap();
    let loose = BoundaryValidationPolicy {
        max_gap: 3e-4,
        ..Default::default()
    };
    let octant = doc.entity(1).unwrap().boundary(2, &loose).unwrap();
    assert!(octant.report.all_trims_checked());

    for source in [&source, &polar] {
        let doc = Document::parse(source, &Limits::default()).unwrap();
        let policy = BoundaryValidationPolicy {
            max_gap: 1e-6,
            ..Default::default()
        };
        let b = doc.entity(1).unwrap().boundary(2, &policy).unwrap();
        assert!(b.report.all_trims_checked());
        assert_eq!(b.body.edges().len(), 6);
        let result = b
            .body
            .realize(
                exedra_math::Placement3::IDENTITY,
                &RealizationPolicy {
                    geometry_gap: policy.max_gap,
                    tolerance: 1e-5,
                    ..Default::default()
                },
            )
            .unwrap();
        assert!(result.report.within_tolerance());
        assert!(result.mesh.boundary_loops().unwrap().is_empty());
    }
}

#[cfg(feature = "analytic")]
#[test]
fn a_revolved_spline_wall_keeps_both_uses_of_the_original_seam() {
    use exedra_analytic::{
        realize::RealizationPolicy,
        validation::{BoundaryValidationPolicy, SplineSide},
    };
    let text = washer_file().replace("CYLINDRICAL_SURFACE('',#12,2.);","
SURFACE_OF_REVOLUTION('',#111,#112);
#111=B_SPLINE_CURVE_WITH_KNOTS('',2,(#30,#113,#31),.UNSPECIFIED.,.F.,.F.,(3,3),(7.,9.),.UNSPECIFIED.);
#112=AXIS1_PLACEMENT('',#10,#7);
#113=CARTESIAN_POINT('',(2.,0.,3.));");
    let policy = BoundaryValidationPolicy {
        max_gap: 1e-6,
        ..Default::default()
    };
    let doc = Document::parse(&text, &Limits::default()).unwrap();
    let wall = doc.entity(43).unwrap().spline_face(&policy).unwrap();
    assert_eq!(wall.surface.domain()[1], [7., 9.]);
    let seam = |k: usize| {
        let SplineSide::Edge(co) = wall.boundary.sides[k] else {
            panic!()
        };
        assert_eq!(wall.edges[co.edge.index()].role, 39);
        co
    };
    assert_eq!(seam(1).edge, seam(3).edge);
    assert_ne!(seam(1).reversed, seam(3).reversed);
    let b = doc.entity(1).unwrap().boundary(2, &policy).unwrap();
    assert!(b.report.all_trims_checked());
    assert_eq!(b.body.edges().len(), 6);
    let result = b
        .body
        .realize(
            exedra_math::Placement3::IDENTITY,
            &RealizationPolicy {
                geometry_gap: policy.max_gap,
                tolerance: 5e-5,
                ..Default::default()
            },
        )
        .unwrap();
    assert!(result.report.within_tolerance());
    assert!(result.mesh.boundary_loops().unwrap().is_empty());
    for invalid in [
        text.replace("(2.,0.,3.)", "(2.5,0.,3.)"),
        text.replace("#39,.F.", "#39,.T."),
        text.replace("#10,#7);", "#10,#8);"),
    ] {
        let doc = Document::parse(&invalid, &Limits::default()).unwrap();
        assert!(doc.entity(43).unwrap().spline_face(&policy).is_err());
    }
}
