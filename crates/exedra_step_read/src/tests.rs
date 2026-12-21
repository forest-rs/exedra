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
