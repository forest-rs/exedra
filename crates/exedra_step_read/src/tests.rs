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
