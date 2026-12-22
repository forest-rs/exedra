// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;
use exedra_io::slice_sink;

const FACET: Facet = Facet {
    normal: [0., 0., -1.],
    vertices: [[-0., 0., 0.], [1., 0., 0.], [0., 1., 0.]],
    attribute: 0x12ab,
};

#[test]
fn independent_binary_layout_and_round_trip() {
    let mut bytes = [0; 134];
    bytes[..5].copy_from_slice(b"solid");
    bytes[80] = 1;
    bytes[92..96].copy_from_slice(&(-1_f32).to_le_bytes());
    bytes[99] = 128;
    bytes[108..112].copy_from_slice(&1_f32.to_le_bytes());
    bytes[124..128].copy_from_slice(&1_f32.to_le_bytes());
    bytes[132..].copy_from_slice(&[0xab, 0x12]);
    let doc = Document::binary(&bytes, Limits::default()).unwrap();
    assert_eq!(doc.declared_facets(), Some(1));
    let f = doc.facets().next().unwrap().unwrap();
    assert_eq!(f, FACET);
    assert!(f.vertices[0][0].is_sign_negative());
    let mut out = [0; 134];
    assert_eq!(
        write_binary(
            doc.binary_header().unwrap(),
            [f],
            slice_sink(&mut out.as_mut_slice())
        ),
        Ok(1)
    );
    assert_eq!(out, bytes);
}

#[test]
fn counts_are_checked_before_decoding_and_component_offsets_are_precise() {
    let mut bytes = [0; 184];
    let limits = Limits::default();
    for n in 0..84 {
        assert_eq!(
            Document::binary(&bytes[..n], limits).unwrap_err().problem,
            ReadProblem::Header
        );
    }
    bytes[80..84].copy_from_slice(&u32::MAX.to_le_bytes());
    assert_eq!(
        Document::binary(&bytes, limits).unwrap_err().problem,
        ReadProblem::FacetLimit
    );
    bytes[80] = 2;
    bytes[81..84].fill(0);
    assert!(matches!(
        Document::binary(&bytes[..183], limits).unwrap_err().problem,
        ReadProblem::BinaryLength { .. }
    ));
    bytes[154..158].copy_from_slice(&f32::NAN.to_le_bytes());
    let doc = Document::binary(&bytes, limits).unwrap();
    let mut facets = doc.facets();
    assert!(facets.next().unwrap().is_ok());
    assert_eq!(
        facets.next(),
        Some(Err(ReadError {
            offset: 154,
            facet: Some(1),
            problem: ReadProblem::NonFinite
        }))
    );
    assert_eq!(facets.next(), None);
}

#[test]
fn sink_and_data_errors_stop_output() {
    let mut calls = 0;
    assert_eq!(
        write_binary(&[0; 80], [FACET; 2], |_| {
            calls += 1;
            Err(7)
        }),
        Err(WriteError::Sink(7))
    );
    assert_eq!(calls, 1);
    let mut bad = FACET;
    bad.vertices[0][1] = f32::INFINITY;
    assert_eq!(
        write_binary(&[0; 80], [FACET, bad], |_| Ok::<_, ()>(())),
        Err(WriteError::Format(EncodeError::NonFinite { facet: 1 }))
    );
}

#[test]
fn detection_and_ascii_round_trip() {
    let mut out = [0; 1024];
    let mut header = [0; 80];
    header[..6].copy_from_slice(b"solid ");
    write_binary(&header, [FACET], slice_sink(&mut out.as_mut_slice())).unwrap();
    let doc = Document::parse(&out[..134], Limits::default()).unwrap();
    assert_eq!(doc.binary_header(), Some(&header));

    let extreme = Facet {
        normal: [f32::MAX, f32::MIN, f32::from_bits(1)],
        attribute: 0,
        ..FACET
    };
    let mut free = out.as_mut_slice();
    assert_eq!(
        write_ascii("case A", [extreme], slice_sink(&mut free)),
        Ok(1)
    );
    let len = 1024 - free.len();
    let doc = Document::parse(&out[..len], Limits::default()).unwrap();
    assert_eq!(doc.name(), Some("case A"));
    assert_eq!(doc.declared_facets(), None);
    assert!(doc.facets().eq([Ok(extreme)]));
    assert!(doc.facets().next().unwrap().unwrap().vertices[0][0].is_sign_negative());
    assert!(matches!(
        write_ascii("", [FACET], slice_sink(&mut out.as_mut_slice())),
        Err(WriteError::Format(EncodeError::Attribute { facet: 0 }))
    ));
    assert!(matches!(
        write_ascii("a\nb", [], slice_sink(&mut out.as_mut_slice())),
        Err(WriteError::Format(EncodeError::InvalidName))
    ));
}

#[test]
fn ascii_whitespace_limits_and_malformed_records() {
    let text=b" \nsolid a\r\nfacet normal 0 0 -1E+0\r\nouter loop vertex 0 0 0 vertex 1 0 0 vertex 0 1 0 endloop endfacet\nendsolid\r\n";
    let limits = Limits::default();
    let doc = Document::parse(text, limits).unwrap();
    assert!(doc.facets().eq([Ok(Facet {
        attribute: 0,
        ..FACET
    })]));
    let limited = Document::ascii(
        text,
        Limits {
            max_facets: 0,
            ..limits
        },
    )
    .unwrap();
    assert_eq!(
        limited.facets().next().unwrap().unwrap_err().problem,
        ReadProblem::FacetLimit
    );
    assert_eq!(
        Document::parse(
            text,
            Limits {
                max_bytes: 10,
                ..limits
            }
        )
        .unwrap_err()
        .problem,
        ReadProblem::ByteLimit
    );
    for bad in [
        b"solid a\nendsolid b".as_slice(),
        b"solid a\nendsolid a\nsolid b",
        b"solid a\nfacet normal nan 0 0",
        b"solid a\nfacet normal 0 0 1 outer loop endloop endfacet",
        b"solid a\nfacet normal 0 0 1.0e999",
        b"solid a\n",
    ] {
        let mut iter = Document::ascii(bad, limits).unwrap().facets();
        assert!(iter.next().unwrap().is_err());
        assert!(iter.next().is_none());
    }
}
