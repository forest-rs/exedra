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
