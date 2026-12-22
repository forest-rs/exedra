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
    let text = b" \nsolid a\r\nfacet normal 0 0 -1E+0\r\nouter loop vertex 0 0 0 vertex 1 0 0 vertex 0 1 0 endloop endfacet\nendsolid\r\n";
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

#[cfg(feature = "mesh")]
mod mesh {
    use super::*;
    use exedra_mesh::{PartitionIndices, indexed_mesh_facts, repair_indexed_winding};

    #[test]
    fn inspect_and_repair_a_reversed_tetrahedron_face() {
        let positions = [
            [0., 0., 0.],
            [1000., 0., 0.],
            [0., 1000., 0.],
            [0., 0., 1000.],
        ];
        let mut faces = [[0_i32, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]];
        faces[1].swap(1, 2);
        let mut bytes = [0; 284];
        write_binary_indexed(
            &[0; 80],
            &positions,
            &faces,
            slice_sink(&mut bytes.as_mut_slice()),
        )
        .unwrap();
        let doc = Document::parse(&bytes, Limits::default()).unwrap();
        let mut mesh = doc
            .indexed(IndexOptions {
                scale: 0.001,
                ..IndexOptions::default()
            })
            .unwrap();
        assert_eq!(mesh.positions.len(), 4);
        assert_eq!(mesh.positions[1], [0., 1., 0.]);
        for (facet, triangle) in doc.facets().zip(&mesh.triangles) {
            assert_eq!(
                facet.unwrap().vertices,
                triangle.map(|i| mesh.positions[i as usize].map(|x| 1000. * x))
            );
        }
        let labels = PartitionIndices::Original(mesh.positions.len());
        let facts = indexed_mesh_facts(&mesh.triangles, labels).unwrap();
        assert!(facts.has_closed_topology());
        assert_eq!(facts.first_winding_flip, Some(1));
        let repair = repair_indexed_winding(&mesh.triangles, mesh.positions.len()).unwrap();
        for &i in repair.flipped_faces() {
            mesh.triangles[i].swap(1, 2);
        }
        let mut ascii = [0; 2048];
        let mut free = ascii.as_mut_slice();
        write_ascii_indexed(
            "tetrahedron",
            &mesh.positions,
            &mesh.triangles,
            slice_sink(&mut free),
        )
        .unwrap();
        let len = 2048 - free.len();
        let checked = Document::parse(&ascii[..len], Limits::default()).unwrap();
        let first = checked.facets().next().unwrap().unwrap();
        assert_eq!(first.normal, [0., 0., -1.]);
        let result = checked.indexed(IndexOptions::default()).unwrap();
        assert_eq!(result, mesh);
        assert_eq!(
            indexed_mesh_facts(&result.triangles, labels)
                .unwrap()
                .winding_flips,
            0
        );
    }

    #[test]
    fn touching_shells_keep_both_faces_when_their_points_coincide() {
        let positions = [
            [0., 0., 0.],
            [1., 0., 0.],
            [0., 1., 0.],
            [0., 0., 1.],
            [0., 0., 0.],
            [1., 0., 0.],
            [0., 1., 0.],
            [0., 0., -1.],
        ];
        let faces = [
            [0, 2, 1],
            [0, 1, 3],
            [1, 2, 3],
            [2, 0, 3],
            [4, 5, 6],
            [4, 7, 5],
            [5, 7, 6],
            [6, 7, 4],
        ];
        let facts = indexed_mesh_facts(faces, PartitionIndices::Original(8)).unwrap();
        assert!(facts.has_closed_topology());
        let mut output = [0; 484];
        write_binary_indexed(
            &[0; 80],
            &positions,
            &faces,
            slice_sink(&mut output.as_mut_slice()),
        )
        .unwrap();
        let mesh = Document::binary(&output, Limits::default())
            .unwrap()
            .indexed(IndexOptions::default())
            .unwrap();
        let facts = indexed_mesh_facts(
            &mesh.triangles,
            PartitionIndices::Original(mesh.positions.len()),
        )
        .unwrap();
        assert_eq!(facts.faces, 8);
        assert_eq!(facts.points, 5);
        assert_eq!(facts.edges.non_manifold, 3);
        assert_eq!(facts.reversed_duplicates, 1);
        assert!(!facts.has_closed_topology());
    }

    #[test]
    fn indexing_preserves_damaged_facets_and_declared_attributes_remain_accessible() {
        let mut bytes = [0; 134];
        write_binary(&[0; 80], [FACET], slice_sink(&mut bytes.as_mut_slice())).unwrap();
        let doc = Document::binary(&bytes, Limits::default()).unwrap();
        let options = IndexOptions {
            scale: 0.5,
            weld_tolerance: 0.5,
        };
        let welded = doc.indexed(options).unwrap();
        assert_eq!(welded.triangles, [[0, 0, 0]]);
        assert_eq!(doc.facets().next().unwrap().unwrap(), FACET);
        for scale in [0., -1., f64::NAN, f64::INFINITY] {
            assert_eq!(
                doc.indexed(IndexOptions { scale, ..options }),
                Err(IndexError::InvalidScale)
            );
        }
        for scale in [f64::MAX, f64::MIN_POSITIVE] {
            assert_eq!(
                doc.indexed(IndexOptions { scale, ..options }),
                Err(IndexError::ScaleRange {
                    facet: 0,
                    corner: 1
                })
            );
        }
    }

    #[test]
    fn indexed_output_reports_bad_source_labels_and_uses_wide_normals() {
        let anchors = [[0., 0., 0.]; 3];
        for (faces, expected) in [
            (
                [[0, 1, -1]],
                EncodeError::InvalidIndex {
                    facet: 0,
                    corner: 2,
                    index: -1,
                },
            ),
            (
                [[0, 3, 2]],
                EncodeError::InvalidIndex {
                    facet: 0,
                    corner: 1,
                    index: 3,
                },
            ),
            ([[0, 1, 2]], EncodeError::Degenerate { facet: 0 }),
        ] {
            assert_eq!(
                write_ascii_indexed("a", &anchors, &faces, |_| Ok::<_, ()>(())),
                Err(WriteError::Format(expected))
            );
        }
        for length in [f32::MAX, f32::from_bits(1)] {
            let points = [[0., 0., 0.], [length, 0., 0.], [0., length, 0.]];
            let mut out = [0; 134];
            write_binary_indexed(
                &[0; 80],
                &points,
                &[[0, 1, 2]],
                slice_sink(&mut out.as_mut_slice()),
            )
            .unwrap();
            let doc = Document::binary(&out, Limits::default()).unwrap();
            assert_eq!(doc.facets().next().unwrap().unwrap().normal, [0., 0., 1.]);
        }
    }
}
