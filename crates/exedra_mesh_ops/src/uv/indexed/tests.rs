// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use crate::uv::*;
use PolygonAttribute::{Face, IndexedCorner};
use alloc::{vec, vec::Vec};
use exedra_mesh::{
    BuildError, IndexedPolygons, Mesh, PolygonAttribute, PolygonRenderError, PrepareParams,
    SourceCorner, TangentUv, op,
};

fn params<F>(projection: UvProjection) -> UvMappingParams<F> {
    UvMappingParams {
        scope: UvScope::WholeMesh,
        mapping: UvMapping {
            projection,
            transform: UvTransform::IDENTITY,
        },
        options: UvMappingOptions::default(),
        write_missing_only: false,
    }
}

#[test]
fn all_projections_match_half_edges_after_transform_on_a_pentagon() {
    let points = [
        [0., 0., 2.],
        [1., -0.5, 2.],
        [2., -0.25, 2.],
        [2., 0.25, 2.],
        [1., 0.5, 2.],
    ];
    let vertices = [0_u32, 1, 2, 3, 4];
    let polygons = IndexedPolygons::new(&points, &[5], &vertices).unwrap();
    let uvs = [[0., 1.], [1., 1.], [0.2, 0.3]];
    let rows = [1, 2, 0, 0, 1];
    let normals = [[0., 0., 1.], [0., -1., 0.], [1., 0., 0.]];
    let channels = IndexedUvChannels {
        primary: Some(IndexedCorner {
            values: &uvs,
            indices: &rows,
        }),
        normals: Some(IndexedCorner {
            values: &normals,
            indices: &rows,
        }),
        ..Default::default()
    };
    let mut out = IndexedUvOutput::default();
    for projection in [
        UvProjection::Existing,
        UvProjection::Planar(UvFrame::XY),
        UvProjection::Box(BoxUv::default()),
        UvProjection::Face,
        UvProjection::Cylindrical(UvFrame::XY),
        UvProjection::Spherical(UvFrame::XY),
        UvProjection::Toroidal {
            frame: UvFrame::XY,
            major_radius: 1.5,
        },
        UvProjection::Perspective(PerspectiveUv {
            frame: UvFrame::XY,
            focal: [1., 2.],
            near: 0.1,
        }),
    ] {
        let mut mesh = Mesh::from_polygons(&points, &[&vertices]).unwrap();
        let face = mesh.faces().next().unwrap();
        let corners: Vec<_> = mesh
            .face_loop(face)
            .map(|c| (c, mesh.to_vertex(c).unwrap().index() as usize))
            .collect();
        let mut edit = mesh.edit();
        for &(corner, i) in &corners {
            op::set_corner_uv(&mut edit, corner, uvs[rows[i] as usize]).unwrap();
            op::set_corner_normal_override(&mut edit, corner, Some(normals[rows[i] as usize]))
                .unwrap();
        }
        let mut p = params(projection);
        p.options.target = UvSet::Secondary;
        p.mapping.transform = UvTransform::rotate_offset_scale(0.4, [2., 3.], [0.5, -2.]).unwrap();
        let expected = map_uvs(&mut edit, &p).unwrap();
        let _: () = edit.finish();
        let indexed = UvMappingParams {
            mapping: p.mapping,
            options: p.options,
            ..params(projection)
        };
        map_indexed_uvs(&polygons, channels, &indexed, &mut out).unwrap();
        for &(corner, i) in &corners {
            let row = if out.indices.is_empty() {
                i
            } else {
                out.indices[i] as usize
            };
            assert_eq!(
                corner_uv(&mesh, UvSet::Secondary, corner),
                Some(out.values[row]),
                "{projection:?} corner {i}"
            );
            assert_eq!(
                corner_uv(&mesh, UvSet::Primary, corner),
                Some(uvs[rows[i] as usize])
            );
        }
        assert_eq!(out.report.corners_written, expected.corners_written);
        assert_eq!(out.report.mapped_bounds, expected.mapped_bounds);
        assert_eq!(
            out.report.seam_corners_adjusted,
            expected.seam_corners_adjusted
        );
        assert_eq!(
            out.report.pole_corners_repaired,
            expected.pole_corners_repaired
        );
        if matches!(projection, UvProjection::Spherical(_)) {
            assert_eq!(out.report.pole_corners_repaired, 1);
            assert!(out.report.seam_corners_adjusted > 0);
        }
    }
}

#[test]
fn nonmanifold_faces_keep_source_corner_display_and_unrelated_uvs() {
    let points = [
        [0., 0., 0.],
        [1., 0., 0.],
        [0., 1., 0.],
        [0., -1., 0.],
        [1., 1., 0.],
    ];
    let vertices = [0, 1, 2, 1, 0, 3, 0, 1, 4];
    let loops: Vec<_> = vertices
        .as_chunks::<3>()
        .0
        .iter()
        .map(|v| v.as_slice())
        .collect();
    assert!(matches!(
        Mesh::from_polygons(&points, &loops),
        Err(BuildError::NonManifoldEdge { .. })
    ));
    let polygons = IndexedPolygons::new(&points, &[3; 3], &vertices).unwrap();
    let other = [[1., 2.], [1., 2.]];
    let ids = [0, 0, 0, 1, 1, 1, 0, 0, 0];
    let secondary = IndexedCorner {
        values: &other,
        indices: &ids,
    };
    let channels = IndexedUvChannels {
        secondary: Some(secondary),
        ..Default::default()
    };
    let mut out = IndexedUvOutput::default();
    map_indexed_uvs(
        &polygons,
        channels,
        &params(UvProjection::Planar(UvFrame::XY)),
        &mut out,
    )
    .unwrap();
    let plan = polygons.triangulate(&PrepareParams::default()).unwrap();
    let (display, report) = plan
        .to_trimesh_with_tangents(
            Face(&[[0., 0., 1.]; 3]),
            Some(out.attribute()),
            &[("second", secondary)],
            TangentUv::Primary,
        )
        .unwrap();
    assert!(report.fallback_corners.is_empty());
    assert_eq!(
        display.positions.len(),
        7,
        "independent secondary rows stay split"
    );
    display.validate_geometry().unwrap();
    let exedra_mesh::AttributeBuffer::Vec2(kept) = &display.attributes[0].values else {
        panic!()
    };
    for (original, drawn) in plan.triangles().zip(display.indices.as_chunks::<3>().0) {
        for (i, &v) in drawn.iter().enumerate() {
            let flat = original.corners[i];
            let point = points[vertices[flat] as usize];
            assert_eq!(display.uvs[v as usize], [point[0], point[1]]);
            assert_eq!(kept[v as usize], other[ids[flat] as usize]);
        }
    }
}

#[test]
fn selected_edits_preserve_old_rows_equal_seams_and_shared_rows() {
    let polygons =
        IndexedPolygons::new(&[[0.; 3]; 3], &[3_i32; 3], &[0, 1, 2, 0, 1, 2, 0, 1, 2]).unwrap();
    let old = [[2., 3.], [2., 3.], [4., 5.], [f32::NAN; 2]];
    let ids = [0, 1, 2, 0, 1, 2, 1, 0, 2];
    let source = IndexedCorner {
        values: &old,
        indices: &ids,
    };
    let channels = IndexedUvChannels {
        primary: Some(source),
        ..Default::default()
    };
    let mut p = params(UvProjection::Existing);
    p.scope = UvScope::FaceSet(vec![2, 0, 2]);
    let mut out = IndexedUvOutput::default();
    map_indexed_uvs(&polygons, channels, &p, &mut out).unwrap();
    assert_eq!(out.indices, ids);
    assert_eq!(out.report.corners_unchanged, 6);
    p.mapping.transform.offset = [1., -1.];
    map_indexed_uvs(&polygons, channels, &p, &mut out).unwrap();
    assert_eq!(out.indices, [4, 5, 6, 0, 1, 2, 5, 4, 6]);
    assert_eq!(&out.values[..3], &old[..3]);
    assert!(out.values[3][0].is_nan());
    assert_eq!(&out.values[4..], &[[3., 2.], [3., 2.], [5., 4.]]);
    assert_eq!(out.report.faces, [0, 2]);
    assert!(out.report.selections_canonicalized);
    assert_eq!(out.report.corners_written, 6);
    p.options.target = UvSet::Secondary;
    map_indexed_uvs(
        &polygons,
        IndexedUvChannels {
            missing_index: Some(-1),
            ..channels
        },
        &p,
        &mut out,
    )
    .unwrap();
    assert_eq!(out.indices, [0, 1, 2, -1, -1, -1, 1, 0, 2]);
}

#[test]
fn missing_only_keeps_angular_context_and_refusals_locate_original_corners() {
    let points = [[1., -0.1, 0.], [1., 0.1, 0.], [0., 0., 1.]];
    let polygons = IndexedPolygons::new(&points, &[3_i32], &[0, 1, 2]).unwrap();
    let mut p = params(UvProjection::Spherical(UvFrame::XY));
    let mut out = IndexedUvOutput::default();
    map_indexed_uvs(&polygons, IndexedUvChannels::default(), &p, &mut out).unwrap();
    let pole = out.values[2];
    let channels = IndexedUvChannels {
        primary: Some(IndexedCorner {
            values: &[[9., 9.]],
            indices: &[0, 0, -1],
        }),
        secondary: Some(IndexedCorner {
            values: &[[4., 5.]],
            indices: &[-8, -9, 0],
        }),
        missing_index: Some(-1),
        ..Default::default()
    };
    p.write_missing_only = true;
    map_indexed_uvs(&polygons, channels, &p, &mut out).unwrap();
    assert_eq!(out.indices, [0, 0, 1]);
    assert_eq!(out.values, [[9., 9.], pole]);
    assert_eq!(out.report.pole_corners_repaired, 1);
    assert_eq!(out.report.corners_skipped_existing, 2);
    p.options.poles = UvPolePolicy::Refuse;
    let source = SourceCorner { face: 0, corner: 2 };
    assert!(matches!(map_indexed_uvs(&polygons, channels, &p, &mut out),
        Err(IndexedUvMappingError::Mapping { source: Some(c), error: UvMappingError::UndefinedAngle { .. } }) if c == source));
    assert!(out.values.is_empty() && out.indices.is_empty() && out.report.faces.is_empty());
    p.mapping.projection = UvProjection::Existing;
    assert_eq!(
        map_indexed_uvs(&polygons, channels, &p, &mut out),
        Err(IndexedUvMappingError::Mapping {
            source: Some(source),
            error: UvMappingError::MissingUv
        })
    );
    p.options.source = UvSet::Secondary;
    map_indexed_uvs(&polygons, channels, &p, &mut out).unwrap();
    assert_eq!(out.values, [[9., 9.], [4., 5.]]);
    p.write_missing_only = false;
    assert!(matches!(
        map_indexed_uvs(&polygons, channels, &p, &mut out),
        Err(IndexedUvMappingError::Attribute(
            PolygonRenderError::Index {
                source: SourceCorner { face: 0, corner: 0 },
                index: -8,
                ..
            }
        ))
    ));
}

#[test]
fn missing_row_marker_must_not_alias_an_input_or_output_row() {
    let points = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]];
    let polygons = IndexedPolygons::new(&points, &[3_u32], &[0, 1, 2]).unwrap();
    let mut out = IndexedUvOutput::default();
    let p = params(UvProjection::Planar(UvFrame::XY));
    let channels = IndexedUvChannels {
        primary: Some(IndexedCorner {
            values: &[[9., 9.]],
            indices: &[0, 0, 0],
        }),
        missing_index: Some(0),
        ..Default::default()
    };
    assert!(matches!(
        map_indexed_uvs(&polygons, channels, &p, &mut out),
        Err(IndexedUvMappingError::MissingIndexCollision { index: 0, .. })
    ));
    assert_eq!(
        map_indexed_uvs(
            &polygons,
            IndexedUvChannels {
                missing_index: Some(1),
                ..channels
            },
            &p,
            &mut out
        ),
        Err(IndexedUvMappingError::RowOverflow(1))
    );
    assert!(out.values.is_empty() && out.indices.is_empty());
}

#[test]
fn direct_corner_edits_and_tangents_match_an_authored_mesh() {
    let points = [
        [0., 0., 0.],
        [1., 0., 0.],
        [2., 1., 0.],
        [1., 2., 0.],
        [0., 1., 0.],
    ];
    let indices = [0_u32, 1, 2, 3, 4];
    let polygons = IndexedPolygons::new(&points, &[5], &indices).unwrap();
    let mut mesh = Mesh::from_polygons(&points, &[&indices]).unwrap();
    let projection = UvProjection::Planar(UvFrame::XY);
    map_uvs(&mut mesh.edit(), &params(projection)).unwrap();
    let (expected, stats) = mesh.to_trimesh(&exedra_mesh::ExtractParams {
        face_triangulation: exedra_mesh::FaceTriangulation::Robust,
        tangents: Some(TangentUv::Primary),
        ..Default::default()
    });
    let mut out = IndexedUvOutput::default();
    let channels = IndexedUvChannels {
        primary: Some(PolygonAttribute::Corner(&[[0., 0.]; 5])),
        ..Default::default()
    };
    map_indexed_uvs(&polygons, channels, &params(projection), &mut out).unwrap();
    assert!(out.indices.is_empty());
    assert_eq!(out.report.corners_unchanged, 1);
    let (display, report) = polygons
        .triangulate(&PrepareParams::default())
        .unwrap()
        .to_trimesh_with_tangents(
            Face(&[[0., 0., 1.]]),
            Some(out.attribute()),
            &[],
            TangentUv::Primary,
        )
        .unwrap();
    assert_eq!(display.indices.len(), expected.indices.len());
    assert_eq!(report.splits, stats.tangent_split_count);
    assert!(report.fallback_corners.is_empty());
    for (i, point) in display.positions.iter().enumerate() {
        let j = expected.positions.iter().position(|p| p == point).unwrap();
        assert_eq!(display.uvs[i], expected.uvs[j]);
        assert_eq!(display.tangents[i], expected.tangents[j]);
    }
}

#[test]
fn invalid_sources_are_reported_only_when_read() {
    let polygons =
        IndexedPolygons::new(&[[f32::NAN; 3]; 3], &[3_i32; 2], &[2, 0, 1, 0, 1, 2]).unwrap();
    let mut out = IndexedUvOutput::default();
    let mut p = params(UvProjection::Existing);
    let channels = IndexedUvChannels {
        primary: Some(IndexedCorner {
            values: &[[1., 1.], [f32::INFINITY, 0.]],
            indices: &[0, 0, 0, 0, 1, 0],
        }),
        ..Default::default()
    };
    p.scope = UvScope::FaceSet(vec![0]);
    map_indexed_uvs(&polygons, channels, &p, &mut out).unwrap();
    assert_eq!(out.report.corners_unchanged, 3);
    p.scope = UvScope::WholeMesh;
    assert_eq!(
        map_indexed_uvs(&polygons, channels, &p, &mut out),
        Err(IndexedUvMappingError::Mapping {
            source: Some(SourceCorner { face: 1, corner: 1 }),
            error: UvMappingError::NumericLimit
        })
    );
    assert!(out.values.is_empty());
    p.scope = UvScope::FaceSet(vec![2]);
    assert_eq!(
        map_indexed_uvs(&polygons, channels, &p, &mut out),
        Err(IndexedUvMappingError::InvalidFace(2))
    );
}
