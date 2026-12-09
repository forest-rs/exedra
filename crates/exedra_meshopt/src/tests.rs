// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use exedra_mesh::{
    AttributeBuffer, ExtractAttribute, ExtractParams, FaceBuildAttrs, MeshBuilder, NormalsSource,
    TangentUv, attr, op,
};

use super::*;

fn triangle() -> TriMesh {
    TriMesh {
        positions: vec![[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]],
        indices: vec![0, 1, 2],
        ..TriMesh::default()
    }
}

fn solid(x: i32, y: i32) -> bool {
    (0..12).contains(&x)
        && (0..8).contains(&y)
        && !((3..5).contains(&y) && ((2..4).contains(&x) || (8..10).contains(&x)))
}

// Two mounting holes pass through a 12 x 8 x 1 panel. The front has two
// materials and a mirrored UV chart that crosses the material boundary.
fn faceplate() -> TriMesh {
    let mut builder = MeshBuilder::default();
    for z in 0..2 {
        for y in 0..=8 {
            for x in 0..=12 {
                builder.push_vertex([x as f32, y as f32, z as f32]);
            }
        }
    }
    let mut add = |vertices: &[u32], region| {
        builder
            .add_face_with_attrs(
                vertices,
                &FaceBuildAttrs {
                    region: Some(region),
                    ..FaceBuildAttrs::default()
                },
            )
            .unwrap();
    };
    for y in 0..8 {
        for x in 0..12 {
            if !solid(x, y) {
                continue;
            }
            let a = u32::try_from(y * 13 + x).unwrap();
            let b = [a, a + 1, a + 14, a + 13];
            let t = b.map(|v| v + 117);
            add(&t, if x < 6 { 10 } else { 20 });
            add(&[b[3], b[2], b[1], b[0]], 30);
            for (i, (dx, dy)) in [(0, -1), (1, 0), (0, 1), (-1, 0)].into_iter().enumerate() {
                let j = (i + 1) % 4;
                if !solid(x + dx, y + dy) {
                    add(&[b[i], b[j], t[j], t[i]], 40);
                }
            }
        }
    }
    let mut mesh = builder.build().unwrap().mesh;
    let mut corners = Vec::new();
    for face in mesh.faces() {
        let rows: Vec<_> = mesh
            .face_loop(face)
            .map(|c| {
                (
                    c,
                    *mesh.vertex_position(mesh.to_vertex(c).unwrap()).unwrap(),
                )
            })
            .collect();
        let a = rows[0].1;
        let u: [f32; 3] = std::array::from_fn(|i| rows[1].1[i] - a[i]);
        let v: [f32; 3] = std::array::from_fn(|i| rows[3].1[i] - a[i]);
        let n = [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ];
        let mirrored = n[2] > 0. && rows.iter().all(|(_, p)| p[1] >= 4.);
        for (c, [x, y, z]) in rows {
            let uv = if n[0] != 0. {
                [y, z]
            } else if n[1] != 0. {
                [x, z]
            } else if mirrored {
                [-x, y]
            } else {
                [x, y]
            };
            corners.push((c, n, uv));
        }
    }
    let mut edit = mesh.edit();
    for (c, n, uv) in corners {
        op::set_corner_uv(&mut edit, c, uv).unwrap();
        op::set_corner_normal_override(&mut edit, c, Some(n)).unwrap();
    }
    let _: () = edit.finish();
    mesh.to_trimesh(&ExtractParams {
        normals: NormalsSource::CustomOrDerived,
        tangents: Some(TangentUv::Primary),
        attributes: vec![ExtractAttribute::new(attr::FACE_REGION, 0)],
        ..ExtractParams::default()
    })
    .0
}

#[test]
fn textured_faceplate_keeps_bores_uv_charts_and_pick_regions() {
    let source = faceplate();
    let Some(AttributeBuffer::U32(materials)) = source.attribute(attr::FACE_REGION) else {
        panic!("missing regions")
    };
    let labels: Vec<_> = source
        .indices
        .as_chunks::<3>()
        .0
        .iter()
        .map(|t| materials[t[0] as usize])
        .collect();
    let feature = source
        .positions
        .iter()
        .position(|p| *p == [5., 2., 1.])
        .unwrap();
    let locks = [u32::try_from(feature).unwrap()];
    let mut options = LodOptions::new(labels.len() * 3 / 4);
    options.triangle_regions = Some(&labels);
    options.locked_vertices = &locks;
    let result = simplify(&source, &options).unwrap();
    assert!(result.report.target_reached(), "{:?}", result.report);
    assert!(result.source_vertices.contains(&locks[0]));
    assert_eq!(result, simplify(&source, &options).unwrap());
    check_faceplate(&source, materials, &result);
    options.target_triangles = 1;
    let tight = simplify(&source, &options).unwrap();
    assert!(!tight.report.target_reached());
    assert!(tight.report.output_triangles < tight.report.input_triangles);
    assert!(tight.source_vertices.contains(&locks[0]));
    check_faceplate(&source, materials, &tight);
}

fn check_faceplate(source: &TriMesh, materials: &[u32], result: &DisplayLod) {
    let mesh = &result.mesh;
    let regions = result.triangle_regions.as_ref().unwrap();
    assert_eq!(regions.len(), mesh.indices.len() / 3);
    let Some(AttributeBuffer::U32(render_regions)) = mesh.attribute(attr::FACE_REGION) else {
        panic!("missing regions")
    };
    for (i, &src) in result.source_vertices.iter().enumerate() {
        let src = src as usize;
        assert_eq!(mesh.positions[i], source.positions[src]);
        assert_eq!(mesh.uvs[i], source.uvs[src]);
        assert_eq!(mesh.normals[i], source.normals[src]);
        assert_eq!(mesh.tangents[i], source.tangents[src]);
        assert_eq!(render_regions[i], materials[src]);
    }

    // Cast vertical rays at every source cell. The analytic plate determines
    // which surfaces they hit, the front material and the interpolated UV.
    for y in 0..8 {
        for x in 0..12 {
            let point = [x as f32 + 0.31, y as f32 + 0.47];
            let mut hits = Vec::new();
            for (t, &region) in mesh.indices.as_chunks::<3>().0.iter().zip(regions) {
                let [a, b, c] = t.map(|v| mesh.positions[v as usize]);
                let cross = |a: [f32; 3], b: [f32; 3], p: [f32; 2]| {
                    (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
                };
                let area = cross(a, b, [c[0], c[1]]);
                if area == 0. {
                    continue;
                }
                let weights = [
                    cross(b, c, point) / area,
                    cross(c, a, point) / area,
                    cross(a, b, point) / area,
                ];
                if weights.iter().any(|w| *w < 0.) {
                    continue;
                }
                hits.push(region);
                if a[2] == 1. {
                    let expected = [if y >= 4 { -point[0] } else { point[0] }, point[1]];
                    for (i, target) in expected.into_iter().enumerate() {
                        let uv: f32 = t
                            .iter()
                            .zip(weights)
                            .map(|(&v, w)| mesh.uvs[v as usize][i] * w)
                            .sum();
                        assert!((uv - target).abs() < 1e-4, "UV mismatch at {point:?}");
                    }
                }
            }
            hits.sort_unstable();
            let expected = if solid(x, y) {
                vec![if x < 6 { 10 } else { 20 }, 30]
            } else {
                vec![]
            };
            assert_eq!(hits, expected, "ray at {point:?}");
        }
    }
}

#[test]
fn shared_vertices_can_bound_distinct_regions() {
    let mut mesh = triangle();
    mesh.positions.push([1., 1., 0.]);
    mesh.indices.extend([1, 3, 2]);
    let mut options = LodOptions::new(0);
    options.lock_boundaries = false;
    options.triangle_regions = Some(&[7, 9]);
    let result = simplify(&mesh, &options).unwrap();
    assert_eq!(result.triangle_regions.as_deref(), Some(&[7, 9][..]));
    assert_eq!(result.mesh, mesh);
    assert!(!result.report.target_reached());
}

#[test]
fn compacts_even_when_the_budget_is_already_met() {
    let mut mesh = triangle();
    mesh.positions.push([4.; 3]);
    mesh.indices.rotate_left(1);
    let result = simplify(&mesh, &LodOptions::new(usize::MAX)).unwrap();
    assert_eq!(result.source_vertices, [1, 2, 0]);
    assert_eq!(result.mesh.indices, [0, 1, 2]);
    assert!(result.mesh.tangents.is_empty());
    assert_eq!(result.report.estimated_error, 0.);
    assert!(result.report.target_reached());
    let empty = simplify(&TriMesh::default(), &LodOptions::new(0)).unwrap();
    assert_eq!(empty.mesh, TriMesh::default());
    assert!(empty.report.target_reached());
}

#[test]
fn malformed_inputs_fail_before_the_native_call_even_with_a_large_budget() {
    let mut mesh = triangle();
    let mut options = LodOptions::new(12);
    options.max_error = f32::NAN;
    assert_eq!(simplify(&mesh, &options), Err(LodError::InvalidErrorLimit));
    options.max_error = 0.;
    options.triangle_regions = Some(&[]);
    assert!(matches!(
        simplify(&mesh, &options),
        Err(LodError::Length {
            stream: "triangle regions",
            ..
        })
    ));
    options.triangle_regions = None;
    mesh.positions.push([1.; 3]);
    options.locked_vertices = &[3];
    assert_eq!(
        simplify(&mesh, &options),
        Err(LodError::UnreferencedLock(3))
    );
    options.locked_vertices = &[];
    mesh.uvs.push([0., 0.]);
    assert!(matches!(
        simplify(&mesh, &options),
        Err(LodError::Length { stream: "UVs", .. })
    ));
    mesh.uvs.resize(4, [0.; 2]);
    mesh.uvs[1][0] = f32::INFINITY;
    assert_eq!(
        simplify(&mesh, &options),
        Err(LodError::NonFiniteAttribute {
            stream: "UVs",
            vertex: 1
        })
    );
    mesh.uvs.clear();
    mesh.indices[0] = 99;
    assert!(matches!(
        simplify(&mesh, &options),
        Err(LodError::InputGeometry(_))
    ));
}

#[test]
fn error_limit_can_stop_a_closed_mesh_before_the_triangle_budget() {
    let mesh = TriMesh {
        positions: vec![
            [1., 0., 0.],
            [0., 1., 0.],
            [-1., 0., 0.],
            [0., -1., 0.],
            [0., 0., 1.],
            [0., 0., -1.],
        ],
        indices: vec![
            0, 1, 4, 1, 2, 4, 2, 3, 4, 3, 0, 4, 1, 0, 5, 2, 1, 5, 3, 2, 5, 0, 3, 5,
        ],
        ..TriMesh::default()
    };
    let mut options = LodOptions::new(4);
    let coarse = simplify(&mesh, &options).unwrap();
    assert!(coarse.report.target_reached());
    assert!(coarse.report.estimated_error > 0.);
    options.max_error = 0.;
    let exact = simplify(&mesh, &options).unwrap();
    assert_eq!(exact.report.output_triangles, 8);
    assert_eq!(exact.report.estimated_error, 0.);
}

#[test]
fn relaxing_borders_allows_reduction_and_an_explicit_lock_survives() {
    let mut mesh = triangle();
    mesh.positions.extend([[1., 1., 0.], [0.5, 0.5, 0.]]);
    mesh.indices = vec![0, 1, 4, 1, 3, 4, 3, 2, 4, 2, 0, 4];
    let mut options = LodOptions::new(1);
    let protected = simplify(&mesh, &options).unwrap();
    assert_eq!(protected.report.output_triangles, 2);
    options.lock_boundaries = false;
    options.locked_vertices = &[2];
    let relaxed = simplify(&mesh, &options).unwrap();
    assert!(relaxed.report.target_reached());
    assert!(relaxed.source_vertices.contains(&2));
}

#[test]
fn input_retention_is_reported_when_a_whole_region_would_disappear() {
    let mesh = triangle();
    let mut options = LodOptions::new(0);
    options.lock_boundaries = false;
    options.triangle_regions = Some(&[0]);
    let lod = simplify(&mesh, &options).unwrap();
    assert!(lod.report.kept_input_for_features);
    assert_eq!(lod.mesh, mesh);
    assert_eq!(lod.triangle_regions.unwrap(), [0]);
}

#[test]
fn rejects_unrepresentable_extents_before_simplifying() {
    let mut mesh = triangle();
    mesh.positions[1][0] = f32::MAX;
    mesh.positions[0][0] = -f32::MAX;
    assert_eq!(
        simplify(&mesh, &LodOptions::new(0)),
        Err(LodError::NumericRange)
    );
}
