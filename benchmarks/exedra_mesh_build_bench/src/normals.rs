// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use exedra_mesh::{IndexedNormalParams, MeshBuilder, NormalParams, indexed_corner_normals};

use super::{Leaves, measure};

pub(super) fn cases(count: u32) {
    {
        let leaves = Leaves::new(count / 2);
        compare("islands", &leaves.positions, &leaves.triangles);
    }

    // A continuous corrugated sheet, with shared smooth and sharp edges.
    let side = count.isqrt();
    let stride = side + 1;
    let positions: Vec<_> = (0..stride * stride)
        .map(|i| {
            let (x, y) = (i % stride, i / stride);
            let z = [0.0, 0.25, 0.625, 0.25][x as usize % 4];
            [x as f32, y as f32, z]
        })
        .collect();
    let faces: Vec<_> = (0..side * side)
        .map(|i| {
            let v = i + i / side;
            [v, v + 1, v + stride + 1, v + stride]
        })
        .collect();
    compare("sheet", &positions, &faces);
}

fn compare<const N: usize>(case: &str, points: &[[f32; 3]], faces: &[[u32; N]]) {
    let normals = NormalParams {
        auto_sharp_angle_degrees: Some(35.0),
        ..NormalParams::default()
    };
    let via_builder = || {
        let mut builder = MeshBuilder::new();
        for &p in points {
            builder.push_vertex(p);
        }
        for face in faces {
            builder.add_face(face).expect("valid polygon");
        }
        let built = builder.build().expect("valid surface");
        let derived = built.mesh.derive_corner_normals(&normals);
        let mut out = Vec::with_capacity(faces.len() * N);
        for edges in &built.face_edge_ids {
            // The incoming edge ends at the source corner.
            for &edge in edges.iter().cycle().skip(N - 1).take(N) {
                out.push(derived.get(edge).expect("nondegenerate corner"));
            }
        }
        out
    };
    let params = IndexedNormalParams {
        normals,
        ..IndexedNormalParams::default()
    };
    let indexed = || indexed_corner_normals(points, faces, &params).expect("valid polygons");
    // Check every component before timing, allowing for summation order.
    {
        let expected = via_builder();
        let actual = indexed();
        assert_eq!(actual.len(), expected.len(), "{case} corner count");
        for (a, b) in actual.iter().flatten().zip(expected.iter().flatten()) {
            assert!((a - b).abs() < 1e-6, "{case} normal mismatch");
        }
    }
    measure("builder_normals", case, faces.len(), via_builder, Vec::len);
    measure("indexed_normals", case, faces.len(), indexed, Vec::len);
}
