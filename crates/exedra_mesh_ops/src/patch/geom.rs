// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use exedra_mesh::VertexId;

pub(crate) fn centroid(mesh: &exedra_mesh::Mesh, vertices: &[VertexId]) -> Option<[f32; 3]> {
    if vertices.is_empty() {
        return None;
    }
    let mut sum = [0.0_f32, 0.0, 0.0];
    for &vertex in vertices {
        let position = mesh.vertex_position(vertex)?;
        sum[0] += position[0];
        sum[1] += position[1];
        sum[2] += position[2];
    }
    let inv = 1.0 / (vertices.len() as f32);
    Some([sum[0] * inv, sum[1] * inv, sum[2] * inv])
}

pub(crate) fn normalized_face_normal(
    mesh: &exedra_mesh::Mesh,
    face: exedra_mesh::FaceId,
) -> Option<[f32; 3]> {
    exedra_mesh::geometric_face_normal(mesh, face).map(exedra_math::narrow)
}
