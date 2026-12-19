// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Repair a pinched sheet, retain a split seam and verify every attribute
//! through the public half-edge API. All source geometry is static.

use exedra::mesh::{
    BuildParams, FaceBuildAttrs, FaceCompactor, FanSplit, FanSplitError, MeshBuildResult,
    MeshBuilder, PartitionIndices, PrepareParams, attr,
    attributes::{AttrKey, Domain},
    inspect_indexed_edges, op, partition_faces, prepare_indexed_polygons, weld_positions,
};

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;

// Face 1 touches face 0 only at row 0. Face 2 is reversed. Face 3 uses
// separate vertex rows for the right edge of face 2, with distinct weights.
const POSITIONS: [[f32; 3]; 13] = [
    [0., 0., 0.],
    [1., 0., 0.],
    [1., 1., 0.],
    [0., 1., 0.],
    [2., 0., 0.],
    [2., 1., 0.],
    [-1., 0., 0.],
    [-1., -1., 0.],
    [0., -1., 0.],
    [2., 0., 0.],
    [2., 1., 0.],
    [3., 0., 0.],
    [3., 1., 0.],
];
const FACES: [[i32; 4]; 4] = [[0, 1, 2, 3], [0, 6, 7, 8], [1, 2, 5, 4], [9, 11, 12, 10]];
const MATERIAL: [u32; 4] = [2, 7, 5, 2];
const WEIGHTS: [u32; 13] = [92, 6, 17, 22, 24, 31, 16, 1, 8, 91, 42, 3, 4];
const LIGHTMAP: [[f32; 2]; 5] = [[0., 0.], [0., 1.], [1., 1.], [1., 0.], [0.5, 0.5]];
const UV_ROWS: [[u32; 4]; 4] = [[1, 3, 0, 4], [4, 0, 1, 2], [2, 1, 0, 3], [4, 1, 3, 0]];
const SEAMS: [[bool; 4]; 4] = [
    [false, true, false, true],
    [true, false, false, false],
    [true, false, true, false],
    [false, true, false, true],
];
const WEIGHT: AttrKey<u32> = AttrKey::new(Domain::Vertex, "demo.weight");
const LIGHTMAP_ROW: AttrKey<u32> = AttrKey::new(Domain::HalfEdge, "demo.lightmap_row");

fn uv(face: usize, corner: usize) -> [f32; 2] {
    let [u, v] = [[0., 0.], [1., 0.], [1., 1.], [0., 1.]][corner];
    [u + [0., 2., 4., 6.][face], v]
}

fn normal(corner: usize) -> [f32; 3] {
    [
        [0., 0., 1.],
        [0.6, 0., 0.8],
        [0., 0.6, 0.8],
        [-0.6, 0., 0.8],
    ][corner]
}

struct Preview {
    revision: u64,
    split: FanSplit,
    flips: Vec<usize>,
}

fn preview(revision: u64) -> Result<Preview> {
    let original = inspect_indexed_edges(FACES, PartitionIndices::Original(POSITIONS.len()))?;
    let fans = original.vertex_fans();
    let pinches: Vec<_> = fans
        .vertices()
        .filter(|v| v.fans().len() > 1)
        .map(|v| v.label)
        .collect();
    assert_eq!(pinches, [0], "point contact");
    assert!(
        original
            .boundary_paths()
            .paths()
            .any(|p| p.start.degree == 4),
        "boundary branch"
    );
    // Exact welding discovers the seam for orientation only. Using the
    // original rows for the split keeps the two weights at each end distinct.
    let weld = weld_positions(&POSITIONS, 0.)?;
    let joined = inspect_indexed_edges(FACES, PartitionIndices::Remapped(weld.remap()))?;
    assert_eq!(
        joined.split_vertex_fans(),
        Err(FanSplitError::RemappedIndices),
        "remapped edit refused"
    );
    let mut flips = Vec::new();
    for patch in joined.winding_patches().patches() {
        flips.extend_from_slice(patch.flipped_faces?);
    }
    Ok(Preview {
        revision,
        split: original.split_vertex_fans()?,
        flips,
    })
}

struct Repaired {
    positions: Vec<[f32; 3]>,
    source_rows: Vec<usize>,
    faces: Vec<[u32; 4]>,
    corners: [[usize; 4]; 4],
    seams: [[bool; 4]; 4],
}

impl Preview {
    // The host changes the revision on any input or attribute change.
    fn apply(&self, current: u64) -> Result<Repaired> {
        if current != self.revision {
            return Err("stale repair preview".into());
        }
        let mut source_rows: Vec<_> = (0..POSITIONS.len()).collect();
        source_rows.extend(self.split.appended_sources.iter().map(|&v| v as usize));
        let positions = source_rows.iter().map(|&row| POSITIONS[row]).collect();
        let mut faces = self.split.indices.as_chunks::<4>().0.to_vec();
        let mut corners = [[0, 1, 2, 3]; 4];
        let mut seams = SEAMS;
        for &f in &self.flips {
            faces[f][1..].reverse();
            corners[f][1..].reverse();
            // Flags belong to outgoing edges. The final edge becomes the first.
            seams[f].reverse();
        }
        Ok(Repaired {
            positions,
            source_rows,
            faces,
            corners,
            seams,
        })
    }
}

fn build(input: &Repaired) -> Result<MeshBuildResult> {
    let mut builder = MeshBuilder::new();
    for &position in &input.positions {
        builder.push_vertex(position);
    }
    for (f, face) in input.faces.iter().enumerate() {
        builder.add_face_with_attrs(
            face,
            &FaceBuildAttrs {
                region: Some(MATERIAL[f]),
                edge_seams: Some(&input.seams[f]),
                ..Default::default()
            },
        )?;
    }
    let mut built = builder.build()?;
    built.mesh.define_dense_layer(WEIGHT, 0)?;
    built.mesh.define_dense_layer(LIGHTMAP_ROW, 0)?;
    built.mesh.define_dense_layer(attr::CORNER_UV1, [0., 0.])?;
    let mut edit = built.mesh.edit();
    for (&id, &row) in built.vertex_ids.iter().zip(&input.source_rows) {
        op::set_attribute(&mut edit, WEIGHT, id, WEIGHTS[row])?;
    }
    for (f, edges) in built.face_edge_ids.iter().enumerate() {
        for (i, &edge) in edges.iter().enumerate() {
            // Builder edge i runs from i to i+1. Mesh corner attributes
            // belong to its destination, including the closing edge.
            let c = input.corners[f][(i + 1) % edges.len()];
            let row = UV_ROWS[f][c];
            op::set_corner_uv(&mut edit, edge, uv(f, c))?;
            op::set_attribute(&mut edit, LIGHTMAP_ROW, edge, row)?;
            op::set_attribute(&mut edit, attr::CORNER_UV1, edge, LIGHTMAP[row as usize])?;
            op::set_corner_normal_override(&mut edit, edge, Some(normal(c)))?;
        }
    }
    let _: () = edit.finish();
    Ok(built)
}

// Derive expected source corners from the built vertex IDs and the original
// faces. Do not use the preview's corner permutation to verify its own writes.
fn verify(mesh: &MeshBuildResult) -> Result<()> {
    let attrs = mesh.mesh.attrs();
    let dense = attrs.dense(WEIGHT).ok_or("missing weights")?;
    assert_eq!(mesh.vertex_ids.len(), 14, "one appended row");
    assert_eq!(
        mesh.mesh.boundary_loops()?.len(),
        3,
        "three source boundaries"
    );
    assert!(mesh.mesh.validate_deep().is_empty(), "half-edge invariants");
    assert_eq!(mesh.face_ids.len(), FACES.len(), "face count");
    let source = |vertex| {
        let id = mesh
            .vertex_ids
            .iter()
            .position(|&v| v == vertex)
            .expect("builder vertex");
        if id == 13 { 0 } else { id }
    };
    for (f, &id) in mesh.face_ids.iter().enumerate() {
        assert_eq!(
            attrs.dense(attr::FACE_REGION).unwrap().get(id.as_id()),
            Some(&MATERIAL[f]),
            "material"
        );
        let mut visited = [false; 4];
        for edge in mesh.mesh.face_loop(id) {
            let v = mesh.mesh.to_vertex(edge).unwrap();
            let row = source(v);
            let c = FACES[f]
                .iter()
                .position(|&i| i as usize == row)
                .expect("original corner");
            visited[c] = true;
            let prior = source(mesh.mesh.from_vertex(edge).unwrap());
            let outgoing = if FACES[f][(c + 1) % 4] as usize == prior {
                c
            } else {
                (c + 3) % 4
            };
            let key = edge.as_id();
            let light = UV_ROWS[f][c];
            assert_eq!(
                mesh.mesh.vertex_position(v),
                Some(&POSITIONS[row]),
                "position"
            );
            assert_eq!(
                dense.get(v.as_id()),
                Some(&WEIGHTS[row]),
                "vertex attribute"
            );
            assert_eq!(
                mesh.mesh.edge_seam(edge),
                Some(SEAMS[f][outgoing]),
                "edge seam"
            );
            assert_eq!(
                attrs.sparse(attr::CORNER_UV).unwrap().get(key),
                Some(&uv(f, c)),
                "direct UV"
            );
            assert_eq!(
                attrs.dense(LIGHTMAP_ROW).unwrap().get(key),
                Some(&light),
                "indexed UV row"
            );
            assert_eq!(
                attrs.dense(attr::CORNER_UV1).unwrap().get(key),
                Some(&LIGHTMAP[light as usize]),
                "indexed UV value"
            );
            assert_eq!(
                attrs.sparse(attr::CORNER_NORMAL_OVERRIDE).unwrap().get(key),
                Some(&normal(c)),
                "authored normal"
            );
        }
        assert!(
            visited.into_iter().all(|v| v),
            "every source corner read back"
        );
    }
    Ok(())
}

// Group by exact positional connectivity, then compact ORIGINAL rows.
// The seam between faces 2 and 3 stays split in the output buffers.
fn verify_components(input: &Repaired, built: &MeshBuildResult) -> Result<()> {
    let weld = weld_positions(&input.positions, 0.)?;
    let by_position = PartitionIndices::Remapped(weld.remap());
    let partition = partition_faces(&input.faces, by_position)?;
    assert!(
        partition.components().eq([&[0, 2, 3][..], &[1]]),
        "two positional components"
    );
    let check = inspect_indexed_edges(&input.faces, by_position)?;
    for patch in check.winding_patches().patches() {
        assert!(
            patch.flipped_faces?.is_empty(),
            "winding repair is idempotent"
        );
    }

    let mut compactor =
        FaceCompactor::new(input.faces.as_flattened(), [4; 4], input.positions.len())?;
    let mut visits = [0; 4];
    for component in partition.components() {
        let compact = compactor.compact(component)?;
        let points: Vec<_> = compact
            .source_vertices()
            .iter()
            .map(|&v| input.positions[v])
            .collect();
        let faces = compact.indices().as_chunks::<4>().0;
        let prepared = prepare_indexed_polygons(&points, faces, &PrepareParams::default())?;
        let attrs = built.mesh.attrs();
        let mut triangles = Vec::new();
        for triangle in prepared.triangles {
            let f = compact.source_faces()[triangle.face];
            visits[f] += 1;
            let indices = triangle.corners.map(|i| faces[triangle.face][i]);
            let [a, b, c] = indices.map(|i| points[i as usize]);
            let area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
            assert!(area > 0., "every triangle faces +Z");
            triangles.push(indices);
            assert_eq!(
                attrs
                    .dense(attr::FACE_REGION)
                    .unwrap()
                    .get(built.face_ids[f].as_id()),
                Some(&MATERIAL[f]),
                "triangle material"
            );
            for (corner, id) in triangle.corners.into_iter().zip(indices) {
                let v = compact.source_vertices()[id as usize];
                let edge = built.face_edge_ids[f][(corner + 3) % 4];
                assert_eq!(
                    built.mesh.to_vertex(edge),
                    Some(built.vertex_ids[v]),
                    "triangle vertex row"
                );
                let original = input.corners[f][corner];
                assert_eq!(
                    input.source_rows[v],
                    usize::try_from(FACES[f][original])?,
                    "source correspondence"
                );
                assert_eq!(
                    attrs.sparse(attr::CORNER_UV).unwrap().get(edge.as_id()),
                    Some(&uv(f, original)),
                    "triangle UV"
                );
                assert_eq!(
                    attrs.dense(LIGHTMAP_ROW).unwrap().get(edge.as_id()),
                    Some(&UV_ROWS[f][original]),
                    "triangle lightmap index"
                );
            }
        }
        let mesh =
            exedra::Mesh::from_indexed_triangles(&points, &triangles, &BuildParams::default())?;
        assert!(
            mesh.validate_deep().is_empty(),
            "triangulated component passes deep validation"
        );
        assert_eq!(
            mesh.boundary_loops()?.len(),
            if component.len() == 3 { 2 } else { 1 },
            "split UV seam remains split"
        );
    }
    assert_eq!(visits, [2; 4], "two triangles for every source quad");
    Ok(())
}

fn main() -> Result<()> {
    let stale = preview(7)?;
    let revision = 8;
    assert!(stale.apply(revision).is_err(), "reject stale preview");
    let plan = preview(revision)?;
    assert_eq!(
        plan.split.appended_sources,
        [0],
        "duplicate the pinched vertex"
    );
    assert_eq!(plan.flips, [2], "reverse only the middle strip face");
    let input = plan.apply(revision)?;
    let after = inspect_indexed_edges(
        &input.faces,
        PartitionIndices::Original(input.positions.len()),
    )?;
    assert!(
        after.vertex_fans().vertices().all(|v| v.fans().len() == 1),
        "all original rows have one fan"
    );
    let paths = after.boundary_paths();
    assert!(paths.paths().all(|p| p.is_loop()), "no open chains remain");
    assert_eq!(paths.paths().len(), 3, "three source loops");
    let second = after.split_vertex_fans()?;
    assert!(
        second.appended_sources.is_empty(),
        "second split adds nothing"
    );
    assert_eq!(
        second.indices,
        input.faces.as_flattened(),
        "second split preserves all corners"
    );
    let built = build(&input)?;
    verify(&built)?;
    verify_components(&input, &built)?;
    println!("Rejected stale preview. Copied vertex 0 to 13 and reversed face 2.");
    println!("Verified 16 corners on 4 faces, 3 source loops and 2 positional components.");
    println!("Built 8 triangles. A second pass requested no copies or reversals.");
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    // A geometry-only check would miss this mistake. Deliberately leave the
    // UVs and normals in authored order when reversing a face.
    #[test]
    #[should_panic(expected = "direct UV")]
    fn readback_detects_a_missing_corner_permutation() {
        let mut input = preview(1).unwrap().apply(1).unwrap();
        input.corners[2] = [0, 1, 2, 3];
        let built = build(&input).unwrap();
        verify(&built).unwrap();
    }

    #[test]
    fn repair_and_read_back() -> Result<()> {
        main()
    }
}
