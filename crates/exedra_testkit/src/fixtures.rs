// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Deterministic mesh fixtures for tests.

use exedra_mesh::{BuildParams, Mesh, MeshBuilder, op::set_vertex_position};
use exedra_primitives::{
    BoxParams, CapFill, CylinderParams, QuadParams, UvSphereParams, box_primitive, cylinder, quad,
    uv_sphere,
};

/// Returns one-triangle fixture mesh.
#[must_use]
pub fn triangle_mesh() -> Mesh {
    Mesh::from_indexed_triangles(
        &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
        &[[0, 1, 2]],
        &BuildParams::default(),
    )
    .expect("triangle fixture must be valid")
}

/// Returns one-quad fixture mesh.
#[must_use]
pub fn quad_mesh() -> Mesh {
    Mesh::from_polygons(
        &[
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ],
        &[&[0, 1, 2, 3]],
    )
    .expect("quad fixture must be valid")
}

/// Returns the canonical unit quad fixture backed by `exedra_primitives`.
#[must_use]
pub fn unit_quad() -> Mesh {
    quad(&QuadParams::default()).mesh
}

/// Returns the canonical centered unit box fixture backed by `exedra_primitives`.
#[must_use]
pub fn unit_box() -> Mesh {
    box_primitive(&BoxParams::default()).mesh
}

/// Returns the canonical capped eight-segment cylinder fixture.
#[must_use]
pub fn capped_cylinder_8() -> Mesh {
    cylinder(&CylinderParams {
        segments: 8,
        cap_fill: CapFill::Ngon,
        ..CylinderParams::default()
    })
    .mesh
}

/// Returns the canonical low-resolution UV sphere fixture.
#[must_use]
pub fn uv_sphere_8() -> Mesh {
    uv_sphere(&UvSphereParams {
        lat_segments: 4,
        lon_segments: 8,
        ..UvSphereParams::default()
    })
    .mesh
}

/// Returns the canonical sphere fixture.
#[must_use]
pub fn sphere_mesh() -> Mesh {
    uv_sphere_8()
}

/// Returns one-tetrahedron fixture mesh.
#[must_use]
pub fn tetrahedron_mesh() -> Mesh {
    Mesh::from_indexed_triangles(
        &[
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.5, 0.866_025_4, 0.0],
            [0.5, 0.288_675_13, 0.816_496_6],
        ],
        &[[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]],
        &BuildParams::default(),
    )
    .expect("tetrahedron fixture must be valid")
}

/// Returns a planar `width x height` quad grid fixture.
///
/// Cells are emitted in row-major order with deterministic winding.
#[must_use]
pub fn grid_mesh(width: u32, height: u32) -> Mesh {
    assert!(width > 0, "grid width must be > 0");
    assert!(height > 0, "grid height must be > 0");

    let mut builder = MeshBuilder::new();
    let columns = width + 1;
    let rows = height + 1;

    for y in 0..rows {
        for x in 0..columns {
            let _ = builder.push_vertex([x as f32, y as f32, 0.0]);
        }
    }

    let index = |x: u32, y: u32| y * columns + x;
    for y in 0..height {
        for x in 0..width {
            let face = [
                index(x, y),
                index(x + 1, y),
                index(x + 1, y + 1),
                index(x, y + 1),
            ];
            builder
                .add_face(&face)
                .expect("grid face must be valid and manifold");
        }
    }

    builder
        .build()
        .expect("grid fixture build must succeed")
        .mesh
}

/// Returns a copy of `mesh` with every vertex position replaced by `map`.
///
/// Topology, identities and attributes are unchanged, so callers can place
/// one primitive at several exact offsets or exact quarter-turn rotations.
#[must_use]
pub fn map_positions(mesh: &Mesh, map: impl Fn([f32; 3]) -> [f32; 3]) -> Mesh {
    let mut mapped = mesh.clone();
    let vertices: alloc::vec::Vec<_> = mapped.vertices().collect();
    let mut session = mapped.edit();
    for vertex in vertices {
        let position = *session
            .mesh()
            .vertex_position(vertex)
            .expect("live vertex has a position");
        set_vertex_position(&mut session, vertex, map(position))
            .expect("live vertex position is writable");
    }
    let _: () = session.finish();
    mapped
}

/// Returns an axis-aligned box of `size` centered at `center`.
#[must_use]
pub fn box_at(size: [f32; 3], center: [f32; 3]) -> Mesh {
    let mesh = box_primitive(&BoxParams {
        size,
        centered: true,
        segments: [1, 1, 1],
    })
    .mesh;
    map_positions(&mesh, |p| {
        [p[0] + center[0], p[1] + center[1], p[2] + center[2]]
    })
}

/// Returns a closed cylinder along the Y axis with n-gon caps, centered at
/// `center`.
#[must_use]
pub fn cylinder_at(radius: f32, height: f32, segments: u32, center: [f32; 3]) -> Mesh {
    let mesh = cylinder(&CylinderParams {
        radius,
        height,
        segments,
        cap_fill: CapFill::Ngon,
        centered: true,
    })
    .mesh;
    map_positions(&mesh, |p| {
        [p[0] + center[0], p[1] + center[1], p[2] + center[2]]
    })
}

/// Builds a polygon mesh from the `v` and `f` records of Wavefront OBJ text.
///
/// Only one-based positive vertex indices are read; texture and normal
/// references after `/` are ignored.
#[must_use]
pub fn mesh_from_obj(text: &str) -> Mesh {
    let mut positions = alloc::vec::Vec::new();
    let mut faces: alloc::vec::Vec<alloc::vec::Vec<u32>> = alloc::vec::Vec::new();
    for line in text.lines() {
        let mut fields = line.split_whitespace();
        match fields.next() {
            Some("v") => {
                let mut coordinate = || -> f32 {
                    fields
                        .next()
                        .and_then(|field| field.parse().ok())
                        .expect("vertex coordinate")
                };
                positions.push([coordinate(), coordinate(), coordinate()]);
            }
            Some("f") => faces.push(
                fields
                    .map(|field| {
                        field
                            .split('/')
                            .next()
                            .and_then(|index| index.parse::<u32>().ok())
                            .expect("one-based vertex index")
                            - 1
                    })
                    .collect(),
            ),
            _ => {}
        }
    }
    let loops: alloc::vec::Vec<&[u32]> = faces.iter().map(alloc::vec::Vec::as_slice).collect();
    Mesh::from_polygons(&positions, &loops).expect("valid OBJ fixture")
}

/// A Boolean reproduction from a level-8 icosphere studded with 5120 small
/// level-2 icospheres on a Fibonacci lattice: `(sphere patch, stud)`.
///
/// The sphere is cropped to the faces within 0.03 of the stud and closed by
/// a cone to the origin, which keeps every face the stud meets. Fixtures exist
/// for studs 2138 and 3967, where the sphere passes within rounding of stud
/// vertices.
#[must_use]
pub fn sphere_stud_pair(stud: u32) -> Option<(Mesh, Mesh)> {
    let (sphere, stud) = match stud {
        2138 => (
            include_str!("../fixtures/booleans/stud-2138-sphere.obj"),
            include_str!("../fixtures/booleans/stud-2138-stud.obj"),
        ),
        3967 => (
            include_str!("../fixtures/booleans/stud-3967-sphere.obj"),
            include_str!("../fixtures/booleans/stud-3967-stud.obj"),
        ),
        _ => return None,
    };
    Some((mesh_from_obj(sphere), mesh_from_obj(stud)))
}

/// A Boolean reproduction whose difference crosses itself once constructed
/// points are rounded to `f32`: `(minuend, subtrahend)`.
///
/// Both are caps of radius 0.01 cut from level-8 unit icospheres, one rotated
/// by `(0.3, 0.7, 0.11)` and moved by `(0.53, 0.31, 0.17)`, each closed by a
/// cone to its sphere's centre. Every intersection point is exact before it is
/// stored; rounding two of them tilts a created face through its neighbour.
#[must_use]
pub fn rounding_crossing_pair() -> (Mesh, Mesh) {
    (
        mesh_from_obj(include_str!("../fixtures/booleans/rounding-crossing-a.obj")),
        mesh_from_obj(include_str!("../fixtures/booleans/rounding-crossing-b.obj")),
    )
}

#[cfg(test)]
mod tests {
    use alloc::vec::Vec;

    use super::{
        capped_cylinder_8, grid_mesh, quad_mesh, sphere_mesh, tetrahedron_mesh, triangle_mesh,
        unit_box, unit_quad,
    };

    #[test]
    fn stud_fixtures_are_closed_meshes() {
        for stud in [2138, 3967] {
            let (sphere, stud_mesh) = super::sphere_stud_pair(stud).expect("fixture exists");
            for mesh in [&sphere, &stud_mesh] {
                assert!(mesh.validate_deep().is_empty(), "stud {stud}");
                assert!(
                    mesh.boundary_loops().expect("loops").is_empty(),
                    "stud {stud}"
                );
            }
        }
        assert!(super::sphere_stud_pair(0).is_none());
        let (a, b) = super::rounding_crossing_pair();
        for mesh in [&a, &b] {
            assert!(mesh.validate_deep().is_empty());
            assert!(mesh.boundary_loops().expect("loops").is_empty());
        }
    }

    #[test]
    fn core_fixtures_validate_deep() {
        let fixtures = [
            triangle_mesh(),
            quad_mesh(),
            unit_quad(),
            unit_box(),
            capped_cylinder_8(),
            sphere_mesh(),
            tetrahedron_mesh(),
            grid_mesh(2, 3),
        ];
        for mesh in fixtures {
            assert!(mesh.validate_fast().is_empty());
            assert!(mesh.validate_deep().is_empty());
        }
    }

    #[test]
    fn grid_fixture_counts_are_deterministic() {
        let mesh = grid_mesh(3, 2);
        let vertices = mesh.vertices().collect::<Vec<_>>();
        let faces = mesh.faces().collect::<Vec<_>>();
        assert_eq!(vertices.len(), 12);
        assert_eq!(faces.len(), 6);
    }
}
