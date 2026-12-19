// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Deterministic corner-normal derivation and authored-normal source policy.

use alloc::vec;
use alloc::vec::Vec;
use core::num::NonZeroU32;

use crate::math::FloatExt;
use crate::{CornerId, FaceId, HalfEdgeId, Mesh};
use exedra_math::{cross, dot, norm, normalize, sub};

mod indexed;
pub use indexed::{IndexedNormalError, IndexedNormalParams, indexed_corner_normals};

/// Weighting mode used for derived corner normals.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq, Hash)]
pub enum NormalWeightMode {
    /// Weight each contributing face by the interior corner angle only.
    Angle,
    /// Weight each contributing face by polygon area only.
    Area,
    /// Weight each contributing face by interior corner angle times area.
    #[default]
    AngleArea,
}

/// Parameters controlling deterministic derived corner normals.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct NormalParams {
    /// Optional automatic hard-edge threshold in degrees.
    ///
    /// When set, interior edges whose dihedral angle exceeds the threshold are
    /// treated as hard shading boundaries in addition to explicit sharp edges.
    pub auto_sharp_angle_degrees: Option<f32>,
    /// Face weighting mode used during corner-normal accumulation.
    pub weight_mode: NormalWeightMode,
}

impl Default for NormalParams {
    fn default() -> Self {
        Self {
            auto_sharp_angle_degrees: None,
            weight_mode: NormalWeightMode::AngleArea,
        }
    }
}

/// Source policy for render/extraction normals.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq, Hash)]
pub enum NormalsSource {
    /// Ignore authored overrides and always use derived geometry normals.
    #[default]
    Derived,
    /// Use authored corner overrides where present, otherwise use derived normals.
    CustomOrDerived,
    /// Use authored corner overrides only; missing overrides become zero normals.
    CustomOnly,
}

/// Deterministic corner-normal buffer indexed by [`CornerId`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DerivedCornerNormals {
    values: Vec<Option<(NonZeroU32, [f32; 3])>>,
}

impl DerivedCornerNormals {
    pub(crate) fn with_slot_count(slots: usize) -> Self {
        Self {
            values: vec![None; slots],
        }
    }

    pub(crate) fn set(&mut self, corner: CornerId, normal: [f32; 3]) {
        let index = corner.index() as usize;
        if index < self.values.len() {
            self.values[index] = Some((corner.generation(), normal));
        }
    }

    /// Returns the derived normal for `corner`, when present.
    #[must_use]
    pub fn get(&self, corner: CornerId) -> Option<[f32; 3]> {
        let (generation, normal) = self
            .values
            .get(corner.index() as usize)
            .copied()
            .flatten()?;
        (generation == corner.generation()).then_some(normal)
    }
}

#[derive(Copy, Clone, Debug)]
struct FaceNormalData {
    unit: [f64; 3],
    area_weight: f64,
}

impl FaceNormalData {
    fn from_area_vector(vector: [f64; 3]) -> Option<Self> {
        Some(Self {
            unit: normalize(vector)?,
            area_weight: norm(vector),
        })
    }

    fn weight(self, mode: NormalWeightMode, angle: impl FnOnce() -> Option<f64>) -> f64 {
        match mode {
            NormalWeightMode::Angle => angle().unwrap_or(1.0),
            NormalWeightMode::Area => self.area_weight,
            NormalWeightMode::AngleArea => angle().unwrap_or(1.0) * self.area_weight,
        }
    }

    fn exceeds_angle(self, other: Self, threshold_degrees: f32) -> bool {
        let sine = norm(cross(self.unit, other.unit));
        let cosine = dot(self.unit, other.unit);
        sine.atan2_ext(cosine) > f64::from(threshold_degrees).to_radians()
    }
}

impl Mesh {
    /// Computes derived corner normals for the current mesh state.
    ///
    /// The result is deterministic for identical mesh state and parameters.
    #[must_use]
    pub fn derive_corner_normals(&self, params: &NormalParams) -> DerivedCornerNormals {
        let face_normals = compute_face_normals(self);
        let mut by_vertex = vec![Vec::<CornerId>::new(); self.vertices.slot_count()];
        for face in self.faces() {
            for corner in self.face_loop(face) {
                let Some(vertex) = self.to_vertex(corner) else {
                    continue;
                };
                by_vertex[vertex.index() as usize].push(corner);
            }
        }

        let mut out = DerivedCornerNormals::with_slot_count(self.half_edges.slot_count());
        for corners in by_vertex {
            if corners.is_empty() {
                continue;
            }
            for &seed in &corners {
                if out.get(seed).is_some() {
                    continue;
                }
                let group = smooth_corner_group(self, &face_normals, seed, params);
                if group.is_empty() {
                    continue;
                }
                let mut sum = [0.0_f64, 0.0, 0.0];
                for corner in &group {
                    let Some(face) = self.face(*corner) else {
                        continue;
                    };
                    let Some(face_data) = face_normal_data(face, &face_normals) else {
                        continue;
                    };
                    let weight = face_data.weight(params.weight_mode, || {
                        corner_angle(self, *corner, face_data.unit)
                    });
                    sum[0] += face_data.unit[0] * weight;
                    sum[1] += face_data.unit[1] * weight;
                    sum[2] += face_data.unit[2] * weight;
                }
                let Some(normal) = normalize(sum) else {
                    continue;
                };
                for corner in group {
                    out.set(corner, exedra_math::narrow(normal));
                }
            }
        }
        out
    }
}

fn compute_face_normals(mesh: &Mesh) -> Vec<Option<FaceNormalData>> {
    let mut normals = vec![None; mesh.faces.slot_count()];
    for face in mesh.faces() {
        normals[face.index() as usize] =
            crate::uvs::face_normal_sum(mesh, face).and_then(FaceNormalData::from_area_vector);
    }
    normals
}

fn face_normal_data(face: FaceId, values: &[Option<FaceNormalData>]) -> Option<FaceNormalData> {
    if face == FaceId::OUTSIDE {
        return None;
    }
    values.get(face.index() as usize).copied().flatten()
}

fn smooth_corner_group(
    mesh: &Mesh,
    face_normals: &[Option<FaceNormalData>],
    seed: CornerId,
    params: &NormalParams,
) -> Vec<CornerId> {
    let seed_vertex = mesh.to_vertex(seed).expect("seed corner must have vertex");
    let mut stack = vec![seed];
    let mut visited = Vec::<CornerId>::new();
    while let Some(corner) = stack.pop() {
        if visited.contains(&corner) {
            continue;
        }
        visited.push(corner);
        for neighbor in corner_neighbors(mesh, corner).into_iter().flatten() {
            if mesh.to_vertex(neighbor) != Some(seed_vertex) {
                continue;
            }
            if edge_is_sharp_between(mesh, face_normals, corner, neighbor, params) {
                continue;
            }
            if !visited.contains(&neighbor) {
                stack.push(neighbor);
            }
        }
    }
    visited.sort_unstable();
    visited
}

fn corner_neighbors(mesh: &Mesh, corner: CornerId) -> [Option<CornerId>; 2] {
    let across_incoming = mesh
        .twin(corner)
        .and_then(|twin| {
            mesh.face(twin)
                .filter(|face| *face != FaceId::OUTSIDE)
                .map(|_| twin)
        })
        .and_then(|twin| mesh.prev(twin));
    let across_outgoing = mesh
        .next(corner)
        .and_then(|next| mesh.twin(next))
        .and_then(|twin| {
            mesh.face(twin)
                .filter(|face| *face != FaceId::OUTSIDE)
                .map(|_| twin)
        });
    [across_incoming, across_outgoing]
}

fn edge_is_sharp_between(
    mesh: &Mesh,
    face_normals: &[Option<FaceNormalData>],
    from_corner: CornerId,
    to_corner: CornerId,
    params: &NormalParams,
) -> bool {
    let Some(shared_edge) = shared_vertex_edge(mesh, from_corner, to_corner) else {
        return true;
    };
    if mesh.face(shared_edge) == Some(FaceId::OUTSIDE) {
        return true;
    }
    let Some(twin) = mesh.twin(shared_edge) else {
        return true;
    };
    if mesh.face(twin) == Some(FaceId::OUTSIDE) {
        return true;
    }
    if mesh
        .edge_sharpness(shared_edge)
        .is_some_and(|sharp| sharp > 0.0)
    {
        return true;
    }
    let Some(threshold_degrees) = params.auto_sharp_angle_degrees else {
        return false;
    };
    let Some(face_a) = mesh.face(shared_edge) else {
        return true;
    };
    let Some(face_b) = mesh.face(twin) else {
        return true;
    };
    let Some(normal_a) = face_normal_data(face_a, face_normals) else {
        return true;
    };
    let Some(normal_b) = face_normal_data(face_b, face_normals) else {
        return true;
    };
    normal_a.exceeds_angle(normal_b, threshold_degrees)
}

fn shared_vertex_edge(
    mesh: &Mesh,
    from_corner: CornerId,
    to_corner: CornerId,
) -> Option<HalfEdgeId> {
    let incoming_neighbor = mesh
        .twin(from_corner)
        .and_then(|twin| mesh.prev(twin))
        .filter(|corner| *corner == to_corner)
        .map(|_| from_corner);
    let outgoing_neighbor = mesh
        .next(from_corner)
        .and_then(|next| mesh.twin(next))
        .filter(|corner| *corner == to_corner)
        .and_then(|_| mesh.next(from_corner));
    incoming_neighbor.or(outgoing_neighbor)
}

fn corner_angle(mesh: &Mesh, corner: CornerId, face_normal: [f64; 3]) -> Option<f64> {
    let vertex = mesh.to_vertex(corner)?;
    let prev_vertex = mesh.from_vertex(corner)?;
    let next_vertex = mesh.next(corner).and_then(|next| mesh.to_vertex(next))?;
    let center = mesh.vertex_position(vertex)?;
    let prev = mesh.vertex_position(prev_vertex)?;
    let next = mesh.vertex_position(next_vertex)?;
    interior_angle(*prev, *center, *next, face_normal)
}

fn interior_angle(
    prev: [f32; 3],
    center: [f32; 3],
    next: [f32; 3],
    face_normal: [f64; 3],
) -> Option<f64> {
    let center = center.map(f64::from);
    let prev = prev.map(f64::from);
    let next = next.map(f64::from);
    let a = sub(prev, center);
    let b = sub(next, center);
    if a == [0.0; 3] || b == [0.0; 3] {
        return None;
    }

    // The 3D ray angle remains meaningful on a warped face. Its interior
    // side follows the winding of the face's dominant projection.
    let angle = norm(cross(a, b)).atan2_ext(dot(a, b));
    let (u, v) = crate::mesh::oriented_projection_axes(face_normal)?;
    let project = |p: [f64; 3]| [p[u], p[v]];
    let turn = exedra_math::predicates::orient2d(project(prev), project(center), project(next));
    let interior = if turn == exedra_math::predicates::Orientation::Cw {
        core::f64::consts::TAU - angle
    } else {
        angle
    };
    Some(interior)
}

#[cfg(test)]
mod tests {
    use alloc::vec::Vec;

    use crate::{BuildParams, ChangeSetBuilder, Mesh, MeshBuilder, op};

    use super::{NormalParams, NormalWeightMode};

    #[test]
    fn derived_normals_on_triangle_match_face_normal() {
        let mesh = Mesh::from_indexed_triangles(
            &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            &[[0, 1, 2]],
            &BuildParams::default(),
        )
        .expect("triangle mesh should build");
        let normals = mesh.derive_corner_normals(&NormalParams::default());
        for face in mesh.faces() {
            for corner in mesh.face_loop(face) {
                assert_eq!(normals.get(corner), Some([0.0, 0.0, 1.0]));
            }
        }
    }

    #[test]
    fn angle_weighting_uses_reflex_interior_angles() {
        let mut builder = MeshBuilder::new();
        for point in [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [2.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
            [1.0, 2.0, 0.0],
            [0.0, 2.0, 0.0],
            [2.0, 1.0, 1.0],
            [1.0, 1.0, 1.0],
        ] {
            builder.push_vertex(point);
        }
        // The L-shaped face contributes +Z with a 270 degree corner and
        // area 3. The upright quad contributes -Y with a 90 degree corner
        // and area 1. The shared edge ends at the reflex corner.
        builder.add_face(&[0, 1, 2, 3, 4, 5]).unwrap();
        builder.add_face(&[3, 2, 6, 7]).unwrap();
        let built = builder.build().unwrap();
        let corner = built.face_edge_ids[0][2];
        for (weight_mode, z_weight) in [
            (NormalWeightMode::Angle, 3.0),
            (NormalWeightMode::AngleArea, 9.0),
            (NormalWeightMode::Area, 3.0),
        ] {
            let normals = built.mesh.derive_corner_normals(&NormalParams {
                weight_mode,
                ..NormalParams::default()
            });
            let actual = normals.get(corner).unwrap();
            let expected = exedra_math::normalize([0.0, -1.0, z_weight]).unwrap();
            for (actual, expected) in actual.into_iter().zip(expected) {
                assert!(
                    (actual - expected).abs() < 1.0e-6,
                    "{weight_mode:?}: {actual} != {expected}"
                );
            }
        }
    }

    #[test]
    fn recycled_ids_cannot_edit_or_sample_their_replacements() {
        let mut mesh =
            Mesh::from_polygons(&[[0.; 3], [1., 0., 0.], [0., 1., 0.]], &[&[0, 1, 2]]).unwrap();
        let old_face = mesh.faces().next().unwrap();
        let old_vertices: Vec<_> = mesh.vertices().collect();
        let old_corners: Vec<_> = mesh.face_loop(old_face).collect();
        let old_normals = mesh.derive_corner_normals(&NormalParams::default());
        let mut edit = mesh.edit();
        op::delete_faces(&mut edit, &[old_face], crate::DeletePolicy::CleanupIsolated).unwrap();
        let vertices = [[0.; 3], [0., 1., 0.], [1., 0., 0.]].map(|p| op::add_vertex(&mut edit, p));
        let face = op::add_face(&mut edit, &vertices).unwrap();
        let _: () = edit.finish();
        assert_eq!(old_face.index(), face.index());
        let mut edit = mesh.edit_with(ChangeSetBuilder::new());
        for vertex in old_vertices {
            assert!(vertices.iter().any(|v| v.index() == vertex.index()));
            assert!(edit.mesh().vertex_position(vertex).is_none());
            assert!(op::set_vertex_position(&mut edit, vertex, [9.; 3]).is_err());
        }
        assert!(op::set_face_region(&mut edit, old_face, 91).is_err());
        let dirty = edit.finish().dirty;
        assert!(!dirty.has_dirty_vertices() && !dirty.has_dirty_faces());
        let normals = mesh.derive_corner_normals(&NormalParams::default());
        for corner in mesh.face_loop(face) {
            assert_eq!(normals.get(corner), Some([0., 0., -1.]));
            assert_eq!(old_normals.get(corner), None);
        }
        for corner in old_corners {
            assert_eq!(normals.get(corner), None);
            assert_eq!(old_normals.get(corner), Some([0., 0., 1.]));
        }
    }

    #[test]
    fn auto_sharp_splits_only_above_the_requested_angle() {
        for (rise, threshold, split) in [
            (0.00008726646, 0.01, false),
            (0.00008726646, 0.001, true),
            (1.0, 45.0, false),
            (1.0, 44.999, true),
        ] {
            let mesh = Mesh::from_polygons(
                &[[0.; 3], [1., 0., 0.], [0., 1., 0.], [0., -1., rise]],
                &[&[0, 1, 2], &[1, 0, 3]],
            )
            .unwrap();
            let normals = mesh.derive_corner_normals(&NormalParams {
                auto_sharp_angle_degrees: Some(threshold),
                ..Default::default()
            });
            let at_origin: Vec<_> = mesh
                .faces()
                .flat_map(|f| mesh.face_loop(f))
                .filter(|&c| mesh.vertex_position(mesh.to_vertex(c).unwrap()) == Some(&[0.; 3]))
                .map(|c| normals.get(c).unwrap())
                .collect();
            assert_eq!(at_origin[0] != at_origin[1], split);
        }
    }

    #[test]
    fn narrow_convex_angles_keep_their_sign_before_rounding() {
        // Each cap has a small negative determinant between its two outward
        // rays at the origin. Independently normalizing the rays in f32
        // reverses that sign. A perpendicular neighbor exposes the weight.
        for (previous, next, extra, expected_z) in [
            ([3998., 3999., 0.], [3999., 4000., 0.], None, 1.99044e-8),
            (
                [12288., 18598., 0.],
                [12214., 18486., 0.],
                Some([16000., 18000., 0.]),
                5.15598e-9,
            ),
        ] {
            for scale in [1., 1. / 4096.] {
                let mut builder = MeshBuilder::new();
                for p in [previous, [0.; 3], next, [0., 0., 1.]] {
                    builder.push_vertex(p.map(|x| x * scale));
                }
                if let Some(p) = extra {
                    builder.push_vertex(p.map(|x| x * scale));
                    builder.add_face(&[0, 1, 2, 4]).unwrap();
                } else {
                    builder.add_face(&[0, 1, 2]).unwrap();
                }
                builder.add_face(&[1, 0, 3]).unwrap();
                let built = builder.build().unwrap();
                let normals = built.mesh.derive_corner_normals(&NormalParams {
                    weight_mode: NormalWeightMode::Angle,
                    ..NormalParams::default()
                });
                let z = normals.get(built.face_edge_ids[0][0]).unwrap()[2];
                assert!((z - expected_z).abs() < expected_z * 0.001, "{z}");
            }
        }
    }

    #[test]
    fn small_acute_faces_keep_unit_normals_under_each_weighting() {
        // A valid bore-wall fragment from the pavilion rafter. Its small area
        // and acute corner both used to be mistaken for a degenerate normal.
        let points = [
            [0.05245941, 0.085, 0.102458164],
            [0.0, 0.085, 0.12490708],
            [0.052487444, 0.085, 0.10244966],
        ];
        for scale in [0.001_f32, 1.0, 1_000.0] {
            let mesh = Mesh::from_indexed_triangles(
                &points.map(|p| p.map(|v| v * scale)),
                &[[0, 1, 2]],
                &BuildParams::default(),
            )
            .expect("the small triangle is not degenerate");
            for weight_mode in [
                NormalWeightMode::Angle,
                NormalWeightMode::Area,
                NormalWeightMode::AngleArea,
            ] {
                let normals = mesh.derive_corner_normals(&NormalParams {
                    weight_mode,
                    ..NormalParams::default()
                });
                for face in mesh.faces() {
                    for corner in mesh.face_loop(face) {
                        let normal = normals
                            .get(corner)
                            .expect("every valid corner needs a normal");
                        assert!(
                            (normal[1] - 1.0).abs() < 1.0e-6,
                            "scale={scale}, mode={weight_mode:?}: {normal:?}"
                        );
                        assert_eq!([normal[0], normal[2]], [0.0, 0.0]);
                    }
                }
            }
        }
    }

    #[test]
    fn derived_normals_respect_explicit_sharp_edges() {
        let mut builder = MeshBuilder::new();
        let v0 = builder.push_vertex([-1.0, -1.0, -1.0]);
        let v1 = builder.push_vertex([1.0, -1.0, -1.0]);
        let v2 = builder.push_vertex([1.0, 1.0, -1.0]);
        let v3 = builder.push_vertex([-1.0, 1.0, -1.0]);
        let v4 = builder.push_vertex([-1.0, -1.0, 1.0]);
        let v5 = builder.push_vertex([1.0, -1.0, 1.0]);
        let v6 = builder.push_vertex([1.0, 1.0, 1.0]);
        let v7 = builder.push_vertex([-1.0, 1.0, 1.0]);
        builder.add_face(&[v0, v3, v2, v1]).expect("face");
        builder.add_face(&[v4, v5, v6, v7]).expect("face");
        builder.add_face(&[v0, v1, v5, v4]).expect("face");
        builder.add_face(&[v1, v2, v6, v5]).expect("face");
        builder.add_face(&[v2, v3, v7, v6]).expect("face");
        builder.add_face(&[v3, v0, v4, v7]).expect("face");
        let built = builder.build().expect("cube mesh should build");
        let mut mesh = built.mesh;
        let edges = mesh
            .faces()
            .flat_map(|face| mesh.face_loop(face))
            .filter(|&edge| {
                mesh.twin(edge)
                    .is_some_and(|twin| core::cmp::min(edge, twin) == edge)
            })
            .collect::<Vec<_>>();

        let mut edit = mesh.edit_with(ChangeSetBuilder::new());
        for edge in edges {
            op::set_edge_sharpness(&mut edit, edge, 1.0).expect("cube edge should be live");
        }
        let _ = edit.finish();

        let normals = mesh.derive_corner_normals(&NormalParams::default());
        let top_face = mesh
            .faces()
            .find(|&face| {
                mesh.face_loop(face).all(|corner| {
                    mesh.to_vertex(corner)
                        .and_then(|v| mesh.vertex_position(v))
                        .is_some_and(|p| p[2] > 0.0)
                })
            })
            .expect("top face exists");
        for corner in mesh.face_loop(top_face) {
            assert_eq!(normals.get(corner), Some([0.0, 0.0, 1.0]));
        }
    }

    #[test]
    fn normal_params_default_is_stable() {
        let params = NormalParams::default();
        assert_eq!(params.auto_sharp_angle_degrees, None);
        assert_eq!(params.weight_mode, NormalWeightMode::AngleArea);
    }
}
