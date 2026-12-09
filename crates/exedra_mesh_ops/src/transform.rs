// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Affine mesh placement with normal transport and reflection repair.

use alloc::collections::BTreeMap;
use alloc::vec::Vec;

use exedra_mesh::{HalfEdgeId, Mesh, VertexId};

use exedra_math::Placement3;

use crate::layers::{CornerSample, Transfer, VertexSample};

/// Refusal to transform a mesh into representable geometry.
#[derive(Clone, Debug, PartialEq)]
pub enum TransformError {
    /// Invalid source topology or attribute storage, before any output is made.
    InvalidMesh(Vec<exedra_mesh::ValidationError>),
    /// A placement, transformed position or transported normal is nonfinite or
    /// cannot be represented, including singular normal transport.
    NonFiniteGeometry,
    /// Distinct endpoints of a source edge become equal in f32 output storage.
    CollapsedGeometry,
    /// Rebuilding reflected topology failed.
    Build(exedra_mesh::BuildError),
}

impl core::fmt::Display for TransformError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidMesh(errors) => write!(
                f,
                "invalid transform source: {} structural failures",
                errors.len()
            ),
            Self::NonFiniteGeometry => f.write_str("mesh transform exceeds representable geometry"),
            Self::CollapsedGeometry => f.write_str("mesh transform collapses a source edge"),
            Self::Build(error) => write!(f, "reflected mesh construction failed: {error}"),
        }
    }
}
impl core::error::Error for TransformError {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::Build(error) => Some(error),
            _ => None,
        }
    }
}
impl From<exedra_mesh::BuildError> for TransformError {
    fn from(error: exedra_mesh::BuildError) -> Self {
        Self::Build(error)
    }
}

#[derive(Copy, Clone, Debug, Default)]
struct EdgeAttrs {
    seam: Option<bool>,
    sharpness: Option<f32>,
}

/// Places a mesh under an affine placement.
///
/// Positions transform in `f64` and narrow once to `f32`; authored corner
/// normal overrides transport as covectors (inverse transpose, renormalized).
/// A non-reflecting placement retains topology IDs and all other attributes.
/// Reflecting placements rebuild reversed face loops, preserving built-in
/// attributes (regions, UVs, normals, seams and edge/vertex sharpness) and
/// every caller-defined layer with its rule. The rebuild only re-winds faces,
/// so caller values are carried unchanged onto the same face, corner and
/// vertex, whatever their rule. Values whose meaning depends on handedness
/// (a tangent frame's sign, a winding-dependent orientation) are not adjusted;
/// callers that store such data must correct it after a reflection.
///
/// In both paths, output face and vertex iteration order corresponds one-to-one
/// with the source iteration order. Callers can zip those IDs to carry their own
/// provenance; no geometric matching is needed. Reflection may change IDs.
/// Source geometry is never mutated, including on failure.
///
/// # Errors
///
/// [`TransformError::NonFiniteGeometry`] when a transformed position or
/// normal is not representable, or when an authored normal cannot be
/// transported because the placement's linear part is singular. Invalid source
/// structure returns [`TransformError::InvalidMesh`]; collapsed source edges and
/// reflected reconstruction failures retain their distinct typed errors.
pub fn transform(source: &Mesh, placement: &Placement3) -> Result<Mesh, TransformError> {
    if !placement.is_finite() {
        return Err(TransformError::NonFiniteGeometry);
    }
    let errors = source.validate_fast();
    if !errors.is_empty() {
        return Err(TransformError::InvalidMesh(errors));
    }
    if placement.linear_determinant() < 0.0 {
        transform_reflecting(source, placement)
    } else {
        transform_proper(source, placement)
    }
}

/// Applies a non-reflecting placement in place: topology and every attribute
/// keep their ids, positions and authored normals move.
fn transform_proper(source: &Mesh, placement: &Placement3) -> Result<Mesh, TransformError> {
    let positions = placed_positions(source, placement)?;
    let normals = placed_normals(source, placement)?;
    let mut mesh = source.clone();
    {
        let mut edit = mesh.edit();
        for (vertex, position) in positions {
            exedra_mesh::op::set_vertex_position(&mut edit, vertex, position)
                .expect("a cloned live vertex stays live");
        }
        for (corner, normal) in normals {
            exedra_mesh::op::set_corner_normal_override(&mut edit, corner, Some(normal))
                .expect("a cloned live corner stays live");
        }
        #[expect(unused_must_use, reason = "discard sink output")]
        {
            edit.finish();
        }
    }
    Ok(mesh)
}

/// Every live vertex with its placed, narrowed position.
///
/// Narrowing is the representation boundary the placement contract owns:
/// an overflow to infinity is refused, and so is a placement that folds two
/// distinct endpoints of a face edge onto one `f32` position, because the
/// source's nondegenerate edge would silently become a zero-length one.
fn placed_positions(
    source: &Mesh,
    placement: &Placement3,
) -> Result<Vec<(VertexId, [f32; 3])>, TransformError> {
    let mut positions = Vec::with_capacity(source.vertices().count());
    let mut placed = BTreeMap::<u32, [f32; 3]>::new();
    for vertex in source.vertices() {
        let local = source
            .vertex_position(vertex)
            .copied()
            .expect("a live vertex has a position")
            .map(f64::from);
        let position = exedra_math::narrow(placement.transform_point(local));
        if !exedra_math::finite(position) {
            return Err(TransformError::NonFiniteGeometry);
        }
        positions.push((vertex, position));
        placed.insert(vertex.index(), position);
    }
    for edge in source.faces().flat_map(|face| source.face_loop(face)) {
        let from = source
            .from_vertex(edge)
            .expect("a validated face edge has an origin");
        let to = source
            .to_vertex(edge)
            .expect("a validated face edge has a destination");
        let distinct_source = source.vertex_position(from) != source.vertex_position(to);
        if distinct_source && placed[&from.index()] == placed[&to.index()] {
            return Err(TransformError::CollapsedGeometry);
        }
    }
    Ok(positions)
}

/// Every authored corner normal override, transported under `placement`.
fn placed_normals(
    source: &Mesh,
    placement: &Placement3,
) -> Result<Vec<(HalfEdgeId, [f32; 3])>, TransformError> {
    let Some(layer) = source
        .attrs()
        .sparse(exedra_mesh::attr::CORNER_NORMAL_OVERRIDE)
    else {
        return Ok(Vec::new());
    };
    // Inverse-transpose transport is needed only for authored normal
    // overrides. A representable placement with no such overrides should
    // not be refused merely because its inverse overflows at an extreme
    // scale.
    let inverse = inverse_linear(placement);
    let mut normals = Vec::new();
    for corner in source.half_edges() {
        if let Some(normal) = layer.get(corner.into()) {
            let inverse = inverse.ok_or(TransformError::NonFiniteGeometry)?;
            normals.push((corner, transform_normal(*normal, inverse)?));
        }
    }
    Ok(normals)
}

/// Applies a known reflecting placement and repairs the resulting orientation.
///
/// Rebuilding is necessary because an affine transform with negative
/// determinant reverses every face. Face loops are reversed while attributes
/// follow their semantic owners: region values follow faces, seam/sharpness
/// values follow undirected edges, and UV/normal values follow face corners.
fn transform_reflecting(source: &Mesh, placement: &Placement3) -> Result<Mesh, TransformError> {
    debug_assert!(
        placement.linear_determinant() < 0.0,
        "orientation repair is only needed for reflecting placements"
    );

    // See `placed_normals` for why a missing inverse is tolerated here.
    let inverse = inverse_linear(placement);
    let regions = source
        .attrs()
        .dense(exedra_mesh::attr::FACE_REGION)
        .expect("every mesh has the built-in face-region layer");
    let seams = source.attrs().sparse(exedra_mesh::attr::EDGE_SEAM);
    let edge_sharpness = source.attrs().sparse(exedra_mesh::attr::EDGE_SHARPNESS);
    let uvs = source.attrs().sparse(exedra_mesh::attr::CORNER_UV);
    let normals = source
        .attrs()
        .sparse(exedra_mesh::attr::CORNER_NORMAL_OVERRIDE);

    let source_edges = collect_edge_attrs(source, seams, edge_sharpness);
    let mut builder = exedra_mesh::MeshBuilder::new();
    let mut vertex_indices = BTreeMap::<u32, u32>::new();
    let mut vertex_sharpness = Vec::with_capacity(source.vertices().count());
    let mut source_vertices_in_order = Vec::with_capacity(source.vertices().count());
    for (vertex, position) in placed_positions(source, placement)? {
        let output = builder.push_vertex(position);
        vertex_indices.insert(vertex.index(), output);
        vertex_sharpness.push(source.vertex_sharpness(vertex));
        source_vertices_in_order.push(vertex);
    }
    let mut layer_sources = Vec::with_capacity(source.faces().count());

    let mut face_attrs = Vec::with_capacity(source.faces().count());
    for face in source.faces() {
        let source_loop = source.face_loop(face).collect::<Vec<_>>();
        let mut source_vertices = source_loop
            .iter()
            .map(|edge| {
                source
                    .from_vertex(*edge)
                    .expect("a validated face edge has an origin")
                    .index()
            })
            .collect::<Vec<_>>();
        source_vertices.reverse();

        let output_loop = source_vertices
            .iter()
            .map(|vertex| vertex_indices[vertex])
            .collect::<Vec<_>>();
        let source_corner_by_vertex: BTreeMap<u32, HalfEdgeId> = source_loop
            .iter()
            .map(|&corner| {
                (
                    source
                        .to_vertex(corner)
                        .expect("a validated face edge has a destination")
                        .index(),
                    corner,
                )
            })
            .collect();
        let mut source_corners = Vec::with_capacity(source_vertices.len());
        let mut output_edges = Vec::with_capacity(source_vertices.len());
        for index in 0..source_vertices.len() {
            let from = source_vertices[index];
            let to = source_vertices[(index + 1) % source_vertices.len()];
            output_edges.push(
                source_edges
                    .get(&ordered_edge(from, to))
                    .copied()
                    .expect("a rebuilt edge comes from one validated source edge"),
            );
            // Corner attributes live on a half-edge's destination vertex.
            // Looking them up by face-local vertex keeps them attached to the
            // same geometric corner after reversing the directed face loop.
            source_corners.push(source_corner_by_vertex[&to]);
        }

        builder.add_face_with_attrs(
            &output_loop,
            &exedra_mesh::FaceBuildAttrs {
                region: regions.get(face.into()).copied(),
                edge_seams: None,
                edge_sharpness: None,
            },
        )?;
        face_attrs.push(output_edges);
        layer_sources.push((face, source_corners));
    }

    let mut built = builder.build()?;
    let mut face_corners = Vec::with_capacity(layer_sources.len());
    for (output_edges, (face, source_corners)) in built.face_edge_ids.iter().zip(layer_sources) {
        let mut corner_pairs = Vec::with_capacity(source_corners.len());
        for (&output, original) in output_edges.iter().zip(source_corners) {
            corner_pairs.push((output, original));
            let twin = built.mesh.twin(output).expect("built edge has a twin");
            if built.mesh.face(twin) == Some(exedra_mesh::FaceId::OUTSIDE) {
                // The reversed outside loop ends this corner at the original
                // edge's opposite endpoint. Follow that same outside loop back
                // one step so even distinct boundary fans keep their own data.
                let outside = source
                    .next(original)
                    .and_then(|e| source.twin(e))
                    .and_then(|e| source.prev(e))
                    .expect("validated boundary has a predecessor");
                corner_pairs.push((twin, outside));
            }
        }
        face_corners.push((face, corner_pairs));
    }
    let has_authored_attrs = vertex_sharpness.iter().any(Option::is_some)
        || face_attrs
            .iter()
            .flatten()
            .any(|e| e.seam.is_some() || e.sharpness.is_some())
        || uvs.is_some_and(|l| l.entries().len() != 0)
        || normals.is_some_and(|l| l.entries().len() != 0);
    if has_authored_attrs {
        let mut edit = built.mesh.edit();
        for (vertex, sharpness) in built.vertex_ids.iter().zip(vertex_sharpness) {
            if let Some(sharpness) = sharpness {
                exedra_mesh::op::set_vertex_sharpness(&mut edit, *vertex, sharpness)
                    .expect("builder provenance names one live vertex");
            }
        }
        for (output_edges, attrs) in built.face_edge_ids.iter().zip(&face_attrs) {
            for (edge, edge_attrs) in output_edges.iter().zip(attrs) {
                if let Some(seam) = edge_attrs.seam {
                    exedra_mesh::op::set_edge_seam(&mut edit, *edge, seam)
                        .expect("builder provenance names one live edge");
                }
                if let Some(sharpness) = edge_attrs.sharpness {
                    exedra_mesh::op::set_edge_sharpness(&mut edit, *edge, sharpness)
                        .expect("builder provenance names one live edge");
                }
            }
        }
        for &(output, original) in face_corners.iter().flat_map(|(_, pairs)| pairs) {
            if let Some(&uv) = uvs.and_then(|layer| layer.get(original.into())) {
                exedra_mesh::op::set_corner_uv(&mut edit, output, uv).expect("live corner");
            }
            if let Some(&normal) = normals.and_then(|layer| layer.get(original.into())) {
                let normal =
                    transform_normal(normal, inverse.ok_or(TransformError::NonFiniteGeometry)?)?;
                exedra_mesh::op::set_corner_normal_override(&mut edit, output, Some(normal))
                    .expect("live corner");
            }
        }
        #[expect(unused_must_use, reason = "discard sink output")]
        {
            edit.finish();
        }
    }
    if let Some(mut transfer) = Transfer::verbatim(source) {
        for (&output, (face, pairs)) in built.face_ids.iter().zip(face_corners) {
            transfer.face(
                output,
                face,
                pairs
                    .into_iter()
                    .map(|(to, from)| (to, CornerSample::Corner(from)))
                    .collect(),
            );
        }
        for (&output, source_vertex) in built.vertex_ids.iter().zip(source_vertices_in_order) {
            transfer.vertex(output, VertexSample::Vertex(source_vertex));
        }
        let _ = transfer
            .apply(&mut built.mesh)
            .expect("a fresh mesh adopts every source layer");
    }

    Ok(built.mesh)
}

fn collect_edge_attrs(
    source: &Mesh,
    seams: Option<&exedra_mesh::attributes::SparseLayer<bool>>,
    sharpness: Option<&exedra_mesh::attributes::SparseLayer<f32>>,
) -> BTreeMap<(u32, u32), EdgeAttrs> {
    let mut attributes = BTreeMap::new();
    for face in source.faces() {
        for edge in source.face_loop(face) {
            let from = source
                .from_vertex(edge)
                .expect("a validated face edge has an origin")
                .index();
            let to = source
                .to_vertex(edge)
                .expect("a validated face edge has a destination")
                .index();
            let canonical = source
                .canonical_edge(edge)
                .expect("a validated face edge has a twin");
            attributes
                .entry(ordered_edge(from, to))
                .or_insert(EdgeAttrs {
                    seam: seams.and_then(|layer| layer.get(canonical.into()).copied()),
                    sharpness: sharpness.and_then(|layer| layer.get(canonical.into()).copied()),
                });
        }
    }
    attributes
}

fn transform_normal(normal: [f32; 3], inverse: [[f64; 3]; 3]) -> Result<[f32; 3], TransformError> {
    let normal = normal.map(f64::from);
    // Normals are covectors: inverse-transpose is required under non-uniform
    // scale or shear. Reversing reflected loops then makes this transformed
    // outward normal agree with the repaired geometric winding.
    let transformed = [
        inverse[0][0] * normal[0] + inverse[1][0] * normal[1] + inverse[2][0] * normal[2],
        inverse[0][1] * normal[0] + inverse[1][1] * normal[1] + inverse[2][1] * normal[2],
        inverse[0][2] * normal[0] + inverse[1][2] * normal[1] + inverse[2][2] * normal[2],
    ];
    exedra_math::normalize(transformed)
        .map(exedra_math::narrow)
        .ok_or(TransformError::NonFiniteGeometry)
}

fn inverse_linear(placement: &Placement3) -> Option<[[f64; 3]; 3]> {
    let a = [
        [
            placement.rows[0][0],
            placement.rows[0][1],
            placement.rows[0][2],
        ],
        [
            placement.rows[1][0],
            placement.rows[1][1],
            placement.rows[1][2],
        ],
        [
            placement.rows[2][0],
            placement.rows[2][1],
            placement.rows[2][2],
        ],
    ];
    let determinant = exedra_math::det3(a);
    if !determinant.is_finite() || determinant == 0.0 {
        return None;
    }
    let inverse = [
        [
            (a[1][1] * a[2][2] - a[1][2] * a[2][1]) / determinant,
            (a[0][2] * a[2][1] - a[0][1] * a[2][2]) / determinant,
            (a[0][1] * a[1][2] - a[0][2] * a[1][1]) / determinant,
        ],
        [
            (a[1][2] * a[2][0] - a[1][0] * a[2][2]) / determinant,
            (a[0][0] * a[2][2] - a[0][2] * a[2][0]) / determinant,
            (a[0][2] * a[1][0] - a[0][0] * a[1][2]) / determinant,
        ],
        [
            (a[1][0] * a[2][1] - a[1][1] * a[2][0]) / determinant,
            (a[0][1] * a[2][0] - a[0][0] * a[2][1]) / determinant,
            (a[0][0] * a[1][1] - a[0][1] * a[1][0]) / determinant,
        ],
    ];
    inverse
        .iter()
        .flatten()
        .all(|value| value.is_finite())
        .then_some(inverse)
}

fn ordered_edge(a: u32, b: u32) -> (u32, u32) {
    (a.min(b), a.max(b))
}

#[cfg(test)]
mod tests {
    use super::*;
    use exedra_mesh::{attr, op};

    #[test]
    fn boundary_corners_keep_their_uvs_and_transport_their_normals() {
        let mut mesh =
            Mesh::from_polygons(&[[0.; 3], [2., 0., 0.], [0., 2., 0.]], &[&[0, 1, 2]]).unwrap();
        let outside = mesh
            .half_edges()
            .find(|&e| mesh.face(e) == Some(exedra_mesh::FaceId::OUTSIDE))
            .unwrap();
        let original_vertex = mesh.to_vertex(outside).unwrap();
        let mut edit = mesh.edit();
        op::set_corner_uv(&mut edit, outside, [7., 11.]).unwrap();
        op::set_corner_normal_override(&mut edit, outside, Some([1., 0., 0.])).unwrap();
        op::set_attribute(&mut edit, attr::CORNER_UV1, outside, [2., 3.]).unwrap();
        let _: () = edit.finish();
        for sy in [-1., 1.] {
            let placed = transform(
                &mesh,
                &Placement3 {
                    rows: [[-1., 0., 0., 0.], [0., sy, 0., 0.], [0., 0., 1., 0.]],
                },
            )
            .unwrap();
            let mapped = mesh
                .vertices()
                .zip(placed.vertices())
                .find(|(v, _)| *v == original_vertex)
                .unwrap()
                .1;
            let corner = placed
                .half_edges()
                .find(|&e| {
                    placed.face(e) == Some(exedra_mesh::FaceId::OUTSIDE)
                        && placed.to_vertex(e) == Some(mapped)
                })
                .unwrap();
            for (key, want) in [(attr::CORNER_UV, [7., 11.]), (attr::CORNER_UV1, [2., 3.])] {
                let layer = placed.attrs().sparse(key).unwrap();
                assert_eq!(layer.entries().len(), 1);
                assert_eq!(layer.get(corner.into()), Some(&want));
            }
            assert_eq!(
                placed
                    .attrs()
                    .sparse(attr::CORNER_NORMAL_OVERRIDE)
                    .unwrap()
                    .get(corner.into()),
                Some(&[-1., 0., 0.])
            );
        }
    }

    #[test]
    fn reflection_transports_corner_data_and_retains_source_order() {
        let mut mesh = Mesh::from_polygons(
            &[[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 2.0, 0.0]],
            &[&[0, 1, 2]],
        )
        .unwrap();
        let face = mesh.faces().next().unwrap();
        let corners: Vec<_> = mesh.face_loop(face).collect();
        {
            let mut edit = mesh.edit();
            op::set_face_region(&mut edit, face, 19).unwrap();
            for corner in corners {
                let vertex = edit.mesh().to_vertex(corner).unwrap();
                let p = *edit.mesh().vertex_position(vertex).unwrap();
                op::set_corner_uv(&mut edit, corner, [p[0], p[1]]).unwrap();
                op::set_corner_normal_override(&mut edit, corner, Some([1.0, 0.0, 1.0])).unwrap();
                op::set_edge_seam(&mut edit, corner, true).unwrap();
            }
        }
        let placement = Placement3 {
            rows: [
                [-2.0, 0.0, 0.0, 3.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
            ],
        };
        let result = transform(&mesh, &placement).unwrap();
        assert!(result.validate_deep().is_empty());
        for (source, placed) in mesh.vertices().zip(result.vertices()) {
            let p = *mesh.vertex_position(source).unwrap();
            assert_eq!(
                result.vertex_position(placed),
                Some(&[3.0 - 2.0 * p[0], p[1], p[2]])
            );
        }
        let output_face = result.faces().next().unwrap();
        assert_eq!(
            result
                .attrs()
                .dense(attr::FACE_REGION)
                .unwrap()
                .get(output_face.as_id()),
            Some(&19)
        );
        for corner in result.face_loop(output_face) {
            let vertex = result.to_vertex(corner).unwrap();
            let p = *result.vertex_position(vertex).unwrap();
            assert_eq!(
                result
                    .attrs()
                    .sparse(attr::CORNER_UV)
                    .unwrap()
                    .get(corner.as_id()),
                Some(&[(3.0 - p[0]) / 2.0, p[1]])
            );
            let normal = result
                .attrs()
                .sparse(attr::CORNER_NORMAL_OVERRIDE)
                .unwrap()
                .get(corner.as_id())
                .unwrap();
            let expected = exedra_math::normalize([-0.5_f32, 0.0, 1.0]).unwrap();
            for (value, expected) in normal.iter().zip(expected) {
                assert!((value - expected).abs() < 1e-6);
            }
            assert_eq!(result.edge_seam(corner), Some(true));
        }
        assert_eq!(
            mesh.vertex_position(mesh.vertices().next().unwrap()),
            Some(&[0.0, 0.0, 0.0]),
            "source is unchanged"
        );
    }

    #[test]
    fn raw_transform_checks_placement_even_for_empty_geometry() {
        let mut placement = Placement3::IDENTITY;
        placement.rows[0][3] = f64::NAN;
        assert!(matches!(
            transform(&Mesh::new(), &placement),
            Err(TransformError::NonFiniteGeometry)
        ));
    }

    #[test]
    fn f32_collapse_is_refused_without_changing_source() {
        let mesh = Mesh::from_polygons(
            &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            &[&[0, 1, 2]],
        )
        .unwrap();
        assert!(matches!(
            transform(&mesh, &Placement3::translate(1e30, 1e30, 0.0)),
            Err(TransformError::CollapsedGeometry)
        ));
        assert_eq!(mesh.faces().count(), 1);
        assert!(mesh.validate_deep().is_empty());
    }
}
