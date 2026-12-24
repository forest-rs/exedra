// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::TriangulatedPolygons;
use crate::{
    AttributeBuffer, AttributeStream, SourceCorner, TangentUv, TriMesh, attributes::Domain,
};
use alloc::vec::Vec;
use core::hash::{BuildHasher, Hash, Hasher};
use hashbrown::{DefaultHashBuilder, HashTable, hash_table::Entry};

/// Borrowed normal or texture coordinates in original polygon order.
/// `N` is three for normals and two for texture coordinates.
#[derive(Clone, Copy, Debug)]
pub enum PolygonAttribute<'a, I, const N: usize> {
    /// One value per position, including unreferenced points.
    Vertex(&'a [[f32; N]]),
    /// One value per source face, including dropped faces.
    Face(&'a [[f32; N]]),
    /// One value per original corner in flat order.
    Corner(&'a [[f32; N]]),
    /// One independent value index per original corner in flat order.
    IndexedCorner {
        /// Attribute values. Unreferenced rows are not read.
        values: &'a [[f32; N]],
        /// Offsets into `values`, using the source index storage type.
        indices: &'a [I],
    },
}

/// A render input addressed by [`TriangulatedPolygons::to_trimesh`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PolygonStream {
    /// Authored or caller-derived normals.
    Normal,
    /// Primary texture coordinates.
    Uv,
    /// Another texture coordinate set identified by its stream name.
    ExtraUv(&'static str),
}

/// Failure before a complete indexed render mesh could be emitted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum PolygonRenderError {
    /// A stream does not cover its original source domain.
    Length {
        /// Offending stream.
        stream: PolygonStream,
        /// Required value or index count.
        expected: usize,
        /// Supplied value or index count.
        actual: usize,
    },
    /// An emitted corner references a missing attribute value.
    Index {
        /// Offending stream.
        stream: PolygonStream,
        /// Original face and local corner.
        source: SourceCorner,
        /// Original signed or unsigned index.
        index: i64,
        /// Supplied value count.
        values: usize,
    },
    /// An emitted attribute contains a nonfinite component.
    NonFinite {
        /// Offending stream.
        stream: PolygonStream,
        /// Original face and local corner.
        source: SourceCorner,
    },
    /// A named texture stream was supplied twice.
    DuplicateUv(&'static str),
    /// A new render vertex would exceed the `u32` index space.
    VertexOverflow,
    /// The tangent pass needs one `u32` address per emitted triangle corner.
    CornerOverflow,
}

impl core::fmt::Display for PolygonRenderError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "cannot extract polygon render buffers: {self:?}")
    }
}
impl core::error::Error for PolygonRenderError {}

#[derive(Clone, Copy)]
struct Address {
    vertex: u32,
    flat: usize,
    source: SourceCorner,
}

#[derive(Hash, PartialEq, Eq)]
enum Key<const N: usize> {
    Value([u32; N]),
    Index(i64),
}

impl<I: Copy + Into<i64>, const N: usize> PolygonAttribute<'_, I, N> {
    fn check(
        self,
        stream: PolygonStream,
        mesh: &TriangulatedPolygons<'_, I>,
    ) -> Result<Domain, PolygonRenderError> {
        let p = &mesh.source;
        let (domain, expected, actual) = match self {
            Self::Vertex(v) => (Domain::Vertex, p.positions.len(), v.len()),
            Self::Face(v) => (Domain::Face, p.counts.len(), v.len()),
            Self::Corner(v) => (Domain::HalfEdge, p.indices.len(), v.len()),
            Self::IndexedCorner { indices, .. } => {
                (Domain::HalfEdge, p.indices.len(), indices.len())
            }
        };
        if actual != expected {
            return Err(PolygonRenderError::Length {
                stream,
                expected,
                actual,
            });
        }
        Ok(domain)
    }

    fn read(self, a: Address, stream: PolygonStream) -> Result<[f32; N], PolygonRenderError> {
        let value = match self {
            Self::Vertex(v) => v[a.vertex as usize],
            Self::Face(v) => v[a.source.face],
            Self::Corner(v) => v[a.flat],
            Self::IndexedCorner { values, indices } => {
                let index = indices[a.flat].into();
                *usize::try_from(index)
                    .ok()
                    .and_then(|i| values.get(i))
                    .ok_or(PolygonRenderError::Index {
                        stream,
                        source: a.source,
                        index,
                        values: values.len(),
                    })?
            }
        };
        if !value.iter().all(|x| x.is_finite()) {
            return Err(PolygonRenderError::NonFinite {
                stream,
                source: a.source,
            });
        }
        Ok(value)
    }

    fn key(self, flat: usize, value: [f32; N]) -> Key<N> {
        match self {
            Self::IndexedCorner { indices, .. } => Key::Index(indices[flat].into()),
            _ => Key::Value(value.map(f32::to_bits)),
        }
    }
}

/// MikkTSpace diagnostics in emitted triangle order.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PolygonTangentReport {
    /// Additional render vertices required for distinct tangent frames.
    pub splits: u64,
    /// The selected texture stream was absent. All tangents use the fallback.
    pub missing_uv_set: bool,
    /// Each emitted corner that used the deterministic fallback tangent.
    /// A polygon corner can occur more than once after triangulation.
    pub fallback_corners: Vec<SourceCorner>,
}

struct Candidate {
    hash: u64,
    vertex: u32,
    flat: usize,
    output: u32,
}

impl<I: Copy + Into<i64>> TriangulatedPolygons<'_, I> {
    /// Build indexed render buffers in [`Self::triangles`] order without a
    /// half-edge mesh. Use the corresponding triangle's `face` for materials.
    ///
    /// Supply normals directly, or pass [`crate::indexed_corner_normals`]
    /// output as [`PolygonAttribute::Corner`]. Values are copied verbatim.
    /// An absent primary UV emits zeros. Extra UVs become named
    /// [`AttributeBuffer::Vec2`] streams in request order. Tangents stay empty.
    ///
    /// Vertices share only within a source position. Direct attributes match
    /// by exact component bits. Independent indices preserve authored splits
    /// even between equal values. First triangle use fixes output order.
    ///
    /// # Example
    ///
    /// ```
    /// use exedra_mesh::{IndexedPolygons, PolygonAttribute, PrepareParams};
    ///
    /// let points = [[0.,0.,0.], [1.,0.,0.], [1.,1.,0.], [0.,1.,0.]];
    /// let polygons = IndexedPolygons::new(&points, &[4_i32], &[0,1,2,3])?;
    /// let plan = polygons.triangulate(&PrepareParams::default())?;
    /// let uv = PolygonAttribute::IndexedCorner {
    ///     values: &[[0.,0.], [1.,0.], [1.,1.], [0.,1.]],
    ///     indices: &[3,2,1,0],
    /// };
    /// let mesh = plan.to_trimesh(PolygonAttribute::Face(&[[0.,0.,1.]]), Some(uv), &[])?;
    /// let materials = ["paint"];
    /// for (source, triangle) in plan.triangles().zip(mesh.indices.as_chunks::<3>().0) {
    ///     assert_eq!(materials[source.face], "paint");
    ///     assert_eq!(mesh.positions[triangle[0] as usize], points[source.vertices[0] as usize]);
    /// }
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    ///
    /// # Errors
    ///
    /// Domain lengths include omitted faces and corners. Index range and
    /// finiteness are checked only at emitted corners. Returns no partial mesh.
    pub fn to_trimesh(
        &self,
        normals: PolygonAttribute<'_, I, 3>,
        uv: Option<PolygonAttribute<'_, I, 2>>,
        extra_uvs: &[(&'static str, PolygonAttribute<'_, I, 2>)],
    ) -> Result<TriMesh, PolygonRenderError> {
        normals.check(PolygonStream::Normal, self)?;
        if let Some(uv) = uv {
            uv.check(PolygonStream::Uv, self)?;
        }
        let mut out = TriMesh::default();
        for (i, &(name, attr)) in extra_uvs.iter().enumerate() {
            if extra_uvs[..i].iter().any(|x| x.0 == name) {
                return Err(PolygonRenderError::DuplicateUv(name));
            }
            out.attributes.push(AttributeStream {
                name,
                domain: attr.check(PolygonStream::ExtraUv(name), self)?,
                values: AttributeBuffer::Vec2(Vec::new()),
            });
        }
        let mut extra = Vec::with_capacity(extra_uvs.len());
        // Expect one vertex per point before seams. A small referenced
        // subset of a much larger point buffer only pays for its corners.
        let indices = self.triangles().len() * 3;
        let estimate = self
            .source
            .positions
            .len()
            .min(self.source.indices.len())
            .min(indices);
        let mut table = HashTable::<Candidate>::with_capacity(estimate);
        let hasher = DefaultHashBuilder::default();
        out.indices.reserve_exact(indices);
        out.positions.reserve_exact(estimate);
        out.normals.reserve_exact(estimate);
        out.uvs.reserve_exact(estimate);
        for (tri, local) in self.triangles().zip(&self.preparation().triangles) {
            for k in 0..3 {
                let vertex = tri.vertices[k];
                let flat = tri.corners[k];
                let a = Address {
                    vertex,
                    flat,
                    source: SourceCorner {
                        face: tri.face,
                        corner: local.corners[k],
                    },
                };
                let n = normals.read(a, PolygonStream::Normal)?;
                let t = uv
                    .map(|u| u.read(a, PolygonStream::Uv))
                    .transpose()?
                    .unwrap_or_default();
                let normal_key = normals.key(flat, n);
                let uv_key = uv.map(|u| u.key(flat, t));
                let mut h = hasher.build_hasher();
                (vertex, &normal_key, &uv_key).hash(&mut h);
                extra.clear();
                for &(name, attr) in extra_uvs {
                    let v = attr.read(a, PolygonStream::ExtraUv(name))?;
                    attr.key(flat, v).hash(&mut h);
                    extra.push(v);
                }
                let hash = h.finish();
                let matches = |c: &Candidate| {
                    let i = c.output as usize;
                    c.vertex == vertex
                        && normals.key(c.flat, out.normals[i]) == normal_key
                        && uv.map(|u| u.key(c.flat, out.uvs[i])) == uv_key
                        && extra_uvs.iter().enumerate().all(|(j, &(_, attr))| {
                            let AttributeBuffer::Vec2(v) = &out.attributes[j].values else {
                                unreachable!()
                            };
                            attr.key(c.flat, v[i]) == attr.key(flat, extra[j])
                        })
                };
                let index = match table.entry(hash, matches, |c| c.hash) {
                    Entry::Occupied(e) => e.get().output,
                    Entry::Vacant(e) => {
                        let output = u32::try_from(out.positions.len())
                            .map_err(|_| PolygonRenderError::VertexOverflow)?;
                        e.insert(Candidate {
                            hash,
                            vertex,
                            flat,
                            output,
                        });
                        out.positions.push(self.source.positions[vertex as usize]);
                        out.normals.push(n);
                        out.uvs.push(t);
                        for (stream, &value) in out.attributes.iter_mut().zip(&extra) {
                            let AttributeBuffer::Vec2(values) = &mut stream.values else {
                                unreachable!()
                            };
                            values.push(value);
                        }
                        output
                    }
                };
                out.indices.push(index);
            }
        }
        Ok(out)
    }

    /// As [`Self::to_trimesh`], with the same MikkTSpace pass used by [`crate::Mesh`].
    ///
    /// [`TangentUv::Attribute`] selects an extra UV by name and original
    /// domain. For example, use [`crate::attr::CORNER_UV1`] with a corner
    /// stream of that name. A missing stream or unusable gradient produces
    /// deterministic fallback tangents. Splits copy every carried attribute
    /// and preserve triangle and corner order.
    ///
    /// # Errors
    ///
    /// Includes [`Self::to_trimesh`] failures. The tangent pass additionally
    /// requires the number of emitted triangle corners to fit in `u32`.
    pub fn to_trimesh_with_tangents(
        &self,
        normals: PolygonAttribute<'_, I, 3>,
        uv: Option<PolygonAttribute<'_, I, 2>>,
        extra_uvs: &[(&'static str, PolygonAttribute<'_, I, 2>)],
        tangent_uv: TangentUv,
    ) -> Result<(TriMesh, PolygonTangentReport), PolygonRenderError> {
        if self.preparation().triangles.len() > u32::MAX as usize / 3 {
            return Err(PolygonRenderError::CornerOverflow);
        }
        let mesh = self.to_trimesh(normals, uv, extra_uvs)?;
        let mut stats = crate::ExtractStats::default();
        let mut fallback_corners = Vec::new();
        let mesh =
            crate::render::tangents::apply::<true>(mesh, tangent_uv, &mut stats, u32::MAX, |i| {
                let triangle = &self.preparation().triangles[i / 3];
                fallback_corners.push(SourceCorner {
                    face: triangle.face,
                    corner: triangle.corners[i % 3],
                });
            })
            .map_err(|_| PolygonRenderError::VertexOverflow)?;
        Ok((
            mesh,
            PolygonTangentReport {
                splits: stats.tangent_split_count,
                missing_uv_set: stats.missing_tangent_uv_sets != 0
                    || (tangent_uv == TangentUv::Primary && uv.is_none()),
                fallback_corners,
            },
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{IndexedPolygons, PrepareParams};
    use PolygonAttribute::{Corner, Face, IndexedCorner, Vertex};

    const POINTS: [[f32; 3]; 4] = [[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.]];
    const Z: [f32; 3] = [0., 0., 1.];
    const UV: [[f32; 2]; 4] = [[0., 0.], [1., 0.], [1., 1.], [0., 1.]];

    #[test]
    fn extra_uv_seams_and_independent_normal_indices_control_sharing() {
        let p = IndexedPolygons::new(&POINTS, &[3_i32, 3], &[0, 1, 2, 0, 2, 3]).unwrap();
        let t = p.triangulate(&PrepareParams::default()).unwrap();
        let smooth = t
            .to_trimesh(Corner(&[Z; 6]), Some(Vertex(&UV)), &[])
            .unwrap();
        assert_eq!(smooth.positions.len(), 4);
        let normals = IndexedCorner {
            values: &[Z, Z],
            indices: &[0, 0, 0, 1, 0, 0],
        };
        let second = IndexedCorner {
            values: &[[0., 0.], [0., 0.]],
            indices: &[0, 0, 0, 0, 1, 1],
        };
        let split = t
            .to_trimesh(normals, Some(Vertex(&UV)), &[("light", second)])
            .unwrap();
        assert_eq!(
            split.positions.len(),
            6,
            "independent seams even with equal values"
        );
        assert_eq!(split.indices, [0, 1, 2, 3, 4, 5]);
        assert_eq!(split.attributes[0].domain, Domain::HalfEdge);
        assert_eq!(
            split,
            t.to_trimesh(normals, Some(Vertex(&UV)), &[("light", second)])
                .unwrap()
        );
        let sharp = t.to_trimesh(Face(&[Z, [0., 0., -1.]]), None, &[]).unwrap();
        assert_eq!(sharp.positions.len(), 6);
        assert_eq!(sharp.uvs, [[0.; 2]; 6]);
    }

    #[test]
    fn diagnoses_the_original_corner_even_after_a_dropped_face() {
        let p = IndexedPolygons::new(&POINTS, &[2_i32, 3], &[2, 3, 0, 1, 2]).unwrap();
        let t = p
            .triangulate(&PrepareParams {
                degenerate_faces: crate::DegenerateFacePolicy::Drop,
                ..Default::default()
            })
            .unwrap();
        let n = Vertex(&[Z; 4]);
        let uv = IndexedCorner {
            values: &UV,
            indices: &[-9, -9, 0, -1, 2],
        };
        assert_eq!(
            t.to_trimesh(n, None, &[("light", uv)]).unwrap_err(),
            PolygonRenderError::Index {
                stream: PolygonStream::ExtraUv("light"),
                source: SourceCorner { face: 1, corner: 1 },
                index: -1,
                values: 4
            }
        );
        let uv = IndexedCorner {
            values: &UV,
            indices: &[-9, -9, 0, 1, 2],
        };
        assert_eq!(
            t.to_trimesh(n, Some(uv), &[]).unwrap().uvs,
            [UV[2], UV[0], UV[1]]
        );
        assert!(matches!(
            t.to_trimesh(n, Some(Corner(&UV)), &[]),
            Err(PolygonRenderError::Length {
                expected: 5,
                actual: 4,
                ..
            })
        ));
        assert!(matches!(
            t.to_trimesh(Face(&[Z, [f32::NAN; 3]]), None, &[]),
            Err(PolygonRenderError::NonFinite {
                source: SourceCorner { face: 1, corner: 2 },
                ..
            })
        ));
        assert!(matches!(
            t.to_trimesh(n, None, &[("light", uv), ("light", uv)]),
            Err(PolygonRenderError::DuplicateUv("light"))
        ));
    }

    #[test]
    fn mirrored_secondary_splits_tangents_and_gathers_both_sets() {
        let p = IndexedPolygons::new(&POINTS, &[3_i32, 3], &[0, 1, 2, 0, 2, 3]).unwrap();
        let t = p.triangulate(&PrepareParams::default()).unwrap();
        let second = crate::attr::CORNER_UV1;
        let reflected = IndexedCorner {
            values: &UV,
            indices: &[0, 1, 2, 0, 2, 1],
        };
        let render = |set| {
            t.to_trimesh_with_tangents(
                Face(&[Z; 2]),
                Some(Vertex(&UV)),
                &[(second.name(), reflected)],
                set,
            )
            .unwrap()
        };
        let (primary, report) = render(TangentUv::Primary);
        assert_eq!(report, PolygonTangentReport::default());
        assert_eq!(primary.positions.len(), 4);
        let (mesh, report) = render(TangentUv::Attribute(second));
        assert_eq!(report.splits, 2);
        assert!(report.fallback_corners.is_empty());
        assert!(!report.missing_uv_set);
        assert_eq!(mesh.indices, [0, 1, 2, 3, 4, 5]);
        assert_eq!(mesh.tangents[0][3], -mesh.tangents[3][3]);
        let Some(AttributeBuffer::Vec2(alt)) = mesh.attribute(second) else {
            panic!()
        };
        for (triangle, render) in t.triangles().zip(mesh.indices.as_chunks::<3>().0) {
            for (i, &id) in render.iter().enumerate() {
                assert_eq!(mesh.uvs[id as usize], UV[triangle.vertices[i] as usize]);
                assert_eq!(
                    alt[id as usize],
                    UV[[0, 1, 2, 0, 2, 1][triangle.corners[i]]]
                );
            }
        }
    }

    #[test]
    fn missing_tangent_stream_reports_original_corners_after_cleanup() {
        let p = IndexedPolygons::new(&POINTS, &[2_i32, 4], &[0, 1, 0, 1, 2, 3]).unwrap();
        let t = p
            .triangulate(&PrepareParams {
                degenerate_faces: crate::DegenerateFacePolicy::Drop,
                ..Default::default()
            })
            .unwrap();
        let (mesh, report) = t
            .to_trimesh_with_tangents(
                Vertex(&[Z; 4]),
                Some(Vertex(&UV)),
                &[],
                TangentUv::Attribute(crate::attr::CORNER_UV1),
            )
            .unwrap();
        assert!(report.missing_uv_set);
        assert_eq!(report.fallback_corners.len(), 6);
        for (&id, source) in mesh.indices.iter().zip(report.fallback_corners) {
            assert_eq!(source.face, 1);
            assert_eq!(mesh.positions[id as usize], POINTS[source.corner]);
        }
    }

    #[test]
    fn every_emitted_corner_can_be_traced_through_independent_streams() {
        // Three faces share the first edge. Two are quads with opposite winding.
        let indices = [0_u32, 1, 2, 3, 1, 0, 3, 2, 0, 1, 3];
        let p = IndexedPolygons::new(&POINTS, &[4, 4, 3], &indices).unwrap();
        let t = p.triangulate(&PrepareParams::default()).unwrap();
        // Smoothing across the opposite quads would cancel their normals.
        assert!(matches!(
            crate::indexed_corner_normals(
                &POINTS,
                p.faces(),
                &crate::IndexedNormalParams::default()
            ),
            Err(crate::IndexedNormalError::UndefinedNormal { .. })
        ));
        let normals = crate::indexed_corner_normals(
            &POINTS,
            p.faces(),
            &crate::IndexedNormalParams {
                sharp_edges: Some(&[true; 11]),
                ..Default::default()
            },
        )
        .unwrap();
        let uv_indices = [3, 1, 0, 2, 0, 1, 2, 3, 1, 0, 2];
        let alt = indices.map(|i| [i as f32, 0.]);
        let mesh = t
            .to_trimesh(
                Corner(&normals),
                Some(IndexedCorner {
                    values: &UV,
                    indices: &uv_indices,
                }),
                &[("alt", Corner(&alt))],
            )
            .unwrap();
        mesh.validate_geometry().unwrap();
        assert_eq!(mesh.indices.len(), 15);
        let AttributeBuffer::Vec2(extra) = &mesh.attributes[0].values else {
            panic!()
        };
        assert_eq!(
            t.triangles().map(|t| t.face).collect::<Vec<_>>(),
            [0, 0, 1, 1, 2]
        );
        for (triangle, emitted) in t.triangles().zip(mesh.indices.as_chunks::<3>().0) {
            for (corner, &render) in triangle.corners.into_iter().zip(emitted) {
                let i = render as usize;
                assert_eq!(mesh.positions[i], POINTS[indices[corner] as usize]);
                assert_eq!(mesh.uvs[i], UV[uv_indices[corner] as usize]);
                assert_eq!(mesh.normals[i], normals[corner]);
                assert_eq!(extra[i], alt[corner]);
            }
        }
    }
}
