// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Optional global checks on one explicitly requested realization.

use super::MeshCheck;
use exedra_analytic::{
    realize::{RealizationError as Error, RealizationPolicy},
    validation::BoundaryValidationPolicy,
};
use exedra_mesh_ops::measure::{
    PolygonSurfaceError, ShellError, ShellInspection, SurfaceDistanceError, TriangleRelation,
    inspect_mesh_shell,
};
use exedra_step_read::solid::InspectedBoundary;
use serde_json::{Value, json};

const EXAMPLES: usize = 8;

pub(super) fn check(
    b: &InspectedBoundary,
    policy: &BoundaryValidationPolicy,
    check: MeshCheck,
) -> Value {
    let body = &b.body;
    let frame = match body.mesh_frame() {
        Ok(f) => f,
        Err(e) => {
            eprintln!("solid #{} {e}", b.solid);
            return json!({"status":"refused","code":"frame"});
        }
    };
    let realized = match body.realize(
        frame.body_to_mesh(),
        &RealizationPolicy {
            geometry_gap: policy.max_gap,
            max_source_work: policy.max_source_work,
            tolerance: check.tolerance,
            ..Default::default()
        },
    ) {
        Ok(r) => r,
        Err(Error::Budget {
            storage,
            required,
            maximum,
        }) => {
            return json!({
                "status": "refused", "code": "realization_budget",
                "storage": storage, "required": required, "maximum": maximum
            });
        }
        Err(error) => {
            let source = match &error {
                Error::UnsupportedSurfaceTrim { face }
                | Error::SurfaceSampling { face, .. }
                | Error::NonFiniteFaceSample { face, .. }
                | Error::Arrangement { face, .. }
                | Error::DegenerateFace { face } => body.faces()[face.index()].role,
                Error::Sampling { edge, .. }
                | Error::NonManifold { edge, .. }
                | Error::CollapsedEdge { edge } => body.edges()[edge.index()].role,
                Error::DuplicateEdge { first, second } => {
                    let edges = [first, second].map(|edge| body.edges()[edge.index()].role);
                    return json!({"status":"refused", "code":"duplicate_edge", "edges":edges});
                }
                Error::NonFiniteVertex { vertex } => b.vertex_sources[vertex.index()],
                _ => b.solid,
            };
            eprintln!("solid #{} entity #{source} {error}", b.solid);
            return json!({"status":"refused","code":"realization","source":source});
        }
    };
    let r = &realized.report;
    eprintln!(
        "solid #{} triangles {} deviation bound {} m (endpoint {}, support {}, curve {}, surface {}, vertex {}, ruling {})",
        b.solid,
        realized.mesh_faces.len(),
        r.max_deviation,
        r.max_endpoint_gap,
        r.max_support_gap,
        r.max_curve_deviation,
        r.max_surface_deviation,
        r.max_vertex_displacement,
        r.max_ruling_displacement,
    );
    if !r.within_tolerance() {
        return json!({"status":"over_tolerance"});
    }
    // Both tables use live mesh-face order, before any render regrouping.
    let source = |row: usize| body.faces()[realized.mesh_faces[row].1.index()].role;
    match inspect_mesh_shell(&realized.mesh, check.max_pairs, EXAMPLES) {
        Err(error) => {
            eprintln!("solid #{} {error}", b.solid);
            match error {
                ShellError::Surface(PolygonSurfaceError::Surface {
                    cause: SurfaceDistanceError::SearchLimit { examined },
                    ..
                }) => json!({"status":"refused", "code":"pair_budget", "examined":examined}),
                ShellError::Surface(PolygonSurfaceError::Surface {
                    source: Some(piece),
                    ..
                }) => {
                    json!({"status":"refused", "code":"triangle", "source":source(piece.face), "triangle":piece.face})
                }
                ShellError::UncertainVolume { .. } => {
                    json!({"status":"refused", "code":"uncertain_volume"})
                }
                _ => json!({"status":"refused", "code":"shell"}),
            }
        }
        Ok(ShellInspection::Oriented(o)) => {
            eprintln!("solid #{} pairs {}", b.solid, o.pairs_examined);
            if o.flipped_faces.is_empty() {
                return json!({"status":"outward"});
            }
            let inward = o.flipped_faces.len() == realized.mesh_faces.len();
            let examples: Vec<_> = o
                .flipped_faces
                .iter()
                .take(EXAMPLES)
                .map(|&i| json!({"face":source(i), "triangle":i}))
                .collect();
            json!({
                "status": if inward {"inward"} else {"mixed"},
                "reversed_triangles": o.flipped_faces.len(),
                "examples": examples
            })
        }
        Ok(ShellInspection::Contacts {
            crossings,
            coplanar_overlaps,
            touches,
            examples,
            pairs_examined,
        }) => {
            eprintln!("solid #{} pairs {}", b.solid, pairs_examined);
            let hits: Vec<_> = examples
                .iter()
                .map(|example| {
                    let kind = match example.relation {
                        TriangleRelation::Touching => "touching",
                        TriangleRelation::Crossing => "crossing",
                        TriangleRelation::CoplanarOverlap => "coplanar_overlap",
                        TriangleRelation::Separated => unreachable!("only contacts are reported"),
                    };
                    let faces = example.pieces.map(|piece| source(piece.face));
                    let triangles = example.pieces.map(|piece| piece.face);
                    json!({"relation":kind, "faces":faces, "triangles":triangles})
                })
                .collect();
            json!({
                "status":"contacts", "crossings":crossings,
                "coplanar_overlaps":coplanar_overlaps, "touches":touches, "examples":hits
            })
        }
    }
}
