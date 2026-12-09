// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use crate::axial_finish::AxialFinishError;
use crate::evaluate::{Fidelity, evaluate};
use crate::ir::{
    CapMode, CornerFinish, ExtrusionEnd, NodeId, NodeKind, Placement3, Recipe, RecipeBuilder,
    RecipeError,
};
use crate::profile::{Loop2, Profile2, Seg2, SegTag};
use crate::tessellate::{EvalPolicy, TessellateError};
use exedra_math::{cross, dot};
use exedra_mesh::FaceTriangulation;

const SIDE: SegTag = SegTag(7);

/// A 4 x 2 block, 3 tall and turned, whose sides are tagged by `tags`,
/// starting with the one along +X from the bottom left.
fn block(builder: &mut RecipeBuilder, tags: [SegTag; 4]) -> NodeId {
    labelled_block(builder, tags, None)
}

fn labelled_block(builder: &mut RecipeBuilder, tags: [SegTag; 4], label: Option<&str>) -> NodeId {
    let corners = [(2.0, -1.0), (2.0, 1.0), (-2.0, 1.0), (-2.0, -1.0)];
    let segs = corners
        .into_iter()
        .zip(tags)
        .map(|(to, tag)| Seg2::line(to).tagged(tag))
        .collect();
    let profile = builder.add_profile(Profile2::simple(Loop2::new(segs).unwrap()).unwrap());
    let mut node = crate::ir::Node::new(NodeKind::Extrude {
        profile,
        placement: Placement3::rotate_z_then_translate(0.3, 1.0, 2.0, -1.0),
        height: 3.0,
        caps: CapMode::Both,
    });
    if let Some(label) = label {
        node = node.with_source(builder.source_ref(label));
    }
    builder.add_node(node).unwrap()
}

fn finish(builder: &mut RecipeBuilder, base: NodeId, finish: CornerFinish) -> NodeId {
    builder
        .add_node(NodeKind::AxialFinish {
            base,
            tag: SIDE,
            finish,
            transition: None,
        })
        .unwrap()
}

fn enclosed(recipe: &Recipe) -> f64 {
    let result = evaluate(recipe, &EvalPolicy::default()).unwrap();
    assert_eq!(
        result.report.fidelity_of(recipe.root()),
        Some(Fidelity::Exact),
        "{:?}",
        result.report.diagnostics
    );
    let mesh = &result.bodies[0].body.mesh;
    assert!(mesh.validate_deep().is_empty());
    let mut volume = 0.0;
    for face in mesh.faces() {
        let (triangles, _) = mesh.face_triangles_counted(face, FaceTriangulation::Robust);
        for t in triangles {
            let [a, b, c] = t.map(|he| {
                mesh.vertex_position(mesh.to_vertex(he).unwrap())
                    .unwrap()
                    .map(f64::from)
            });
            volume += dot(a, cross(b, c)) / 6.0;
        }
    }
    volume
}

#[test]
fn axial_finishes_treat_the_corners_between_tagged_sides() {
    // Every corner filleted, 0.5: each loses a square less a quarter disk.
    let mut builder = RecipeBuilder::new();
    let base = block(&mut builder, [SIDE; 4]);
    let root = finish(&mut builder, base, CornerFinish::Fillet { radius: 0.5 });
    let lost = 4.0 * (0.25 - core::f64::consts::PI / 16.0);
    let expected = (8.0 - lost) * 3.0;
    let volume = enclosed(&builder.finish(root).unwrap());
    // The fillets' chords cut a little more.
    assert!(
        (0.0..5e-3).contains(&((expected - volume) / expected)),
        "{volume} {expected}"
    );
    // Only the corner between the two tagged sides, chamfered by 0.5, and
    // a pocket cut into the finished block.
    let mut builder = RecipeBuilder::new();
    let base = block(&mut builder, [SIDE, SIDE, SegTag(1), SegTag(2)]);
    let finished = finish(&mut builder, base, CornerFinish::Chamfer { distance: 0.5 });
    let recess = builder.add_profile(crate::builders::rect_centered(1.0, 1.0).unwrap());
    let root = builder
        .add_node(NodeKind::Pocket {
            base: finished,
            profile: recess,
            end: ExtrusionEnd::End,
            depth: 1.0,
            tag: None,
        })
        .unwrap();
    let expected = (8.0 - 0.125) * 3.0 - 1.0;
    let volume = enclosed(&builder.finish(root).unwrap());
    assert!((volume - expected).abs() < 1e-4, "{volume} {expected}");
}

#[test]
fn axial_finishes_name_what_they_cannot_treat() {
    // Not an extrusion, and no size.
    let mut builder = RecipeBuilder::new();
    let base = block(&mut builder, [SIDE; 4]);
    let refused = |builder: &mut RecipeBuilder, base, size| {
        builder
            .add_node(NodeKind::AxialFinish {
                base,
                tag: SIDE,
                finish: CornerFinish::Fillet { radius: size },
                transition: None,
            })
            .unwrap_err()
    };
    let group = builder
        .add_node(NodeKind::Group {
            children: alloc::vec![base],
        })
        .unwrap();
    assert_eq!(
        refused(&mut builder, group, 0.5),
        RecipeError::InvalidParameter {
            what: "axial finish base"
        }
    );
    assert_eq!(
        refused(&mut builder, base, 0.0),
        RecipeError::InvalidParameter { what: "size" }
    );
    // No corner lies between two sides with the tag.
    let mut builder = RecipeBuilder::new();
    let base = block(&mut builder, [SIDE, SegTag(1), SIDE, SegTag(2)]);
    let root = finish(&mut builder, base, CornerFinish::Fillet { radius: 0.5 });
    let error = evaluate(&builder.finish(root).unwrap(), &EvalPolicy::default()).unwrap_err();
    assert!(
        matches!(
            error.error,
            TessellateError::AxialFinish(AxialFinishError::NoCorners { tag: SIDE })
        ),
        "{error:?}"
    );
}

#[test]
fn finished_surfaces_remain_the_extrusions() {
    use crate::workplane::{SurfaceSelector, WorkplaneAttachment};
    // A peg on the labelled block's end cap, after an unlabelled finish.
    let mut builder = RecipeBuilder::new();
    let base = labelled_block(&mut builder, [SIDE; 4], Some("block"));
    let support = finish(&mut builder, base, CornerFinish::Chamfer { distance: 0.25 });
    let peg = builder.add_profile(crate::builders::rect_centered(0.2, 0.2).unwrap());
    let child = builder
        .add_node(NodeKind::Extrude {
            profile: peg,
            placement: Placement3::IDENTITY,
            height: 0.5,
            caps: CapMode::Both,
        })
        .unwrap();
    let root = builder
        .add_node(NodeKind::OnWorkplane {
            support,
            child,
            attachment: WorkplaneAttachment {
                surface: SurfaceSelector::SourceEndCap("block".into()),
                anchor: [1.0, 2.0, 0.0],
                projection: [0.0, 0.0, 1.0],
                x_direction: [1.0, 0.0, 0.0],
            },
        })
        .unwrap();
    let result = evaluate(&builder.finish(root).unwrap(), &EvalPolicy::default()).unwrap();
    let bounds = crate::evaluate::mesh_bounds(&result.bodies[0].body.mesh);
    assert!((bounds.min[2] - 2.0).abs() < 1e-6 && (bounds.max[2] - 2.5).abs() < 1e-6);
}
