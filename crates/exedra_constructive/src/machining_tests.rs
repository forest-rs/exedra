// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use crate::builders;
use crate::evaluate::{Evaluation, Fidelity, evaluate};
use crate::ir::{
    BoreEnd, BoreStep, CapMode, Node, NodeId, NodeKind, Passage, Placement3, Recipe, RecipeBuilder,
    RecipeError,
};
use crate::tessellate::{EvalPolicy, Feature};
use core::f64::consts::PI;
use exedra_math::{cross, dot, sub};
use exedra_mesh::{FaceId, FaceTriangulation};

/// A 4 x 3 block, 2 tall, turned and moved.
fn block(builder: &mut RecipeBuilder) -> NodeId {
    let profile = builder.add_profile(builders::rect_centered(4.0, 3.0).unwrap());
    builder
        .add_node(NodeKind::Extrude {
            profile,
            placement: Placement3::rotate_z_then_translate(0.4, 5.0, -2.0, 1.0),
            height: 2.0,
            caps: CapMode::Both,
        })
        .unwrap()
}

/// `(x, y)` in the block's profile, at height `z`, in the node's
/// coordinates.
fn on_block(x: f64, y: f64, z: f64) -> [f64; 3] {
    Placement3::rotate_z_then_translate(0.4, 5.0, -2.0, 1.0).transform_point([x, y, z])
}

const UP: [f64; 3] = [0.0, 0.0, 1.0];

fn evaluated(recipe: &Recipe) -> Evaluation {
    let result = evaluate(recipe, &EvalPolicy::default()).unwrap();
    assert_eq!(
        result.report.fidelity_of(recipe.root()),
        Some(Fidelity::Exact),
        "{:?}",
        result.report.diagnostics
    );
    assert_eq!(result.bodies.len(), 1);
    result
}

/// The closed mesh's volume.
fn volume(result: &Evaluation) -> f64 {
    let body = &result.bodies[0].body;
    let mesh = &body.mesh;
    assert!(mesh.validate_deep().is_empty());
    body.source_map.check(mesh).unwrap();
    let mut volume = 0.0;
    for face in mesh.faces() {
        assert!(
            mesh.face_loop(face)
                .all(|he| mesh.face(mesh.twin(he).unwrap()) != Some(FaceId::OUTSIDE)),
            "open face {face:?}"
        );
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

/// Whether `volume` is a 24 unit block less about `removed`: circles are
/// chorded to the default tolerance, so cylinders remove a little less.
fn close(volume: f64, removed: f64) {
    let missing = removed - (24.0 - volume);
    assert!(
        (0.0..0.03 * removed).contains(&missing),
        "{volume} {removed}"
    );
}

#[test]
fn bores_drill_their_steps_from_the_entry() {
    // A counterbore 1 wide and 0.5 deep, then a 0.5 bore 1.5 deep, from
    // the block's end cap; and the same narrowing through the far side.
    for (last, removed) in [
        (BoreEnd::Depth(1.5), PI * (0.5 + 0.25)),
        (BoreEnd::Through, PI * (0.5 + 0.25 * 1.5)),
    ] {
        let mut builder = RecipeBuilder::new();
        let base = block(&mut builder);
        let label = builder.source_ref("port");
        let root = builder
            .add_node(
                Node::new(NodeKind::Bore {
                    base,
                    entry: on_block(-0.5, 0.25, 2.0),
                    direction: [0.0, 0.0, -3.0],
                    steps: alloc::vec![
                        BoreStep {
                            radius: 1.0,
                            end: BoreEnd::Depth(0.5),
                        },
                        BoreStep {
                            radius: 0.5,
                            end: last,
                        },
                    ],
                    tag: None,
                    clearance: None,
                })
                .with_source(label),
            )
            .unwrap();
        let recipe = builder.finish(root).unwrap();
        let result = evaluated(&recipe);
        close(volume(&result), removed);
        // The shoulder, and a floor where the bore stops, are the bore's.
        let body = &result.bodies[0].body;
        let features: alloc::collections::BTreeSet<_> = body
            .mesh
            .faces()
            .filter_map(|face| body.source_map.surface_origin(face))
            .filter(|origin| origin.source.as_deref() == Some("port"))
            .map(|origin| origin.feature)
            .filter(|feature| !matches!(feature, Feature::Wall { .. }))
            .collect();
        let mut expected = alloc::vec![Feature::BoreShoulder { step: 0 }];
        if last != BoreEnd::Through {
            expected.insert(0, Feature::BoreFloor);
        }
        assert_eq!(
            features.into_iter().collect::<alloc::vec::Vec<_>>(),
            expected
        );
    }
}

#[test]
fn passages_cut_through_and_may_cross() {
    // Two passages along the block's height, crossing: two unit circles
    // whose centres are 1 apart.
    let mut builder = RecipeBuilder::new();
    let base = block(&mut builder);
    let passages = [-0.5, 0.5].map(|x| Passage {
        point: on_block(x, 0.0, 7.0),
        direction: UP,
        radius: 1.0,
    });
    let root = builder
        .add_node(NodeKind::Passages {
            base,
            passages: passages.to_vec(),
            tag: None,
            clearance: None,
        })
        .unwrap();
    let recipe = builder.finish(root).unwrap();
    // Each circle less the lens they share: 2 (pi - lens / 2) + lens.
    let lens = 2.0 * 0.5_f64.acos() - 0.5 * 3.0_f64.sqrt();
    close(volume(&evaluated(&recipe)), 2.0 * (2.0 * PI - lens));
}

#[test]
fn machining_names_what_it_cannot_cut() {
    let refused = |kind: &dyn Fn(NodeId) -> NodeKind| {
        let mut builder = RecipeBuilder::new();
        let base = block(&mut builder);
        builder.add_node(kind(base)).unwrap_err()
    };
    let bore = |steps: &[(f64, BoreEnd)], direction| {
        let steps = steps
            .iter()
            .map(|&(radius, end)| BoreStep { radius, end })
            .collect::<alloc::vec::Vec<_>>();
        refused(&|base| NodeKind::Bore {
            base,
            entry: on_block(0.0, 0.0, 2.0),
            direction,
            steps: steps.clone(),
            tag: None,
            clearance: None,
        })
    };
    let what = |what| RecipeError::InvalidParameter { what };
    assert_eq!(bore(&[], UP), what("bore steps"));
    assert_eq!(
        bore(&[(1.0, BoreEnd::Depth(1.0))], [0.0; 3]),
        what("direction")
    );
    // Widening, shallowing, and going through before the last step.
    let widening = [(0.5, BoreEnd::Depth(0.5)), (1.0, BoreEnd::Depth(1.0))];
    assert_eq!(bore(&widening, UP), what("radius"));
    let shallowing = [(1.0, BoreEnd::Depth(1.0)), (0.5, BoreEnd::Depth(0.5))];
    assert_eq!(bore(&shallowing, UP), what("depth"));
    let early = [(1.0, BoreEnd::Through), (0.5, BoreEnd::Depth(1.0))];
    assert_eq!(bore(&early, UP), what("depth"));
    let passages = |passages: alloc::vec::Vec<Passage>| {
        refused(&|base| NodeKind::Passages {
            base,
            passages: passages.clone(),
            tag: None,
            clearance: None,
        })
    };
    assert_eq!(passages(alloc::vec![]), what("passages"));
    let flat = Passage {
        point: [0.0; 3],
        direction: UP,
        radius: 0.0,
    };
    assert_eq!(passages(alloc::vec![flat]), what("radius"));
    let unit = Passage {
        point: [0.0; 3],
        direction: UP,
        radius: 1.0,
    };
    let crowded = refused(&|base| NodeKind::Passages {
        base,
        passages: alloc::vec![unit],
        tag: None,
        clearance: Some(0.0),
    });
    assert_eq!(crowded, what("clearance"));
}

#[test]
fn machining_round_trips_through_text_and_interchange() {
    let mut builder = RecipeBuilder::new();
    let base = block(&mut builder);
    let bored = builder
        .add_node(NodeKind::Bore {
            base,
            entry: on_block(1.0, 0.5, 2.0),
            direction: [0.0, 0.0, -1.0],
            steps: alloc::vec![
                BoreStep {
                    radius: 0.5,
                    end: BoreEnd::Depth(0.25),
                },
                BoreStep {
                    radius: 0.25,
                    end: BoreEnd::Through,
                },
            ],
            tag: Some(crate::profile::SegTag(3)),
            clearance: Some(0.125),
        })
        .unwrap();
    let root = builder
        .add_node(NodeKind::Passages {
            base: bored,
            passages: alloc::vec![Passage {
                point: on_block(-1.0, 0.0, 1.0),
                direction: sub(on_block(1.0, 0.0, 1.0), on_block(-1.0, 0.0, 1.0)),
                radius: 0.3,
            }],
            tag: Some(crate::profile::SegTag(4)),
            clearance: None,
        })
        .unwrap();
    let recipe = builder.finish(root).unwrap();
    let text = crate::text::parse_recipe(&crate::text::dump_recipe(&recipe)).unwrap();
    assert_eq!(text.recipe_fingerprint(), recipe.recipe_fingerprint());
    #[cfg(feature = "serde")]
    {
        let json = crate::interchange::from_dto(&crate::interchange::to_dto(&recipe)).unwrap();
        assert_eq!(json.recipe_fingerprint(), recipe.recipe_fingerprint());
    }
}
