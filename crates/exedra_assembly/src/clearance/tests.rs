// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use alloc::{format, string::ToString, vec};

use super::*;
use crate::{
    Assembly, CompilePolicy, FlattenOptions, InstanceId, LodEmission, LodLevel, PartCompiler,
    PartId, RenderItem, flatten_with,
};
use exedra_constructive::{
    builders,
    ir::{CapMode, NodeKind, Placement3, Recipe, RecipeBuilder},
};

const LIMITS: ClearanceLimits = ClearanceLimits {
    max_placed_bodies: 4096,
    max_pair_tests: 8192,
    max_candidates: 1024,
};

fn item(id: u32, min: [f64; 3], max: [f64; 3]) -> RenderItem {
    RenderItem {
        path: InstancePath::from_segments(&[&format!("box{id:04}")]),
        instance: InstanceId(id),
        part: PartId(0),
        body: 0,
        world: Placement3::translate(min[0], min[1], min[2]),
        world_bounds: Some(Aabb3 { min, max }),
        regions: vec![],
        lod: None,
    }
}

#[test]
fn touching_overlap_and_small_positive_gap() {
    let gap = 1.0 / 1024.0;
    let mut list = RenderList {
        items: vec![
            item(1, [0.0; 3], [1.0; 3]),
            item(2, [1.0; 3], [2.0; 3]),
            item(3, [0.5; 3], [0.75; 3]),
        ],
        batches: vec![],
    };
    let report = list.clearance_candidates(0.0, LIMITS).unwrap();
    assert_eq!(report.candidates.len(), 2);
    for (pair, expected) in report.candidates.iter().zip([2, 3]) {
        assert_eq!(pair.first.path, &list.items[0].path);
        assert_eq!(pair.second.path, &list.items[expected - 1].path);
        assert_eq!(pair.distance_lower_bound, 0.0);
    }
    list.items[1] = item(2, [1.0 + gap, 0.0, 0.0], [2.0; 3]);
    let below = list.clearance_candidates(gap / 2.0, LIMITS).unwrap();
    assert_eq!(below.candidates.len(), 1);
    let at = list.clearance_candidates(gap, LIMITS).unwrap();
    assert_eq!(at.candidates.len(), 2);
    assert_eq!(at.candidates[0].distance_lower_bound, gap);
}

#[test]
fn lower_bound_is_conservative_at_integer_diagonals_and_inexact_subtractions() {
    let point = |p| Aabb3 { min: p, max: p };
    let origin = point([0.0; 3]);
    // Includes (2, 2, 1) where two rounded hypotenuses overshoot three.
    for x in 0..40 {
        for y in 0..40 {
            for z in 0..40 {
                let p = point([x, y, z].map(f64::from));
                let squared = f64::from(x * x + y * y + z * z);
                let bound = nearby_distance(&origin, &p, 100.0).unwrap();
                assert!(bound * bound <= squared, "{p:?} gave {bound}");
                assert!(squared - bound * bound < 1e-10);
            }
        }
    }
    assert!(nearby_distance(&origin, &point([2.0, 2.0, 1.0]), 3.0).is_some());
    let small = 0.75 * f64::EPSILON;
    for (a, b) in [(-1.0, small), (-small, 1.0)] {
        let x = point([a, 0.0, 0.0]);
        let y = point([b, 0.0, 0.0]);
        assert_eq!(nearby_distance(&x, &y, 2.0), Some(1.0));
    }
    let far = point([f64::MAX; 3]);
    assert_eq!(nearby_distance(&far, &origin, f64::MAX), None);
    assert_eq!(nearby_distance(&far, &point([f64::MIN; 3]), f64::MAX), None);
}

#[test]
fn diagonal_gaps_survive_extreme_scales() {
    for unit in [1e-200, 1e200] {
        for delta in [
            [3.0 * unit, 0.0, 4.0 * unit],
            [3.0 * unit, 4.0 * unit, 12.0 * unit],
        ] {
            let list = RenderList {
                items: vec![item(1, [0.0; 3], [0.0; 3]), item(2, delta, delta)],
                batches: vec![],
            };
            let expected = if delta[1] == 0.0 { 5.0 } else { 13.0 };
            let below = list
                .clearance_candidates((expected - 0.5) * unit, LIMITS)
                .unwrap();
            assert!(below.candidates.is_empty());
            let above = list
                .clearance_candidates((expected + 0.5) * unit, LIMITS)
                .unwrap();
            let distance = above.candidates[0].distance_lower_bound;
            assert!((distance / unit - expected).abs() < 1e-12);
        }
    }
}

fn panel(width: f64) -> Recipe {
    let mut builder = RecipeBuilder::new();
    let profile = builder.add_profile(builders::rect_from_corner(width, 1.0).unwrap());
    let root = builder
        .add_node(NodeKind::Extrude {
            profile,
            height: 1.0,
            placement: Placement3::IDENTITY,
            caps: CapMode::Both,
        })
        .unwrap();
    builder.finish(root).unwrap()
}

fn rotated_list() -> RenderList {
    let mut assembly = Assembly::new();
    let part = assembly.add_recipe_part("panel", panel(4.0)).unwrap();
    let coarse = assembly.add_recipe_part("coarse", panel(20.0)).unwrap();
    assembly
        .set_part_lods(
            part,
            vec![LodLevel::new(part, 0.5), LodLevel::new(coarse, 0.0)],
        )
        .unwrap();
    let rotation = Placement3::from_axes(
        [0.0, 1.0, 0.0],
        [-1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 0.0],
    );
    let frame = assembly.add_frame(None, "frame", rotation).unwrap();
    assembly
        .add_placement_set(
            Some(frame),
            "panels",
            part,
            vec![Placement3::IDENTITY, Placement3::translate(5.0, 0.0, 0.0)],
        )
        .unwrap();
    assembly
        .add_instance(None, "top", part, Placement3::translate(0.0, 10.0, 0.0))
        .unwrap();
    let snapshot = PartCompiler::new()
        .compile_snapshot(&assembly, &CompilePolicy::default())
        .unwrap();
    let list = flatten_with(
        &assembly,
        snapshot.compiled(),
        &FlattenOptions::default().with_lods(LodEmission::AllLevels),
    );
    assert_eq!(
        snapshot
            .render()
            .clearance_candidates(1.0, LIMITS)
            .unwrap()
            .candidates,
        list.clearance_candidates(1.0, LIMITS).unwrap().candidates
    );
    list
}

#[test]
fn composed_rotation_preserves_set_identity_and_ignores_coarser_lods() {
    let mut list = rotated_list();
    // A second body extends both panels toward the next occurrence.
    // This changes the gaps without creating self-pairs or duplicate results.
    let mut extra = list.batches[0].clone();
    extra.body = 1;
    for bounds in &mut extra.world_bounds {
        bounds.max[1] += 0.5;
    }
    list.batches.push(extra);
    let report = list.clearance_candidates(1.0, LIMITS).unwrap();
    assert_eq!(report.placed_bodies, 8);
    assert_eq!(report.occurrences, 3);
    let [a, b] = report.candidates.as_slice() else {
        panic!("expected two pairs: {report:?}");
    };
    assert_eq!(a.first.to_string(), "frame/panels#0");
    assert_eq!(a.second.to_string(), "frame/panels#1");
    assert_eq!(a.second, b.first);
    assert_eq!(b.second.to_string(), "top");
    assert_eq!(a.distance_lower_bound, 0.5);
    assert_eq!(b.distance_lower_bound, 0.5);
}

#[test]
fn invalid_query_and_malformed_render_data_are_refused() {
    let mut list = rotated_list();
    for distance in [-1.0, f64::NAN, f64::INFINITY] {
        assert_eq!(
            list.clearance_candidates(distance, LIMITS),
            Err(ClearanceError::InvalidClearance)
        );
    }
    list.batches[0].world_bounds.pop();
    assert_eq!(
        list.clearance_candidates(0.0, LIMITS),
        Err(ClearanceError::InvalidBatch(0))
    );
    list.batches[0].world_bounds.clear();
    assert_eq!(
        list.clearance_candidates(0.0, LIMITS),
        Err(ClearanceError::InvalidBatch(0))
    );
    list.batches[0].regions.clear();
    for bad in [f64::NAN, f64::INFINITY, 100.0] {
        list.items[0].world_bounds.as_mut().unwrap().min[0] = bad;
        assert_eq!(
            list.clearance_candidates(0.0, LIMITS),
            Err(ClearanceError::InvalidItem(0))
        );
    }
    list.items[0].world_bounds = None;
    assert_eq!(
        list.clearance_candidates(0.0, LIMITS),
        Err(ClearanceError::InvalidItem(0))
    );
    list.items[0].regions.clear();
    assert_eq!(
        list.clearance_candidates(0.0, LIMITS).unwrap().occurrences,
        0
    );
    list.items[0].world.rows[0][0] = f64::NAN;
    assert_eq!(
        list.clearance_candidates(0.0, LIMITS),
        Err(ClearanceError::InvalidItem(0))
    );
}

#[test]
fn limits_include_batch_expansion_and_refuse_dense_windows_before_testing() {
    let list = rotated_list();
    let mut limits = ClearanceLimits {
        max_placed_bodies: 5,
        ..LIMITS
    };
    assert_eq!(
        list.clearance_candidates(1.0, limits),
        Err(ClearanceError::PlacedBodyLimit)
    );
    limits.max_placed_bodies = 6;
    limits.max_pair_tests = 2;
    limits.max_candidates = 1;
    assert_eq!(
        list.clearance_candidates(1.0, limits),
        Err(ClearanceError::CandidateLimit)
    );
    limits.max_candidates = 2;
    assert_eq!(
        list.clearance_candidates(1.0, limits).unwrap().pair_tests,
        2
    );
    let dense = RenderList {
        items: (0..4096).map(|i| item(i, [1.0; 3], [1.0; 3])).collect(),
        batches: vec![],
    };
    assert_eq!(
        dense.clearance_candidates(0.0, LIMITS),
        Err(ClearanceError::PairTestLimit {
            required: 4096 * 4095 / 2
        })
    );
}

#[test]
fn empty_and_sparse_lists_need_no_pair_budget() {
    let mut limits = ClearanceLimits {
        max_placed_bodies: 0,
        max_pair_tests: 0,
        max_candidates: 0,
    };
    let empty = RenderList::default();
    assert!(
        empty
            .clearance_candidates(0.0, limits)
            .unwrap()
            .candidates
            .is_empty()
    );
    limits.max_placed_bodies = 2048;
    let sparse = RenderList {
        items: (0..2048)
            .map(|i| {
                let y = f64::from(i) * 2.0;
                item(i, [0.0, y, 0.0], [1e12, y + 1.0, 1.0])
            })
            .collect(),
        batches: vec![],
    };
    let report = sparse.clearance_candidates(0.5, limits).unwrap();
    assert_eq!(report.occurrences, 2048);
    assert_eq!(report.pair_tests, 0);
}

#[test]
fn sweep_matches_exhaustive_squared_distance_in_any_input_order() {
    for clearance in [0.0, 1.0, 2.5, 3.0, 5.0, 7.5] {
        for seed in 0..8 {
            compare_sweep(clearance, seed);
        }
    }
}

fn compare_sweep(clearance: f64, seed: u32) {
    let mut list = RenderList {
        items: (0..96)
            .map(|i| {
                let min = [
                    i * (17 + seed) % 19,
                    i * (23 + seed) % 29,
                    i * (31 + seed) % 37,
                ]
                .map(|v| f64::from(v) - 15.0);
                let max = core::array::from_fn(|axis| {
                    min[axis] + f64::from((i + seed) % [7, 6, 5][axis])
                });
                item(i, min, max)
            })
            .collect(),
        batches: vec![],
    };
    let mut expected = vec![];
    for (i, left) in list.items.iter().enumerate() {
        for right in &list.items[i + 1..] {
            let a = left.world_bounds.unwrap();
            let b = right.world_bounds.unwrap();
            let mut squared = 0.0;
            for axis in 0..3 {
                let closest = a.min[axis].clamp(b.min[axis], b.max[axis]);
                let gap = closest - closest.clamp(a.min[axis], a.max[axis]);
                squared += gap * gap;
            }
            if squared <= clearance * clearance {
                expected.push((left.path.clone(), right.path.clone(), squared));
            }
        }
    }
    for _ in 0..2 {
        list.items.reverse();
        let report = list
            .clearance_candidates(
                clearance,
                ClearanceLimits {
                    max_candidates: expected.len(),
                    ..LIMITS
                },
            )
            .unwrap();
        assert_eq!(report.candidates.len(), expected.len());
        for (pair, (a, b, squared)) in report.candidates.iter().zip(&expected) {
            assert_eq!((pair.first.path, pair.second.path), (a, b));
            let distance = pair.distance_lower_bound;
            assert!((distance * distance - squared).abs() < 1e-12);
        }
    }
}
