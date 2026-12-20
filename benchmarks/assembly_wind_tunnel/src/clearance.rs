// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! AS-2 measures a clearance query over an already flattened placement set.

use std::hint::black_box;
use std::time::{Duration, Instant};

use exedra_assembly::{
    Assembly, ClearanceIndex, ClearanceLimits, CompilePolicy, EvaluationSnapshot, PartCompiler,
    SurfaceClearanceLimits,
};
use exedra_constructive::ir::{NodeKind, Placement3, PrimitiveSpec, RecipeBuilder};

pub(super) fn grid(count: usize, columns: usize) -> (EvaluationSnapshot, ClearanceLimits) {
    let mut builder = RecipeBuilder::new();
    let root = builder
        .add_node(NodeKind::Primitive {
            spec: PrimitiveSpec::Box { size: [1.0; 3] },
            placement: Placement3::IDENTITY,
        })
        .unwrap();
    let mut assembly = Assembly::new();
    let part = assembly
        .add_recipe_part("box", builder.finish(root).unwrap())
        .unwrap();
    let placements = (0..count)
        .map(|i| Placement3::translate(2.0 * (i % columns) as f64, 2.0 * (i / columns) as f64, 0.0))
        .collect();
    assembly
        .add_placement_set(None, "grid", part, placements)
        .unwrap();
    let compiled = PartCompiler::new()
        .compile_snapshot(&assembly, &CompilePolicy::default())
        .unwrap();
    let limits = ClearanceLimits {
        max_placed_bodies: count,
        max_pair_tests: 150 * count,
        max_candidates: 2 * count,
    };
    (compiled, limits)
}

pub(super) fn run(count: usize) {
    let columns = if std::env::args().any(|arg| arg == "--line") {
        count
    } else {
        100
    };
    let rows = count / columns;
    let (snapshot, limits) = grid(count, columns);
    let list = snapshot.render();
    let query = || black_box(&list).clearance_candidates(1.0, limits).unwrap();
    let first = query();
    assert!(first == query(), "clearance reports must be deterministic");
    // Exactly the horizontal and vertical neighbors, excluding diagonals.
    let pairs = first.candidates.len();
    let tests = first.pair_tests;
    assert_eq!(
        pairs,
        (columns - 1) * rows + columns * (rows - 1),
        "one pair per grid edge"
    );
    assert!(
        first
            .candidates
            .iter()
            .all(|p| p.distance_lower_bound == 1.0),
        "grid edges have a one-unit gap"
    );
    drop(first);

    if std::env::args().any(|arg| arg == "--sample") {
        let start = Instant::now();
        while start.elapsed() < Duration::from_secs(12) {
            black_box(query());
        }
    }
    let mut timings = [Duration::ZERO; 7];
    for sample in &mut timings {
        let start = Instant::now();
        black_box(query());
        *sample = start.elapsed();
    }
    timings.sort_unstable();
    println!(
        "scenario=AS-2 rows={rows} columns={columns} placements={count} pair_tests={tests} candidates={pairs} median_ms={:.3}",
        super::ms(timings[3]),
    );
}

/// AS-3 checks the complete grid once, then previews a move of its first
/// corner between the original pose and a half-unit slide toward the right.
pub(super) fn spatial(count: usize) {
    let (snapshot, sweep_limits) = grid(count, 100);
    let sweep = snapshot
        .render()
        .clearance_candidates(1., sweep_limits)
        .unwrap();
    let start = Instant::now();
    let mut index = ClearanceIndex::new(&snapshot).unwrap();
    let build = start.elapsed();
    assert_eq!(index.indexed_bodies(), 1, "one reusable box surface");
    let limits = SurfaceClearanceLimits {
        max_box_tests: 150 * count,
        max_triangle_pairs: 144 * 2 * count,
        max_hits: 2 * count,
    };
    let start = Instant::now();
    let all = index.query(None, 1., limits).unwrap();
    let full = start.elapsed();
    assert_eq!(
        all.hits.len(),
        sweep.candidates.len(),
        "each box candidate should have an actual neighbor"
    );
    assert_eq!(
        all.hits.len(),
        2 * count - 100 - count / 100,
        "one result per horizontal and vertical edge"
    );
    for (pair, hit) in sweep.candidates.iter().zip(&all.hits) {
        assert_eq!(
            (pair.first, pair.second),
            (hit.first.occurrence, hit.second.occurrence),
            "the sweep and the index should agree on both identities"
        );
        assert_eq!(hit.distance, 1., "every grid edge has a unit gap");
    }
    let key = all.hits[0].first.occurrence;
    let original = index.world(key).unwrap();
    let moved = Placement3::translate(0.5, 0., 0.);
    let writes = index.set_world(key, moved).unwrap();
    let local = index.query(Some(key), 1., limits).unwrap();
    // The upper neighbor is still exactly one unit away along Y.
    assert_eq!(local.hits.len(), 2, "the corner has two neighbors");
    assert_eq!(
        local.hits[0].distance, 0.5,
        "the slide halves the horizontal gap"
    );
    assert_eq!(
        local.hits[1].distance, 1.,
        "the slide preserves the vertical gap"
    );
    assert!(
        writes <= 1 + count.next_power_of_two().ilog2() as usize,
        "only the ancestor path should be refitted"
    );
    let mut scratch = index.query(Some(key), 1., limits).unwrap();
    let mut cycle = || {
        for pose in [original, moved] {
            black_box(index.set_world(key, pose).unwrap());
            index
                .query_into(Some(key), 1., limits, &mut scratch)
                .unwrap();
            black_box(&scratch);
        }
    };
    let median = time_moves(&mut cycle);
    println!(
        "scenario=AS-3 placements={count} bodies={} build_ms={:.3} full_ms={:.3} box_tests={} triangle_pairs={} hits={} refit_nodes={writes} local_box_tests={} local_triangle_pairs={} move_query_us={:.3}",
        index.indexed_bodies(),
        super::ms(build),
        super::ms(full),
        all.box_tests,
        all.triangle_pairs,
        all.hits.len(),
        local.box_tests,
        local.triangle_pairs,
        super::ms(median) * 1000.
    );
}

fn time_moves(mut cycle: impl FnMut()) -> Duration {
    if std::env::args().any(|arg| arg == "--sample") {
        let start = Instant::now();
        while start.elapsed() < Duration::from_secs(12) {
            cycle();
        }
    }
    let mut timings = [Duration::ZERO; 7];
    for t in &mut timings {
        let start = Instant::now();
        for _ in 0..100 {
            cycle();
        }
        *t = start.elapsed() / 200;
    }
    timings.sort_unstable();
    timings[3]
}

/// AS-4 uses the AS-3 poses with a retained graph and a clearance rule.
pub(super) fn graph(count: usize) {
    use exedra_assembly::{ClearanceDecision, ClearanceGraph, ClearanceOccurrence};
    let (snapshot, _) = grid(count, 100);
    let mut index = ClearanceIndex::new(&snapshot).unwrap();
    let limits = SurfaceClearanceLimits {
        max_box_tests: 150 * count,
        max_triangle_pairs: 288 * count,
        max_hits: 2 * count,
    };
    let key = ClearanceOccurrence {
        path: &snapshot.render().batches[0].path,
        placement: Some(0),
    };
    let original = index.world(key).unwrap();
    let moved = Placement3::translate(0.5, 0., 0.);
    let start = Instant::now();
    let mut graph = ClearanceGraph::new(&mut index, 1., limits).unwrap();
    let build = start.elapsed();
    let edges = graph.pairs(None).unwrap().count();
    assert_eq!(
        edges,
        2 * count - 100 - count / 100,
        "one pair per grid edge"
    );
    let mut cycle = || {
        for (pose, expected) in [(moved, 1), (original, 0)] {
            let update = graph.set_world(key, pose, limits).unwrap();
            assert_eq!(
                (update.before.len(), update.after.hits.len()),
                (2, 2),
                "both neighbors survive the slide"
            );
            let warnings = graph
                .assess(Some(key), 0.75, 0.01)
                .unwrap()
                .filter(|(_, d)| *d == ClearanceDecision::Violated)
                .count();
            assert_eq!(
                warnings, expected,
                "only the shifted pose violates the rule"
            );
        }
    };
    cycle();
    let median = time_moves(&mut cycle);
    // A distant move changes membership, then restoration must restore
    // every witness exactly. Keep the full reference query out of timing.
    graph
        .set_world(key, Placement3::translate(-5., 0., 0.), limits)
        .unwrap();
    assert_eq!(
        graph.pairs(None).unwrap().count(),
        edges - 2,
        "old neighbors must be removed"
    );
    graph.set_world(key, original, limits).unwrap();
    let full = graph.index().query(None, 1., limits).unwrap();
    assert!(
        graph.pairs(None).unwrap().eq(&full.hits),
        "restored graph must match the full query"
    );
    println!(
        "scenario=AS-4 placements={count} edges={edges} full_graph_ms={:.3} move_assess_us={:.3}",
        super::ms(build),
        super::ms(median) * 1000.
    );
}
