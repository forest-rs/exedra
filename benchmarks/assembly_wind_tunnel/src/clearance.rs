// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! AS-2 measures a clearance query over an already flattened placement set.

use std::hint::black_box;
use std::time::{Duration, Instant};

use exedra_assembly::{
    Assembly, ClearanceLimits, CompilePolicy, PartCompiler, RenderList, flatten,
};
use exedra_constructive::ir::{NodeKind, Placement3, PrimitiveSpec, RecipeBuilder};

pub(super) fn grid(count: usize, columns: usize) -> (RenderList, ClearanceLimits) {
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
        .compile_parts(&assembly, &CompilePolicy::default())
        .unwrap();
    let limits = ClearanceLimits {
        max_placed_bodies: count,
        max_pair_tests: 150 * count,
        max_candidates: 2 * count,
    };
    (flatten(&assembly, &compiled), limits)
}

pub(super) fn run(count: usize) {
    let columns = if std::env::args().any(|arg| arg == "--line") {
        count
    } else {
        100
    };
    let rows = count / columns;
    let (list, limits) = grid(count, columns);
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
