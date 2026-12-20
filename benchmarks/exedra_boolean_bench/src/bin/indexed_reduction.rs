// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Run with `cargo run --release -p exedra_boolean_bench --bin indexed_reduction`.
//! Add `-- --sample` to repeat the curved sheet for CPU sampling.

use exedra_mesh_ops::simplify::{SimplifyOptions, simplify_indexed};
use std::hint::black_box;
use std::time::{Duration, Instant};

fn sheet(side: u32, curved: bool) -> (Vec<[f32; 3]>, Vec<[u32; 3]>) {
    let stride = side + 1;
    let positions = (0..stride * stride)
        .map(|i| {
            let x = (i % stride) as f32;
            let y = (i / stride) as f32;
            let z = if curved {
                3.0 * (x * 0.1).sin() * (y * 0.17).cos()
            } else {
                0.0
            };
            [x, y, z]
        })
        .collect();
    let triangles = (0..side * side)
        .flat_map(|i| {
            let a = i % side + (i / side) * stride;
            [[a, a + 1, a + stride], [a + 1, a + 1 + stride, a + stride]]
        })
        .collect();
    (positions, triangles)
}

fn main() {
    let sample = std::env::args().any(|arg| arg == "--sample");
    for (side, curved) in [(50, false), (224, false), (224, true)] {
        let (positions, triangles) = sheet(side, curved);
        let options = SimplifyOptions::new(triangles.len() / 4);
        let run = || simplify_indexed(black_box(&positions), &triangles, &options).unwrap();
        let result = run();
        assert!(
            result.triangles.len() <= options.target_triangles,
            "sheet should reach the target"
        );
        assert_eq!(result, run(), "deterministic row and corner correspondence");
        for (row, corners) in result.triangles.iter().zip(&result.source_corners) {
            assert_eq!(
                *row,
                corners.map(|i| triangles[i / 3][i % 3]),
                "each output corner must index its source point"
            );
        }
        if sample && curved {
            let start = Instant::now();
            while start.elapsed() < Duration::from_secs(12) {
                black_box(run());
            }
        }
        let mut times = [Duration::ZERO; 5];
        for t in &mut times {
            let start = Instant::now();
            let _output = black_box(run());
            *t = start.elapsed();
        }
        times.sort_unstable();
        println!(
            "input={} curved={curved} output={} median={:?} work={:?}",
            triangles.len(),
            result.triangles.len(),
            times[2],
            result.stats
        );
    }
}
