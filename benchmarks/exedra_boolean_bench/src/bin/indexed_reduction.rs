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
    if std::env::args().any(|arg| arg == "--uv") {
        uv_quality();
        return;
    }
    if std::env::args().any(|arg| arg == "--quality") {
        quality();
        return;
    }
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

// Reduce one skin of a thin part. Keep the back skin fixed. Measuring
// each skin against its own source avoids matching the opposite side
// when a coarse approximation passes through the wall.
fn quality() {
    use exedra_mesh::{PartitionIndices, partition_faces};
    use exedra_mesh_ops::measure::SurfaceIndex;
    use std::num::NonZeroU16;
    let side = 32;
    let (mut positions, front) = sheet(side, true);
    let offset = u32::try_from(positions.len()).unwrap();
    let back: Vec<_> = positions
        .iter()
        .map(|&[x, y, z]| [x, y, z - 0.025])
        .collect();
    positions.extend(back);
    let mut source = front.clone();
    source.extend(
        front
            .iter()
            .map(|&[a, b, c]| [a + offset, c + offset, b + offset]),
    );
    let locked: Vec<_> = (offset..2 * offset).collect();
    // A second UV chart begins at the material boundary. Each source
    // corner addresses a chart-specific value even on the shared seam.
    let regions: Vec<_> = (0..source.len())
        .map(|i| u32::from(i / 2 % side as usize >= (side / 2) as usize))
        .collect();
    let index = |rows: &[[u32; 3]]| {
        SurfaceIndex::from_owned(
            rows.iter()
                .map(|t| t.map(|v| positions[v as usize].map(f64::from)))
                .collect(),
        )
        .unwrap()
    };
    let original = index(&front);
    let mut accepted_reduction = false;
    let mut refused_crossing = false;
    for keep in [100, 90, 75, 50, 25] {
        let mut options = SimplifyOptions::new(front.len() + front.len() * keep / 100);
        options.locked_vertices = &locked;
        options.triangle_regions = Some(&regions);
        let reduced = simplify_indexed(&positions, &source, &options).unwrap();
        let split = reduced.source_faces.partition_point(|&i| i < front.len());
        assert_eq!(
            &reduced.triangles[split..],
            &source[front.len()..],
            "fixed back skin"
        );
        let components = partition_faces(
            &reduced.triangles,
            PartitionIndices::Original(positions.len()),
        )
        .unwrap();
        assert_eq!(components.components().len(), 2, "both skins must survive");
        for (row, corners) in reduced.source_corners.iter().enumerate() {
            let region = regions[reduced.source_faces[row]];
            for (i, &corner) in corners.iter().enumerate() {
                let uv = (regions[corner / 3], source[corner / 3][corner % 3]);
                assert_eq!(
                    uv,
                    (region, reduced.triangles[row][i]),
                    "UV chart and source point"
                );
            }
        }
        let changed = index(&reduced.triangles[..split]);
        let error = original
            .sampled_deviation(&changed, NonZeroU16::new(3).unwrap(), 5_000_000)
            .unwrap();
        let hits = index(&reduced.triangles)
            .interior_intersections(500_000, 1)
            .unwrap();
        let accepted_here =
            error.maximum() <= 0.02 && hits.crossings == 0 && hits.coplanar_overlaps == 0;
        if keep == 100 {
            assert!(accepted_here, "the input must start clean");
        }
        accepted_reduction |= accepted_here && split < front.len();
        let example = hits.examples.first().map(|h| {
            [
                reduced.source_faces[h.first],
                reduced.source_faces[h.second],
            ]
        });
        if let Some(pair) = example {
            options.max_intersection_pairs = Some(500_000);
            let guarded = simplify_indexed(&positions, &source, &options);
            assert!(
                matches!(guarded,Err(exedra_mesh_ops::simplify::SimplifyError::Intersection { source_faces,.. }) if source_faces==pair),
                "the checked reduction must identify the same original faces"
            );
            refused_crossing |= hits.crossings > 0;
        }
        println!(
            "front={split} forward={:.6} reverse={:.6} crossings={} overlaps={} source_pair={example:?} accepted={accepted_here}",
            error.forward.distance, error.reverse.distance, hits.crossings, hits.coplanar_overlaps
        );
    }
    assert!(
        accepted_reduction && refused_crossing,
        "exercise both outcomes of the quality check"
    );
}

// A shear preserves the orientation of each source grid cell. After a
// collapse the new edges can cut across the bend in texture space.
fn uv_quality() {
    use exedra_mesh_ops::uv::quality::{IndexedUvError, UvQualityIssue, UvTriangleMetrics};
    let (points, faces) = sheet(224, true);
    let uv: Vec<_> = points
        .iter()
        .rev()
        .map(|&[x, y, _]| [x / 224., (y + 10. * (x * 0.45).sin()) / 224.])
        .collect();
    let indices: Vec<_> = faces
        .iter()
        .flatten()
        .map(|&v| i32::try_from(uv.len() - 1 - v as usize).unwrap())
        .collect();
    let maps = [exedra_mesh_ops::simplify::ProtectedUv::IndexedI32(
        &uv, &indices,
    )];
    for (keep, protected) in [
        (100, false),
        (50, false),
        (50, true),
        (25, false),
        (25, true),
    ] {
        let mut options = SimplifyOptions::new(faces.len() * keep / 100);
        if protected {
            options.protected_uvs = &maps;
        }
        let result = simplify_indexed(&points, &faces, &options).unwrap();
        let scan = || {
            let mut mirrored = 0;
            let mut collapsed = 0;
            let mut worst = 0.0_f64;
            for (&vertices, corners) in result.triangles.iter().zip(&result.source_corners) {
                let rows = corners.map(|i| indices[i]);
                let m = match UvTriangleMetrics::from_indexed(
                    &points, vertices, &uv, rows, [2048; 2],
                ) {
                    Ok(m) => m,
                    Err(IndexedUvError::Measurement(UvQualityIssue::DegenerateUv)) => {
                        collapsed += 1;
                        continue;
                    }
                    Err(e) => panic!("unexpected UV refusal: {e}"),
                };
                mirrored += usize::from(m.mirrored);
                worst = worst.max(m.anisotropy);
            }
            (mirrored, collapsed, worst)
        };
        let (mirrored, collapsed, worst) = scan();
        if keep == 100 || protected {
            assert_eq!(
                (mirrored, collapsed),
                (0, 0),
                "input and protected output must have positive UV orientation"
            );
        }
        let mut times = [Duration::ZERO; 9];
        for t in &mut times {
            let start = Instant::now();
            let measured = black_box(scan());
            *t = start.elapsed();
            assert_eq!(measured, (mirrored, collapsed, worst), "repeatable scan");
        }
        times.sort_unstable();
        println!(
            "protected={protected} rejected={} triangles={} mirrored={mirrored} collapsed={collapsed} max_anisotropy={worst:.3} median={:?}",
            result.stats.uv_rejections,
            result.triangles.len(),
            times[4]
        );
    }
}
