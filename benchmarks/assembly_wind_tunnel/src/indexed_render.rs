// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use exedra_assembly::Assembly;
use exedra_constructive::ir::Placement3;
use exedra_mesh::{IndexedPolygons, PolygonAttribute, PrepareParams};
use std::{
    hint::black_box,
    time::{Duration, Instant},
};

pub(super) fn run(stress: bool) {
    let side = if stress { 384_i32 } else { 128 };
    let stride = side + 1;
    let points: Vec<_> = (0..stride * stride)
        .map(|i| [(i % stride) as f32, (i / stride) as f32, 0.])
        .collect();
    let indices: Vec<_> = (0..side * side)
        .flat_map(|i| {
            let a = i + i / side;
            [a, a + 1, a + stride + 1, a + stride]
        })
        .collect();
    let counts = vec![4_i32; indices.len() / 4];
    let normals = vec![[0., 0., 1.]; points.len()];
    let values: Vec<_> = points.iter().map(|&[x, y, _]| [x, y]).collect();
    let seams: Vec<_> = (0..side * side * 4).map(|i| i % 4).collect();
    let mut scene = Assembly::indexed();
    let polygons = IndexedPolygons::new(&points, &counts, &indices).unwrap();
    let part = scene.add_indexed_part("panel", polygons, &[]).unwrap();
    scene
        .add_placement_set(None, "copies", part, vec![Placement3::IDENTITY; 100])
        .unwrap();
    let start = Instant::now();
    let plans =
        scene.map_placed_parts(|p| p.polygons().triangulate(&PrepareParams::default()).unwrap());
    let preparation = start.elapsed();
    assert_eq!(plans.len(), 1, "one triangulation across all copies");
    let plan = &plans[&part];
    let tiled = std::env::args().any(|arg| arg == "--seams");
    let uv = PolygonAttribute::IndexedCorner {
        values: if tiled {
            &[[0., 0.], [1., 0.], [1., 1.], [0., 1.]]
        } else {
            &values
        },
        indices: if tiled { &seams } else { &indices },
    };
    let extract = || {
        black_box(plan)
            .to_trimesh(PolygonAttribute::Vertex(&normals), Some(uv), &[])
            .unwrap()
    };
    let mesh = extract();
    assert_eq!(
        mesh.positions.len(),
        if tiled { indices.len() } else { points.len() },
        "only authored seams split positions"
    );
    assert_eq!(
        mesh.indices.len(),
        counts.len() * 6,
        "two triangles per quad"
    );
    for (source, emitted) in plan.triangles().zip(mesh.indices.as_chunks::<3>().0) {
        for (&c, &v) in source.corners.iter().zip(emitted) {
            assert_eq!(
                points[indices[c] as usize], mesh.positions[v as usize],
                "source correspondence"
            );
        }
    }
    if std::env::args().any(|arg| arg == "--sample") {
        let start = Instant::now();
        while start.elapsed() < Duration::from_secs(12) {
            black_box(extract());
        }
    }
    let mut times = [Duration::ZERO; 9];
    for time in &mut times {
        let start = Instant::now();
        let result = extract();
        *time = start.elapsed();
        black_box(result);
    }
    times.sort_unstable();
    println!(
        "faces={} vertices={} tiled={tiled} preparation={preparation:?} extraction_median={:?}",
        counts.len(),
        mesh.positions.len(),
        times[4]
    );
}
