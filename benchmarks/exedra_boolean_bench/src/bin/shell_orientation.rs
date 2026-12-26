// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Measure winding recovery and contact checks on round and thin triangles.

use exedra_mesh_ops::measure::orient_indexed_shell;
use exedra_primitives::{IcosphereParams, icosphere};
use std::time::{Duration, Instant};

fn main() {
    hemisphere();
    capped_prism();
}

fn hemisphere() {
    let mesh = icosphere(&IcosphereParams {
        radius: 1.,
        subdivisions: 5,
    })
    .mesh;
    let vertices: Vec<_> = mesh.vertices().collect();
    let points: Vec<_> = vertices
        .iter()
        .map(|&v| *mesh.vertex_position(v).unwrap())
        .collect();
    let mut faces: Vec<_> = mesh
        .faces()
        .map(|f| {
            let mut corners = mesh.face_loop(f).map(|c| {
                let v = mesh.to_vertex(c).unwrap();
                i32::try_from(vertices.binary_search(&v).unwrap()).unwrap()
            });
            [(); 3].map(|()| corners.next().unwrap())
        })
        .collect();
    let mut expected = Vec::new();
    for (face, t) in faces.iter_mut().enumerate() {
        if t.iter().map(|&v| points[v as usize][2]).sum::<f32>() < 0. {
            t.swap(1, 2);
            expected.push(face);
        }
    }
    let run = || orient_indexed_shell(&points, &faces, 1_000_000).unwrap();
    let mut times = [Duration::ZERO; 5];
    for time in &mut times {
        let start = Instant::now();
        let result = run();
        *time = start.elapsed();
        assert_eq!(
            result.flipped_faces, expected,
            "only the reversed hemisphere should change"
        );
        assert!(
            (4.18..4.19).contains(&result.volume),
            "near the unit sphere volume"
        );
    }
    times.sort_unstable();
    let result = run();
    println!(
        "faces={} flips={} pairs={} volume={} median={:?}",
        faces.len(),
        expected.len(),
        result.pairs_examined,
        result.volume,
        times[2]
    );
}

// Every triangle on a cap shares the same rim vertex, so the spatial
// index has to consider all pairs even on a perfectly regular polygon.
fn capped_prism() {
    const N: u32 = 1024;
    let mut points = Vec::new();
    for z in [0., 1.] {
        for i in 0..N {
            let (y, x) = (std::f32::consts::TAU * i as f32 / N as f32).sin_cos();
            points.push([x, y, z]);
        }
    }
    let mut faces = Vec::new();
    for i in 0..N {
        let j = (i + 1) % N;
        faces.extend([[i, j, j + N], [i, j + N, i + N]]);
        if i != 0 && j != 0 {
            faces.extend([[0, j, i], [N, N + i, N + j]]);
        }
    }
    let mut times = [Duration::ZERO; 5];
    let mut pairs = 0;
    for time in &mut times {
        let start = Instant::now();
        let result = orient_indexed_shell(&points, &faces, 4_000_000).unwrap();
        *time = start.elapsed();
        assert!(
            result.flipped_faces.is_empty(),
            "the prism already faces outward"
        );
        assert!(
            (result.volume - std::f64::consts::PI).abs() < 0.0001,
            "near the unit cylinder volume"
        );
        pairs = result.pairs_examined;
    }
    times.sort_unstable();
    println!(
        "prism faces={} pairs={pairs} median={:?}",
        faces.len(),
        times[2]
    );
}
