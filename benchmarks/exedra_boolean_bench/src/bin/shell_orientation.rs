// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Recover the outward winding of a shell with one reversed hemisphere.

use exedra_mesh_ops::measure::orient_indexed_shell;
use exedra_primitives::{IcosphereParams, icosphere};
use std::time::{Duration, Instant};

fn main() {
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
