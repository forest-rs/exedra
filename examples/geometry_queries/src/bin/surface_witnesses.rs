// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Measure two triangle surfaces in one model frame and check both witnesses.

use std::hint::black_box;
use std::time::{Duration, Instant};

use exedra::mesh_ops::measure::{SurfaceDistanceError, TriangleRelation, surface_distance};

type Triangle = [[f64; 3]; 3];

fn unit_box(z: f64) -> [Triangle; 12] {
    let points = [
        [0., 0., z],
        [1., 0., z],
        [1., 1., z],
        [0., 1., z],
        [0., 0., z + 1.],
        [1., 0., z + 1.],
        [1., 1., z + 1.],
        [0., 1., z + 1.],
    ];
    [
        [0, 2, 1],
        [0, 3, 2],
        [4, 5, 6],
        [4, 6, 7],
        [0, 1, 5],
        [0, 5, 4],
        [1, 2, 6],
        [1, 6, 5],
        [2, 3, 7],
        [2, 7, 6],
        [3, 0, 4],
        [3, 4, 7],
    ]
    .map(|face| face.map(|index| points[index]))
}

fn main() -> Result<(), SurfaceDistanceError> {
    let lower = unit_box(-1.);
    let upper = unit_box(1e-6);
    // A preview budget cannot produce a minimum, so explicitly retry the
    // complete pair count for these small inputs.
    assert_eq!(
        surface_distance(&lower, &upper, 100),
        Err(SurfaceDistanceError::PairLimit { required: 144 }),
        "budget must cover every pair"
    );
    let query = || surface_distance(black_box(&lower), black_box(&upper), 144);
    let result = query()?;
    assert_eq!(result.relation, TriangleRelation::Separated, "analytic gap");
    assert!((result.distance - 1e-6).abs() < 1e-15, "gap in model units");
    assert_eq!(result.pairs_examined, 144, "full Cartesian product");
    for (label, rows, witness) in [
        ("lower", &lower, result.first),
        ("upper", &upper, result.second),
    ] {
        let triangle = rows[witness.triangle];
        for axis in 0..3 {
            let coordinate: f64 = (0..3)
                .map(|k| triangle[k][axis] * witness.barycentric[k])
                .sum();
            assert!(
                (coordinate - witness.point[axis]).abs() < 1e-14,
                "witness reconstruction"
            );
        }
        println!(
            "box={label} row={} support={:?} point={:?} weights={:?}",
            witness.triangle, witness.support, witness.point, witness.barycentric
        );
    }
    let flush = surface_distance(&lower, &unit_box(0.), 144)?;
    assert_eq!(
        flush.relation,
        TriangleRelation::CoplanarOverlap,
        "flush faces share area"
    );
    assert_eq!(flush.distance, 0., "closed gap");
    println!(
        "distance={} pairs={} flush={:?}",
        result.distance, result.pairs_examined, flush.relation
    );

    if std::env::args().any(|arg| arg == "--sample") {
        let start = Instant::now();
        while start.elapsed() < Duration::from_secs(10) {
            black_box(query()?);
        }
    }
    if std::env::args().any(|arg| arg == "--timing") {
        let mut samples = [Duration::ZERO; 11];
        for sample in &mut samples {
            let start = Instant::now();
            for _ in 0..100 {
                black_box(query()?);
            }
            *sample = start.elapsed() / 100;
        }
        samples.sort_unstable();
        println!("median_query_ns={}", samples[5].as_nanos());
    }
    Ok(())
}
