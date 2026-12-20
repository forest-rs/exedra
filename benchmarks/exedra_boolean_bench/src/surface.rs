// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use exedra_mesh_ops::measure::{SurfaceIndex, surface_distance};
use std::hint::black_box;
use std::time::{Duration, Instant};

fn median<T>(mut run: impl FnMut() -> T) -> Duration {
    let mut times = [Duration::ZERO; 7];
    for elapsed in &mut times {
        let start = Instant::now();
        let result = black_box(run());
        *elapsed = start.elapsed();
        drop(result);
    }
    times.sort_unstable();
    times[3]
}

pub(super) fn run() {
    for (side, stacked) in [(16, false), (16, true), (100, false)] {
        let sheet = |z| {
            (0..side * side)
                .map(|i| {
                    let (x, y) = if stacked {
                        (0., 0.)
                    } else {
                        (2. * f64::from(i % side), 2. * f64::from(i / side))
                    };
                    [[x, y, z], [x + 1., y, z], [x, y + 1., z]]
                })
                .collect::<Vec<_>>()
        };
        let a = sheet(0.);
        let b = sheet(1.);
        let n = a.len();
        let build = || SurfaceIndex::new(&a).unwrap();
        let first = build();
        let second = SurfaceIndex::new(&b).unwrap();
        let distance = || first.distance(&second, n * n).unwrap();
        let inspect = || first.interior_intersections(n * n, 0).unwrap();
        let found = distance();
        let hits = inspect();
        assert_eq!(
            hits.coplanar_overlaps,
            if stacked { n * (n - 1) / 2 } else { 0 },
            "overlap count"
        );
        assert_eq!(found.distance, 1., "sheet separation");
        println!(
            "indexed n={n} stacked={stacked} build={:?} distance={:?} pairs={} inspect={:?} pairs={}",
            median(build),
            median(distance),
            found.pairs_examined,
            median(inspect),
            hits.pairs_examined
        );
        if side == 16 {
            let scan = || surface_distance(&a, &b, n * n).unwrap();
            let mut reference = scan();
            reference.pairs_examined = found.pairs_examined;
            assert_eq!(reference, found, "indexed witnesses");
            println!("exhaustive n={n} stacked={stacked} {:?}", median(scan));
        }
    }

    let grid = (0..50 * 50)
        .flat_map(|i| {
            let (x, y) = (f64::from(i % 50), f64::from(i / 50));
            let (a, b, c, d) = (
                [x, y, 0.],
                [x + 1., y, 0.],
                [x + 1., y + 1., 0.],
                [x, y + 1., 0.],
            );
            [[a, b, c], [c, d, a]]
        })
        .collect::<Vec<_>>();
    let index = SurfaceIndex::new(&grid).unwrap();
    let scan = || index.interior_intersections(usize::MAX, 0).unwrap();
    let facts = scan();
    assert_eq!(
        facts.crossings + facts.coplanar_overlaps,
        0,
        "grid interiors"
    );
    println!(
        "connected n={} inspect={:?} pairs={}",
        grid.len(),
        median(scan),
        facts.pairs_examined
    );
}

// A duplicate every hundredth quad. Compare one preview against scanning
// both versions with the original surface already indexed in both cases.
pub(super) fn polygons() {
    use exedra_mesh::PrepareParams;
    use exedra_mesh_ops::measure::PolygonSurface;
    let side = 100_i16;
    let points = (0..=side)
        .flat_map(|y| (0..=side).map(move |x| [f32::from(x), f32::from(y), 0.]))
        .collect::<Vec<_>>();
    let mut faces = (0..side * side)
        .map(|i| {
            let k = i + i / side;
            [k, k + 1, k + side + 2, k + side + 1].map(i32::from)
        })
        .collect::<Vec<_>>();
    let n = faces.len();
    for i in (0..n).step_by(100) {
        faces.push(faces[i]);
    }
    let params = PrepareParams::default();
    let build = || PolygonSurface::new(&points, &faces, &params).unwrap();
    let index = build();
    let preview = || {
        index
            .preview_removal(n..faces.len(), usize::MAX, 4)
            .unwrap()
    };
    let separate = || {
        let before = index.interior_intersections(usize::MAX, 4).unwrap();
        let after = PolygonSurface::new(&points, &faces[..n], &params)
            .unwrap()
            .interior_intersections(usize::MAX, 4)
            .unwrap();
        (before, after)
    };
    let check = preview();
    assert_eq!(
        check.before.coplanar_overlaps,
        2 * (faces.len() - n),
        "each duplicate adds two pieces"
    );
    assert_eq!(
        check.after.coplanar_overlaps + check.after.crossings,
        0,
        "the retained sheet is clean"
    );
    assert_eq!(
        (check.before, check.after),
        separate(),
        "predicted counts and evidence must match a fresh measurement"
    );
    if std::env::args().any(|arg| arg == "--sample") {
        let start = Instant::now();
        while start.elapsed() < Duration::from_secs(12) {
            black_box(preview());
        }
    }
    println!(
        "polygons n={} build={:?} preview={:?} separate={:?}",
        faces.len(),
        median(build),
        median(preview),
        median(separate)
    );
}
