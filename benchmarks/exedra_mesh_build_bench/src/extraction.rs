// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Compare complete topology extraction passes on the same face selections.
//! Both paths emit signed indices and source rows. Timing includes scratch
//! setup and output destruction. Partitioning and attribute gathering are
//! outside the timed region.

use std::hash::{DefaultHasher, Hash, Hasher};
use std::hint::black_box;
use std::time::{Duration, Instant};

use exedra_mesh::{FaceCompactor, PartitionIndices, partition_faces};

pub(super) fn cases(counts: &[u32]) {
    println!("case            implementation     faces   components       min    median       max");
    for &count in counts {
        let count = i32::try_from(count).expect("benchmark count fits i32");
        assert!(
            (2..=1_000_000).contains(&count),
            "extraction benchmark counts must be in 2..=1,000,000"
        );
        for (name, stride, strip) in [
            ("islands", 3, 0),
            ("mixed", 3, count / 2),
            ("sparse", 64, 0),
            ("sparse-mixed", 64, count / 2),
        ] {
            let islands = (count - strip) / 2;
            let faces: Vec<[i32; 3]> = (0..strip)
                .map(|i| [i + 1, i + 2, i + 3])
                .chain((0..2).flat_map(|pass| {
                    (0..islands).map(move |i| {
                        let start = strip + 3 + i * stride;
                        if pass == 0 {
                            [0, start, start + 1]
                        } else {
                            [start + 1, start, start + 2]
                        }
                    })
                }))
                .collect();
            let vertex_count =
                usize::try_from(strip + 3 + islands * stride).expect("benchmark vertex count");
            let partition = partition_faces(&faces, PartitionIndices::Original(vertex_count))
                .expect("valid benchmark faces");
            let selections: Vec<_> = partition.components().collect();
            let topology = Topology {
                counts: vec![3; faces.len()],
                indices: faces.as_flattened(),
                vertex_count,
            };
            let verify = |extract: fn(&Topology<'_>, &[&[usize]], &mut Observer<'_>)| {
                let mut hash = DefaultHasher::new();
                extract(&topology, &selections, &mut |indices, rows, faces| {
                    indices.hash(&mut hash);
                    rows.hash(&mut hash);
                    faces.hash(&mut hash);
                });
                hash.finish()
            };
            assert_eq!(verify(baseline), verify(compactor), "{name} output");
            let mut observe = |indices: &[i32], rows: &[usize], faces: &[usize]| {
                black_box((indices, rows, faces));
            };
            measure(
                name,
                "signed-dense",
                topology.counts.len(),
                selections.len(),
                || baseline(&topology, &selections, &mut observe),
            );
            measure(
                name,
                "compactor-i32",
                topology.counts.len(),
                selections.len(),
                || {
                    compactor(&topology, &selections, &mut observe);
                },
            );
        }
    }
}

struct Topology<'a> {
    counts: Vec<usize>,
    indices: &'a [i32],
    vertex_count: usize,
}

type Observer<'a> = dyn FnMut(&[i32], &[usize], &[usize]) + 'a;

fn baseline(topology: &Topology<'_>, selections: &[&[usize]], observe: &mut Observer<'_>) {
    let mut offsets = Vec::with_capacity(topology.counts.len() + 1);
    offsets.push(0_usize);
    let mut end = 0;
    for &count in &topology.counts {
        end += count;
        offsets.push(end);
    }
    let mut map = vec![-1; topology.vertex_count];
    let mut rows = Vec::new();
    for &faces in selections {
        let mut indices = Vec::with_capacity(faces.iter().map(|&f| topology.counts[f]).sum());
        for &face in faces {
            for &index in &topology.indices[offsets[face]..offsets[face + 1]] {
                let row = index.cast_unsigned() as usize;
                let local = &mut map[row];
                if *local == -1 {
                    *local = i32::try_from(rows.len()).expect("benchmark local index");
                    rows.push(row);
                }
                indices.push(*local);
            }
        }
        observe(&indices, &rows, faces);
        for row in rows.drain(..) {
            map[row] = -1;
        }
    }
}

fn compactor(topology: &Topology<'_>, selections: &[&[usize]], observe: &mut Observer<'_>) {
    let mut compactor = FaceCompactor::new(
        topology.indices,
        topology.counts.iter().copied(),
        topology.vertex_count,
    )
    .expect("valid benchmark topology");
    for &faces in selections {
        let output = compactor.compact(faces).expect("valid selected faces");
        let rows = output.source_vertices();
        let source_faces = output.source_faces();
        // Local IDs from an i32 source fit in i32. Include the conversion in
        // the timed pass so both implementations return the same layout.
        let indices: Vec<_> = output
            .into_indices()
            .into_iter()
            .map(u32::cast_signed)
            .collect();
        observe(&indices, rows, source_faces);
    }
}

fn measure(case: &str, name: &str, faces: usize, components: usize, mut run: impl FnMut()) {
    run();
    let mut durations = [Duration::ZERO; 11];
    for time in &mut durations {
        let start = Instant::now();
        run();
        *time = start.elapsed();
    }
    durations.sort_unstable();
    println!(
        "{case:<15} {name:<14} {faces:>9} {components:>12} {:>8.3}ms {:>8.3}ms {:>8.3}ms",
        durations[0].as_secs_f64() * 1_000.0,
        durations[5].as_secs_f64() * 1_000.0,
        durations[10].as_secs_f64() * 1_000.0,
    );
}
