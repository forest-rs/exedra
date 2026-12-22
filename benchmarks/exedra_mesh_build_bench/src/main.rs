// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Scaling benchmark for half-edge mesh construction from many open patches.
//!
//! Foliage-style inputs merge tens of thousands of disconnected quads into one
//! mesh, so every edge is an open boundary edge. Boundary stitching and
//! position welding must stay near-linear in that edge and vertex count.
//!
//! The normal cases start with indexed positions and loops and end with one
//! normal per source corner. The builder baseline includes topology creation
//! and gathering the half-edge results back into source order.
//!
//! Run with:
//! `cargo run --release -p exedra_mesh_build_bench`
//!
//! Pass face counts to override the default `10000 100000` sweep, e.g.
//! `cargo run --release -p exedra_mesh_build_bench -- 1000 10000`.
//! Pass `--extract` before the counts to benchmark component extraction alone.

use std::hint::black_box;
use std::time::{Duration, Instant};

use exedra_mesh::{
    BuildParams, FaceRemoval, Mesh, MeshBuilder, PartitionIndices, PositionIndexer, PrepareParams,
    duplicate_faces, indexed_face_quality, indexed_mesh_facts, inspect_indexed_edges,
    partition_faces, prepare_indexed_polygons, repair_indexed_winding, weld_positions,
};

mod extraction;
mod normals;
mod weld;

fn main() {
    let mut args = std::env::args().skip(1).peekable();
    let extraction_only = args.next_if(|arg| arg == "--extract").is_some();
    let mut counts = args
        .map(|arg| {
            arg.parse::<u32>().unwrap_or_else(|_| {
                eprintln!("face counts must be positive integers, got {arg}");
                std::process::exit(2);
            })
        })
        .collect::<Vec<_>>();
    if counts.is_empty() {
        counts = vec![10_000, 100_000];
    }
    if extraction_only {
        extraction::cases(&counts);
        return;
    }

    println!("scenario                         faces  boundary_edges      time");
    for &faces in &counts {
        let quads = faces / 2;
        let leaves = Leaves::new(quads);
        let boundary_edges = quads as usize * 4;

        report("builder_quads", quads as usize, boundary_edges, || {
            let mut builder = MeshBuilder::new();
            for position in &leaves.positions {
                builder.push_vertex(*position);
            }
            for quad in &leaves.quads {
                builder.add_face(quad).expect("leaf quad is valid");
            }
            builder.build().expect("leaf quads build").mesh
        });
        report(
            "indexed_triangles",
            leaves.triangles.len(),
            boundary_edges,
            || {
                Mesh::from_indexed_triangles(
                    &leaves.positions,
                    &leaves.triangles,
                    &BuildParams::default(),
                )
                .expect("leaf triangles build")
            },
        );
        report(
            "indexed_triangles_welded",
            leaves.unwelded_triangles.len(),
            boundary_edges,
            || {
                Mesh::from_indexed_triangles(
                    &leaves.unwelded_positions,
                    &leaves.unwelded_triangles,
                    &BuildParams {
                        weld_tolerance: Some(1.0e-5),
                    },
                )
                .expect("welded leaf triangles build")
            },
        );
    }

    println!("operation        workload     inputs    outputs     median");
    for count in counts {
        preparation_cases(count);
        partition_cases(count);
        normals::cases(count);
        quality_cases(count);
        removal_cases(count as usize);
        winding_cases(count);
        contact_cases(count);
        weld::cases(count, |case, points, tolerance| {
            measure(
                "weld",
                case,
                points.len(),
                || {
                    weld_positions(black_box(points), tolerance)
                        .expect("finite benchmark positions")
                },
                |w| w.positions().len(),
            );
            measure(
                "weld_stream",
                case,
                points.len(),
                || {
                    let mut stream = PositionIndexer::new(tolerance).unwrap();
                    let indices: Vec<_> = black_box(points)
                        .iter()
                        .map(|&p| stream.insert(p).unwrap())
                        .collect();
                    (stream.into_positions(), indices)
                },
                |(points, _)| points.len(),
            );
        });
    }
}

fn quad_sheet(side: u32) -> Vec<[u32; 4]> {
    let stride = side + 1;
    (0..side * side)
        .map(|i| {
            let v = i + i / side;
            [v, v + 1, v + stride + 1, v + stride]
        })
        .collect()
}

fn contact_cases(count: u32) {
    let side = count.isqrt();
    if side == 0 {
        return;
    }
    let analyze = |case, input: &[[u32; 4]], vertices, expected, degree, copies| {
        let report = inspect_indexed_edges(input, PartitionIndices::Original(vertices))
            .expect("valid indices");
        measure(
            "split_fans",
            case,
            input.len(),
            || report.split_vertex_fans().expect("unambiguous edge uses"),
            |result| {
                assert_eq!(result.indices.len(), 4 * input.len(), "{case} corner count");
                assert_eq!(
                    result.appended_sources.len(),
                    copies,
                    "{case} appended rows"
                );
                for (&index, &source) in result.indices.iter().zip(input.as_flattened()) {
                    let original = if (index as usize) < vertices {
                        index
                    } else {
                        result.appended_sources[index as usize - vertices]
                    };
                    assert_eq!(source, original, "{case} vertex correspondence");
                }
                copies
            },
        );
        let edges = report.counts().boundary;
        measure(
            "boundary_paths",
            case,
            input.len(),
            || report.boundary_paths(),
            |result| {
                assert_eq!(result.paths().len(), expected, "{case} path count");
                let mut total = 0;
                for path in result.paths() {
                    assert_eq!(path.start.degree, degree, "{case} start degree");
                    assert_eq!(path.end.degree, degree, "{case} end degree");
                    total += path.uses.len();
                }
                assert_eq!(total, edges, "{case} edge coverage");
                expected
            },
        );
    };
    let mut faces = quad_sheet(side);
    analyze("sheet", &faces, ((side + 1) * (side + 1)) as usize, 1, 2, 0);
    for (i, face) in faces.iter_mut().enumerate() {
        let i = 4 * u32::try_from(i).expect("quad index fits u32");
        *face = [i, i + 1, i + 2, i + 3];
    }
    let vertices = 4 * faces.len();
    analyze("islands", &faces, vertices, faces.len(), 2, 0);
    for face in &mut faces {
        face[0] = 0;
    }
    analyze(
        "point",
        &faces,
        vertices,
        faces.len(),
        2 * faces.len(),
        faces.len() - 1,
    );
    for index in faces.as_flattened_mut() {
        *index = index.checked_mul(16).expect("sparse index fits u32");
    }
    analyze(
        "sparse",
        &faces,
        vertices * 16,
        faces.len(),
        2 * faces.len(),
        faces.len() - 1,
    );
}

fn removal_cases(count: usize) {
    let counts = vec![3_i32; count];
    for (case, step) in [("sparse", 1_000), ("alternate", 2), ("all", 1)] {
        let removed = (0..count).step_by(step);
        measure(
            "face_removal",
            case,
            count,
            || FaceRemoval::new(black_box(&counts), count * 3, removed.clone()).unwrap(),
            |plan| {
                let retained = count - removed.len();
                assert_eq!(plan.face_count(), retained, "{case} retained faces");
                assert_eq!(plan.corner_count(), retained * 3, "{case} retained corners");
                plan.retained_ranges().len()
            },
        );
    }
}

fn quality_cases(count: u32) {
    let side = count.isqrt();
    let stride = side + 1;
    let faces = quad_sheet(side);
    for (case, height) in [("sheet", 1.0), ("narrow", 1.0 / 1024.0), ("flat_line", 0.0)] {
        let points: Vec<_> = (0..stride * stride)
            .map(|i| [(i % stride) as f32, (i / stride) as f32 * height, 0.0])
            .collect();
        measure(
            "face_quality",
            case,
            faces.len(),
            || {
                indexed_face_quality(black_box(&points), &faces)
                    .filter(|q| black_box(q.as_ref().unwrap()).compactness() < 0.01)
                    .count()
            },
            |&count| {
                assert_eq!(
                    count,
                    if case == "sheet" { 0 } else { faces.len() },
                    "{case} selection"
                );
                count
            },
        );
    }
}

fn winding_cases(count: u32) {
    let side = count.isqrt();
    let stride = side + 1;
    let mut faces = quad_sheet(side);
    let bench = |case: &str, faces: &[[u32; 4]], expected| {
        measure(
            "winding",
            case,
            faces.len(),
            || repair_indexed_winding(faces, (stride * stride) as usize).expect("orientable sheet"),
            |result| {
                let flips = result.flipped_faces().len();
                assert_eq!(flips, expected, "{case} winding correction");
                flips
            },
        );
    };
    measure(
        "edge_survey",
        "sheet",
        faces.len(),
        || {
            inspect_indexed_edges(
                &faces,
                PartitionIndices::Original((stride * stride) as usize),
            )
            .expect("valid sheet")
            .counts()
        },
        |counts| {
            assert_eq!(counts.boundary, 4 * side as usize, "sheet perimeter");
            assert_eq!(
                counts.opposite + counts.boundary,
                (2 * side * stride) as usize,
                "sheet edge count"
            );
            counts.boundary
        },
    );
    bench("sheet", &faces, 0);
    for face in faces.iter_mut().skip(1).step_by(3) {
        face[1..].reverse();
    }
    let expected = (faces.len() + 1) / 3;
    bench("mixed", &faces, expected);
    let indices = PartitionIndices::Original((stride * stride) as usize);
    let analyze = |case, input: &[[u32; 4]], groups, flips, expected_splits| {
        // Measure reuse separately from collecting and sorting the survey.
        let report = inspect_indexed_edges(input, indices).expect("valid indices");
        measure(
            "patches",
            case,
            input.len(),
            || report.winding_patches(),
            |result| {
                assert_eq!(result.patches().len(), groups, "{case} patch count");
                let found: usize = result
                    .patches()
                    .map(|p| p.flipped_faces.expect("consistent patch").len())
                    .sum();
                assert_eq!(found, flips, "{case} patch reversals");
                groups
            },
        );
        measure(
            "vertex_fans",
            case,
            input.len(),
            || report.vertex_fans(),
            |result| {
                let mut split = 0;
                let mut corners = 0;
                for vertex in result.vertices() {
                    split += usize::from(vertex.fans().len() > 1);
                    corners += vertex.fans().map(<[_]>::len).sum::<usize>();
                }
                assert_eq!(corners, 4 * input.len(), "{case} corner coverage");
                assert_eq!(split, expected_splits, "{case} split labels");
                split
            },
        );
    };
    let duplicates = |case: &str, input: &[[u32; 4]], copies| {
        measure(
            "mesh_facts",
            case,
            input.len(),
            || {
                indexed_mesh_facts(
                    input,
                    PartitionIndices::Original((stride * stride) as usize),
                )
                .unwrap()
            },
            |facts| {
                assert_eq!(
                    facts.winding_flips,
                    if copies == 0 { expected } else { 0 },
                    "{case} winding flips"
                );
                assert_eq!(facts.conflicting_patches, 0, "{case} winding conflicts");
                assert_eq!(facts.duplicate_faces, copies, "{case} full duplicate count");
                assert_eq!(
                    facts.split_vertices,
                    if copies == 0 { 0 } else { 4 },
                    "{case} split labels"
                );
                facts.corners
            },
        );
        measure(
            "duplicate_faces",
            case,
            input.len(),
            || {
                duplicate_faces(
                    input,
                    PartitionIndices::Original((stride * stride) as usize),
                )
                .unwrap()
            },
            |found| {
                assert_eq!(found.len(), copies, "{case} duplicate count");
                for hit in found {
                    assert_eq!(hit.first.face, 0, "{case} duplicate first face");
                    assert_eq!(
                        hit.first.corner,
                        hit.face % 4,
                        "{case} duplicate corner alignment"
                    );
                    assert_eq!(
                        hit.reversed,
                        hit.face % 2 == 1,
                        "{case} duplicate direction"
                    );
                }
                found.len()
            },
        );
    };
    duplicates("mixed", &faces, 0);
    analyze("mixed", &faces, 1, expected, 0);
    if faces.len() >= 3 {
        faces.fill([0, 1, 2, 3]);
        analyze("stacked", &faces, faces.len(), 0, 4);
        for (i, face) in faces.iter_mut().enumerate() {
            face.rotate_left(i % 4);
            if i % 2 == 1 {
                face[1..].reverse();
            }
        }
        duplicates("stacked", &faces, faces.len() - 1);
    }
    measure(
        "edge_survey",
        "repeated",
        faces.len(),
        || {
            inspect_indexed_edges(
                core::iter::repeat_n([0_i32, 1, 2, 3], faces.len()),
                PartitionIndices::Original(4),
            )
            .expect("valid labels")
            .counts()
        },
        |counts| {
            assert_eq!(
                counts.non_manifold,
                if faces.len() > 2 { 4 } else { 0 },
                "four shared edges on stacked quads"
            );
            counts.non_manifold
        },
    );
}

fn preparation_cases(count: u32) {
    let leaves = Leaves::new(count / 2);
    let bench = |case: &str, width: usize| {
        measure(
            "prepare",
            case,
            leaves.quads.len(),
            || {
                prepare_indexed_polygons(
                    &leaves.positions,
                    leaves.quads.iter().map(|face| &face[..width]),
                    &PrepareParams::default(),
                )
                .expect("planar polygons")
            },
            |result| {
                let output = result.triangles.len();
                assert_eq!(
                    output,
                    leaves.quads.len() * (width - 2),
                    "{case} triangle count"
                );
                output
            },
        );
    };
    bench("triangles", 3);
    bench("quads", 4);
}

fn partition_cases(count: u32) {
    let leaves = Leaves::new(count / 2);
    let weld = weld_positions(&leaves.unwelded_positions, 1.0e-5).expect("finite positions");
    let islands = leaves.triangles.len() / 2;
    let bench = |case: &str, faces: &[[u32; 3]], indices, expected| {
        measure(
            "partition",
            case,
            faces.len(),
            || partition_faces(black_box(faces), indices).expect("valid loops"),
            |p| {
                let count = p.components().len();
                assert_eq!(count, expected, "{case} component count");
                count
            },
        );
    };
    bench(
        "islands",
        &leaves.triangles,
        PartitionIndices::Original(leaves.positions.len()),
        islands,
    );
    bench(
        "remapped",
        &leaves.unwelded_triangles,
        PartitionIndices::Remapped(weld.remap()),
        islands,
    );
    let mut triangles: Vec<_> = (0..count).map(|i| [i, i + 1, i + 2]).collect();
    let indices = PartitionIndices::Original(count as usize + 2);
    let connected = usize::from(count > 0);
    bench("strip", &triangles, indices, connected);
    triangles.fill([0, 1, 2]);
    bench("repeated", &triangles, indices, connected);
}

// One warmup followed by eleven timed calls, excluding input generation,
// result inspection and destruction. Check stable output sizes at every run.
fn measure<T>(
    operation: &str,
    case: &str,
    inputs: usize,
    run: impl Fn() -> T,
    size: impl Fn(&T) -> usize,
) {
    let outputs = size(&run());
    let mut samples = [Duration::ZERO; 11];
    for sample in &mut samples {
        let start = Instant::now();
        let result = black_box(run());
        *sample = start.elapsed();
        assert_eq!(size(&result), outputs, "{operation} {case} output count");
    }
    samples.sort_unstable();
    println!(
        "{operation:<16} {case:<10} {inputs:>8} {outputs:>10} {:>10}",
        format_duration(samples[5])
    );
}

fn report(label: &str, faces: usize, boundary_edges: usize, build: impl Fn() -> Mesh) {
    let start = Instant::now();
    let mesh = black_box(build());
    let elapsed = start.elapsed();
    assert_eq!(mesh.faces().count(), faces, "{label} face count");
    println!(
        "{label:<28} {faces:>9} {boundary_edges:>15} {:>9}",
        format_duration(elapsed)
    );
}

fn format_duration(duration: Duration) -> String {
    let millis = duration.as_secs_f64() * 1.0e3;
    if millis >= 1.0e3 {
        format!("{:.2}s", millis / 1.0e3)
    } else {
        format!("{millis:.2}ms")
    }
}

/// Disconnected leaf cards scattered on a jittered lattice.
struct Leaves {
    positions: Vec<[f32; 3]>,
    quads: Vec<[u32; 4]>,
    triangles: Vec<[u32; 3]>,
    /// One position per triangle corner, so welding restores the shared quad
    /// diagonal.
    unwelded_positions: Vec<[f32; 3]>,
    unwelded_triangles: Vec<[u32; 3]>,
}

impl Leaves {
    fn new(count: u32) -> Self {
        let side = (1..).find(|side: &u32| side.pow(3) >= count).unwrap_or(1);
        let mut positions = Vec::with_capacity(count as usize * 4);
        let mut quads = Vec::with_capacity(count as usize);
        let mut triangles = Vec::with_capacity(count as usize * 2);
        let mut state = 0x9e37_79b9_u32;
        for leaf in 0..count {
            let cell = [leaf % side, (leaf / side) % side, leaf / (side * side)];
            let origin = cell.map(|axis| axis as f32 * 1.5);
            let tilt = next_unit(&mut state) * 0.4;
            let base = leaf * 4;
            positions.push(origin);
            positions.push([origin[0] + 1.0, origin[1], origin[2] + tilt]);
            positions.push([origin[0] + 1.0, origin[1] + 1.0, origin[2] + tilt]);
            positions.push([origin[0], origin[1] + 1.0, origin[2]]);
            quads.push([base, base + 1, base + 2, base + 3]);
            triangles.push([base, base + 1, base + 2]);
            triangles.push([base, base + 2, base + 3]);
        }
        let mut unwelded_positions = Vec::with_capacity(triangles.len() * 3);
        let mut unwelded_triangles = Vec::with_capacity(triangles.len());
        for triangle in &triangles {
            let base = u32::try_from(unwelded_positions.len()).expect("benchmark fits u32");
            unwelded_positions.extend(triangle.map(|index| positions[index as usize]));
            unwelded_triangles.push([base, base + 1, base + 2]);
        }
        Self {
            positions,
            quads,
            triangles,
            unwelded_positions,
            unwelded_triangles,
        }
    }
}

fn next_unit(state: &mut u32) -> f32 {
    *state ^= *state << 13;
    *state ^= *state >> 17;
    *state ^= *state << 5;
    (*state >> 8) as f32 / (1_u32 << 24) as f32
}
