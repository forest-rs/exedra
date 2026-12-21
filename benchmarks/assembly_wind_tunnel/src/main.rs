// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Executable wind-tunnel scenarios for assembly flattening at placement
//! scale.
//!
//! AS-1 places one compiled part (a subdivided icosphere standing in for a
//! vegetation asset) thousands of times under one frame and times assembly
//! construction and flattening in two representations: individual instances
//! (`mode=instances`) and one placement set (`mode=set`). Flattening uses the
//! default transformed-box bounds; `flatten_exact_ms` times exact per-vertex
//! bounds for comparison. Each mode asserts a deterministic flatten, and both
//! modes must agree on placed triangles and bounds, before timing.
//!
//! Run the quick profile (10k placements, the default):
//! `cargo run --release -p assembly_wind_tunnel -- --quick`
//!
//! Run the stress profile (100k placements):
//! `cargo run --release -p assembly_wind_tunnel -- --stress`

use std::hint::black_box;
use std::time::{Duration, Instant};

use exedra_assembly::{
    Assembly, BoundsPolicy, CompilePolicy, CompiledParts, FlattenOptions, PartCompiler, PartId,
    RenderList, flatten, flatten_with,
};
use exedra_constructive::ir::Placement3;
use exedra_mesh::Mesh;
use exedra_primitives::{IcosphereParams, icosphere};

mod clearance;
mod indexed_render;

fn main() {
    let stress = std::env::args().any(|arg| arg == "--stress");
    let placements = if stress { 100_000 } else { 10_000 };
    if std::env::args().any(|arg| arg == "--indexed-render") {
        indexed_render::run(stress);
    } else if std::env::args().any(|arg| arg == "--winding") {
        winding(placements);
    } else if std::env::args().any(|arg| arg == "--clearance") {
        clearance::run(placements);
    } else if std::env::args().any(|arg| arg == "--spatial") {
        clearance::spatial(placements);
    } else if std::env::args().any(|arg| arg == "--graph") {
        clearance::graph(placements);
    } else {
        run_as1(placements);
    }
}

/// A deterministic scatter: a square grid with keyed yaw.
fn scatter(count: usize) -> Vec<Placement3> {
    let side = (1..=count).find(|s| s * s >= count).unwrap_or(1);
    (0..count)
        .map(|i| {
            let (x, y) = ((i % side) as f64 * 7.0, (i / side) as f64 * 7.0);
            let yaw = (i as f64 * 2.399_963_229_728_653) % core::f64::consts::TAU;
            Placement3::rotate_z_then_translate(yaw, x, y, 0.0)
        })
        .collect()
}

fn tree_mesh() -> Mesh {
    icosphere(&IcosphereParams {
        radius: 3.0,
        subdivisions: 4,
    })
    .mesh
}

fn run_as1(count: usize) {
    let placements = scatter(count);
    // Mesh generation is not assembly work; build it before the timers.
    let mesh = tree_mesh();

    let started = Instant::now();
    let mut instances = Assembly::new();
    let part = instances
        .add_baked_part("tree", mesh.clone(), &[])
        .expect("baked part");
    let forest = instances
        .add_frame(None, "forest", Placement3::IDENTITY)
        .expect("frame");
    for (i, placement) in placements.iter().enumerate() {
        instances
            .add_instance(Some(forest), &format!("tree{i}"), part, *placement)
            .expect("instance");
    }
    let instances_build = started.elapsed();

    let started = Instant::now();
    let mut set = Assembly::new();
    let set_part = set.add_baked_part("tree", mesh, &[]).expect("baked part");
    let set_forest = set
        .add_frame(None, "forest", Placement3::IDENTITY)
        .expect("frame");
    set.add_placement_set(Some(set_forest), "trees", set_part, placements)
        .expect("placement set");
    let set_build = started.elapsed();

    let instance_list = report("instances", &instances, part, count, instances_build);
    let set_list = report("set", &set, set_part, count, set_build);
    assert_eq!(
        instance_list.triangle_count(),
        set_list.triangle_count(),
        "instances and a set place the same triangles"
    );
    assert_eq!(
        instance_list.bounds(),
        set_list.bounds(),
        "instances and a set have the same world bounds"
    );
}

fn report(
    mode: &str,
    assembly: &Assembly,
    part: PartId,
    count: usize,
    build: Duration,
) -> RenderList {
    let compiled = PartCompiler::new()
        .compile_parts(assembly, &CompilePolicy::default())
        .expect("compile");
    let vertices = compiled.part(part).expect("compiled").bodies[0]
        .tri
        .positions
        .len();

    // Determinism before timing.
    let first = flatten(assembly, &compiled);
    let second = flatten(assembly, &compiled);
    assert_eq!(
        first.placed_body_count(),
        count as u64,
        "every placement is flattened"
    );
    assert_eq!(first.bounds(), second.bounds(), "flatten is deterministic");
    assert_eq!(
        first.placed_body_count(),
        second.placed_body_count(),
        "flatten places the same bodies"
    );
    assert_eq!(
        first.triangle_count(),
        second.triangle_count(),
        "flatten places the same triangles"
    );
    assert!(
        first
            .items
            .iter()
            .zip(&second.items)
            .all(|(a, b)| a.path == b.path && a.world == b.world),
        "items flatten deterministically"
    );
    assert!(
        first
            .batches
            .iter()
            .zip(&second.batches)
            .all(|(a, b)| a.path == b.path && a.world == b.world),
        "batches flatten deterministically"
    );

    let flatten_time = best_of(3, || {
        black_box(flatten(black_box(assembly), black_box(&compiled)));
    });
    let exact_time = best_of(3, || {
        black_box(exact(black_box(assembly), black_box(&compiled)));
    });
    let bounds = first.bounds().expect("placed geometry");
    println!(
        "scenario=AS-1 mode={mode} placements={count} part_vertices={vertices} \
         build_ms={:.1} flatten_ms={:.1} flatten_exact_ms={:.1} \
         bounds_min={:?} bounds_max={:?}",
        ms(build),
        ms(flatten_time),
        ms(exact_time),
        bounds.min,
        bounds.max,
    );
    first
}

fn exact(assembly: &Assembly, compiled: &CompiledParts) -> RenderList {
    flatten_with(
        assembly,
        compiled,
        &FlattenOptions::default().with_bounds(BoundsPolicy::Exact),
    )
}

fn best_of(runs: usize, mut f: impl FnMut()) -> Duration {
    (0..runs)
        .map(|_| {
            let started = Instant::now();
            f();
            started.elapsed()
        })
        .min()
        .expect("at least one run")
}

fn ms(duration: Duration) -> f64 {
    duration.as_secs_f64() * 1000.0
}

// A reflected parent reverses each child's local parity.
fn winding(count: usize) {
    let mut mirror = Placement3::IDENTITY;
    mirror.rows[0][0] = -1.;
    let mut poses = scatter(count);
    for pose in poses.iter_mut().step_by(2) {
        *pose = *pose * mirror;
    }
    if std::env::args().any(|arg| arg == "--indexed") {
        indexed_winding(poses, mirror);
        return;
    }
    let mut assembly = Assembly::new();
    let part = assembly.add_baked_part("sphere", tree_mesh(), &[]).unwrap();
    let root = assembly.add_frame(None, "frame", mirror).unwrap();
    assembly
        .add_placement_set(Some(root), "copies", part, poses)
        .unwrap();
    let snapshot = PartCompiler::new()
        .compile_snapshot(&assembly, &CompilePolicy::default())
        .unwrap();
    let start = Instant::now();
    let survey = snapshot.inspect_winding(1_000_000);
    let local = start.elapsed();
    assert_eq!(survey.bodies().len(), 1, "one local assessment");
    let source = survey.bodies().next().unwrap();
    let shell = source.local.as_ref().unwrap();
    assert!(shell.flipped_faces.is_empty(), "source was already outward");
    assert!(
        survey
            .placements()
            .enumerate()
            .all(|(i, p)| { core::ptr::eq(p.source, source) && p.reflected == Some(i % 2 == 1) }),
        "composed world sign for each placement"
    );
    let scan = || {
        black_box(&survey)
            .placements()
            .filter(|p| p.reflected == Some(true))
            .count()
    };
    measure_scans(count, local, shell.pairs_examined, scan);
}

fn indexed_winding(poses: Vec<Placement3>, mirror: Placement3) {
    // Use the same sphere as AS-5, but hand the assembly signed buffers
    // with one reversed triangle. Fixture generation is outside the timers.
    let mesh = tree_mesh();
    let points = mesh
        .attrs()
        .dense(exedra_mesh::attr::VERTEX_POSITION)
        .unwrap()
        .slot_values();
    let counts = vec![3_i32; mesh.faces().count()];
    let mut corners: Vec<_> = mesh
        .faces()
        .flat_map(|f| mesh.face_loop(f))
        .map(|c| i32::try_from(mesh.to_vertex(c).unwrap().index()).unwrap())
        .collect();
    corners.swap(1, 2);
    let count = poses.len();
    let mut tree = Assembly::indexed();
    let start = Instant::now();
    let polygons = exedra_mesh::IndexedPolygons::new(points, &counts, &corners).unwrap();
    let validation = start.elapsed();
    let part = tree.add_indexed_part("sphere", polygons, &[]).unwrap();
    let frame = tree.add_frame(None, "frame", mirror).unwrap();
    if std::env::args().any(|arg| arg == "--instances") {
        for (i, pose) in poses.into_iter().enumerate() {
            tree.add_instance(Some(frame), &format!("copy{i}"), part, pose)
                .unwrap();
        }
    } else {
        tree.add_placement_set(Some(frame), "copies", part, poses)
            .unwrap();
    }
    let start = Instant::now();
    let result = tree.inspect_winding(1_000_000);
    let local = start.elapsed();
    assert_eq!(result.len(), 1, "inspect the shared indexed part once");
    let shell = result[&part].as_ref().unwrap();
    assert_eq!(
        shell.flipped_faces,
        [0],
        "identify only the reversed source face"
    );
    println!("indexed validation={validation:?}");
    measure_scans(count, local, shell.pairs_examined, || {
        let mut mirrored = 0;
        black_box(&tree).visit_placements(|p| {
            mirrored += usize::from(p.world.reverses_orientation() == Some(true));
        });
        mirrored
    });
}

fn measure_scans(count: usize, local: Duration, pairs: usize, scan: impl Fn() -> usize) {
    if std::env::args().any(|arg| arg == "--sample") {
        let start = Instant::now();
        while start.elapsed() < Duration::from_secs(12) {
            black_box(scan());
        }
    }
    let mut times = [Duration::ZERO; 9];
    for time in &mut times {
        let start = Instant::now();
        let mirrored = scan();
        *time = start.elapsed();
        assert_eq!(mirrored, count / 2, "one reflection per pair");
    }
    times.sort_unstable();
    println!(
        "count={count} local={local:?} pairs={} placement_median={:?}",
        pairs, times[4]
    );
}
