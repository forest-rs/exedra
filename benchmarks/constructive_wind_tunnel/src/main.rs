// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Executable wind-tunnel scenarios for constructive recipe evaluation:
//! CT-1 (evaluation + source-map lookups at scale), CT-2 (incremental
//! regeneration: a one-parameter edit re-tessellates exactly one body,
//! bit-identical to a full rebuild), and CT-3 (the gallery's direct
//! Boolean-plus-rounding card, timed by phase), and CT-4 (constructive
//! stretch exact rewrites versus the general imported-mesh path), and CT-5
//! (spherical corner triangle count, memory and rounding time), CT-6
//! (a through-drill with distinct body and cutter material slots), and CT-7
//! (a long polyline sweep).
//!
//! Run the quick profile (the default):
//! `cargo run --release -p constructive_wind_tunnel -- --quick`
//!
//! Run the formal stress profile:
//! `cargo run --release -p constructive_wind_tunnel -- --ct1-stress`
//!
//! Isolate the gallery fixture for profiling:
//! `cargo run --release -p constructive_wind_tunnel -- --gallery-stress`
//!
//! Keep the gallery fixture alive for an external sampling profiler:
//! `cargo run --release -p constructive_wind_tunnel -- --gallery-sample`
//!
//! Isolate constructive stretch:
//! `cargo run --release -p constructive_wind_tunnel -- --stretch`
//!
//! Isolate sweep framing and mesh construction:
//! `cargo run --release -p constructive_wind_tunnel -- --sweep`

use std::hint::black_box;
use std::time::{Duration, Instant};

use exedra_constructive::builders;
use exedra_constructive::cache::EvalCache;
use exedra_constructive::evaluate::{Evaluation, evaluate, evaluate_with_cache};
use exedra_constructive::ir::{
    CapMode, CsgOp, FramePolicy, Node, NodeKind, Path3, Placement3, Plane3, PrimitiveSpec, Recipe,
    RecipeBuilder, SectionLaw,
};
use exedra_constructive::tessellate::{EvalPolicy, tessellate_path_sweep, tessellate_primitive};
use exedra_mesh::{ExtractParams, FaceTriangulation, Mesh, MeshBuilder, NormalsSource};
use exedra_mesh_ops::boolean::{
    BooleanDiagnostics, BooleanOp, BooleanParams, BooleanScratch, BooleanStats, boolean_mesh,
};
use exedra_mesh_ops::round::{RoundPolicy, RoundStats, round_sharp_edges};
use exedra_testkit::trimesh_signature;

fn main() {
    let config = Config::from_args(std::env::args().skip(1));
    if config.materials_only {
        run_ct6(config.profile);
    } else if config.sweep_only {
        run_ct7(config.profile);
    } else if config.corners_only {
        run_ct5(config.profile);
    } else if config.stretch_only {
        run_ct4(config.profile);
    } else if config.gallery_only {
        run_ct3(config.profile);
    } else {
        run_ct1(config.profile);
        run_ct2(config.profile);
        run_ct3(config.profile);
        run_ct4(config.profile);
        run_ct5(config.profile);
        run_ct6(config.profile);
        run_ct7(config.profile);
    }
}

#[derive(Copy, Clone, Debug, Eq, PartialEq)]
struct Config {
    profile: Profile,
    gallery_only: bool,
    stretch_only: bool,
    corners_only: bool,
    materials_only: bool,
    sweep_only: bool,
}

#[derive(Copy, Clone, Debug, Eq, PartialEq)]
enum Profile {
    Quick,
    Stress,
    Sample,
}

impl Profile {
    const fn label(self) -> &'static str {
        match self {
            Self::Quick => "quick",
            Self::Stress => "stress",
            Self::Sample => "sample",
        }
    }

    /// Number of parameterized recipes per pass.
    const fn recipe_count(self) -> u32 {
        match self {
            Self::Quick => 64,
            Self::Stress | Self::Sample => 1024,
        }
    }

    const fn iterations(self) -> u32 {
        match self {
            Self::Quick => 4,
            Self::Stress | Self::Sample => 3,
        }
    }

    /// Body-node count for the CT-2 incremental scenario.
    const fn ct2_nodes(self) -> u32 {
        match self {
            Self::Quick => 100,
            Self::Stress | Self::Sample => 400,
        }
    }

    /// Iterations for the gallery-shaped Boolean and rounding phases. The
    /// stress count keeps each phase alive long enough for `sample` while the
    /// quick count remains suitable for local before/after measurements.
    const fn gallery_iterations(self) -> u32 {
        match self {
            Self::Quick => 8,
            Self::Stress => 32,
            // About one minute on the gallery fixture: long enough for an
            // external profiler to attach through a separate process and
            // collect steady-state stacks without changing the workload.
            Self::Sample => 4096,
        }
    }

    /// Cross-section resolution for the CT-4 general mesh case. The stress
    /// fixture intentionally reaches five-digit vertex counts so provenance
    /// lookup costs cannot hide behind the eight-vertex correctness fixture.
    const fn ct4_import_sides(self) -> u32 {
        match self {
            Self::Quick => 127,
            Self::Stress | Self::Sample => 8_191,
        }
    }

    /// The large stress mesh needs fewer repetitions than the exact cases to
    /// keep the wind tunnel practical under debug profilers.
    const fn ct4_mesh_iterations(self) -> u32 {
        match self {
            Self::Quick => 64,
            Self::Stress | Self::Sample => 4,
        }
    }
}

impl Config {
    fn from_args(args: impl Iterator<Item = String>) -> Self {
        let mut config = Self {
            profile: Profile::Quick,
            gallery_only: false,
            stretch_only: false,
            corners_only: false,
            materials_only: false,
            sweep_only: false,
        };
        for arg in args {
            match arg.as_str() {
                "--quick" => config.profile = Profile::Quick,
                "--ct1-stress" => config.profile = Profile::Stress,
                "--gallery" => config.gallery_only = true,
                "--gallery-stress" => {
                    config.profile = Profile::Stress;
                    config.gallery_only = true;
                }
                "--gallery-sample" => {
                    config.profile = Profile::Sample;
                    config.gallery_only = true;
                }
                "--stretch" => config.stretch_only = true,
                "--corners" => config.corners_only = true,
                "--materials" => config.materials_only = true,
                "--sweep" => config.sweep_only = true,
                "--materials-sample" => {
                    config.profile = Profile::Sample;
                    config.materials_only = true;
                }
                "--corners-sample" => {
                    config.profile = Profile::Sample;
                    config.corners_only = true;
                }
                "--stretch-stress" => {
                    config.profile = Profile::Stress;
                    config.stretch_only = true;
                }
                "--help" | "-h" => {
                    print_help();
                    std::process::exit(0);
                }
                _ => {
                    eprintln!("unknown argument: {arg}");
                    print_help();
                    std::process::exit(2);
                }
            }
        }
        config
    }
}

fn print_help() {
    eprintln!(
        "usage: constructive_wind_tunnel [--quick | --ct1-stress | --gallery | --gallery-stress | --gallery-sample | --stretch | --stretch-stress | --corners | --corners-sample | --materials | --materials-sample | --sweep]"
    );
}

/// Builds the `index`-th parameterized recipe: a rounded-profile extrusion
/// whose dimensions derive from the index (integer-derived, deterministic).
fn build_recipe(index: u32) -> Recipe {
    let width = 200.0 + f64::from(index % 17) * 10.0;
    let height = 120.0 + f64::from(index % 11) * 8.0;
    let radius = 8.0 + f64::from(index % 5) * 3.0;
    let depth = 400.0 + f64::from(index % 7) * 25.0;

    let mut b = RecipeBuilder::new();
    let profile = b.add_profile(
        builders::rounded_rect_from_corner(width, height, radius)
            .expect("wind-tunnel dimensions are valid"),
    );
    let node = b
        .add_node(NodeKind::Extrude {
            profile,
            placement: Placement3::translate(f64::from(index) * 300.0, 0.0, 0.0),
            height: depth,
            caps: CapMode::Both,
        })
        .expect("wind-tunnel extrude is valid");
    b.finish(node).expect("wind-tunnel recipe is valid")
}

/// One full pass: evaluate every recipe, fold signatures and counters.
fn run_pass(recipes: &[Recipe], policy: &EvalPolicy) -> PassResult {
    let mut signature = 0_u64;
    let mut faces = 0_u64;
    let mut map_bytes = 0_u64;
    let mut lookups = 0_u64;
    for recipe in recipes {
        let result: Evaluation = evaluate(recipe, policy).expect("wind-tunnel recipes evaluate");
        for placed in &result.bodies {
            let (tri, _) = placed.body.mesh.to_trimesh(&ExtractParams::default());
            let rotation = u32::try_from(faces % 63).expect("modulo 63 fits");
            signature ^= trimesh_signature(&tri).rotate_left(rotation);
            faces += placed.body.mesh.faces().count() as u64;
            // Exercise source-map lookups at scale: every face resolves
            // forward, and its feature resolves back to a face set that
            // contains it.
            for face in placed.body.mesh.faces() {
                let feature = placed
                    .body
                    .source_map
                    .face_feature(face)
                    .expect("every face is mapped");
                let reverse = placed.body.source_map.faces_for(feature);
                assert!(
                    reverse.iter().any(|&(_, i)| i == face.index()),
                    "reverse lookup must contain the face"
                );
                lookups += 2;
            }
        }
        map_bytes += result.report.counters.source_map_bytes;
    }
    PassResult {
        signature,
        faces,
        map_bytes,
        lookups,
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
struct PassResult {
    signature: u64,
    faces: u64,
    map_bytes: u64,
    lookups: u64,
}

fn run_ct1(profile: Profile) {
    let policy = EvalPolicy::default();
    let build_start = Instant::now();
    let recipes: Vec<Recipe> = (0..profile.recipe_count()).map(build_recipe).collect();
    let build_time = build_start.elapsed();

    // Determinism oracle before any timing: two full passes must agree bit
    // for bit (signatures fold every mesh).
    let first = run_pass(&recipes, &policy);
    let second = run_pass(&recipes, &policy);
    assert_eq!(first, second, "CT-1 determinism violated: passes disagree");

    let mut best = Duration::MAX;
    let mut total = Duration::ZERO;
    for _ in 0..profile.iterations() {
        let start = Instant::now();
        black_box(run_pass(&recipes, &policy));
        let elapsed = start.elapsed();
        best = best.min(elapsed);
        total += elapsed;
    }
    let avg = total / profile.iterations();

    println!(
        "scenario=CT-1 profile={} recipes={} faces={} lookups={} map_bytes={} \
         build_ns={} best_ns={} avg_ns={} signature={:016x}",
        profile.label(),
        profile.recipe_count(),
        first.faces,
        first.lookups,
        first.map_bytes,
        build_time.as_nanos(),
        best.as_nanos(),
        avg.as_nanos(),
        first.signature,
    );
}

/// Builds one recipe with `nodes` extrude bodies under a single group;
/// `edited` overrides the height of node `edit_index` when set.
fn build_ct2_recipe(nodes: u32, edit_index: u32, edited: Option<f64>) -> Recipe {
    let mut b = RecipeBuilder::new();
    let mut children = Vec::new();
    for i in 0..nodes {
        let width = 200.0 + f64::from(i % 17) * 10.0;
        let height = 120.0 + f64::from(i % 11) * 8.0;
        let radius = 8.0 + f64::from(i % 5) * 3.0;
        let mut depth = 400.0 + f64::from(i % 7) * 25.0;
        if i == edit_index
            && let Some(d) = edited
        {
            depth = d;
        }
        let profile = b.add_profile(
            builders::rounded_rect_from_corner(width, height, radius)
                .expect("wind-tunnel dimensions are valid"),
        );
        let node = b
            .add_node(NodeKind::Extrude {
                profile,
                placement: Placement3::translate(f64::from(i) * 300.0, 0.0, 0.0),
                height: depth,
                caps: CapMode::Both,
            })
            .expect("wind-tunnel extrude is valid");
        children.push(node);
    }
    let root = b
        .add_node(NodeKind::Group { children })
        .expect("wind-tunnel group is valid");
    b.finish(root).expect("wind-tunnel recipe is valid")
}

/// Folds every body's trimesh signature (extraction outside any timing).
fn fold_signature(evaluation: &Evaluation) -> u64 {
    let mut signature = 0_u64;
    for (index, placed) in evaluation.bodies.iter().enumerate() {
        let (tri, _) = placed.body.mesh.to_trimesh(&ExtractParams::default());
        let rotation = u32::try_from(index % 63).expect("modulo 63 fits");
        signature ^= trimesh_signature(&tri).rotate_left(rotation);
    }
    signature
}

/// CT-2: one-parameter edit on an N-body recipe re-tessellates exactly the
/// edited body, bit-identical to a full rebuild, and reports the speedup.
fn run_ct2(profile: Profile) {
    let policy = EvalPolicy::default();
    let nodes = profile.ct2_nodes();
    let edit_index = nodes / 2;
    let base = build_ct2_recipe(nodes, edit_index, None);
    let edited = build_ct2_recipe(nodes, edit_index, Some(555.0));

    // Determinism oracle before any timing: the warm (cached) evaluation
    // of the edited recipe must equal a cold full rebuild bit for bit,
    // twice over.
    let full = evaluate(&edited, &policy).expect("wind-tunnel recipes evaluate");
    let full_signature = fold_signature(&full);
    for round in 0..2 {
        let mut cache = EvalCache::with_capacity(4096);
        let cold =
            evaluate_with_cache(&base, &policy, &mut cache).expect("wind-tunnel recipes evaluate");
        assert_eq!(
            u64::from(cold.report.counters.tessellations),
            u64::from(nodes),
            "cold pass tessellates every body"
        );
        let warm = evaluate_with_cache(&edited, &policy, &mut cache)
            .expect("wind-tunnel recipes evaluate");
        assert_eq!(
            warm.report.counters.cache_misses, 1,
            "round {round}: exactly the edited node misses"
        );
        assert_eq!(
            warm.report.counters.tessellations, 1,
            "round {round}: exactly the edited node re-tessellates"
        );
        assert_eq!(
            u64::from(warm.report.counters.cache_hits),
            u64::from(nodes - 1),
            "round {round}: every other body reuses"
        );
        assert_eq!(
            fold_signature(&warm),
            full_signature,
            "round {round}: incremental output equals the full rebuild"
        );
    }

    // Timing: full rebuild of the edited recipe vs cached re-evaluation
    // with the pre-edit cache (re-primed untimed each iteration, since the
    // warm pass itself inserts the edited body).
    let mut cold_best = Duration::MAX;
    let mut warm_best = Duration::MAX;
    for _ in 0..profile.iterations() {
        let start = Instant::now();
        black_box(evaluate(&edited, &policy).expect("wind-tunnel recipes evaluate"));
        cold_best = cold_best.min(start.elapsed());

        let mut cache = EvalCache::with_capacity(4096);
        black_box(
            evaluate_with_cache(&base, &policy, &mut cache).expect("wind-tunnel recipes evaluate"),
        );
        let start = Instant::now();
        black_box(
            evaluate_with_cache(&edited, &policy, &mut cache)
                .expect("wind-tunnel recipes evaluate"),
        );
        warm_best = warm_best.min(start.elapsed());
    }
    #[expect(
        clippy::cast_precision_loss,
        reason = "nanosecond ratios for reporting only"
    )]
    let speedup = cold_best.as_nanos() as f64 / warm_best.as_nanos().max(1) as f64;

    println!(
        "scenario=CT-2 profile={} nodes={} edit_index={} cold_ns={} warm_ns={} \
         speedup={speedup:.1} warm_misses=1 signature={full_signature:016x}",
        profile.label(),
        nodes,
        edit_index,
        cold_best.as_nanos(),
        warm_best.as_nanos(),
    );
}

/// CT-3 operands mirror the gallery's rounded-drill card: a 4 × 4 × 1 slab
/// minus a 16-gon prism which passes through both caps. Keeping this fixture in
/// the benchmark crate lets profiling isolate the kernel phases without OBJ
/// formatting, filesystem I/O, or the gallery's other scenarios.
fn build_gallery_drill_operands() -> (Mesh, Mesh) {
    let mut slab = MeshBuilder::new();
    for position in [
        [0.0, 0.0, 0.0],
        [4.0, 0.0, 0.0],
        [4.0, 4.0, 0.0],
        [0.0, 4.0, 0.0],
        [0.0, 0.0, 1.0],
        [4.0, 0.0, 1.0],
        [4.0, 4.0, 1.0],
        [0.0, 4.0, 1.0],
    ] {
        slab.push_vertex(position);
    }
    for face in [
        [3_u32, 2, 1, 0],
        [4, 5, 6, 7],
        [0, 1, 5, 4],
        [1, 2, 6, 5],
        [2, 3, 7, 6],
        [3, 0, 4, 7],
    ] {
        slab.add_face(&face).expect("slab face is valid");
    }

    let sides = 16_u32;
    let mut drill = MeshBuilder::new();
    for z in [-1.0_f64, 2.0] {
        for side in 0..sides {
            let angle = core::f64::consts::TAU * f64::from(side) / f64::from(sides);
            let point = [2.0 + 0.8 * angle.cos(), 2.0 + 0.8 * angle.sin(), z];
            #[expect(
                clippy::cast_possible_truncation,
                reason = "the gallery fixture stores finite unit-scale f32 positions"
            )]
            drill.push_vertex([point[0] as f32, point[1] as f32, point[2] as f32]);
        }
    }
    let bottom: Vec<u32> = (0..sides).rev().collect();
    drill.add_face(&bottom).expect("drill bottom cap is valid");
    let top: Vec<u32> = (sides..2 * sides).collect();
    drill.add_face(&top).expect("drill top cap is valid");
    for side in 0..sides {
        let next = (side + 1) % sides;
        drill
            .add_face(&[side, next, sides + next, sides + side])
            .expect("drill wall is valid");
    }

    (
        slab.build().expect("slab is manifold").mesh,
        drill.build().expect("drill is manifold").mesh,
    )
}

/// The gallery's public constructive CSG card. Unlike the direct 16-sided
/// rounding fixture, this uses the default circle discretization and therefore
/// exercises the higher-resolution face-splitting path seen in the gallery
/// process sample.
fn build_gallery_csg_recipe(mixed_materials: bool) -> Recipe {
    let mut builder = RecipeBuilder::new();
    let block =
        builder.add_profile(builders::rect_from_corner(200.0, 100.0).expect("valid block profile"));
    let drill = builder.add_profile(builders::circle(30.0).expect("valid drill profile"));
    let panel = mixed_materials.then(|| builder.material_slot("panel"));
    let block = builder
        .add_node(Node {
            material: panel,
            ..Node::new(NodeKind::Extrude {
                profile: block,
                placement: Placement3::IDENTITY,
                height: 80.0,
                caps: CapMode::Both,
            })
        })
        .expect("valid block extrusion");
    let cut = mixed_materials.then(|| builder.material_slot("cut"));
    let drill = builder
        .add_node(Node {
            material: cut,
            ..Node::new(NodeKind::Extrude {
                profile: drill,
                placement: Placement3::translate(130.0, 50.0, -20.0),
                height: 120.0,
                caps: CapMode::Both,
            })
        })
        .expect("valid drill extrusion");
    let difference = builder
        .add_node(NodeKind::Csg {
            op: CsgOp::Difference,
            operands: vec![block, drill],
        })
        .expect("valid difference");
    let moved = builder
        .add_node(NodeKind::Transform {
            child: difference,
            xf: Placement3::rotate_z_then_translate(core::f64::consts::FRAC_PI_4, 50.0, 0.0, 0.0),
        })
        .expect("valid transform");
    builder.finish(moved).expect("valid gallery CSG recipe")
}

fn gallery_boolean(slab: &Mesh, drill: &Mesh) -> (Mesh, BooleanStats) {
    let mut scratch = BooleanScratch::new();
    let mut diagnostics = BooleanDiagnostics::default();
    let output = boolean_mesh(
        slab,
        drill,
        BooleanOp::Difference,
        BooleanParams::new(FaceTriangulation::Fan),
        &mut scratch,
        &mut diagnostics,
    )
    .expect("gallery drill Boolean succeeds");
    assert!(
        diagnostics.is_clean(),
        "gallery drill diagnostics: {:?}",
        diagnostics.entries()
    );
    (output.mesh, output.stats)
}

fn gallery_round(drilled: &Mesh) -> (Mesh, RoundStats) {
    let mut rounded = drilled.clone();
    let mut policy = RoundPolicy::fillet(0.3);
    policy.region = Some(9);
    let stats = round_sharp_edges(&mut rounded, &policy).expect("gallery drill rounds");
    (rounded, stats)
}

/// Times a complete phase, including destruction of its returned allocation.
/// Best and average are both reported: best is useful for before/after local
/// comparisons, while a large best/average gap exposes scheduler noise.
fn time_phase(iterations: u32, mut phase: impl FnMut()) -> (Duration, Duration) {
    let mut best = Duration::MAX;
    let mut total = Duration::ZERO;
    for _ in 0..iterations {
        let start = Instant::now();
        phase();
        let elapsed = start.elapsed();
        best = best.min(elapsed);
        total += elapsed;
    }
    (best, total / iterations)
}

/// CT-3: the gallery's direct Boolean-plus-rounding card, with Boolean,
/// rounding, and render extraction measured independently. Determinism and
/// deep validity are established before timing so performance work cannot
/// trade away topology, attributes, or orientation.
fn run_ct3(profile: Profile) {
    let policy = EvalPolicy::default();
    let recipe = build_gallery_csg_recipe(false);
    let evaluated_a = evaluate(&recipe, &policy).expect("gallery CSG evaluates");
    let evaluated_b = evaluate(&recipe, &policy).expect("gallery CSG evaluates");
    assert_eq!(
        fold_signature(&evaluated_a),
        fold_signature(&evaluated_b),
        "constructive CSG is deterministic"
    );
    assert!(
        evaluated_a
            .bodies
            .iter()
            .all(|body| body.body.mesh.validate_deep().is_empty()),
        "constructive CSG bodies are valid"
    );
    let constructive_signature = fold_signature(&evaluated_a);
    let constructive_faces: usize = evaluated_a
        .bodies
        .iter()
        .map(|body| body.body.mesh.faces().count())
        .sum();

    let (slab, drill) = build_gallery_drill_operands();
    let (drilled_a, boolean_stats_a) = gallery_boolean(&slab, &drill);
    let (drilled_b, boolean_stats_b) = gallery_boolean(&slab, &drill);
    assert_eq!(boolean_stats_a, boolean_stats_b, "Boolean stats are stable");
    assert!(
        drilled_a.validate_deep().is_empty(),
        "drilled mesh is valid"
    );
    let drilled_signature = fold_mesh_signature(&drilled_a);
    assert_eq!(
        drilled_signature,
        fold_mesh_signature(&drilled_b),
        "drilled mesh is deterministic"
    );

    let (rounded_a, round_stats_a) = gallery_round(&drilled_a);
    let (rounded_b, round_stats_b) = gallery_round(&drilled_a);
    assert_eq!(round_stats_a, round_stats_b, "rounding stats are stable");
    assert!(
        rounded_a.validate_deep().is_empty(),
        "rounded mesh is valid"
    );
    let rounded_signature = fold_mesh_signature(&rounded_a);
    assert_eq!(
        rounded_signature,
        fold_mesh_signature(&rounded_b),
        "rounded mesh is deterministic"
    );

    let iterations = profile.gallery_iterations();
    let (constructive_best, constructive_avg) = time_phase(iterations, || {
        black_box(evaluate(black_box(&recipe), black_box(&policy)).expect("gallery CSG evaluates"));
    });
    let (boolean_best, boolean_avg) = time_phase(iterations, || {
        black_box(gallery_boolean(black_box(&slab), black_box(&drill)));
    });
    let (round_best, round_avg) = time_phase(iterations, || {
        black_box(gallery_round(black_box(&drilled_a)));
    });
    let params = ExtractParams::default();
    let (extract_best, extract_avg) = time_phase(iterations, || {
        black_box(rounded_a.to_trimesh(black_box(&params)));
    });

    println!(
        "scenario=CT-3 profile={} iterations={} constructive_best_ns={} constructive_avg_ns={} \
         boolean_best_ns={} boolean_avg_ns={} \
         round_best_ns={} round_avg_ns={} extract_best_ns={} extract_avg_ns={} \
         constructive_faces={} drilled_faces={} rounded_faces={} segments={} seam_edges={} \
         strip_faces={} constructive_signature={constructive_signature:016x} \
         drilled_signature={drilled_signature:016x} rounded_signature={rounded_signature:016x}",
        profile.label(),
        iterations,
        constructive_best.as_nanos(),
        constructive_avg.as_nanos(),
        boolean_best.as_nanos(),
        boolean_avg.as_nanos(),
        round_best.as_nanos(),
        round_avg.as_nanos(),
        extract_best.as_nanos(),
        extract_avg.as_nanos(),
        constructive_faces,
        drilled_a.faces().count(),
        rounded_a.faces().count(),
        boolean_stats_a.segments,
        boolean_stats_a.seam_edges,
        round_stats_a.strip_faces,
    );
}

/// CT-7: a long, small-section polyline sweep. This keeps frame construction
/// visible next to mesh construction when changing sweep guide storage.
fn run_ct7(profile: Profile) {
    let section = builders::rect_centered(2.0, 1.0).expect("CT-7 profile is valid");
    let path = Path3::Polyline {
        points: (0..256)
            .map(|station| [0.0, 0.0, f64::from(station)])
            .collect(),
        frame: FramePolicy::RotationMinimizing,
    };
    let law = SectionLaw::IDENTITY;
    let placement = Placement3::IDENTITY;
    let policy = EvalPolicy::default();
    let build = || {
        tessellate_path_sweep(
            black_box(&section),
            black_box(&placement),
            black_box(&path),
            black_box(&law),
            CapMode::Both,
            None,
            black_box(&policy),
        )
        .expect("CT-7 sweep succeeds")
    };
    let body = build();
    assert!(
        body.mesh.validate_deep().is_empty(),
        "CT-7 sweep mesh is valid"
    );
    let faces = body.mesh.faces().count();
    let samples = match profile {
        Profile::Quick => 16,
        Profile::Stress | Profile::Sample => 64,
    };
    let sweeps_per_sample = 16;
    let (best, average) = time_phase(samples, || {
        for _ in 0..sweeps_per_sample {
            black_box(build());
        }
    });
    println!(
        "scenario=CT-7 profile={} samples={samples} sweeps_per_sample={sweeps_per_sample} best_ns_per_sweep={} avg_ns_per_sweep={} faces={faces}",
        profile.label(),
        best.as_nanos() / sweeps_per_sample,
        average.as_nanos() / sweeps_per_sample,
    );
}

fn fold_mesh_signature(mesh: &Mesh) -> u64 {
    let (triangles, _) = mesh.to_trimesh(&ExtractParams::default());
    trimesh_signature(&triangles)
}

fn build_ct4_exact_box() -> Recipe {
    let mut builder = RecipeBuilder::new();
    let child = builder
        .add_node(NodeKind::Primitive {
            spec: PrimitiveSpec::Box {
                size: [800.0, 450.0, 18.0],
            },
            placement: Placement3::IDENTITY,
        })
        .expect("CT-4 box is valid");
    let stretch = builder
        .add_node(NodeKind::Stretch {
            child,
            plane: Plane3 {
                normal: [1.0, 0.0, 0.0],
                distance: 350.0,
            },
            length: 125.0,
        })
        .expect("CT-4 stretch is valid");
    builder.finish(stretch).expect("CT-4 recipe is valid")
}

fn build_ct4_exact_extrude() -> Recipe {
    let mut builder = RecipeBuilder::new();
    let profile = builder.add_profile(
        builders::rounded_rect_from_corner(800.0, 450.0, 25.0).expect("CT-4 profile is valid"),
    );
    let child = builder
        .add_node(NodeKind::Extrude {
            profile,
            placement: Placement3::IDENTITY,
            height: 18.0,
            caps: CapMode::Both,
        })
        .expect("CT-4 extrude is valid");
    let stretch = builder
        .add_node(NodeKind::Stretch {
            child,
            plane: Plane3 {
                normal: [1.0, 0.0, 0.0],
                distance: 350.0,
            },
            length: 125.0,
        })
        .expect("CT-4 stretch is valid");
    builder.finish(stretch).expect("CT-4 recipe is valid")
}

fn build_ct4_import(sides: u32) -> Recipe {
    // A closed high-sided prism supplies a controllable vertex count while
    // keeping the stretch section topologically simple: two cap crossings
    // joined by two split wall faces. Odd side counts keep vertices off the
    // section plane without a tolerance-dependent offset.
    let mut mesh = MeshBuilder::new();
    for z in [0.0_f64, 18.0] {
        for side in 0..sides {
            let angle = core::f64::consts::TAU * f64::from(side) / f64::from(sides);
            #[expect(
                clippy::cast_possible_truncation,
                reason = "the finite CT-4 fixture intentionally crosses the f32 mesh boundary"
            )]
            let point = [
                (400.0 + 300.0 * angle.cos()) as f32,
                (225.0 + 150.0 * angle.sin()) as f32,
                z as f32,
            ];
            mesh.push_vertex(point);
        }
    }
    let bottom = (0..sides).rev().collect::<Vec<_>>();
    mesh.add_face(&bottom).expect("CT-4 bottom cap is valid");
    let top = (sides..2 * sides).collect::<Vec<_>>();
    mesh.add_face(&top).expect("CT-4 top cap is valid");
    for side in 0..sides {
        let next = (side + 1) % sides;
        mesh.add_face(&[side, next, sides + next, sides + side])
            .expect("CT-4 wall is valid");
    }
    let mesh = mesh.build().expect("CT-4 prism is manifold").mesh;
    let mut builder = RecipeBuilder::new();
    let import = builder.add_import(mesh).expect("CT-4 import is valid");
    let child = builder
        .add_node(NodeKind::MeshImport {
            import,
            placement: Placement3::IDENTITY,
        })
        .expect("CT-4 import node is valid");
    let stretch = builder
        .add_node(NodeKind::Stretch {
            child,
            plane: Plane3 {
                normal: [1.0, 0.0, 0.0],
                distance: 400.0,
            },
            length: 125.0,
        })
        .expect("CT-4 stretch is valid");
    builder.finish(stretch).expect("CT-4 recipe is valid")
}

/// CT-4 times the two algebraic shapes separately from the imported-mesh
/// fallback. Signatures and deep validity are established before timing so
/// later optimization cannot quietly exchange modeling fidelity for speed.
fn run_ct4(profile: Profile) {
    let policy = EvalPolicy::default();
    let box_recipe = build_ct4_exact_box();
    let extrude_recipe = build_ct4_exact_extrude();
    let import_sides = profile.ct4_import_sides();
    let import_recipe = build_ct4_import(import_sides);
    let recipes = [&box_recipe, &extrude_recipe, &import_recipe];
    let mut signatures = [0_u64; 3];
    let mut exact_nodes = [0_u32; 3];
    let mut mesh_nodes = [0_u32; 3];
    let mut split_faces = [0_u64; 3];
    let mut band_faces = [0_u64; 3];
    for (index, recipe) in recipes.into_iter().enumerate() {
        let first = evaluate(recipe, &policy).expect("CT-4 stretch evaluates");
        let second = evaluate(recipe, &policy).expect("CT-4 stretch evaluates");
        assert_eq!(first.bodies.len(), 1, "CT-4 stretch emits one body");
        assert!(
            first.bodies[0].body.mesh.validate_deep().is_empty(),
            "CT-4 stretch output remains deeply valid"
        );
        signatures[index] = fold_signature(&first);
        exact_nodes[index] = first.report.counters.stretch_exact;
        mesh_nodes[index] = first.report.counters.stretch_mesh;
        split_faces[index] = first.report.counters.stretch_faces_split;
        band_faces[index] = first.report.counters.stretch_band_faces;
        assert_eq!(
            signatures[index],
            fold_signature(&second),
            "CT-4 stretch output is deterministic"
        );
    }

    let exact_iterations = profile.recipe_count();
    let mesh_iterations = profile.ct4_mesh_iterations();
    let (box_best, box_avg) = time_phase(exact_iterations, || {
        black_box(evaluate(black_box(&box_recipe), black_box(&policy)).expect("box stretches"));
    });
    let (extrude_best, extrude_avg) = time_phase(exact_iterations, || {
        black_box(
            evaluate(black_box(&extrude_recipe), black_box(&policy)).expect("extrude stretches"),
        );
    });
    let (mesh_best, mesh_avg) = time_phase(mesh_iterations, || {
        black_box(evaluate(black_box(&import_recipe), black_box(&policy)).expect("mesh stretches"));
    });

    println!(
        "scenario=CT-4 profile={} exact_iterations={} mesh_iterations={} \
         import_vertices={} box_best_ns={} box_avg_ns={} \
         extrude_best_ns={} extrude_avg_ns={} mesh_best_ns={} mesh_avg_ns={} \
         box_exact={} extrude_exact={} mesh_general={} mesh_split_faces={} mesh_band_faces={} \
         box_signature={:016x} extrude_signature={:016x} mesh_signature={:016x}",
        profile.label(),
        exact_iterations,
        mesh_iterations,
        import_sides * 2,
        box_best.as_nanos(),
        box_avg.as_nanos(),
        extrude_best.as_nanos(),
        extrude_avg.as_nanos(),
        mesh_best.as_nanos(),
        mesh_avg.as_nanos(),
        exact_nodes[0],
        exact_nodes[1],
        mesh_nodes[2],
        split_faces[2],
        band_faces[2],
        signatures[0],
        signatures[1],
        signatures[2],
    );
}

/// CT-5 separates tessellation density from rounding and extraction cost.
fn run_ct5(profile: Profile) {
    for (shape, placement) in [
        ("rail", Placement3::IDENTITY),
        (
            "skewed",
            Placement3 {
                rows: [
                    [1.0, 0.25, 0.0, 0.0],
                    [0.0, 1.0, 0.0, 0.0],
                    [0.0, 0.0, 1.0, 0.0],
                ],
            },
        ),
    ] {
        let original = tessellate_primitive(
            PrimitiveSpec::Box {
                size: [0.09, 0.2, 2.0],
            },
            &placement,
            &EvalPolicy::default(),
        )
        .expect("CT-5 input")
        .mesh;
        for tolerance in [0.001, 0.0002, 0.00005, 0.00002] {
            let mut policy = RoundPolicy::fillet(0.006);
            policy.chord_tolerance = tolerance;
            let build = || {
                let mut mesh = original.clone();
                let stats = round_sharp_edges(&mut mesh, &policy).expect("CT-5 rounds");
                (mesh, stats)
            };
            let (mesh, stats) = build();
            let (repeat, repeat_stats) = build();
            let errors = mesh.validate_deep();
            assert!(errors.is_empty(), "CT-5 {shape}: {errors:?}");
            assert_eq!(stats, repeat_stats, "CT-5 rounding work must repeat");
            let signature = fold_mesh_signature(&mesh);
            assert_eq!(
                signature,
                fold_mesh_signature(&repeat),
                "CT-5 rounded geometry must repeat"
            );
            let params = ExtractParams {
                normals: NormalsSource::CustomOrDerived,
                ..ExtractParams::default()
            };
            let (render, _) = mesh.to_trimesh(&params);
            let render_signature = trimesh_signature(&render);
            assert_eq!(
                render_signature,
                trimesh_signature(&repeat.to_trimesh(&params).0),
                "CT-5 authored render normals must repeat"
            );
            let buffer_bytes = size_of_val(render.positions.as_slice())
                + size_of_val(render.normals.as_slice())
                + size_of_val(render.indices.as_slice());
            let iterations = profile.gallery_iterations();
            let (best, avg) = time_phase(iterations, || {
                black_box(build());
            });
            let (extract_best, extract_avg) = time_phase(iterations, || {
                black_box(mesh.to_trimesh(&params));
            });
            println!(
                "scenario=CT-5 shape={shape} tolerance={tolerance} iterations={iterations} patch_triangles={} triangles={} vertices={} render_bytes={buffer_bytes} round_best_ns={} round_avg_ns={} extract_best_ns={} extract_avg_ns={} signature={signature:016x} render_signature={render_signature:016x}",
                stats.patch_faces,
                render.indices.len() / 3,
                mesh.vertices().count(),
                best.as_nanos(),
                avg.as_nanos(),
                extract_best.as_nanos(),
                extract_avg.as_nanos()
            );
        }
    }
}

/// CT-6 measures the same through-drill with a distinct material on each operand.
fn run_ct6(profile: Profile) {
    let recipe = build_gallery_csg_recipe(true);
    let policy = EvalPolicy::default();
    let first = evaluate(&recipe, &policy).expect("mixed-material CSG evaluates");
    let second = evaluate(&recipe, &policy).expect("mixed-material CSG repeats");
    assert_eq!(first.bodies.len(), 1, "CT-6 emits one complete body");
    assert!(
        first.bodies[0].body.mesh.validate_deep().is_empty(),
        "CT-6 mesh must be deeply valid"
    );
    let signature = fold_signature(&first);
    assert_eq!(
        signature,
        fold_signature(&second),
        "CT-6 geometry must repeat"
    );
    let materials = |evaluation: &Evaluation| {
        let mut counts = [0_usize; 2];
        let mut signature = 14_695_981_039_346_656_037_u64;
        for placed in &evaluation.bodies {
            for face in placed.body.mesh.faces() {
                let slot = placed
                    .material_for_face(face)
                    .expect("every face has a slot");
                counts[slot.0 as usize] += 1;
                for value in [face.index(), slot.0] {
                    signature ^= u64::from(value);
                    signature = signature.wrapping_mul(1_099_511_628_211);
                }
            }
        }
        (signature, counts)
    };
    let (material_signature, counts) = materials(&first);
    assert!(
        counts.iter().all(|&count| count > 0),
        "both materials survive"
    );
    assert_eq!(
        (material_signature, counts),
        materials(&second),
        "CT-6 face material assignments must repeat"
    );
    let iterations = profile.gallery_iterations();
    let (best, avg) = time_phase(iterations, || {
        black_box(evaluate(black_box(&recipe), black_box(&policy)).expect("mixed-material CSG"));
    });
    println!(
        "scenario=CT-6 iterations={iterations} panel_faces={} cut_faces={} best_ns={} avg_ns={} signature={signature:016x} material_signature={material_signature:016x}",
        counts[0],
        counts[1],
        best.as_nanos(),
        avg.as_nanos()
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ct4_stretch_contract_is_deterministic_and_valid() {
        // CT-4 must keep both exact rewrite shapes and the imported-mesh
        // fallback alive; each path emits one deterministic, valid body.
        let policy = EvalPolicy::default();
        for recipe in [
            build_ct4_exact_box(),
            build_ct4_exact_extrude(),
            build_ct4_import(Profile::Quick.ct4_import_sides()),
        ] {
            let first = evaluate(&recipe, &policy).expect("stretch evaluates");
            let second = evaluate(&recipe, &policy).expect("stretch evaluates");
            assert_eq!(first.bodies.len(), 1);
            assert!(first.bodies[0].body.mesh.validate_deep().is_empty());
            assert_eq!(fold_signature(&first), fold_signature(&second));
        }
    }

    #[test]
    fn ct3_gallery_contract_is_deterministic_and_valid() {
        // The profiling fixtures must remain the gallery's two through-drill
        // paths: public constructive evaluation plus the direct Boolean mesh
        // used for rounding. Both must be deterministic and deeply valid.
        let recipe = build_gallery_csg_recipe(false);
        let policy = EvalPolicy::default();
        let evaluated_a = evaluate(&recipe, &policy).expect("evaluates");
        let evaluated_b = evaluate(&recipe, &policy).expect("evaluates");
        assert_eq!(fold_signature(&evaluated_a), fold_signature(&evaluated_b));
        assert!(
            evaluated_a
                .bodies
                .iter()
                .all(|body| body.body.mesh.validate_deep().is_empty())
        );

        let (slab, drill) = build_gallery_drill_operands();
        let (drilled_a, boolean_a) = gallery_boolean(&slab, &drill);
        let (drilled_b, boolean_b) = gallery_boolean(&slab, &drill);
        assert_eq!(boolean_a, boolean_b);
        assert!(boolean_a.segments > 0);
        assert!(boolean_a.seam_edges > 0);
        assert!(drilled_a.validate_deep().is_empty());
        assert_eq!(
            fold_mesh_signature(&drilled_a),
            fold_mesh_signature(&drilled_b)
        );

        let (rounded_a, round_a) = gallery_round(&drilled_a);
        let (rounded_b, round_b) = gallery_round(&drilled_a);
        assert_eq!(round_a, round_b);
        assert!(round_a.strip_faces > 0);
        assert!(rounded_a.validate_deep().is_empty());
        assert_eq!(
            fold_mesh_signature(&rounded_a),
            fold_mesh_signature(&rounded_b)
        );
    }

    #[test]
    fn ct2_incremental_contract() {
        // CI-sized CT-2: the assertions, not the timing.
        assert_eq!(Profile::Quick.ct2_nodes(), 100);
        assert_eq!(Profile::Stress.ct2_nodes(), 400);
        let policy = EvalPolicy::default();
        let nodes = 12_u32;
        let base = build_ct2_recipe(nodes, 6, None);
        let edited = build_ct2_recipe(nodes, 6, Some(555.0));
        let mut cache = EvalCache::new();
        let cold = evaluate_with_cache(&base, &policy, &mut cache).expect("evaluates");
        assert_eq!(
            u64::from(cold.report.counters.tessellations),
            u64::from(nodes)
        );
        let warm = evaluate_with_cache(&edited, &policy, &mut cache).expect("evaluates");
        assert_eq!(warm.report.counters.cache_misses, 1);
        assert_eq!(warm.report.counters.tessellations, 1);
        let full = evaluate(&edited, &policy).expect("evaluates");
        assert_eq!(
            fold_signature(&warm),
            fold_signature(&full),
            "incremental equals full rebuild"
        );
    }

    #[test]
    fn quick_profile_contract() {
        // Pin the profile contract like WT-1 does.
        assert_eq!(Profile::Quick.recipe_count(), 64);
        assert_eq!(Profile::Stress.recipe_count(), 1024);
        assert_eq!(Profile::Sample.gallery_iterations(), 4096);
        let recipes: Vec<Recipe> = (0..4).map(build_recipe).collect();
        let policy = EvalPolicy::default();
        let a = run_pass(&recipes, &policy);
        let b = run_pass(&recipes, &policy);
        assert_eq!(a, b, "pass determinism");
        // Every recipe evaluates to valid geometry.
        for recipe in &recipes {
            let result = evaluate(recipe, &policy).expect("evaluates");
            for placed in &result.bodies {
                assert!(placed.body.mesh.validate_deep().is_empty());
            }
        }
    }
}
