// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Scaling benchmark for staged mesh Booleans.
//!
//! Two overlapping icospheres, the second rotated and offset so the
//! intersection curve crosses faces at general angles, are combined at
//! increasing subdivision. A second scenario studs one icosphere with many
//! small spheres, so the cut splits into many short curves and patches.
//! On these well-shaped operands every stage of `boolean_mesh` stays
//! near-linear in the operand size plus the cut, so the time per operand
//! triangle stays roughly flat down the sweep. A third scenario cuts a
//! bipyramid through its apex, whose valence grows with the level, to track
//! how far such high-valence cuts fall from linear.
//!
//! Run with:
//! `cargo run --release -p exedra_boolean_bench`
//!
//! Pass subdivision levels to override the default `3 4 5 6` sweep (level `n`
//! has `20 * 4^n` triangles per operand), and `--reps N` to change the timed
//! repetitions, e.g.
//! `cargo run --release -p exedra_boolean_bench -- 7 8 --reps 3`. Pass
//! `--scenario NAME` (repeatable) to run only `icosphere_pair`,
//! `studded_icosphere` or `fan_bipyramid`.

use std::hint::black_box;
use std::time::{Duration, Instant};

use exedra_mesh::op::set_vertex_position;
use exedra_mesh::{BuildParams, FaceTriangulation, Mesh};
use exedra_mesh_ops::boolean::{
    BooleanDiagnostics, BooleanError, BooleanOp, BooleanOutput, BooleanParams, BooleanScratch,
    boolean_mesh,
};
use exedra_primitives::{IcosphereParams, icosphere};

mod surface;

fn main() {
    if std::env::args().nth(1).as_deref() == Some("--polygon-removal") {
        surface::polygons();
        return;
    }
    if std::env::args().nth(1).as_deref() == Some("--surface") {
        surface::run();
        return;
    }
    if std::env::args().nth(1).as_deref() == Some("--deviation") {
        surface::deviation();
        return;
    }
    let config = Config::from_args(std::env::args().skip(1));
    for &subdivisions in &config.subdivisions {
        if config.selects("icosphere_pair") {
            let pair = Scenario::icosphere_pair(subdivisions);
            for op in [
                BooleanOp::Union,
                BooleanOp::Intersection,
                BooleanOp::Difference,
            ] {
                run(&pair, op, config.reps);
            }
        }
        if config.selects("studded_icosphere") {
            run(
                &Scenario::studded_icosphere(subdivisions),
                BooleanOp::Difference,
                config.reps,
            );
        }
        if config.selects("fan_bipyramid") {
            run(
                &Scenario::fan_bipyramid(subdivisions),
                BooleanOp::Difference,
                config.reps,
            );
        }
    }
}

struct Config {
    subdivisions: Vec<u32>,
    reps: usize,
    scenarios: Vec<String>,
}

impl Config {
    fn from_args(mut args: impl Iterator<Item = String>) -> Self {
        let mut config = Self {
            subdivisions: Vec::new(),
            reps: 5,
            scenarios: Vec::new(),
        };
        while let Some(arg) = args.next() {
            match arg.as_str() {
                "--reps" => {
                    config.reps = args
                        .next()
                        .and_then(|value| value.parse().ok())
                        .filter(|&reps| reps > 0)
                        .unwrap_or_else(|| usage("--reps takes a positive count"));
                }
                "--scenario" => config.scenarios.push(
                    args.next()
                        .unwrap_or_else(|| usage("--scenario takes a scenario name")),
                ),
                "--help" | "-h" => usage(""),
                level => config.subdivisions.push(
                    level
                        .parse()
                        .ok()
                        .filter(|&level| level <= 9)
                        .unwrap_or_else(|| usage(&format!("unknown argument: {level}"))),
                ),
            }
        }
        if config.subdivisions.is_empty() {
            config.subdivisions = vec![3, 4, 5, 6];
        }
        config
    }

    /// Whether `--scenario` left `name` in the run (all run by default).
    fn selects(&self, name: &str) -> bool {
        self.scenarios.is_empty() || self.scenarios.iter().any(|selected| selected == name)
    }
}

fn usage(error: &str) -> ! {
    if !error.is_empty() {
        eprintln!("{error}");
    }
    println!(
        "exedra_boolean_bench [LEVEL ...] [--reps N] [--scenario NAME ...]\n\n  LEVEL            icosphere subdivision (0..=9), default 3 4 5 6\n  --reps N         timed repetitions per operation, default 5\n  --scenario NAME  run only icosphere_pair, studded_icosphere or\n                   fan_bipyramid (repeatable), default all\n"
    );
    std::process::exit(if error.is_empty() { 0 } else { 2 });
}

/// A fixed operand pair at one subdivision level.
struct Scenario {
    name: &'static str,
    subdivisions: u32,
    a: Mesh,
    b: Mesh,
}

impl Scenario {
    /// A unit icosphere and a rotated, offset copy: one long cut curve.
    fn icosphere_pair(subdivisions: u32) -> Self {
        let a = unit_icosphere(subdivisions);
        let b = rotated_and_offset(&a, [0.3, 0.7, 0.11], [0.53, 0.31, 0.17]);
        Self {
            name: "icosphere_pair",
            subdivisions,
            a,
            b,
        }
    }

    /// A unit icosphere studded with `5 * 4^(level - 3)` small spheres on a
    /// Fibonacci lattice, each straddling its surface: many short cuts and
    /// one patch per stud on each side.
    fn studded_icosphere(subdivisions: u32) -> Self {
        let a = unit_icosphere(subdivisions);
        let count = 5 * 4_usize.pow(subdivisions.saturating_sub(3));
        let stud = unit_icosphere(2);
        let stud_vertices: Vec<_> = stud.vertices().collect();
        let stud_triangles: Vec<[u32; 3]> = stud
            .faces()
            .map(|face| {
                let mut corners = stud.face_loop(face).map(|corner| {
                    let vertex = stud.to_vertex(corner).expect("live corner");
                    let index = stud_vertices.binary_search(&vertex).expect("live vertex");
                    u32::try_from(index).expect("small stud")
                });
                [(); 3].map(|()| corners.next().expect("triangle corner"))
            })
            .collect();
        let radius = 0.6 / (count as f64).sqrt();
        let golden = core::f64::consts::PI * (3.0 - 5.0_f64.sqrt());
        let mut positions = Vec::new();
        let mut triangles = Vec::new();
        for index in 0..count {
            let y = 1.0 - 2.0 * (index as f64 + 0.5) / count as f64;
            let ring = (1.0 - y * y).sqrt();
            let (sin, cos) = (golden * index as f64).sin_cos();
            let center = [ring * cos, y, ring * sin];
            let base = u32::try_from(positions.len()).expect("stud vertices fit u32");
            for &vertex in &stud_vertices {
                let p = stud.vertex_position(vertex).expect("live vertex");
                #[expect(
                    clippy::cast_possible_truncation,
                    reason = "operands store f32 positions"
                )]
                positions.push(std::array::from_fn(|axis| {
                    (center[axis] + radius * f64::from(p[axis])) as f32
                }));
            }
            triangles.extend(stud_triangles.iter().map(|t| t.map(|i| base + i)));
        }
        let b = Mesh::from_indexed_triangles(&positions, &triangles, &BuildParams::default())
            .expect("disjoint studs build");
        Self {
            name: "studded_icosphere",
            subdivisions,
            a,
            b,
        }
    }

    /// A bipyramid whose `10 * 4^level` ring vertices all join two apexes
    /// (so it has as many triangles as the level's icosphere), less a box
    /// whose floor crosses every upper spoke: one apex carries the whole
    /// cut, which exercises edge lookups at a single very high-valence
    /// vertex.
    fn fan_bipyramid(subdivisions: u32) -> Self {
        let ring = 10 * 4_u32.pow(subdivisions);
        let mut positions: Vec<[f32; 3]> = vec![[0.0, 0.0, 1.0]];
        for index in 0..ring {
            let angle = core::f64::consts::TAU * (f64::from(index) + 0.37) / f64::from(ring);
            #[expect(
                clippy::cast_possible_truncation,
                reason = "operands store f32 positions"
            )]
            positions.push([angle.cos() as f32, angle.sin() as f32, 0.0]);
        }
        positions.push([0.0, 0.0, -1.0]);
        let (top, bottom) = (0, ring + 1);
        let mut triangles = Vec::new();
        for index in 0..ring {
            let (here, next) = (1 + index, 1 + (index + 1) % ring);
            triangles.push([top, here, next]);
            triangles.push([bottom, next, here]);
        }
        let a = Mesh::from_indexed_triangles(&positions, &triangles, &BuildParams::default())
            .expect("bipyramid builds");
        let (lo, hi) = ([-2.1, -1.93, 0.47], [1.9, 2.07, 3.0]);
        let corners: Vec<[f32; 3]> = (0..8)
            .map(|bits| {
                std::array::from_fn(|axis| {
                    if bits >> axis & 1 == 0 {
                        lo[axis]
                    } else {
                        hi[axis]
                    }
                })
            })
            .collect();
        let quads = [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ];
        let box_triangles: Vec<[u32; 3]> = quads
            .iter()
            .flat_map(|&[p, q, r, s]| [[p, q, r], [p, r, s]])
            .collect();
        let b = Mesh::from_indexed_triangles(&corners, &box_triangles, &BuildParams::default())
            .expect("box builds");
        Self {
            name: "fan_bipyramid",
            subdivisions,
            a,
            b,
        }
    }

    fn triangles_per_operand(&self) -> usize {
        self.a.faces().count()
    }
}

fn unit_icosphere(subdivisions: u32) -> Mesh {
    icosphere(&IcosphereParams {
        radius: 1.0,
        subdivisions,
    })
    .mesh
}

fn run(pair: &Scenario, op: BooleanOp, reps: usize) {
    let evaluate = || {
        let mut scratch = BooleanScratch::default();
        let mut diagnostics = BooleanDiagnostics::default();
        boolean_mesh(
            &pair.a,
            &pair.b,
            op,
            BooleanParams::new(FaceTriangulation::Fan),
            &mut scratch,
            &mut diagnostics,
        )
    };

    // Determinism before timing: two evaluations must produce the same mesh,
    // or the same typed refusal.
    let warm = evaluate();
    let outcome = |result: &Result<BooleanOutput, BooleanError>| match result {
        Ok(output) => format!("signature={:016x}", mesh_signature(&output.mesh)),
        Err(error) => format!("refusal={:?}", error.to_string()),
    };
    let warm_outcome = outcome(&warm);
    assert_eq!(
        warm_outcome,
        outcome(&evaluate()),
        "Boolean outcome must be deterministic"
    );

    let mut times: Vec<Duration> = (0..reps)
        .map(|_| {
            let start = Instant::now();
            let result = black_box(evaluate());
            let elapsed = start.elapsed();
            drop(result);
            elapsed
        })
        .collect();
    times.sort_unstable();
    let median = times[times.len() / 2];
    let per_triangle = median.as_nanos() / pair.triangles_per_operand().max(1) as u128;
    let result = match &warm {
        Ok(output) => format!(
            "status=ok out_faces={} segments={} patches={} ray_tests={}",
            output.mesh.faces().count(),
            output.stats.segments,
            output.stats.patches,
            output.classification.stats.ray_tests,
        ),
        Err(_) => "status=refused".to_owned(),
    };
    println!(
        "scenario={} subdivisions={} operand_triangles={} op={op:?} {result} reps={reps} best_ns={} median_ns={} median_ns_per_operand_triangle={per_triangle} {warm_outcome}",
        pair.name,
        pair.subdivisions,
        pair.triangles_per_operand(),
        times[0].as_nanos(),
        median.as_nanos(),
    );
}

/// Rotates `mesh` by XYZ Euler angles (radians) and then offsets it, in `f64`.
fn rotated_and_offset(mesh: &Mesh, angles: [f64; 3], offset: [f64; 3]) -> Mesh {
    let [(sx, cx), (sy, cy), (sz, cz)] = angles.map(f64::sin_cos);
    let rotation = [
        [cy * cz, sx * sy * cz - cx * sz, cx * sy * cz + sx * sz],
        [cy * sz, sx * sy * sz + cx * cz, cx * sy * sz - sx * cz],
        [-sy, sx * cy, cx * cy],
    ];
    let mut moved = mesh.clone();
    let vertices: Vec<_> = moved.vertices().collect();
    let mut edit = moved.edit();
    for vertex in vertices {
        let p = edit
            .mesh()
            .vertex_position(vertex)
            .expect("live vertex")
            .map(f64::from);
        #[expect(
            clippy::cast_possible_truncation,
            reason = "operands store f32 positions; narrowing rounds to nearest"
        )]
        let q: [f32; 3] = std::array::from_fn(|row| {
            (rotation[row][0] * p[0]
                + rotation[row][1] * p[1]
                + rotation[row][2] * p[2]
                + offset[row]) as f32
        });
        set_vertex_position(&mut edit, vertex, q).expect("live vertex moves");
    }
    let _: () = edit.finish();
    moved
}

/// FNV-1a over vertex positions, face loops and edge seam/sharpness tags, in
/// arena order.
fn mesh_signature(mesh: &Mesh) -> u64 {
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    let mut eat = |value: u64| {
        for byte in value.to_le_bytes() {
            hash ^= u64::from(byte);
            hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    for vertex in mesh.vertices() {
        eat(u64::from(vertex.index()));
        for component in mesh.vertex_position(vertex).expect("live vertex") {
            eat(u64::from(component.to_bits()));
        }
    }
    for face in mesh.faces() {
        eat(u64::from(face.index()));
        for corner in mesh.face_loop(face) {
            eat(u64::from(
                mesh.to_vertex(corner).expect("live corner").index(),
            ));
        }
    }
    for half_edge in mesh.half_edges() {
        eat(u64::from(mesh.edge_seam(half_edge).unwrap_or(false)));
        eat(mesh
            .edge_sharpness(half_edge)
            .map_or(u64::MAX, |s| u64::from(s.to_bits())));
    }
    hash
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn small_pair_combines_deterministically() {
        let pair = Scenario::icosphere_pair(2);
        assert_eq!(pair.triangles_per_operand(), 320);
        let studded = Scenario::studded_icosphere(4);
        assert_eq!(studded.b.faces().count(), 20 * 320);
        let fan = Scenario::fan_bipyramid(2);
        assert_eq!(fan.triangles_per_operand(), 320);
        for (pair, op) in [
            (&pair, BooleanOp::Union),
            (&pair, BooleanOp::Difference),
            (&studded, BooleanOp::Difference),
            (&fan, BooleanOp::Difference),
        ] {
            let evaluate = || {
                boolean_mesh(
                    &pair.a,
                    &pair.b,
                    op,
                    BooleanParams::new(FaceTriangulation::Fan),
                    &mut BooleanScratch::default(),
                    &mut BooleanDiagnostics::default(),
                )
                .expect("overlapping operands combine")
            };
            let output = evaluate();
            assert!(output.mesh.validate_deep().is_empty());
            assert_eq!(
                mesh_signature(&output.mesh),
                mesh_signature(&evaluate().mesh)
            );
        }
    }
}
