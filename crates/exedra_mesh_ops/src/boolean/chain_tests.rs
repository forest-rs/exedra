// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Chained-modeling regressions: each Boolean result feeds the next one.
//!
//! The probes drill and join cylinders the way CAD features accumulate. Each
//! once failed partway through the chain, with the outcome flipping between
//! triangulation strategies; see the per-test notes for the violated
//! invariant.

use alloc::vec::Vec;

use exedra_mesh::{FaceTriangulation, Mesh};
use exedra_testkit::{box_at, cylinder_at, map_positions};

use super::{BooleanDiagnostics, BooleanOp, BooleanScratch, boolean_mesh};

fn signed_volume(mesh: &Mesh) -> f64 {
    let mut volume = 0.0;
    for face in mesh.faces() {
        for corners in mesh.face_triangles(face, FaceTriangulation::Robust) {
            let [a, b, c] = corners.map(|corner| {
                mesh.vertex_position(mesh.to_vertex(corner).expect("corner"))
                    .expect("position")
                    .map(f64::from)
            });
            volume += a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
                + a[2] * (b[0] * c[1] - b[1] * c[0]);
        }
    }
    volume / 6.0
}

/// Folds `tools` into `start` with `op`, checking every intermediate result.
fn chain(start: Mesh, tools: &[Mesh], op: BooleanOp, strategy: FaceTriangulation) -> Mesh {
    let mut scratch = BooleanScratch::new();
    let mut accumulated = start;
    for (step, tool) in tools.iter().enumerate() {
        let mut diagnostics = BooleanDiagnostics::default();
        let output = boolean_mesh(
            &accumulated,
            tool,
            op,
            strategy,
            &mut scratch,
            &mut diagnostics,
        )
        .unwrap_or_else(|error| panic!("step {step}: {error} {:?}", diagnostics.entries()));
        assert!(
            output.mesh.validate_deep().is_empty(),
            "step {step}: invalid topology"
        );
        assert!(
            output.mesh.boundary_loops().expect("loops").is_empty(),
            "step {step}: open result"
        );
        accumulated = output.mesh;
    }
    accumulated
}

fn plate() -> Mesh {
    box_at([6.0, 1.0, 2.0], [0.0; 3])
}

/// Each drill crosses the previous hole's wall. The wall's rim carries a seam
/// vertex rounded to `f32`, collinear with its neighbours only in the face's
/// projection; robust enumeration used to omit it, leaving a sliver crack
/// between the wall's triangles and the plate top's, so the next cut's chain
/// dangled inside the wall.
#[test]
fn overlapping_drills_chain_through_earlier_walls() {
    let tools: Vec<Mesh> = (0..4)
        .map(|i| cylinder_at(0.4, 2.0, 32, [-1.0 + 0.5 * i as f32, 0.0, 0.0]))
        .collect();
    let drilled = chain(
        plate(),
        &tools,
        BooleanOp::Difference,
        FaceTriangulation::Robust,
    );
    let volume = signed_volume(&drilled);
    assert!(volume > 0.0 && volume < 12.0, "volume {volume}");
}

#[test]
fn separate_drills_chain_through_one_plate() {
    let tools: Vec<Mesh> = (0..5)
        .map(|i| cylinder_at(0.3, 2.0, 32, [-2.0 + i as f32, 0.0, 0.0]))
        .collect();
    let drilled = chain(
        plate(),
        &tools,
        BooleanOp::Difference,
        FaceTriangulation::Robust,
    );
    let hole = 32.0 * 0.5 * 0.09 * (core::f64::consts::TAU / 32.0).sin();
    assert!(
        (signed_volume(&drilled) - (12.0 - 5.0 * hole)).abs() < 1e-4,
        "volume {}",
        signed_volume(&drilled)
    );
}

/// The second union cuts across the first union's seams on three cylinders.
#[test]
fn three_perpendicular_cylinders_union_in_sequence() {
    let along_y = cylinder_at(1.0, 4.0, 32, [0.0; 3]);
    let along_z = map_positions(&along_y, |[x, y, z]| [x, -z, y]);
    let along_x = map_positions(&along_y, |[x, y, z]| [-y, x, z]);
    let joined = chain(
        along_y,
        &[along_z, along_x],
        BooleanOp::Union,
        FaceTriangulation::Robust,
    );
    // Inclusion-exclusion for round cylinders: three of 4π, less three
    // Steinmetz bicylinders of 16/3, plus the tricylinder 8(2 - √2). The
    // 32-gon prisms land within a few hundredths of it.
    let round = 12.0 * core::f64::consts::PI - 16.0 + 8.0 * (2.0 - core::f64::consts::SQRT_2);
    let volume = signed_volume(&joined);
    assert!((volume - round).abs() < 0.3, "volume {volume} vs {round}");
}
