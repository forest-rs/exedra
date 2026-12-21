// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Shared geometric conventions. Dimensions stay in millimeters until a
//! placement or mesh position crosses into the meter-based assembly.

use exedra_math::{Placement3, narrow};
use exedra_measurements::AngularOffset;
use exedra_mesh::{Mesh, MeshBuilder};
use std::f64::consts::FRAC_PI_2;

pub(super) type Point = [f64; 3];

pub(super) fn meters(mm: Point) -> Point {
    mm.map(|value| value / 1000.)
}

pub(super) fn at(x: f64, y: f64, z: f64) -> Placement3 {
    let [x, y, z] = meters([x, y, z]);
    Placement3::translate(x, y, z)
}

pub(super) fn tilt(x: f64, y: f64, z: f64, degrees: i64) -> Placement3 {
    let [x, y, z] = meters([x, y, z]);
    let tilt = AngularOffset::degrees(degrees).expect("small tilt");
    Placement3::rotate_x_then_translate(tilt.as_radians(), x, y, z)
}

/// Sample four arcs counterclockwise, starting at the upper right.
pub(super) fn rounded(w: f64, h: f64, r: f64, steps: usize) -> impl Iterator<Item = [f64; 2]> {
    [(1., 1.), (-1., 1.), (-1., -1.), (1., -1.)]
        .into_iter()
        .enumerate()
        .flat_map(move |(i, (u, v))| {
            (0..=steps).map(move |j| {
                let (s, c) = ((i as f64 + j as f64 / steps as f64) * FRAC_PI_2).sin_cos();
                [(w / 2. - r) * u + r * c, (h / 2. - r) * v + r * s]
            })
        })
}

pub(super) enum Ends {
    Capped,
    Joined,
}

/// Connect corresponding points in successive sections. Wind each section
/// counterclockwise as seen from the advancing end of the path.
pub(super) fn loft(
    sections: impl IntoIterator<Item = impl IntoIterator<Item = Point>>,
    ends: Ends,
) -> Mesh {
    let mut mesh = MeshBuilder::new();
    let mut width = None;
    let mut count = 0;
    for section in sections {
        let mut n = 0;
        for point in section {
            mesh.push_vertex(narrow(meters(point)));
            n += 1;
        }
        assert_eq!(*width.get_or_insert(n), n, "inconsistent section length");
        count += 1;
    }
    let n = width.expect("nonempty loft");
    assert!(count >= 2 && n >= 3, "at least two polygonal sections");
    let spans = match ends {
        Ends::Capped => count - 1,
        Ends::Joined => count,
    };
    let id = |i: u32, j: u32| (i % count) * n + j % n;
    for i in 0..spans {
        for j in 0..n {
            mesh.add_face(&[id(i, j), id(i, j + 1), id(i + 1, j + 1), id(i + 1, j)])
                .expect("quad between adjacent sections");
        }
    }
    if let Ends::Capped = ends {
        mesh.add_face(&(0..n).rev().collect::<Vec<_>>())
            .expect("first cap");
        mesh.add_face(&((count - 1) * n..count * n).collect::<Vec<_>>())
            .expect("last cap");
    }
    mesh.build_mesh().expect("closed section mesh")
}
