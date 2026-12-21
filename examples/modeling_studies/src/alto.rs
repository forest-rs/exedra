// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Alto 35, a mechanical rangefinder. The lens faces negative Y.

use crate::{
    Model, finish,
    shape::{Ends, at, loft, meters, rounded, tilt},
};
use exedra_math::Placement3;
use exedra_measurements::Offset;
use exedra_mesh::Mesh;
use serde_json::Value;
use std::f64::consts::{FRAC_PI_2, TAU};

// Turn a machinist's section on local Z. Profiles walk from bottom to top,
// then inward and back down for hollow parts.
fn turn(profile: &[(f64, f64)], n: usize, ends: Ends) -> Mesh {
    loft(
        profile.iter().map(|&(radius, z)| {
            (0..n).map(move |i| {
                let (s, c) = (TAU * i as f64 / n as f64).sin_cos();
                [radius * c, radius * s, z]
            })
        }),
        ends,
    )
}

fn disc(r: f64, h: f64, b: f64) -> Mesh {
    turn(
        &[(r - b, 0.), (r, b), (r, h - b), (r - b, h)],
        80,
        Ends::Capped,
    )
}

fn ring(inner: f64, r: f64, h: f64, b: f64) -> Mesh {
    turn(
        &[
            (r - b, 0.),
            (r, b),
            (r, h - b),
            (r - b, h),
            (inner + b, h),
            (inner, h - b),
            (inner, b),
            (inner + b, 0.),
        ],
        128,
        Ends::Joined,
    )
}

fn grip(r: f64, h: f64, teeth: usize) -> Mesh {
    loft(
        [
            (0., 0.),
            (0.32, 0.35),
            (0.72, 1.),
            (h - 0.72, 1.),
            (h - 0.32, 0.35),
            (h, 0.),
        ]
        .into_iter()
        .map(|(z, depth)| {
            (0..4 * teeth).map(move |i| {
                let t = TAU * i as f64 / (4 * teeth) as f64;
                let rad = r + if i % 4 == 1 || i % 4 == 2 {
                    0.55 * depth
                } else {
                    0.
                };
                [rad * t.cos(), rad * t.sin(), z]
            })
        }),
        Ends::Joined,
    )
}

fn block(w: f64, d: f64, h: f64, r: f64, b: f64) -> Mesh {
    let mut sections = vec![];
    for i in 0..=5 {
        let a = FRAC_PI_2 * i as f64 / 5.;
        sections.push((b * (1. - a.sin()), b * (1. - a.cos())));
    }
    for i in 0..=5 {
        let a = FRAC_PI_2 * i as f64 / 5.;
        sections.push((b * (1. - a.cos()), h - b * (1. - a.sin())));
    }
    loft(
        sections.into_iter().map(|(off, z)| {
            rounded(w - 2. * off, d - 2. * off, r - off, 9).map(move |[x, y]| [x, y, z])
        }),
        Ends::Capped,
    )
}

fn front(x: f64, z: f64, out: f64) -> Placement3 {
    tilt(x, -out, z, 90)
}

fn spin(p: Placement3, angle: f64) -> Placement3 {
    p * Placement3::rotate_z_then_translate(angle, 0., 0., 0.)
}

const LENS_X: Offset = Offset::millimeters(6).unwrap();
const LENS_Z: Offset = Offset::millimeters(34).unwrap();

fn lens(y: f64) -> Placement3 {
    front(LENS_X.as_millimeters(), LENS_Z.as_millimeters(), y)
}

fn band(r: f64, z: f64, n: usize, major: bool) -> impl Iterator<Item = Placement3> {
    (0..n)
        .filter(move |i| (*i % 5 == 0) == major)
        .map(move |i| {
            let (s, c) = (TAU * i as f64 / n as f64).sin_cos();
            let origin = meters([
                LENS_X.as_millimeters() + r * s,
                -z,
                LENS_Z.as_millimeters() + r * c,
            ]);
            Placement3::from_axes([c, 0., -s], [0., -1., 0.], [s, 0., c], origin)
        })
}

pub(super) fn palette(key: &str) -> Option<Value> {
    let (col, m, r) = match key {
        "Champagne" => ([0.74, 0.66, 0.52], 0.88, 0.32),
        "Trim" => ([0.89, 0.86, 0.78], 0.98, 0.19),
        "Graphite" => ([0.024, 0.026, 0.029], 0.77, 0.32),
        "Grip" => ([0.015, 0.016, 0.018], 0.36, 0.48),
        "Leather" => ([0.022, 0.079, 0.078], 0., 0.6),
        "Enamel" => ([0.78, 0.051, 0.012], 0.20, 0.24),
        "Ivory" => ([0.93, 0.86, 0.68], 0.18, 0.36),
        "Black" => ([0.003, 0.004, 0.006], 0.05, 0.46),
        "Optic" => ([0.012, 0.047, 0.10], 0.59, 0.095),
        "Prism" => ([0.049, 0.156, 0.178], 0.77, 0.13),
        "Gold" => ([0.79, 0.39, 0.084], 0.79, 0.21),
        _ => return None,
    };
    Some(finish(col, m, r))
}

pub(super) fn build(camera: &mut Model, compact: bool) {
    chassis(camera);
    optics(camera, compact);
    viewfinder(camera);
    front_controls(camera);
    controls(camera, compact);
    back_and_sides(camera);
    lettering(camera, compact);
}

fn mark(compact: bool, w: f64, d: f64, h: f64, r: f64, b: f64) -> Mesh {
    // At product scale only the silhouette of a printed stroke matters.
    if !compact {
        return block(w, d, h, r, b);
    }
    let (x, y) = (w / 2., d / 2.);
    loft(
        [0., h].map(|z| [[-x, -y, z], [x, -y, z], [x, y, z], [-x, y, z]]),
        Ends::Capped,
    )
}

fn chassis(camera: &mut Model) {
    // Cast chassis with two seams, wrapped grip, rolled edges.
    camera.place(
        "Body",
        block(135., 39., 75., 11.5, 1.8),
        "Graphite",
        at(0., 0., 2.),
    );
    camera.place(
        "Foot",
        block(136., 40., 6.5, 12., 1.2),
        "Champagne",
        at(0., 0., 0.),
    );
    camera.place(
        "Cover",
        block(136., 40., 22., 12., 1.65),
        "Champagne",
        at(0., 0., 57.5),
    );
    camera.place(
        "Hide",
        block(136.7, 40.7, 50.1, 12., 0.78),
        "Leather",
        at(0., 0., 6.9),
    );
    camera.repeat(
        "Seam",
        block(136., 40., 0.6, 12., 0.15),
        "Trim",
        [at(0., 0., 56.97), at(0., 0., 6.4)],
    );
}

fn optics(camera: &mut Model, compact: bool) {
    camera.place("Flange", disc(29.5, 4.8, 0.55), "Trim", lens(20.));
    camera.place("Spacer", disc(28., 3.5, 0.4), "Graphite", lens(24.7));
    camera.place("Bayonet", disc(27.7, 2.9, 0.36), "Champagne", lens(28.));
    camera.place("Barrel", disc(26., 29., 0.55), "Graphite", lens(30.));
    camera.place("Focusing", grip(27.7, 10.8, 128), "Grip", lens(32.));
    camera.place("Distance", disc(27., 5., 0.38), "Graphite", lens(42.5));
    camera.place("Barrel-bead", disc(27.15, 0.65, 0.12), "Trim", lens(47.4));
    camera.place("Aperture", grip(25.9, 5., 112), "Graphite", lens(49.));
    camera.place("Index", disc(26.4, 1., 0.18), "Gold", lens(54.));
    camera.place("Filter", ring(22., 26., 6.2, 0.46), "Graphite", lens(55.));
    camera.place("Rim", ring(24.8, 25.73, 0.77, 0.16), "Trim", lens(61.05));
    camera.place("Name-ring", ring(16.6, 24.8, 1.9, 0.24), "Grip", lens(59.));
    camera.place("Retainer", ring(15.7, 17., 1., 0.16), "Graphite", lens(59.));
    camera.place(
        "Aperture-shadow",
        disc(15.8, 0.7, 0.14),
        "Black",
        lens(58.3),
    );
    camera.place(
        "Inner-baffle",
        ring(9.5, 15.6, 0.47, 0.1),
        "Prism",
        lens(58.97),
    );
    camera.place(
        "Iris",
        turn(
            &[(10.9, 0.), (11., 0.26), (7.6, 0.4), (7.2, 0.1)],
            9,
            Ends::Joined,
        ),
        "Graphite",
        lens(59.),
    );
    camera.place(
        "Front-element",
        turn(
            &[
                (15.7, 0.),
                (15.7, 0.25),
                (14., 0.78),
                (12., 1.24),
                (9., 1.68),
                (6., 1.98),
                (3., 2.17),
                (1., 2.21),
            ],
            128,
            Ends::Capped,
        ),
        "Optic",
        lens(59.48),
    );
    camera.repeat(
        "Long-mark",
        mark(compact, 0.39, 3.4, 0.15, 0.14, 0.04),
        "Ivory",
        band(26.95, 44.96, 80, true),
    );
    camera.repeat(
        "Short-mark",
        mark(compact, 0.19, 1.6, 0.15, 0.08, 0.03),
        "Ivory",
        band(26.96, 45.87, 80, false),
    );
    camera.place(
        "Lens-dot",
        disc(1.18, 0.32, 0.08),
        "Enamel",
        at(LENS_X.as_millimeters(), -29.5, 61.56),
    );
}

fn viewfinder(camera: &mut Model) {
    // The two finder windows sit above the film gate.
    for (i, x, w) in [(0, -45., 23.), (1, -21., 11.)] {
        let mut layer = |name: &str, mesh, finish: &str, out| {
            camera.place(&format!("{name}{i}"), mesh, finish, front(x, 68.2, out));
        };
        let glass = if i == 0 { "Optic" } else { "Prism" };
        layer("Bezel", block(w, 14., 1.7, 2.6, 0.43), "Graphite", 19.93);
        layer("Liner", block(w - 2., 12., 0.7, 1.8, 0.24), "Trim", 21.29);
        layer(
            "Frame",
            block(w - 2.8, 11.2, 0.72, 1.6, 0.2),
            "Black",
            21.51,
        );
        layer("Window", block(w - 5., 8.7, 0.55, 1.2, 0.24), glass, 22.);
    }
    camera.place(
        "Selenium",
        block(15., 10., 1., 1., 0.25),
        "Graphite",
        front(-1., 69.5, 19.9),
    );
    camera.repeat(
        "Meter",
        block(0.57, 8.5, 0.38, 0.24, 0.08),
        "Champagne",
        (0..11).map(|i| front(-7. + 1.21 * i as f64, 69.5, 20.86)),
    );
}

fn front_controls(camera: &mut Model) {
    camera.place(
        "Signal",
        disc(3.2, 0.6, 0.16),
        "Enamel",
        front(20., 69., 19.96),
    );
    camera.place(
        "Timer",
        disc(5.2, 2.9, 0.38),
        "Trim",
        front(-40., 34., 20.15),
    );
    camera.place(
        "Timer-core",
        disc(3.8, 1.1, 0.27),
        "Graphite",
        front(-40., 34., 22.89),
    );
    camera.place(
        "Timer-lever",
        block(3.6, 17., 2.4, 1.68, 0.45),
        "Champagne",
        spin(front(-43.1, 28.5, 23.6), -0.52),
    );
    camera.place(
        "Timer-centre",
        disc(1.3, 0.62, 0.11),
        "Graphite",
        front(-40., 34., 25.9),
    );
    camera.place(
        "Unlock",
        disc(4., 3.1, 0.4),
        "Graphite",
        front(43., 36., 20.2),
    );
    camera.place(
        "Lock-pin",
        disc(3., 1.6, 0.38),
        "Trim",
        front(43., 36., 23.),
    );
}

fn controls(camera: &mut Model, compact: bool) {
    // Rewind crank, accessory shoe and film advance.
    for (i, x, r) in [(0, -46., 9.5), (1, 24., 11.), (2, 49., 8.5)] {
        let mut layer = |name: &str, mesh, finish: &str, z| {
            camera.place(&format!("{name}{i}"), mesh, finish, at(x, 1., z));
        };
        let knurl = if i == 1 { "Graphite" } else { "Trim" };
        layer("Collar", disc(r + 0.65, 1.85, 0.34), "Graphite", 79.35);
        layer("Wheel", disc(r, 6.1, 0.58), "Champagne", 81.);
        layer("Knurl", grip(r, 4.3, 64), knurl, 81.3);
        layer("Scale", disc(r - 1.2, 0.48, 0.14), "Graphite", 86.94);
        layer("Core", disc(r - 3.4, 0.6, 0.16), "Champagne", 87.27);
    }
    camera.repeat(
        "Dial-tick",
        mark(compact, 0.27, 1.45, 0.11, 0.12, 0.04),
        "Ivory",
        (0..40).map(|i| {
            let a = TAU * i as f64 / 40.;
            spin(at(24. - 8.7 * a.sin(), 1. + 8.7 * a.cos(), 87.37), a)
        }),
    );
    camera.place(
        "Rewind",
        block(14., 3., 1.2, 1.2, 0.29),
        "Trim",
        spin(at(-46., 1., 87.74), 0.36),
    );
    camera.place(
        "Crank",
        disc(1.78, 1.9, 0.25),
        "Graphite",
        at(-51., -0.9, 88.5),
    );
    camera.place(
        "Advance",
        block(23., 5., 2., 2.25, 0.47),
        "Champagne",
        spin(at(54., 9., 81.), 0.34),
    );
    camera.place(
        "Paddle",
        block(10., 5.7, 2.6, 2.2, 0.5),
        "Graphite",
        spin(at(61., 11.6, 80.8), 0.34),
    );
    camera.place(
        "Release",
        disc(5., 2.66, 0.44),
        "Graphite",
        at(46., -11.7, 79.46),
    );
    camera.place(
        "Shutter",
        disc(4.12, 2., 0.62),
        "Enamel",
        at(46., -11.7, 82.),
    );
    camera.place(
        "Shoe-base",
        block(21., 19., 1.7, 1.4, 0.43),
        "Graphite",
        at(-6., 4., 79.34),
    );
    camera.repeat(
        "Shoe-rail",
        block(3., 18., 2.5, 0.83, 0.26),
        "Trim",
        [at(-15., 4., 81.), at(3., 4., 81.)],
    );
    camera.place(
        "Shoe-contact",
        disc(1.7, 0.33, 0.1),
        "Gold",
        at(-6., 3., 80.92),
    );
}

fn back_and_sides(camera: &mut Model) {
    camera.place(
        "Eyepiece",
        block(25., 16., 6., 3.2, 1.35),
        "Grip",
        tilt(-45., 19., 68., -90),
    );
    camera.place(
        "Eyeglass",
        block(18., 10., 1.6, 2., 0.6),
        "Optic",
        tilt(-45., 24., 68., -90),
    );
    camera.place(
        "Door",
        block(108., 47., 2., 2., 0.61),
        "Graphite",
        tilt(0., 19., 31., -90),
    );
    camera.place(
        "Door-grip",
        block(106., 45., 1., 1.2, 0.32),
        "Leather",
        tilt(0., 20.86, 31., -90),
    );
    camera.repeat(
        "Lug-pin",
        disc(4.5, 4., 0.65),
        "Trim",
        [-1., 1.].map(|s| {
            at(s * 67.5, 0., 52.) * Placement3::rotate_y_then_translate(s * FRAC_PI_2, 0., 0., 0.)
        }),
    );
    camera.repeat(
        "Lug",
        ring(2.2, 4.6, 3.2, 0.6),
        "Champagne",
        [-1., 1.].map(|s| front(s * 74., 52., -1.6)),
    );
}

fn lettering(camera: &mut Model, compact: bool) {
    // All strokes in each inscription share a mesh.
    for (name, mat, text, size, origin, curve) in [
        (
            "Logotype",
            "Graphite",
            "ALTO",
            7.1,
            front(40., 68.8, 19.98),
            0.,
        ),
        ("Optics", "Ivory", "ALTO  35 MM", 2.15, lens(60.89), 20.8),
        ("Serial", "Ivory", "1:2   05351", 1.98, lens(60.89), -20.7),
    ] {
        let mut strokes = vec![];
        for (i, ch) in text.chars().enumerate() {
            let offset = (i as f64 - (text.len() - 1) as f64 / 2.) * 1.04 * size;
            let alpha = if curve == 0. { 0. } else { -offset / curve };
            for &[x, y, u, v] in strokes_for(ch) {
                let midx = ((x + u) / 2. - 0.34) * size + if curve == 0. { offset } else { 0. };
                let midy = ((y + v) / 2. - 0.5) * size + curve;
                let p = spin(origin, alpha) * at(midx, midy, 0.);
                let length = (x - u).hypot(y - v) + 0.095;
                strokes.push(spin(p, (v - y).atan2(u - x)) * Placement3::scale(length, 1., 1.));
            }
        }
        camera.repeat(
            name,
            mark(compact, size, 0.135 * size, 0.10, 0.056 * size, 0.023),
            mat,
            strokes,
        );
    }
}

fn strokes_for(ch: char) -> &'static [[f64; 4]] {
    match ch {
        'A' => &[
            [0., 0., 0.34, 1.],
            [0.34, 1., 0.68, 0.],
            [0.13, 0.36, 0.55, 0.36],
        ],
        'L' => &[[0., 1., 0., 0.], [0., 0., 0.64, 0.]],
        'T' => &[[0., 1., 0.68, 1.], [0.34, 1., 0.34, 0.]],
        'O' | '0' => &[
            [0., 0.21, 0., 0.79],
            [0., 0.79, 0.16, 1.],
            [0.16, 1., 0.52, 1.],
            [0.52, 1., 0.68, 0.79],
            [0.68, 0.79, 0.68, 0.21],
            [0.68, 0.21, 0.52, 0.],
            [0.52, 0., 0.16, 0.],
            [0.16, 0., 0., 0.21],
        ],
        '1' => &[
            [0.13, 0.8, 0.34, 1.],
            [0.34, 1., 0.34, 0.],
            [0.14, 0., 0.54, 0.],
        ],
        '2' => &[
            [0., 1., 0.66, 1.],
            [0.66, 1., 0.66, 0.61],
            [0.66, 0.61, 0., 0.],
            [0., 0., 0.68, 0.],
        ],
        '3' => &[
            [0., 1., 0.68, 1.],
            [0.68, 1., 0.68, 0.],
            [0., 0.5, 0.68, 0.5],
            [0., 0., 0.68, 0.],
        ],
        '5' => &[
            [0.68, 1., 0., 1.],
            [0., 1., 0., 0.5],
            [0., 0.5, 0.68, 0.5],
            [0.68, 0.5, 0.68, 0.],
            [0., 0., 0.68, 0.],
        ],
        'M' => &[
            [0., 0., 0., 1.],
            [0., 1., 0.34, 0.5],
            [0.34, 0.5, 0.68, 1.],
            [0.68, 1., 0.68, 0.],
        ],
        ':' => &[[0.34, 0.23, 0.34, 0.28], [0.34, 0.72, 0.34, 0.77]],
        _ => &[],
    }
}
