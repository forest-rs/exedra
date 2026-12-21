// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Cove, a demountable lounge chair. X across, Y to the rear.

use crate::{
    Model, Result, finish,
    shape::{Ends, Point, at, loft, meters, rounded, tilt},
};
use exedra_assembly::{ClearanceIndex, EvaluationSnapshot, PartId, SurfaceClearanceLimits};
use exedra_math::{Placement3, narrow};
use exedra_measurements::Length;
use exedra_mesh::{Mesh, MeshBuilder};
use serde_json::{Value, json};
use std::{
    collections::HashMap,
    f64::consts::{FRAC_PI_2, TAU},
};

fn bentwood(inlay: bool) -> Mesh {
    // Bent laminations, a broad elbow rest tapering into the sled.
    let knots = [[-306., 18.], [321., 18.], [231., 549.], [-229., 582.]];
    let radii = [91., 110., 107., 98.];
    let mut rings = vec![];
    for i in 0..4 {
        let [y, z] = knots[i];
        let approach = |p: [f64; 2]| {
            let d = radii[i] / (p[0] - y).hypot(p[1] - z);
            [(p[0] - y) * d, (p[1] - z) * d]
        };
        let a = approach(knots[(i + 3) % 4]);
        let b = approach(knots[(i + 1) % 4]);
        for j in 0..=24 {
            let t = j as f64 / 24.;
            let u = 1. - t;
            let yy = y + u * u * a[0] + t * t * b[0];
            let zz = z + u * u * a[1] + t * t * b[1];
            let dy = t * b[0] - u * a[0];
            let dz = t * b[1] - u * a[1];
            let length = dy.hypot(dz);
            let w = 48. + 18. * (zz / 582.).powi(3);
            let sec = if inlay {
                rounded(1.8, 3.0, 0.7, 3)
            } else {
                rounded(w, 36., 7., 6)
            };
            rings.push(sec.map(move |[x, d]| {
                [
                    x + if inlay { w / 2. - 0.7 } else { 0. },
                    yy + d * dz / length,
                    zz - d * dy / length,
                ]
            }));
        }
    }
    loft(rings, Ends::Joined)
}

fn rail(w: f64, d: f64, h: f64, r: f64) -> Mesh {
    loft(
        [-w / 2., w / 2.]
            .into_iter()
            .map(|x| rounded(d, h, r, 5).map(move |[y, z]| [x, y, z])),
        Ends::Capped,
    )
}

fn boss() -> Mesh {
    loft(
        [
            (-8., 10.),
            (0., 10.),
            (0.8, 9.8),
            (1.3, 9.),
            (1.3, 7.7),
            (0.9, 7.3),
            (1.3, 7.),
        ]
        .into_iter()
        .map(|(x, r)| {
            (0..48).map(move |j| {
                let (s, c) = (TAU * j as f64 / 48.).sin_cos();
                [x, r * c, r * s]
            })
        }),
        Ends::Capped,
    )
}

// Upholstery and piping share the corner radius and the lift at the edges.
struct Cushion {
    size: Point,
    corner: f64,
    lift: f64,
    channel_depth: f64,
    exponent: f64,
}

impl Cushion {
    // Project a box sample onto a rounded corner, then sculpt the crown
    // and channels across the upper surface.
    fn sample(&self, p: Point, channels: usize) -> Point {
        let [w, d, h] = self.size;
        let r = self.corner;
        let o: Point = std::array::from_fn(|a| {
            let extent = self.size[a] / 2. - r;
            p[a].clamp(-extent, extent)
        });
        let length = exedra_math::distance_squared(p, o).sqrt();
        let [x, y, mut z]: Point = std::array::from_fn(|a| o[a] + (p[a] - o[a]) * r / length);
        let (s, t) = (2. * x / w, 2. * y / d);
        if z > 0. {
            let crown = (1. - s.powi(6)) * (1. - t.powi(4));
            let channel = (FRAC_PI_2 * (s + 1.) * channels as f64).sin().abs();
            z += (z * 2. / h) * crown * (12. + self.channel_depth * channel.powf(self.exponent));
        }
        [x, y, z + self.lift * s.powi(2)]
    }

    fn pad(&self, channels: usize) -> Mesh {
        // A shared integer lattice keeps the six sampled panels stitched.
        let counts = [144, 56, 18];
        let mut b = MeshBuilder::new();
        let mut ids = HashMap::new();
        for k in 0..3 {
            let (u, v) = ((k + 1) % 3, (k + 2) % 3);
            for high in [false, true] {
                let mut grid = Vec::with_capacity((counts[u] + 1) * (counts[v] + 1));
                for i in 0..=counts[u] {
                    for j in 0..=counts[v] {
                        let mut g = [0; 3];
                        g[k] = if high { counts[k] } else { 0 };
                        g[u] = i;
                        g[v] = j;
                        grid.push(*ids.entry(g).or_insert_with(|| {
                            let p: Point = std::array::from_fn(|a| {
                                self.size[a] * (g[a] as f64 / counts[a] as f64 - 0.5)
                            });
                            b.push_vertex(narrow(meters(self.sample(p, channels))))
                        }));
                    }
                }
                let stride = counts[v] + 1;
                for i in 0..counts[u] {
                    for j in 0..counts[v] {
                        let a = i * stride + j;
                        let mut f = [grid[a], grid[a + stride], grid[a + stride + 1], grid[a + 1]];
                        if !high {
                            f.reverse();
                        }
                        b.add_face(&f).expect("cushion grid quad");
                    }
                }
            }
        }
        b.build_mesh().expect("closed cushion")
    }

    fn welt(&self) -> Mesh {
        let [w, d, h] = self.size;
        let r = self.corner;
        let mut rows = vec![];
        // Stagger the cord and pad subdivisions. Coincident seams at the
        // centre and diagonal can leave an ambiguous grazing witness.
        let arc_steps = 21;
        let ring: Vec<_> = rounded(w + 2., d + 2., r + 1., arc_steps).collect();
        for (k, &[x, y]) in ring.iter().enumerate() {
            let a = k / (arc_steps + 1);
            let j = k % (arc_steps + 1);
            let (s, c) = ((a as f64 + j as f64 / arc_steps as f64) * FRAC_PI_2).sin_cos();
            let next = ring[(k + 1) % ring.len()];
            let steps = if j == arc_steps { 41 } else { 1 };
            for ii in 0..steps {
                let t = ii as f64 / steps as f64;
                let x = x + (next[0] - x) * t;
                let y = y + (next[1] - y) * t;
                let z = h / 2. - r + 3.1 + self.lift * (2. * x / w).powi(2);
                rows.push((0..12).map(move |l| {
                    let (b, a) = (TAU * (l as f64 + 0.37) / 12.).sin_cos();
                    [x + 2.7 * a * c, y + 2.7 * a * s, z - 2.7 * b]
                }));
            }
        }
        loft(rows, Ends::Joined)
    }
}

// Keep the part handles for the piping check. Display names can change.
pub(super) struct Survey {
    frame: PartId,
    piping: [PartId; 2],
    width: Length,
    channels: usize,
}

pub(super) fn build(chair: &mut Model, width: Length, channels: usize) -> Survey {
    let w = width.as_millimeters();
    const MIRROR: Placement3 = Placement3::scale(-1., 1., 1.);
    let seat = tilt(0., -49., 344., -5);
    let back = tilt(0., 265., 605., 69);
    let side = w / 2. + 33.;
    let sides = [at(side, 0., 0.), at(-side, 0., 0.)];
    let frame = chair.repeat("Bentwood", bentwood(false), "Walnut", sides);

    chair.repeat(
        "Inlay",
        bentwood(true),
        "Maple",
        [sides[0], sides[1] * MIRROR],
    );
    let seat_pad = Cushion {
        size: [w, 572., 132.],
        corner: 46.,
        lift: 0.,
        channel_depth: 3.,
        exponent: 0.7,
    };
    let back_pad = Cushion {
        size: [w - 20., 490., 115.],
        corner: 43.,
        lift: 24.,
        channel_depth: 16.,
        exponent: 0.62,
    };
    let piping =
        [("Seat", seat_pad, seat), ("Back", back_pad, back)].map(|(name, cushion, pose)| {
            chair.place(name, cushion.pad(channels), "Lagoon", pose);
            chair.place(&format!("{name}-piping"), cushion.welt(), "Welt", pose)
        });
    let rails = [-218., 339.];
    chair.repeat(
        "Crossbar",
        rail(2. * side - 46., 59., 52., 9.),
        "Walnut",
        rails.map(|y| seat * at(0., y, -92.)),
    );
    let planks = (0..7).map(|i| seat * at(0., -158.5 + i as f64 * 68., -78.));
    chair.repeat("Seat-deck", rail(w, 60., 24., 6.), "Walnut", planks);
    chair.repeat(
        "Bearer",
        rail(41., 498., 40., 7.),
        "Walnut",
        [-1., 1.].map(|s| seat * at(s * (w / 2. - 50.), 60.5, -110.)),
    );
    chair.repeat(
        "Back-stile",
        rail(56., 443., 29., 9.),
        "Walnut",
        [-1., 1.].map(|s| back * at(s * w * 0.37, 3., -74.)),
    );
    chair.repeat(
        "Back-rail",
        rail(w - 63., 56., 26., 10.),
        "Walnut",
        [-178., 0., 178.].map(|y| back * at(0., y, -47.)),
    );
    chair.place(
        "Shoulder",
        rail(2. * side - 50., 36., 46., 9.),
        "Walnut",
        at(0., 311., 488.),
    );
    chair.repeat(
        "Bracket",
        rail(21., 74., 44., 7.),
        "Brass",
        [-1., 1.].map(|s| at(s * (w / 2. + 2.), 259., 488.)),
    );
    let mut pins = Vec::with_capacity(6);
    for (y, z) in [(-271.4, 271.4), (286.4, 222.8), (242., 488.)] {
        let x = side
            + 24.
            + if z > 400. {
                5.6
            } else if y < 0. {
                2.65
            } else {
                1.73
            };
        let other = at(-x, y, z) * MIRROR;
        pins.extend([at(x, y, z), other]);
    }
    chair.repeat("Bolt", boss(), "Brass", pins);
    Survey {
        frame,
        piping,
        width,
        channels,
    }
}

impl Survey {
    pub(super) fn report(&self, snapshot: &EvaluationSnapshot) -> Result<Value> {
        const RADIUS_MM: u64 = 12;
        let radius = Length::millimeters(RADIUS_MM).unwrap();
        let minimum = Length::millimeters(1).unwrap();
        let gaps = ClearanceIndex::new(snapshot)?.query(
            None,
            radius.as_meters(),
            SurfaceClearanceLimits {
                max_box_tests: 100_000,
                max_triangle_pairs: 10_000_000,
                max_hits: 1024,
            },
        )?;
        let mut pairs = Vec::with_capacity(gaps.hits.len());
        let mut side_gaps = Vec::new();
        for h in &gaps.hits {
            let (a, b) = (h.first.part, h.second.part);
            let mm = h.distance * 1000.;
            if (a == self.frame && self.piping.contains(&b))
                || (b == self.frame && self.piping.contains(&a))
            {
                if h.distance <= minimum.as_meters() {
                    return Err(format!(
                        "{} and {} have only {mm} mm clearance",
                        h.first.occurrence, h.second.occurrence
                    )
                    .into());
                }
                side_gaps.push(mm);
            }
            pairs.push(json!({
                "first": h.first.occurrence.to_string(),
                "second": h.second.occurrence.to_string(),
                "mm": mm,
                "relation": format!("{:?}", h.relation)
            }));
        }
        Ok(json!({
            "query_radius_mm": RADIUS_MM,
            "seat_width_mm": self.width.as_millimeters(),
            "channels": self.channels,
            "triangle_pairs": gaps.triangle_pairs,
            "candidates": gaps.candidates,
            "pairs": pairs,
            "piping_to_sides_mm": side_gaps
        }))
    }
}

pub(super) fn palette(key: &str) -> Option<Value> {
    let (col, m, r) = match key {
        "Lagoon" => ([0.026, 0.174, 0.166], 0., 0.86),
        "Welt" => ([0.012, 0.072, 0.067], 0., 0.72),
        "Walnut" => ([0.228, 0.082, 0.032], 0., 0.34),
        "Maple" => ([0.77, 0.46, 0.19], 0., 0.45),
        "Brass" => ([0.86, 0.48, 0.156], 0.89, 0.26),
        _ => return None,
    };
    Some(finish(col, m, r))
}
