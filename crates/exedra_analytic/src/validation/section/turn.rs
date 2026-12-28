// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Clip a conic to the plane loops and the wall in one angular sweep.
//! The plane chart uses homogeneous coordinates. On the wall only the
//! signs of two rim equations are needed, including at infinity.

use super::{PlanarRegion, Wall};
use crate::{
    body::{Body, FaceId},
    geometry::intersection::axis,
    query::section::{SectionSpan, Sweep},
    validation::trims::{Shape, separated},
};
use core::f64::consts::TAU;
use exedra_math::predicates::{MAX_COORDINATE, Orientation, orient2d};

pub(super) struct Input<'a> {
    pub slot: usize,
    pub plane: &'a PlanarRegion,
    pub band: &'a Wall,
}

pub(super) fn input<'a>(
    pair: [FaceId; 2],
    regions: &'a [super::Region],
    remaining: &mut usize,
    select: fn(&super::Region) -> Option<&Wall>,
) -> Result<Option<Input<'a>>, super::SectionContactError> {
    use super::{Region, SectionContactError as Error};
    if pair[0] == pair[1] || pair.iter().any(|id| id.index() >= regions.len()) {
        return Err(Error::InvalidPair(pair));
    }
    let input = (0..2).find_map(|slot| {
        let Region::Plane(plane) = &regions[pair[slot].index()] else {
            return None;
        };
        let band = select(&regions[pair[1 - slot].index()])?;
        Some(Input { slot, plane, band })
    });
    let cost = input.as_ref().map_or(1, |i| 1 + i.plane.edge_count);
    *remaining = remaining.checked_sub(cost).ok_or(Error::WorkLimit)?;
    Ok(input)
}

// Constant, cosine and sine coefficients.
type Harmonic = [f64; 3];

fn value([a, b, c]: Harmonic, t: f64) -> f64 {
    let (sin, cos) = libm::sincos(t);
    a + b * cos + c * sin
}

pub(super) struct Turn<'a> {
    pub band: &'a Wall,
    pub chart: [Harmonic; 2],
    pub weight: Harmonic,
    // Both equations are section height minus rim height, multiplied
    // by the same weight. Opposite signs mean inside for either sign
    // of the weight. At a pole the two values agree.
    pub rims: [Harmonic; 2],
    // Wall azimuth = phase + sense * section angle, with sense +/-1.
    pub phase: f64,
    pub sense: f64,
    pub clearance: f64,
    pub angular: f64,
    pub gap: f64,
}

impl Turn<'_> {
    pub(super) fn clip<'s, F, E>(
        &self,
        body: &Body<F, E>,
        plane: FaceId,
        region: &PlanarRegion,
        slot: usize,
        sweep: &'s mut Sweep,
    ) -> Option<&'s [SectionSpan]> {
        if ![self.gap, self.clearance, self.angular]
            .into_iter()
            .all(f64::is_finite)
        {
            return None;
        }
        sweep.begin_turn();
        self.wall_events(1 - slot, sweep)?;
        let face = &body.faces()[plane.index()];
        let limit = face
            .domain
            .u
            .bounds()
            .into_iter()
            .chain(face.domain.v.bounds())
            .map(f64::abs)
            .fold(1., f64::max);
        let scale = self
            .chart
            .iter()
            .flatten()
            .map(|x| x.abs())
            .fold(limit, f64::max);
        let gap = self.gap + 1024. * f64::EPSILON * scale;
        let rings = region.rings.as_ref()?;
        for (ring, l) in rings.iter().zip(&face.loops) {
            // Preserve the whole-ellipse clearance proof for both
            // polygonal and elliptic rings when the divisor is constant.
            if self.weight == [1., 0., 0.] {
                let ellipse = Shape::Ellipse {
                    center: self.chart.map(|c| c[0]),
                    cosine: self.chart.map(|c| c[1]),
                    sine: self.chart.map(|c| c[2]),
                    reversed: false,
                };
                if separated(ring, &ellipse, gap) {
                    continue;
                }
            }
            let Shape::Polygon(points) = ring else {
                return None;
            };
            for (i, co) in body.loops()[l.index()].coedges.iter().enumerate() {
                let a = points[i];
                let b = points[(i + 1) % points.len()];
                self.segment(a, b, gap, |angle, error| {
                    sweep.crossing(slot, co.edge, angle, error)
                })?;
            }
        }
        sweep.periodic(|t| {
            let mut inside = [false; 2];
            inside[slot] = self.on_plane(t, rings, limit, gap)?;
            let u = self.phase + self.sense * t;
            inside[1 - slot] = self.on_wall(u)?;
            Some(inside)
        })
    }

    // Each line test is a harmonic after clearing the divisor.
    // The projections measured from opposite ends of the segment
    // must also have opposite signs. This test needs no division and
    // excludes a line intersection at infinity.
    fn segment(
        &self,
        a: [f64; 2],
        b: [f64; 2],
        gap: f64,
        mut emit: impl FnMut(f64, f64) -> Option<()>,
    ) -> Option<()> {
        let d = [b[0] - a[0], b[1] - a[1]];
        let len = libm::hypot(d[0], d[1]);
        if len <= gap || !len.is_finite() {
            return None;
        }
        let [x, y] = d.map(|v| v / len);
        let offset = |i: usize, p: [f64; 2]| {
            [
                self.chart[0][i] - p[0] * self.weight[i],
                self.chart[1][i] - p[1] * self.weight[i],
            ]
        };
        let line = core::array::from_fn(|i| {
            let [u, v] = offset(i, a);
            x * v - y * u
        });
        let ends = [a, b].map(|p| {
            core::array::from_fn(|i| {
                let [u, v] = offset(i, p);
                x * u + y * v
            })
        });
        axis::harmonic(line, gap, |t, error| {
            let side = |h: Harmonic| {
                let along = value(h, t);
                let margin = gap + libm::hypot(h[1], h[2]) * (error + 1024. * f64::EPSILON);
                (along.is_finite() && along.abs() > margin).then_some(along > 0.)
            };
            if side(ends[0])? != side(ends[1])? {
                emit(t, error)?;
            }
            Some(())
        })
    }

    fn on_plane(&self, t: f64, rings: &[Shape], limit: f64, gap: f64) -> Option<bool> {
        let w = value(self.weight, t);
        let xy = self.chart.map(|h| value(h, t));
        if !w.is_finite() || !xy.iter().all(|x| x.is_finite()) {
            return None;
        }
        if xy.iter().any(|x| x.abs() > limit * w.abs() + gap) {
            return Some(false);
        }
        if w.abs() <= 1024. * f64::EPSILON {
            return None;
        }
        let point = xy.map(|x| x / w);
        for (i, ring) in rings.iter().enumerate() {
            let inside = match ring {
                Shape::Polygon(points) => inside_polygon(points, point)?,
                _ => ring.contains(point)?,
            };
            if inside != (i == 0) {
                return Some(false);
            }
        }
        Some(true)
    }

    fn on_wall(&self, u: f64) -> Option<bool> {
        if let Some([(lo, _), (hi, _)]) = self.band.sides
            && unwrap(u, lo) >= hi
        {
            return Some(false);
        }
        let [a, b] = self.rims.map(|h| value(h, u));
        (a.is_finite() && b.is_finite() && a != 0. && b != 0.).then_some((a > 0.) != (b > 0.))
    }
    fn wall_events(&self, slot: usize, sweep: &mut Sweep) -> Option<()> {
        let angle = |u: f64| self.sense * (u - self.phase);
        let du = self.angular;
        if let Some(sides) = self.band.sides {
            let [(lo, _), (hi, _)] = sides;
            if lo.abs().max(hi.abs()) > 32. || (hi - lo).min(TAU - (hi - lo)) <= 2. * du {
                return None;
            }
            for (u, id) in sides {
                let [a, b] = self.rims.map(|h| value(h, u));
                if !a.is_finite() || !b.is_finite() || a.abs().min(b.abs()) <= self.clearance {
                    return None;
                }
                if (a > 0.) != (b > 0.) {
                    sweep.crossing(slot, id, angle(u), du)?;
                }
            }
        }
        for (i, rim) in self.rims.iter().enumerate() {
            axis::harmonic(*rim, self.clearance, |u, error| {
                if let Some([(lo, _), (hi, _)]) = self.band.sides {
                    let t = unwrap(u, lo);
                    if (t - lo).min((t - hi).abs()).min(lo + TAU - t) <= du + error {
                        return None;
                    }
                    if t > hi {
                        return Some(());
                    }
                }
                sweep.crossing(slot, self.band.rim_edges[i], angle(u), error)
            })?;
        }
        Some(())
    }
}

fn unwrap(u: f64, lo: f64) -> f64 {
    u + TAU * libm::ceil((lo - u) / TAU)
}

// The seed is separated from all boundary events. A half-open ray
// counts each vertex once without constructing a second polygon.
fn inside_polygon(points: &[[f64; 2]], p: [f64; 2]) -> Option<bool> {
    if !points
        .iter()
        .flatten()
        .chain(&p)
        .all(|x| x.abs() <= MAX_COORDINATE)
    {
        return None;
    }
    let mut inside = false;
    for (&a, &b) in points.iter().zip(points.iter().cycle().skip(1)) {
        if (a[1] > p[1]) != (b[1] > p[1]) {
            let side = orient2d(a, b, p);
            if side == Orientation::Collinear {
                return None;
            }
            inside ^= (side == Orientation::Ccw) == (a[1] < b[1]);
        }
    }
    Some(inside)
}
