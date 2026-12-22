// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Conic edges and their trims on planar and periodic faces.

use super::*;
use core::f64::consts::{PI, TAU};
use exedra_math::{Placement3, cross};

fn column(frame: Placement3, i: usize) -> [f64; 3] {
    frame.rows.map(|row| row[i])
}

impl Entity<'_> {
    pub(super) fn cone(self, unit: f64) -> Result<Surface> {
        const KIND: &str = "CONICAL_SURFACE";
        let (frame, radius) = self.round_parameters(KIND, unit)?;
        let angle = self.arg(KIND, 3)?.text().parse::<f64>().unwrap_or(0.);
        if !(angle > 0. && angle < core::f64::consts::FRAC_PI_2) {
            return Err(self.problem(Problem::Expected("cone semi-angle in (0, pi/2)")));
        }
        // The native chart uses axial height, not slant distance.
        let (sin, cos) = exedra_math::Real::sin_cos(angle);
        Surface::cone(frame, radius, sin / cos).map_err(|_| self.problem(Problem::Expected("cone")))
    }

    pub(super) fn round_parameters(
        self,
        kind: &'static str,
        unit: f64,
    ) -> Result<(Placement3, f64)> {
        let frame = self.follow(kind, 1)?.frame(unit)?;
        Ok((frame, self.radius(kind, unit)?))
    }

    pub(super) fn radius(self, kind: &'static str, unit: f64) -> Result<f64> {
        let radius = self.arg(kind, 2)?.text().parse::<f64>().unwrap_or(0.) * unit;
        if !radius.is_finite() || radius <= 0. {
            return Err(self.problem(Problem::Expected("positive finite radius")));
        }
        Ok(radius)
    }

    pub(super) fn conic(
        self,
        unit: f64,
        same: bool,
        a: [f64; 3],
        b: [f64; 3],
        closed: bool,
    ) -> Result<(Curve, ParameterRange)> {
        let ellipse = self.find("ELLIPSE")?.is_some();
        let kind = if ellipse { "ELLIPSE" } else { "CIRCLE" };
        let (frame, major) = self.round_parameters(kind, unit)?;
        let center = column(frame, 3);
        let z = scale(column(frame, 2), if same { 1. } else { -1. });
        // Circles have no distinguished major axis. Use a common basis
        // across independently authored arcs, even when their reference
        // directions differ. For a closed circle keep the seam at zero.
        let x = if ellipse {
            column(frame, 0)
        } else if closed {
            sub(a, center)
        } else if z[0].abs() < 0.9 {
            [1., 0., 0.]
        } else {
            [0., 1., 0.]
        };
        let y = normalize(cross(z, x)).ok_or_else(|| self.problem(Problem::Axes))?;
        let frame = Placement3::from_axes(cross(y, z), y, z, center);
        let invalid = || self.problem(Problem::Expected("conic edge interval"));
        let curve = if ellipse {
            let minor = self
                .arg(kind, 3)?
                .text()
                .parse::<f64>()
                .map_err(|_| invalid())?
                * unit;
            Curve::ellipse(frame, major, minor)
                .map_err(|_| self.problem(Problem::Expected("ordered positive ellipse radii")))?
        } else {
            Curve::circle(frame, major).map_err(|_| invalid())?
        };
        let angle = |p| {
            let u = match &curve {
                Curve::Circle(c) => c.parameter(p),
                Curve::Ellipse(e) => e.parameter(p),
                _ => unreachable!(),
            }
            .ok_or_else(invalid)?;
            Ok::<_, DataError>(if u < 0. { u + TAU } else { u })
        };
        let start = if closed && !ellipse { 0. } else { angle(a)? };
        let end = if closed {
            start + TAU
        } else {
            let end = angle(b)?;
            let end = if end < start { end + TAU } else { end };
            if end - start >= TAU {
                return Err(invalid());
            }
            end
        };
        Ok((
            curve,
            ParameterRange::new(start, end).map_err(|_| invalid())?,
        ))
    }
}

pub(super) fn angles(curve: &TrimCurve, axis: usize) -> [f64; 2] {
    match curve {
        TrimCurve::Line { start, end } => [start[axis], end[axis]],
        TrimCurve::Harmonic {
            origin,
            linear,
            range,
            ..
        } => range.bounds().map(|t| origin[axis] + linear[axis] * t),
        TrimCurve::ProjectedRim { .. } => {
            [0., 1.].map(|t| curve.evaluate(t).expect("checked rim endpoint")[axis])
        }
        _ => unreachable!("generator splines are unwrapped as lines"),
    }
}

// Select the adjacent copy of each trim on the unrolled surface. A shared
// seam edge gets two independent chart lines, one at each end of the period.
pub(super) fn unwrap_loop(
    curves: &mut [TrimCurve],
    coedges: &[Coedge],
    source: Entity<'_>,
    axis: usize,
) -> Result<()> {
    let mut previous: Option<f64> = None;
    for (curve, coedge) in curves.iter_mut().zip(coedges) {
        let [mut a, mut b] = angles(curve, axis);
        if coedge.reversed {
            core::mem::swap(&mut a, &mut b);
        }
        if let Some(u) = previous {
            let delta = u - a;
            // A reversed rim can start a full turn away from its
            // principal angle and another turn across the branch cut.
            let count = if delta.abs() > 3. * PI {
                2
            } else if delta.abs() > PI {
                1
            } else {
                0
            };
            let copy = if delta < 0. { -count } else { count };
            let shift = f64::from(copy) * TAU;
            match curve {
                TrimCurve::Line { start, end } => {
                    start[axis] += shift;
                    end[axis] += shift;
                }
                TrimCurve::Harmonic { origin, .. } => origin[axis] += shift,
                TrimCurve::ProjectedRim { turns, .. } => *turns = copy,
                _ => unreachable!(),
            }
            b += shift;
            if (a + shift - u).abs() > PI {
                return Err(source.problem(Problem::Expected("one angular period")));
            }
        }
        previous = Some(b);
    }
    Ok(())
}

// A vertex and its incident curves may have independently rounded coordinates.
// Derive a shared chart corner without changing either 3D curve. The body
// checks the full correspondence of both trims, including their endpoints.
pub(super) fn join_projected(
    surface: &Surface,
    edges: &[Edge<u64>],
    uses: &[Coedge],
    curves: &mut [TrimCurve],
) {
    let geometry = |i: usize| edges[uses[i].edge.index()].regular().unwrap().0;
    for i in 0..uses.len() {
        let j = (i + 1) % uses.len();
        if matches!(surface, Surface::Torus(_)) {
            // At a corner, one circle fixes U and the other fixes V.
            // Do not change the branch or close a missing turn.
            let TrimCurve::Line { start: a, end: b } = curves[i] else {
                continue;
            };
            let TrimCurve::Line { start: c, end: d } = curves[j] else {
                continue;
            };
            let end_i = if uses[i].reversed { a } else { b };
            let start_j = if uses[j].reversed { d } else { c };
            for axis in 0..2 {
                if (end_i[axis] - start_j[axis]).abs() >= PI {
                    continue;
                }
                let (k, fixed) = match (a[axis] == b[axis], c[axis] == d[axis]) {
                    (true, false) => (j, a[axis]),
                    (false, true) => (i, c[axis]),
                    _ => continue,
                };
                if let TrimCurve::Line { start, end } = &mut curves[k] {
                    let corner = if (k == j) != uses[k].reversed {
                        start
                    } else {
                        end
                    };
                    corner[axis] = fixed;
                }
            }
            continue;
        }
        let (line, rim) = match (geometry(i), geometry(j)) {
            (Curve::Line(_), Curve::Circle(_)) => (i, j),
            (Curve::Circle(_), Curve::Line(_)) => (j, i),
            _ => continue,
        };
        // At a join we need the end of i and the start of j in traversal order.
        let at_start = |k: usize| (k == j) != uses[k].reversed;
        let Some(p) = curves[rim].evaluate(if at_start(rim) { 0. } else { 1. }) else {
            continue;
        };
        let TrimCurve::Line { start, end } = &mut curves[line] else {
            continue;
        };
        let corner = if at_start(line) { start } else { end };
        if matches!(surface, Surface::Plane(_)) {
            *corner = p;
        } else if (corner[0] - p[0]).abs() < PI {
            // On a surface of revolution the generator fixes the angle,
            // while the circle fixes the height. Keep the unwrapped turn.
            corner[1] = p[1];
            let angle = corner[0];
            if let TrimCurve::Line { start, end } = &mut curves[rim] {
                let u = if at_start(rim) { start } else { end };
                u[0] = angle;
            }
        }
    }
}
