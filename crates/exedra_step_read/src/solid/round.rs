// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Circular edges and their trims on planar and cylindrical faces.

use super::*;
use core::f64::consts::{PI, TAU};
use exedra_analytic::geometry::Circle;
use exedra_math::{Placement3, cross};

fn column(frame: Placement3, i: usize) -> [f64; 3] {
    frame.rows.map(|row| row[i])
}

impl Entity<'_> {
    pub(super) fn round_parameters(
        self,
        kind: &'static str,
        unit: f64,
    ) -> Result<(Placement3, f64)> {
        let frame = self.follow(kind, 1)?.frame(unit)?;
        let radius = self.arg(kind, 2)?.text().parse::<f64>().unwrap_or(0.) * unit;
        if !radius.is_finite() || radius <= 0. {
            return Err(self.problem(Problem::Expected("positive finite radius")));
        }
        Ok((frame, radius))
    }

    pub(super) fn circle(
        self,
        unit: f64,
        same: bool,
        a: [f64; 3],
        b: [f64; 3],
        closed: bool,
    ) -> Result<(Curve, ParameterRange)> {
        let (frame, radius) = self.round_parameters("CIRCLE", unit)?;
        // Put parameter zero at the start vertex and increase along the
        // canonical edge. Keep the authored centre, radius and support plane.
        let center = column(frame, 3);
        let z = scale(column(frame, 2), if same { 1. } else { -1. });
        let y = normalize(cross(z, sub(a, center))).ok_or_else(|| self.problem(Problem::Axes))?;
        let frame = Placement3::from_axes(cross(y, z), y, z, center);
        let invalid = || self.problem(Problem::Expected("circular edge interval"));
        let curve = Curve::circle(frame, radius).map_err(|_| invalid())?;
        let span = if closed {
            TAU
        } else {
            // Use the same principal-angle projection as a cylindrical trim.
            let [u, _] = Surface::cylinder(frame, radius)
                .map_err(|_| invalid())?
                .parameters(b)
                .ok_or_else(invalid)?;
            let sweep = if u < 0. { u + TAU } else { u };
            if sweep >= TAU {
                return Err(invalid());
            }
            sweep
        };
        Ok((curve, ParameterRange::new(0., span).map_err(|_| invalid())?))
    }
}

pub(super) fn rim(
    surface: &Surface,
    circle: &Circle,
    range: ParameterRange,
    source: Entity<'_>,
) -> Result<TrimCurve> {
    let frame = circle.frame();
    let center = column(frame, 3);
    let x = scale(column(frame, 0), circle.radius());
    let support = surface.frame();
    let project = |p| {
        surface
            .parameters(p)
            .ok_or_else(|| source.problem(Problem::NonFinite))
    };
    if matches!(surface, Surface::Cylinder(_)) {
        let start = project(add(center, x))?;
        let aligned = dot(column(support, 2), column(frame, 2)) > 0.;
        let du = if aligned { range.span() } else { -range.span() };
        Ok(TrimCurve::Line {
            start,
            end: [start[0] + du, start[1]],
        })
    } else {
        let uv = |v| [dot(column(support, 0), v), dot(column(support, 1), v)];
        Ok(TrimCurve::Harmonic {
            origin: project(center)?,
            linear: [0.; 2],
            cosine: uv(x),
            sine: uv(scale(column(frame, 1), circle.radius())),
            range,
        })
    }
}

// Select the adjacent copy of each trim on the unrolled cylinder. A shared
// seam edge gets two independent chart lines, one at each end of the period.
pub(super) fn unwrap_loop(
    curves: &mut [TrimCurve],
    coedges: &[Coedge],
    source: Entity<'_>,
) -> Result<()> {
    let mut previous: Option<f64> = None;
    for (curve, coedge) in curves.iter_mut().zip(coedges) {
        let TrimCurve::Line { start, end } = curve else {
            unreachable!("linear cylinder trims")
        };
        let (a, b) = if coedge.reversed {
            (end, start)
        } else {
            (start, end)
        };
        if let Some(u) = previous {
            let delta = u - a[0];
            // A reversed rim can start a full turn away from its
            // principal angle and another turn across the branch cut.
            let shift = if delta.abs() > 3. * PI {
                (2. * TAU).copysign(delta)
            } else if delta.abs() > PI {
                TAU.copysign(delta)
            } else {
                0.
            };
            a[0] += shift;
            b[0] += shift;
            if (a[0] - u).abs() > PI {
                return Err(source.problem(Problem::Expected("one cylinder period")));
            }
        }
        previous = Some(b[0]);
    }
    Ok(())
}

impl Reader {
    // Some writers use FACE_BOUND for every ring. For complete circles
    // winding identifies a unique candidate. Validation still has to
    // establish separation and containment independently.
    pub(super) fn circular_outer(&self, loops: &[LoopId], sense: Sense) -> Option<usize> {
        let mut outer = None;
        for (i, id) in loops.iter().enumerate() {
            let [
                TrimCurve::Harmonic {
                    cosine,
                    sine,
                    range,
                    ..
                },
            ] = self.parts.trims[id.index()].curves.as_slice()
            else {
                return None;
            };
            if range.span() != TAU {
                return None;
            }
            let reversed = self.parts.loops[id.index()].coedges[0].reversed;
            let det = cosine[0] * sine[1] - cosine[1] * sine[0];
            if !det.is_finite() || det == 0. {
                return None;
            }
            if (det * sense.sign() > 0.) != reversed && outer.replace(i).is_some() {
                return None;
            }
        }
        outer
    }
}
