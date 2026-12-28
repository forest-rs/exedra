// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::super::{Line, Plane, frame_coordinates};
use exedra_math::{add, cross, dot, norm, normalize, scale, sub};

/// The same line on two transverse planes, parameterized by signed distance
/// in model units. The direction follows the cross product of their normals.
/// The origin is the point on the line nearest the first plane's origin.
/// Plane order is retained by [`Self::parameters`].
#[derive(Debug, Clone, PartialEq)]
pub struct PlanePlaneSection {
    line: Line,
    charts: [ChartLine; 2],
    sine: f64,
}

/// A line in native coordinates, including the inverse change of basis
/// used to express a bounded trim relative to it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct ChartLine {
    origin: [f64; 2],
    direction: [f64; 2],
}
impl ChartLine {
    pub(crate) fn vector(self, [x, y]: [f64; 2]) -> [f64; 2] {
        let [u, v] = self.direction;
        let d = u * u + v * v;
        [(x * u + y * v) / d, (y * u - x * v) / d]
    }
    pub(crate) fn point(self, [x, y]: [f64; 2]) -> [f64; 2] {
        self.vector([x - self.origin[0], y - self.origin[1]])
    }
}

impl PlanePlaneSection {
    /// Untrimmed spatial line.
    #[must_use]
    pub fn line(&self) -> &Line {
        &self.line
    }

    /// Native parameters of one point on both supports, in input order.
    /// Returns `None` for non-finite input or overflow.
    #[must_use]
    pub fn parameters(&self, t: f64) -> Option<[[f64; 2]; 2]> {
        let p = self
            .charts
            .map(|c| core::array::from_fn(|i| c.origin[i] + t * c.direction[i]));
        p.iter().flatten().all(|x| x.is_finite()).then_some(p)
    }

    /// Sine of the angle between the plane normals. A distance tolerance
    /// across one support expands by its reciprocal along the other.
    #[must_use]
    pub fn sine(&self) -> f64 {
        self.sine
    }

    pub(crate) fn charts(&self) -> [ChartLine; 2] {
        self.charts
    }
}

/// Construct the intersection of two supporting planes without clipping
/// it to either face. Uses the actual frame bases, including any accepted
/// deviations from orthogonality. Returns `None` for parallel or coincident
/// planes, an angle sine below `1e-6`, or unrepresentable arithmetic.
/// This is a floating-point construction, not a disjointness test.
#[must_use]
pub fn plane_plane(a: &Plane, b: &Plane) -> Option<PlanePlaneSection> {
    let [a, b] = [a.frame(), b.frame()];
    let [p, q] = [a, b].map(|f| f.rows.map(|r| r[3]));
    let [Some(n), Some(m)] =
        [a, b].map(|f| normalize(cross(f.rows.map(|r| r[0]), f.rows.map(|r| r[1]))))
    else {
        return None;
    };
    let axis = cross(n, m);
    let sine = norm(axis);
    if sine < 1e-6 {
        return None;
    }
    let direction = normalize(axis)?;
    let origin = add(p, scale(cross(direction, n), dot(sub(q, p), m) / sine));
    let [Some(first), Some(second)] = [a, b].map(|mut f| {
        let [u, v, _] = frame_coordinates(f, origin)?;
        for row in &mut f.rows {
            row[3] = 0.;
        }
        let [x, y, _] = frame_coordinates(f, direction)?;
        Some(ChartLine {
            origin: [u, v],
            direction: [x, y],
        })
    }) else {
        return None;
    };
    Some(PlanePlaneSection {
        line: Line { origin, direction },
        charts: [first, second],
        sine,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Surface;
    use exedra_math::Placement3;

    #[test]
    fn common_parameter_lifts_to_both_oblique_supports() {
        for x in [0., 100., -1e5] {
            let a = Surface::plane(Placement3::rotate_x_then_translate(0.4, x, 2., -5.)).unwrap();
            let b = Surface::plane(Placement3::rotate_y_then_translate(-0.7, x + 0.1, -2., 1.))
                .unwrap();
            let (Surface::Plane(p), Surface::Plane(q)) = (&a, &b) else {
                unreachable!()
            };
            let cut = plane_plane(p, q).unwrap();
            assert!(plane_plane(p, p).is_none());
            assert!(cut.parameters(f64::NAN).is_none());
            for t in [-3., 0., 2.] {
                let xyz = add(cut.line.origin(), scale(cut.line.direction(), t));
                for (s, uv) in [&a, &b].into_iter().zip(cut.parameters(t).unwrap()) {
                    assert!(norm(sub(s.evaluate(uv).unwrap().point, xyz)) < 1e-10);
                }
            }
        }
    }
}
