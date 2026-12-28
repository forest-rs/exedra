// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Linear functionals on a planar chart. Minima on a closed face
//! occur on the outer loop, including extrema inside curved trims.

use super::{Arc, Chart, Range, clearance, enclosure_dot, padded};
use crate::geometry::{
    ParameterDomain, ParameterRange, Plane, Surface,
    enclosure::{enclosure_cross, unit_angle},
};

pub(crate) struct PlaneProjection {
    origin: Range,
    u: Range,
    v: Range,
}

impl PlaneProjection {
    fn vector(&self, [x, y]: [f64; 2]) -> Range {
        self.u.mul(Range::exact(x)).add(self.v.mul(Range::exact(y)))
    }

    pub(crate) fn point(&self, uv: [f64; 2]) -> f64 {
        self.origin.add(self.vector(uv)).lo
    }

    pub(crate) fn arc(
        &self,
        center: [f64; 2],
        cosine: [f64; 2],
        sine: [f64; 2],
        range: ParameterRange,
    ) -> f64 {
        let [a, b] = range.bounds();
        self.origin
            .add(self.vector(center))
            .add(Arc::new(Range::checked(a, b)).project(self.vector(cosine), self.vector(sine)))
            .lo
    }

    /// Signed clearance beyond a supporting plane of a bounded wall.
    /// Aim the normal at the planar chart center. Only the outward
    /// projection of the entire wall certifies the supporting offset.
    pub(crate) fn beyond_wall(
        plane: &Plane,
        domain: ParameterDomain,
        wall: &Surface,
        bounds: ParameterDomain,
        gap: f64,
    ) -> Option<Self> {
        let mid = |r: ParameterRange| r.at(0.5);
        let center = plane
            .frame()
            .transform_point([mid(domain.u)?, mid(domain.v)?, 0.]);
        let slope = match wall {
            Surface::Cylinder(_) => 0.,
            Surface::Cone(c) => c.slope(),
            _ => return None,
        };
        let [x, y, _] = crate::geometry::frame_coordinates(wall.frame(), center)?;
        let length = libm::hypot(x, y);
        if length == 0. {
            return None;
        }
        let axis = wall
            .frame()
            .rows
            .map(|r| (x / length) * r[0] + (y / length) * r[1] - slope * r[2]);
        let direction = axis.map(Range::exact);
        let limit = Chart::new(wall, bounds)?
            .project(direction)
            .add(clearance(axis, gap)?);
        let dot =
            |i: usize| enclosure_dot(direction, plane.frame().rows.map(|r| Range::exact(r[i])));
        Some(Self {
            origin: dot(3).sub(limit),
            u: dot(0),
            v: dot(1),
        })
    }

    /// If the entire planar chart lies on one side of a radial plane,
    /// all possible contacts lie in one open half turn, modulo a period.
    pub(super) fn half_turn(
        plane: &Plane,
        domain: ParameterDomain,
        wall: &Surface,
        center: f64,
    ) -> Option<Range> {
        let start = center - core::f64::consts::FRAC_PI_2;
        let p = Self::radial(plane, wall, start, 1.)?;
        let side = p
            .origin
            .add(p.u.mul(padded(domain.u)))
            .add(p.v.mul(padded(domain.v)));
        let end = (start + core::f64::consts::PI.next_up()).next_up();
        (side.lo > 0.).then(|| Range::checked(start, end))
    }

    // Signed distance in wall coordinates from the radial plane at
    // the end of the trace. Use the dual basis so the axis contributes
    // exactly zero even when the stored frame isn't quite orthogonal.
    fn radial(plane: &Plane, wall: &Surface, end: f64, sign: f64) -> Option<Self> {
        let column = |s: exedra_math::Placement3, i: usize| s.rows.map(|r| Range::exact(r[i]));
        let [x, y, z, o] = [0, 1, 2, 3].map(|i| column(wall.frame(), i));
        let [c, s] = unit_angle(end)?;
        let radial = core::array::from_fn(|i| x[i].mul(c).add(y[i].mul(s)));
        let n = enclosure_cross(z, radial);
        let scale = Range::exact(sign).div(enclosure_dot(enclosure_cross(x, y), z))?;
        let dot = |i| enclosure_dot(n, column(plane.frame(), i));
        Some(Self {
            origin: dot(3).sub(enclosure_dot(n, o)).mul(scale),
            u: dot(0).mul(scale),
            v: dot(1).mul(scale),
        })
    }
}

/// Maximum lateral travel at the trace radius needed to reach any
/// common azimuth outside the trace. The outline supplies lower bounds
/// for linear functionals over the actual trimmed plane.
pub(crate) fn angular_slack(
    plane: &Plane,
    wall: &Surface,
    domain: ParameterDomain,
    angles: [f64; 2],
    minimum: impl Fn(&PlaneProjection) -> Option<f64>,
) -> Option<f64> {
    let radius = match wall {
        Surface::Cylinder(c) => Range::exact(c.radius()),
        Surface::Cone(c) => {
            Range::exact(c.radius()).add(Range::exact(c.slope()).mul(padded(domain.v)))
        }
        _ => return None,
    };
    if radius.lo <= 0. || !radius.finite() {
        return None;
    }
    let [a, b] = angles;
    let u = padded(domain.u);
    let mut slack = 0_f64;
    for (end, sign, delta) in [
        (a.min(b), 1., a.min(b) - u.lo),
        (a.max(b), -1., u.hi - a.max(b)),
    ] {
        if delta <= 0. {
            continue;
        }
        if delta <= 1024. * f64::EPSILON * end.abs().max(1.) {
            slack = slack.max((delta.next_up() * radius.hi).next_up());
            continue;
        }
        // At angular distance t beyond the end the signed projection
        // is -r sin(t). The chord at radius R is R sin(t)/cos(t/2).
        // A half turn could reach the opposite ray. Keep it unresolved.
        let half = delta.next_up() * 0.5;
        if half >= core::f64::consts::FRAC_PI_2 {
            return None;
        }
        let [cos, _] = unit_angle(half)?;
        let limit = minimum(&PlaneProjection::radial(plane, wall, end, sign)?)?;
        let travel = Range::exact((-limit).max(0.))
            .mul(Range::exact(radius.hi))
            .div(Range::exact(radius.lo).mul(cos))?;
        slack = slack.max(travel.hi);
    }
    Some(slack)
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::{FRAC_PI_2, PI, TAU};
    use exedra_math::Placement3;

    #[test]
    fn a_returning_arc_can_cross_the_radial_plane_between_its_ends() {
        let Surface::Plane(plane) = Surface::plane(Placement3::IDENTITY).unwrap() else {
            unreachable!()
        };
        let wall = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap();
        let p = PlaneProjection::radial(&plane, &wall, 0., 1.).unwrap();
        let range = ParameterRange::new(PI, TAU).unwrap();
        assert!(p.point([-1., 0.5]) > 0. && p.point([1., 0.5]) > 0.);
        let lo = p.arc([0., 0.5], [1., 0.], [0., 1.], range);
        assert!(lo <= -0.5 && lo > -0.50000001);
        let domain = ParameterDomain {
            u: ParameterRange::new(-PI, FRAC_PI_2).unwrap(),
            v: ParameterRange::UNIT,
        };
        // Beyond a half turn the same half-space contains both rays.
        assert!(angular_slack(&plane, &wall, domain, [0., FRAC_PI_2], |_| Some(0.)).is_none());
    }
}
