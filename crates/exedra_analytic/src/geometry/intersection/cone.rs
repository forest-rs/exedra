// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Sections in cone azimuth. Retaining homogeneous coordinates lets
//! clipping work on a whole turn even when some generators have no
//! finite intersection with the plane.

use super::super::{Cone, Plane, frame_coordinates};
use core::f64::consts::TAU;
use exedra_math::Placement3;

/// A plane section of a regular cone, parameterized by cone azimuth.
/// This covers ellipses, parabolas and hyperbolas without fitting a
/// spline or choosing a branch by sampling. Only the positive-radius
/// side of the cone is evaluable.
#[derive(Debug, Clone, PartialEq)]
pub struct PlaneConeSection {
    plane: Placement3,
    // Each triple represents A + B cos(u) + C sin(u). The native
    // parameters are chart / weight and height / weight respectively.
    pub(crate) chart: [[f64; 3]; 2],
    pub(crate) height: [f64; 3],
    pub(crate) weight: [f64; 3],
    pub(crate) radial: f64,
    radius: f64,
    slope: f64,
}

impl PlaneConeSection {
    /// Plane and cone parameters in that order. Returns `None` on the
    /// other nappe, close to an asymptote, outside two turns of zero,
    /// or for non-finite arithmetic. No face boundaries are checked.
    #[must_use]
    pub fn parameters(&self, u: f64) -> Option<[[f64; 2]; 2]> {
        if !u.is_finite() || u.abs() > 2. * TAU {
            return None;
        }
        let (s, c) = libm::sincos(u);
        let at = |[a, b, d]: [f64; 3]| a + b * c + d * s;
        let w = at(self.weight);
        if w.abs() <= 1024. * f64::EPSILON || w.is_sign_positive() != self.radial.is_sign_positive()
        {
            return None;
        }
        let uv = self.chart.map(|v| at(v) / w);
        let v = at(self.height) / w;
        let r = self.radius + self.slope * v;
        (uv.into_iter().all(f64::is_finite) && v.is_finite() && r.is_finite() && r > 0.)
            .then_some([uv, [u, v]])
    }

    /// Spatial point at the given cone azimuth, with the same restrictions
    /// as [`Self::parameters`]. Accuracy degrades near an asymptote.
    #[must_use]
    pub fn point(&self, u: f64) -> Option<[f64; 3]> {
        let [[x, y], _] = self.parameters(u)?;
        let p = self.plane.transform_point([x, y, 0.]);
        p.into_iter().all(f64::is_finite).then_some(p)
    }
}

/// Construct the support section of a plane and a cone using their
/// actual frame bases. Returns `None` for a plane through or numerically
/// indistinguishable from the apex, a generator parallel to the plane
/// everywhere, or unrepresentable arithmetic. In particular, this does
/// not decide whether an apex cut contains one or two straight lines.
/// A returned support can lie entirely on the excluded nappe.
#[must_use]
pub fn plane_cone(plane: &Plane, cone: &Cone) -> Option<PlaneConeSection> {
    let mut frame = plane.frame();
    let axis = |i: usize| cone.frame().rows.map(|r| r[i]);
    let o = frame_coordinates(frame, axis(3))?;
    for row in &mut frame.rows {
        row[3] = 0.;
    }
    let [Some(x), Some(y), Some(z)] = [0, 1, 2].map(|i| frame_coordinates(frame, axis(i))) else {
        return None;
    };
    let r = cone.radius();
    let m = cone.slope();
    // In the plane frame the third coordinate must vanish:
    // o.z + z.z*v + (r+m*v)*(x.z*cos(u)+y.z*sin(u)) = 0.
    // Clearing the divisor cancels the angular terms in the radial
    // numerator. Its sign together with the weight selects the nappe.
    let scale = 1. + m.abs();
    let radius = r / scale;
    let slope = m / scale;
    let weight = [z[2] / scale, slope * x[2], slope * y[2]];
    let height = [-o[2] / scale, -radius * x[2], -radius * y[2]];
    let radial = radius * z[2] - slope * o[2];
    let size = axis(3)
        .into_iter()
        .chain(plane.frame().rows.map(|r| r[3]))
        .map(f64::abs)
        .fold(r, f64::max);
    if radial.abs() <= 1024. * f64::EPSILON * size
        || weight.iter().all(|v| v.abs() <= 1024. * f64::EPSILON)
    {
        return None;
    }
    let chart = core::array::from_fn(|j| {
        let direction = [0., x[j], y[j]];
        core::array::from_fn(|i| o[j] * weight[i] + z[j] * height[i] + radial * direction[i])
    });
    chart
        .iter()
        .flatten()
        .chain(&weight)
        .chain(&height)
        .chain([&radial])
        .all(|a| a.is_finite())
        .then_some(PlaneConeSection {
            plane: plane.frame(),
            chart,
            height,
            weight,
            radial,
            radius: r,
            slope: m,
        })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Surface;
    use core::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};
    use exedra_math::{norm, sub};

    #[test]
    fn plane_and_cone_lifts_agree_on_both_sides_of_infinity() {
        for m in [1., -1.] {
            for offset in [0., 100.] {
                let wall = Surface::cone(
                    Placement3::rotate_z_then_translate(0., offset, 2., -3.),
                    2.,
                    m,
                )
                .unwrap();
                let Surface::Cone(cone) = &wall else {
                    unreachable!()
                };
                for tilt in [0., 0.4, FRAC_PI_4, 1.1, FRAC_PI_2] {
                    let flat = Surface::plane(Placement3::rotate_y_then_translate(
                        tilt,
                        offset + 1.,
                        2.,
                        -3.,
                    ))
                    .unwrap();
                    let Surface::Plane(plane) = &flat else {
                        unreachable!()
                    };
                    let Some(section) = plane_cone(plane, cone) else {
                        panic!()
                    };
                    let mut accepted = 0;
                    for i in -64..=64 {
                        let t = f64::from(i) * PI / 32.;
                        let Some([uv, st]) = section.parameters(t) else {
                            continue;
                        };
                        let p = section.point(t).unwrap();
                        assert_eq!(st[0], t);
                        assert_eq!(flat.evaluate(uv).unwrap().point, p);
                        assert!(norm(sub(wall.evaluate(st).unwrap().point, p)) < 1e-9);
                        accepted += 1;
                    }
                    assert!(accepted > 0);
                    if tilt == FRAC_PI_4 {
                        assert!(section.parameters(if m > 0. { PI } else { 0. }).is_none());
                    }
                    if tilt == FRAC_PI_2 {
                        assert!(section.point(PI).is_none());
                        assert!(section.point(FRAC_PI_2).is_none());
                    }
                }
            }
        }
    }

    #[test]
    fn a_plane_containing_the_apex_is_not_a_regular_conic() {
        let Surface::Cone(c) = Surface::cone(Placement3::IDENTITY, 1., 1.).unwrap() else {
            unreachable!()
        };
        for tilt in [0., 0.7, FRAC_PI_4, FRAC_PI_2] {
            let Surface::Plane(p) =
                Surface::plane(Placement3::rotate_y_then_translate(tilt, 0., 0., -1.)).unwrap()
            else {
                unreachable!()
            };
            assert!(plane_cone(&p, &c).is_none());
        }
    }
}
