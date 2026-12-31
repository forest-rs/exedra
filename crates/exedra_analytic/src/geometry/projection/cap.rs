// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Bound contact near the extremum of a circular cross-section.
use super::{Arc, Range, enclosure_dot, norm_upper, padded, project};
use crate::geometry::{
    Cylinder, FRAME_TOLERANCE, ParameterDomain, ParameterRange, Plane, Surface,
    enclosure::{enclosure_cross, unit_angle},
};

// At a tangent generator the transverse projection has unbounded stretch.
// Bound the entire circular cap instead. In cylinder coordinates every
// intersection satisfies x X + y Y = d - z V, with X² + Y² = r².
// If those points and the known generator project at least h along the
// same unit direction, each lies within sqrt(2 r (r-h)) of its pole.
// This includes both branches of a near-tangent cut and every height.
pub(crate) fn narrow_cap(
    plane: &Plane,
    cylinder: &Cylinder,
    heights: ParameterRange,
    angle: f64,
    allowance: f64,
) -> Option<()> {
    let ([x, y, z], offset) = plane_in_frame(plane, cylinder.frame());
    let cut = offset.sub(z.mul(padded(heights)));
    contains_cut([x, y], cut, cylinder.radius(), angle, allowance)
}

// At azimuth u, a torus cuts the radial plane in a circle about
// R (cos u, sin u, 0). A sphere has R = 0. Project the cutting plane
// onto that circle for every azimuth, retaining the center offset.
pub(crate) fn parallel_cap(
    plane: &Plane,
    wall: &Surface,
    domain: ParameterDomain,
    latitude: f64,
    allowance: f64,
) -> Option<()> {
    let (major, minor) = match wall {
        Surface::Sphere(s) => (0., s.radius()),
        Surface::Torus(t) => (t.major_radius(), t.minor_radius()),
        _ => return None,
    };
    let ([x, y, z], offset) = plane_in_frame(plane, wall.frame());
    let radial = Arc::new(padded(domain.u)).project(x, y);
    let cut = offset.sub(radial.scale(major));
    contains_cut([radial, z], cut, minor, latitude, allowance)
}

fn plane_in_frame(plane: &Plane, frame: exedra_math::Placement3) -> ([Range; 3], Range) {
    let column = |i: usize| plane.frame().rows.map(|r| Range::exact(r[i]));
    let normal = enclosure_cross(column(0), column(1));
    let [x, y, z] = [0, 1, 2].map(|i| project(normal, frame.rows.map(|r| r[i])));
    let delta = core::array::from_fn(|i| {
        Range::exact(plane.frame().rows[i][3]).sub(Range::exact(frame.rows[i][3]))
    });
    ([x, y, z], enclosure_dot(normal, delta))
}

// Project both cylinders onto the first radial frame. At a common point
// M a = d + N b, where a,b are circular coordinates, M,N the projected
// bases and d the projected difference between the two axis points.
// Squaring |M a - d| gives a strip containing the entire intersection:
// 2 a · (Mᵀ d) = |M a|² + |d|² - |N b|².
// The axis points vary independently over both finite height intervals.
// No exact parallelism or orthogonality assumption is needed.
pub(crate) fn cylinder_cap(
    walls: [(&Cylinder, ParameterRange); 2],
    angle: f64,
    allowance: f64,
) -> Option<()> {
    let [(a, ha), (b, hb)] = walls;
    let basis = [0, 1].map(|i| a.frame().rows.map(|r| Range::exact(r[i])));
    let delta = core::array::from_fn(|i| {
        Range::exact(b.frame().rows[i][3]).sub(Range::exact(a.frame().rows[i][3]))
    });
    let axis = |wall: &Cylinder, i: usize| wall.frame().rows.map(|r| r[i]);
    let d = basis.map(|v| {
        enclosure_dot(v, delta)
            .add(project(v, axis(b, 2)).mul(padded(hb)))
            .sub(project(v, axis(a, 2)).mul(padded(ha)))
    });
    let matrix = |wall: &Cylinder| [0, 1].map(|i| basis.map(|v| project(v, axis(wall, i))));
    let dot = |v: [Range; 2], w: [Range; 2]| v[0].mul(w[0]).add(v[1].mul(w[1]));
    let radius2 = |[u, v]: [[Range; 2]; 2], r: f64| {
        let x = dot(u, u);
        let y = dot(v, v);
        // cos² + sin² = 1 and |2 sin cos| <= 1.
        let skew = dot(u, v).magnitude();
        Range::checked(x.lo.min(y.lo), x.hi.max(y.hi))
            .add(Range::checked(-skew, skew))
            .scale(r)
            .scale(r)
    };
    let m = matrix(a);
    let cut = radius2(m, a.radius())
        .add(dot(d, d))
        .sub(radius2(matrix(b), b.radius()))
        .scale(0.5);
    contains_cut(m.map(|v| dot(v, d)), cut, a.radius(), angle, allowance)
}

fn contains_cut(
    [x, y]: [Range; 2],
    cut: Range,
    radius: f64,
    angle: f64,
    allowance: f64,
) -> Option<()> {
    if !allowance.is_finite() || allowance <= 0. {
        return None;
    }
    let [c, s] = unit_angle(angle)?;
    let generator = x.mul(c).add(y.mul(s)).scale(radius);
    if !cut.finite() || !generator.finite() {
        return None;
    }
    let lower = cut.lo.min(generator.lo).max(-cut.hi.max(generator.hi));
    if lower <= 0. {
        return None;
    }
    let height = Range::exact(lower).div(Range::exact(norm_upper([x, y])?))?;
    let depth = Range::exact(radius).sub(height);
    let diameter2 = depth.scale(radius).scale(8.);
    let local = Range::exact(allowance).div(Range::exact(1. + 8. * FRAME_TOLERANCE))?;
    (diameter2.finite() && diameter2.hi >= 0. && diameter2.hi <= local.mul(local).lo).then_some(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::Surface;
    use exedra_math::Placement3;

    #[test]
    fn a_tangent_parallel_must_cover_both_returns_at_every_azimuth() {
        use core::f64::consts::{FRAC_PI_2, TAU};
        let torus = Surface::torus(Placement3::IDENTITY, 3., 1.).unwrap();
        let domain = ParameterDomain {
            u: ParameterRange::new(0., TAU).unwrap(),
            v: ParameterRange::new(0., TAU).unwrap(),
        };
        let check = |tilt, h, v| {
            let Surface::Plane(p) =
                Surface::plane(Placement3::rotate_x_then_translate(tilt, 0., 0., h)).unwrap()
            else {
                unreachable!()
            };
            parallel_cap(&p, &torus, domain, v, 1e-5)
        };
        assert!(check(0., 1., FRAC_PI_2).is_some());
        assert!(check(0., -1., -FRAC_PI_2).is_some());
        assert!(check(0., 1., -FRAC_PI_2).is_none());
        // A plane offset of only 1e-8 gives two circles more than
        // 1e-4 from the top. A small tilt produces the same problem.
        assert!(check(0., 1. - 1e-8, FRAC_PI_2).is_none());
        assert!(check(1e-8, 1., FRAC_PI_2).is_none());
    }

    #[test]
    fn nested_and_external_tangencies_need_an_isolated_generator() {
        use core::f64::consts::PI;
        let wall = |x, tilt, r| {
            let Surface::Cylinder(c) =
                Surface::cylinder(Placement3::rotate_y_then_translate(tilt, x, 0., 0.), r).unwrap()
            else {
                unreachable!()
            };
            c
        };
        let first = wall(0., 0., 1.);
        let test = |other: &Cylinder, u| {
            cylinder_cap(
                [
                    (&first, ParameterRange::UNIT),
                    (other, ParameterRange::UNIT),
                ],
                u,
                1e-5,
            )
        };
        assert!(test(&wall(2., 0., 1.), 0.).is_some());
        assert!(test(&wall(0.5, 0., 0.5), 0.).is_some());
        assert!(test(&wall(1., PI, 2.), PI).is_some());
        assert!(test(&first, 0.).is_none());
        assert!(test(&wall(2., 0., 1.), PI).is_none());
        assert!(test(&wall(2., -0.001, 1.), 0.).is_none());
        // A secant pair has two generators. Test against the actual
        // distance to the other one over several orders of magnitude.
        for h in [1e-5, 1e-4, 1e-3, 1e-2, 0.1] {
            let b = wall(2. * libm::cos(h), 0., 1.);
            let circle = [(&first, ParameterRange::UNIT), (&b, ParameterRange::UNIT)];
            let chord = 2. * libm::sin(h);
            assert!(cylinder_cap(circle, h, 0.99 * chord).is_none());
            assert!(cylinder_cap(circle, h, 1.01 * chord).is_some());
        }
    }
    #[test]
    fn tangent_cap_includes_both_roots_and_the_full_height_interval() {
        let wall = |x| {
            let Surface::Cylinder(c) =
                Surface::cylinder(Placement3::translate(x, 0., 0.), 1.).unwrap()
            else {
                unreachable!()
            };
            c
        };
        let plane = |x, tilt: f64| {
            let (s, c) = libm::sincos(tilt);
            let frame = Placement3::from_axes([0., 1., 0.], [-s, 0., c], [c, 0., s], [x, 0., 0.]);
            let Surface::Plane(p) = Surface::plane(frame).unwrap() else {
                unreachable!()
            };
            p
        };
        let h = ParameterRange::UNIT;
        for datum in [0., 1e8, -1e8] {
            let w = wall(datum);
            assert!(narrow_cap(&plane(datum + 1., 0.), &w, h, 0., 1e-5).is_some());
            assert!(
                narrow_cap(&plane(datum - 1., 0.), &w, h, core::f64::consts::PI, 1e-5).is_some()
            );
            assert!(narrow_cap(&plane(datum - 1., 0.), &w, h, 0., 1e-5).is_none());
        }
        // A plane meets the generator at the bottom, then cuts two
        // distinct branches higher up. Neither may be lost to tangency.
        let w = wall(0.);
        assert!(narrow_cap(&plane(1., 1e-6), &w, h, 0., 1e-5).is_none());
        assert!(narrow_cap(&plane(1., 0.), &w, h, 0., 1e-12).is_none());
        for theta in [0.0001, 0.001, 0.01, 0.1] {
            let secant = plane(libm::cos(theta), 0.);
            let chord = 2. * libm::sin(theta);
            assert!(narrow_cap(&secant, &w, h, theta, chord * 0.999).is_none());
            assert!(narrow_cap(&secant, &w, h, theta, chord * 1.01).is_some());
        }
    }
}
