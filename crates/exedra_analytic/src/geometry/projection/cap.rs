// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Bound contact near the extremum of a circular cross-section.
use super::{Arc, Chart, Range, enclosure_dot, norm_upper, padded, project};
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
    let m = matrix(a);
    let cut = radius2(m, a.radius())
        .add(dot(d, d))
        .sub(radius2(matrix(b), b.radius()))
        .scale(0.5);
    contains_cut(m.map(|v| dot(v, d)), cut, a.radius(), angle, allowance)
}

fn dot(v: [Range; 2], w: [Range; 2]) -> Range {
    v[0].mul(w[0]).add(v[1].mul(w[1]))
}

// Squared length of a projected circle vector. Keep the two basis
// columns correlated even for frames slightly out of alignment.
fn radius2([u, v]: [[Range; 2]; 2], r: f64) -> Range {
    let x = dot(u, u);
    let y = dot(v, v);
    // cos² + sin² = 1 and |2 sin cos| <= 1.
    let skew = dot(u, v).magnitude();
    Range::checked(x.lo.min(y.lo), x.hi.max(y.hi))
        .add(Range::checked(-skew, skew))
        .scale(r)
        .scale(r)
}

// Dual coordinates measure true radial components in the stored
// frame. A dot product with a frame column can leak axial travel.
fn radial_axes(wall: &Surface) -> Option<[[Range; 3]; 2]> {
    let [x, y, z] = [0, 1, 2].map(|i| wall.frame().rows.map(|r| Range::exact(r[i])));
    let inverse = Range::exact(1.).div(enclosure_dot(enclosure_cross(x, y), z))?;
    Some([enclosure_cross(y, z), enclosure_cross(z, x)].map(|n| n.map(|v| v.mul(inverse))))
}

// A neighboring chart ending at a meridian can confine the section
// even when the two surfaces meet tangentially. Intersect both full
// projections along the meridian normal. The opposite ray also has
// zero projection, so independently exclude the rear half-plane.
pub(crate) fn meridian_distance(
    wall: (&Surface, ParameterDomain),
    other: (&Surface, ParameterDomain),
    angle: f64,
) -> Option<f64> {
    let Surface::Torus(_) = wall.0 else {
        return None;
    };
    let [x, y] = radial_axes(wall.0)?;
    let [c, s] = unit_angle(angle)?;
    let radial = core::array::from_fn(|i| x[i].mul(c).add(y[i].mul(s)));
    let tangent = core::array::from_fn(|i| y[i].mul(c).sub(x[i].mul(s)));
    let a = Chart::new(wall.0, wall.1)?;
    let b = Chart::new(other.0, other.1)?;
    let common = |n| {
        let u = a.project(n);
        let v = b.project(n);
        let lo = u.lo.max(v.lo);
        let hi = u.hi.min(v.hi);
        (lo <= hi).then(|| Range::checked(lo, hi).sub(project(n, a.columns[3])))
    };
    // For |delta| <= pi/2, chord / |tangent projection| =
    // 1 / cos(delta/2) <= sqrt(2).
    if common(radial)?.lo < 0. {
        return None;
    }
    let reach = common(tangent)?
        .scale(core::f64::consts::SQRT_2.next_up())
        .scale(1. + 8. * FRAME_TOLERANCE);
    reach.finite().then(|| reach.magnitude())
}

// At any common point the radius rho in the round chart equals the
// length of the projected cylinder vector plus its projected axis
// offset. Bound the former using both columns, then pay the offset
// using the reverse triangle inequality over the full cylinder height.
pub(crate) fn cylinder_parallel(
    wall: &Surface,
    domain: ParameterDomain,
    cylinder: &Cylinder,
    heights: ParameterRange,
    latitude: f64,
    allowance: f64,
) -> Option<()> {
    let (major, minor) = match wall {
        Surface::Sphere(s) => (0., s.radius()),
        Surface::Torus(t) => (t.major_radius(), t.minor_radius()),
        _ => return None,
    };
    let dual = radial_axes(wall)?;
    let o = wall.frame().rows.map(|r| Range::exact(r[3]));
    let axis = |i: usize| cylinder.frame().rows.map(|r| r[i]);
    let matrix = [0, 1].map(|i| dual.map(|n| project(n, axis(i))));
    let delta = core::array::from_fn(|i| Range::exact(axis(3)[i]).sub(o[i]));
    let offset =
        dual.map(|n| enclosure_dot(n, delta).add(project(n, axis(2)).mul(padded(heights))));
    // Coincident axes leave only rounding noise. Its square may
    // underflow even though the sum safely bounds the offset.
    let shift = (offset[0].magnitude() + offset[1].magnitude()).next_up();
    // |p| - r = (|p|² - r²) / (|p| + r), with denominator at least r.
    let r = Range::exact(cylinder.radius());
    let distortion = radius2(matrix, cylinder.radius())
        .sub(r.mul(r))
        .div(r)?
        .magnitude();
    let error = (shift + distortion).next_up();
    let cut = r
        .sub(Range::exact(major))
        .add(Range::checked(-error, error));
    let [c, _] = unit_angle(latitude)?;
    // At equal azimuth the radial component of the meridian chord is
    // its length times minus the sine of the mean latitude.
    let middle = padded(domain.v).add(Range::exact(latitude)).scale(0.5);
    let [one, zero] = [1., 0.].map(Range::exact);
    let sine = Arc::new(middle).project(zero, one);
    if let Some(length) = cut.sub(c.scale(minor)).div(sine)
        && length.scale(1. + 8. * FRAME_TOLERANCE).magnitude() <= allowance
    {
        return Some(());
    }
    contains_cut([one, zero], cut, minor, latitude, allowance)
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
    fn cylinder_radius_distinguishes_the_two_equators_and_both_returns() {
        use core::f64::consts::{FRAC_PI_2, PI, TAU};
        let frame = Placement3::translate(0., 0., 100.);
        let torus = Surface::torus(frame, 3., 1.).unwrap();
        let test = |r, tilt, latitude, end| {
            let Surface::Cylinder(c) =
                Surface::cylinder(Placement3::rotate_y_then_translate(tilt, 0., 0., 100.), r)
                    .unwrap()
            else {
                unreachable!()
            };
            let domain = ParameterDomain {
                u: ParameterRange::new(0., TAU).unwrap(),
                v: ParameterRange::new(0., end).unwrap(),
            };
            cylinder_parallel(&torus, domain, &c, ParameterRange::UNIT, latitude, 1e-5)
        };
        assert!(test(4., 0., 0., TAU).is_some());
        assert!(test(2., 0., PI, TAU).is_some());
        assert!(test(2., 0., 0., TAU).is_none());
        assert!(test(4. - 1e-8, 0., 0., TAU).is_none());
        assert!(test(4., 1e-6, 0., TAU).is_none());
        // At the tube center radius the latitude is unique only
        // when the chart excludes the lower hemisphere.
        assert!(test(3., 0., FRAC_PI_2, PI).is_some());
        assert!(test(3., 0., FRAC_PI_2, TAU).is_none());
    }

    #[test]
    fn the_meridian_plane_alone_does_not_select_the_forward_ray() {
        use core::f64::consts::{FRAC_PI_2, PI};
        let torus = Surface::torus(Placement3::IDENTITY, 3., 1.).unwrap();
        let domain = ParameterDomain {
            u: ParameterRange::new(0., PI).unwrap(),
            v: ParameterRange::new(0., PI).unwrap(),
        };
        let test = |x, overrun: f64| {
            let cylinder = Surface::cylinder(
                Placement3::rotate_x_then_translate(FRAC_PI_2, x, 0., 0.),
                1.,
            )
            .unwrap();
            let other = ParameterDomain {
                u: domain.u,
                v: ParameterRange::new(-overrun, 1.).unwrap(),
            };
            meridian_distance((&torus, domain), (&cylinder, other), 0.)
        };
        let reach = test(3., 0.).unwrap();
        assert!(reach < 2e-12, "{reach}");
        assert!(test(3., 0.1).unwrap() >= 0.1);
        assert!(test(-3., 0.).is_none());
    }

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
