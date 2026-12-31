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
        self.u.scale(x).add(self.v.scale(y))
    }

    pub(crate) fn point(&self, uv: [f64; 2]) -> f64 {
        self.origin.add(self.vector(uv)).lo
    }

    fn arc_range(
        &self,
        center: [f64; 2],
        cosine: [f64; 2],
        sine: [f64; 2],
        range: ParameterRange,
    ) -> Range {
        let [a, b] = range.bounds();
        self.origin
            .add(self.vector(center))
            .add(Arc::new(Range::checked(a, b)).project(self.vector(cosine), self.vector(sine)))
    }

    pub(crate) fn arc(
        &self,
        center: [f64; 2],
        cosine: [f64; 2],
        sine: [f64; 2],
        range: ParameterRange,
    ) -> f64 {
        self.arc_range(center, cosine, sine, range).lo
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
        let dot = |i: usize| super::project(direction, plane.frame().rows.map(|r| r[i]));
        Some(Self {
            origin: dot(3).sub(limit),
            u: dot(0),
            v: dot(1),
        })
    }

    fn domain_minimum(&self, domain: ParameterDomain) -> f64 {
        self.origin
            .add(self.u.mul(padded(domain.u)))
            .add(self.v.mul(padded(domain.v)))
            .lo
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
        let end = (start + core::f64::consts::PI.next_up()).next_up();
        (p.domain_minimum(domain) > 0.).then(|| Range::checked(start, end))
    }

    // Signed distance in wall coordinates from the radial plane at
    // the end of the trace. Use the dual basis so the axis contributes
    // exactly zero even when the stored frame isn't quite orthogonal.
    fn radial(plane: &Plane, wall: &Surface, end: f64, sign: f64) -> Option<Self> {
        let (n, o, scale) = radial_basis(wall, end, sign)?;
        let column = |s: exedra_math::Placement3, i: usize| s.rows.map(|r| Range::exact(r[i]));
        let dot = |i| enclosure_dot(n, column(plane.frame(), i));
        Some(Self {
            origin: dot(3).sub(enclosure_dot(n, o)).mul(scale),
            u: dot(0).mul(scale),
            v: dot(1).mul(scale),
        })
    }
}

fn radial_basis(wall: &Surface, end: f64, sign: f64) -> Option<([Range; 3], [Range; 3], Range)> {
    let column = |s: exedra_math::Placement3, i: usize| s.rows.map(|r| Range::exact(r[i]));
    let [x, y, z, o] = [0, 1, 2, 3].map(|i| column(wall.frame(), i));
    let [c, s] = unit_angle(end)?;
    let radial = core::array::from_fn(|i| x[i].mul(c).add(y[i].mul(s)));
    let n = enclosure_cross(z, radial);
    let scale = Range::exact(sign).div(enclosure_dot(enclosure_cross(x, y), z))?;
    Some((n, o, scale))
}

// A level rim on a cylinder or cone can meet a curved patch. First
// enclose all common heights in the wall frame. Then bound the distance
// outside the two radial planes of the rim using the complete patch.
pub(crate) fn rim_distance(
    patch: (&Surface, ParameterDomain),
    wall: (&Surface, ParameterDomain),
    ends: [[f64; 2]; 2],
) -> Option<f64> {
    let [[a, h], [b, k]] = ends;
    if h != k || a == b {
        return None;
    }
    let slope = match wall.0 {
        Surface::Cylinder(_) => 0.,
        Surface::Cone(c) => c.slope().abs(),
        _ => return None,
    };
    let [lo, hi] = super::common_heights(patch, wall, ends)?;
    let dz = Range::checked(lo, hi).sub(Range::exact(h)).magnitude();
    let chart = Chart::new(patch.0, patch.1)?;
    let travel = lateral_travel(wall.0, wall.1, [a, b], |end, sign| {
        let (n, o, scale) = radial_basis(wall.0, end, sign)?;
        let distance = chart.project(n).sub(enclosure_dot(n, o)).mul(scale);
        distance.finite().then_some(distance.lo)
    })?;
    // Follow the generator to the level of the rim, then the chord
    // to its nearest end. Include the allowed frame distortion.
    let distance = Range::exact(dz)
        .mul(Range::exact(1.).add(Range::exact(slope)))
        .add(Range::exact(travel))
        .scale(1. + 8. * crate::geometry::FRAME_TOLERANCE);
    distance.finite().then_some(distance.hi)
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
    lateral_travel(wall, domain, angles, |end, sign| {
        minimum(&PlaneProjection::radial(plane, wall, end, sign)?)
    })
}

fn lateral_travel(
    wall: &Surface,
    domain: ParameterDomain,
    angles: [f64; 2],
    minimum: impl Fn(f64, f64) -> Option<f64>,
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
    let [lo, hi] = [a.min(b), a.max(b)];
    let mut reach = [(lo - u.lo).next_up(), (u.hi - hi).next_up()];
    if reach
        .iter()
        .any(|&d| d >= core::f64::consts::PI.next_down())
    {
        // A long remainder can pass the ray opposite either end.
        // Split the complementary arc at its midpoint. Every uncovered
        // angle is within half that arc of its nearer endpoint, even
        // across the chart seam. Both radial bounds are then required.
        let sweep = (hi - lo).next_down();
        let half = (core::f64::consts::TAU.next_up() - sweep).next_up() * 0.5;
        if half <= 0. || !half.is_finite() {
            return None;
        }
        reach = [half; 2];
    }
    let mut slack = 0_f64;
    for (end, sign, delta) in [(lo, 1., reach[0]), (hi, -1., reach[1])] {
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
        let limit = minimum(end, sign)?;
        let travel = Range::exact((-limit).max(0.))
            .mul(Range::exact(radius.hi))
            .div(Range::exact(radius.lo).mul(cos))?;
        slack = slack.max(travel.hi);
    }
    Some(slack)
}

// To bound a shared minor rim, expand the covered sector by a known
// angular allowance. For either excluded half-plane a point on the
// cylinder would imply an outer boundary point at least as far from
// the axis: follow the line of constant signed margin in the plane.
// Squared radial distance is convex on that line. Thus it suffices to
// cover the outer boundary by the sector and the OPEN cylinder interior.
pub(crate) struct RimLimit {
    sides: [PlaneProjection; 2],
    radial: [PlaneProjection; 2],
    radius2: f64,
}

impl RimLimit {
    pub(crate) fn new(
        plane: &Plane,
        wall: &Surface,
        angles: [f64; 2],
        allowance: f64,
    ) -> Option<(Self, f64)> {
        let Surface::Cylinder(cylinder) = wall else {
            return None;
        };
        let radius = cylinder.radius();
        let [a, b] = angles;
        let delta = allowance / radius;
        let lo = (a.min(b) - delta).next_down();
        let hi = (a.max(b) + delta).next_up();
        if !(delta > 0. && (hi - lo).next_up() < core::f64::consts::PI.next_down()) {
            return None;
        }
        let travel = Range::exact((a.min(b) - lo).max(hi - a.max(b)).next_up())
            .scale(radius)
            .hi;
        let sides = [
            PlaneProjection::radial(plane, wall, lo, 1.)?,
            PlaneProjection::radial(plane, wall, hi, -1.)?,
        ];
        let axis = |i| wall.frame().rows.map(|r| Range::exact(r[i]));
        let [x, y, z] = [0, 1, 2].map(axis);
        let determinant = enclosure_dot(enclosure_cross(x, y), z);
        let coordinate = |n| {
            let dot = |i| super::project(n, plane.frame().rows.map(|r| r[i]));
            Some(PlaneProjection {
                origin: dot(3).sub(enclosure_dot(n, axis(3))).div(determinant)?,
                u: dot(0).div(determinant)?,
                v: dot(1).div(determinant)?,
            })
        };
        let radial = [
            coordinate(enclosure_cross(y, z))?,
            coordinate(enclosure_cross(z, x))?,
        ];
        Some((
            Self {
                sides,
                radial,
                radius2: (radius * radius).next_down(),
            },
            travel,
        ))
    }

    fn contains(&self, hull: &[[Range; 2]]) -> bool {
        let project =
            |p: &PlaneProjection, uv: [Range; 2]| p.origin.add(p.u.mul(uv[0])).add(p.v.mul(uv[1]));
        self.sides
            .iter()
            .all(|side| hull.iter().all(|&uv| project(side, uv).lo >= 0.))
            || hull.iter().all(|&uv| {
                let [x, y] = self.radial.each_ref().map(|p| project(p, uv));
                x.mul(x).add(y.mul(y)).hi < self.radius2
            })
    }

    pub(crate) fn line(&self, a: [f64; 2], b: [f64; 2]) -> bool {
        self.contains(&[a.map(Range::exact), b.map(Range::exact)])
    }

    pub(crate) fn arc(
        &self,
        center: [f64; 2],
        cosine: [f64; 2],
        sine: [f64; 2],
        range: ParameterRange,
    ) -> Option<()> {
        let point = |[c, s]: [Range; 2]| {
            core::array::from_fn(|i| {
                Range::exact(center[i])
                    .add(c.scale(cosine[i]))
                    .add(s.scale(sine[i]))
            })
        };
        let [a, b] = range.bounds();
        // A span shorter than pi lies in the triangle of its endpoints
        // and the intersection of their tangents. An affine map carries
        // this triangle onto a hull of the elliptic arc. Refine only at
        // the transition between containment and sector coverage.
        // Fixed scratch and work per use. Exhaustion loses a proof.
        let mut stack = [[a, b]; 24];
        let mut pending = 1;
        for _ in 0..64 {
            pending -= 1;
            let [lo, hi] = stack[pending];
            if hi - lo < 2. {
                let p = unit_angle(lo)?;
                let q = unit_angle(hi)?;
                let d = Range::exact(1.).add(p[0].mul(q[0])).add(p[1].mul(q[1]));
                let tangent = [p[0].add(q[0]).div(d)?, p[1].add(q[1]).div(d)?];
                if self.contains(&[point(p), point(tangent), point(q)]) {
                    if pending == 0 {
                        return Some(());
                    }
                    continue;
                }
            }
            let mid = lo.midpoint(hi);
            if mid <= lo || mid >= hi || pending + 2 > stack.len() {
                return None;
            }
            stack[pending] = [lo, mid];
            stack[pending + 1] = [mid, hi];
            pending += 2;
        }
        None
    }
}

// The section lies on height = 0. At either end we must prove that
// the along-line margin is nonnegative there. Its minimum on a closed
// planar region cut by the line occurs on the outer boundary.
pub(crate) struct SectionLimit {
    margin: PlaneProjection,
    height: PlaneProjection,
}

impl SectionLimit {
    // Find a common slope k such that margin + k * height >= 0
    // throughout this control hull. On the line the added term vanishes.
    // Each trim may use a different slope. This works even when part of
    // the trim projects beyond the segment off the line.
    pub(crate) fn covers_hull(&self, points: &[[f64; 2]]) -> bool {
        let (mut lo, mut hi) = (f64::NEG_INFINITY, f64::INFINITY);
        for &p in points {
            let margin = self.margin.point(p);
            let height = self.height.origin.add(self.height.vector(p));
            if !margin.is_finite() || !height.finite() {
                return false;
            }
            // Enforce both extremes of the height enclosure. Round
            // inwards so every surviving slope satisfies all constraints.
            for h in [height.lo, height.hi] {
                if h > 0. {
                    lo = lo.max((-margin / h).next_up());
                } else if h < 0. {
                    hi = hi.min((-margin / h).next_down());
                } else if margin < 0. {
                    return false;
                }
            }
            if lo > hi {
                return false;
            }
        }
        lo < f64::INFINITY && hi > f64::NEG_INFINITY
    }

    pub(crate) fn covers_arc(
        &self,
        origin: [f64; 2],
        cosine: [f64; 2],
        sine: [f64; 2],
        range: ParameterRange,
    ) -> bool {
        if self.margin.arc(origin, cosine, sine, range) >= 0. {
            return true;
        }
        let height = self.height.arc_range(origin, cosine, sine, range);
        height.lo > 0. || height.hi < 0.
    }
}

/// Check the entire possible section against a known native segment.
/// For plane normals n, m and d = n × m, any displacement e satisfies
/// |d| |e| <= |d·e| + |m| |n·e| + |n| |m·e|. Bound the last two
/// terms at the segment ends. For the first term match each possible
/// common projection to the nearest projection on the segment.
pub(crate) fn covers_section(
    planes: [(&Plane, ParameterDomain); 2],
    line: &crate::geometry::Line,
    range: ParameterRange,
    gap: f64,
    covers: impl Fn(usize, &SectionLimit) -> bool,
) -> Option<()> {
    let column = |i: usize| planes.map(|(p, _)| p.frame().rows.map(|r| Range::exact(r[i])));
    let [x, u] = column(0);
    let [y, v] = column(1);
    let [a, b] = column(3);
    let n = enclosure_cross(x, y);
    let m = enclosure_cross(u, v);
    let d = enclosure_cross(n, m);
    // A single component suffices for a lower bound on |d|.
    let length = d.into_iter().map(|c| c.lo.max(-c.hi)).fold(0., f64::max);
    if length < 1e-6 {
        return None;
    }
    let points = range.bounds().map(|t| {
        core::array::from_fn(|i| {
            Range::exact(line.origin()[i]).add(Range::rounded_product(t * line.direction()[i]))
        })
    });
    let residual = |normal, origin: [Range; 3]| {
        points
            .into_iter()
            .map(|p| {
                enclosure_dot(normal, core::array::from_fn(|i| p[i].sub(origin[i]))).magnitude()
            })
            .fold(0., f64::max)
    };
    let normal_error = Range::exact(residual(n, a))
        .mul(Range::exact(super::norm_upper(m)?))
        .add(Range::exact(residual(m, b)).mul(Range::exact(super::norm_upper(n)?)));
    let budget = Range::exact(gap)
        .mul(Range::exact(length))
        .sub(normal_error)
        .lo;
    if budget < 0. {
        return None;
    }
    let [first, last] = points.map(|p| enclosure_dot(d, p));
    if first.hi >= last.lo && last.hi >= first.lo {
        return None;
    }
    let ends = [first.hi.min(last.hi), first.lo.max(last.lo)];
    for (end, sign) in ends.into_iter().zip([1., -1.]) {
        let value = |p| enclosure_dot(d, p).scale(sign);
        let mut covered = false;
        for (i, (plane, domain)) in planes.iter().enumerate() {
            let dot = |j: usize| value(plane.frame().rows.map(|r| Range::exact(r[j])));
            let projection = PlaneProjection {
                origin: dot(3).sub(Range::exact(sign * end)),
                u: dot(0),
                v: dot(1),
            };
            if projection.domain_minimum(*domain) >= -budget {
                covered = true;
                break;
            }
            let (normal, origin) = if i == 0 { (m, b) } else { (n, a) };
            let height =
                |j: usize| enclosure_dot(normal, plane.frame().rows.map(|r| Range::exact(r[j])));
            let limit = SectionLimit {
                margin: PlaneProjection {
                    origin: projection.origin.add(Range::exact(budget)),
                    ..projection
                },
                height: PlaneProjection {
                    origin: height(3).sub(enclosure_dot(normal, origin)),
                    u: height(0),
                    v: height(1),
                },
            };
            if covers(i, &limit) {
                covered = true;
                break;
            }
        }
        if !covered {
            return None;
        }
    }
    Some(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::{FRAC_PI_2, PI, TAU};
    use exedra_math::Placement3;

    #[test]
    fn the_entire_net_must_stay_on_the_rim_side_of_both_cuts() {
        use crate::geometry::NurbsSurface;
        let domain = ParameterDomain {
            u: ParameterRange::UNIT,
            v: ParameterRange::UNIT,
        };
        let sector = ParameterDomain {
            u: ParameterRange::new(-0.4, 2.).unwrap(),
            ..domain
        };
        // A rational quarter circle at height zero continues down the wall.
        // The wall extends past both ends. A middle control can bring the
        // patch back above zero, or across the radial cut at either end.
        let patch = |mid| {
            let mut controls = alloc::vec::Vec::new();
            let mut weights = alloc::vec::Vec::new();
            for [x, y, w] in [
                [1., 0., 1.],
                [1., 1., core::f64::consts::FRAC_1_SQRT_2],
                [0., 1., 1.],
            ] {
                for z in [0., -0.5, -1.] {
                    controls.push([x, y, z]);
                    weights.push(w);
                }
            }
            controls[4] = mid;
            Surface::spline(
                NurbsSurface::new(
                    [3, 3],
                    core::array::from_fn(|_| alloc::vec![0., 0., 0., 1., 1., 1.]),
                    controls,
                    Some(weights),
                )
                .unwrap(),
            )
        };
        for wall in [
            Surface::cylinder(Placement3::IDENTITY, 1.).unwrap(),
            Surface::cone(Placement3::IDENTITY, 1., 0.25).unwrap(),
        ] {
            let bound = |mid, ends| rim_distance((&patch(mid), domain), (&wall, sector), ends);
            let ends = [[0., 0.], [FRAC_PI_2, 0.]];
            let good = [1., 1., -0.5];
            assert!(bound(good, ends).unwrap() < 1e-10);
            assert!(bound(good, [ends[1], ends[0]]).unwrap() < 1e-10);
            for mid in [[1., 1., 0.1], [-0.2, 1., -0.5], [1., -0.2, -0.5]] {
                assert!(bound(mid, ends).is_none_or(|d| d > 0.01));
            }
            assert!(bound(good, [[0., 0.], [FRAC_PI_2, 0.1]]).is_none());
        }
    }

    #[test]
    fn trim_overhang_must_be_strictly_inside_the_cylinder() {
        let Surface::Plane(plane) = Surface::plane(Placement3::IDENTITY).unwrap() else {
            unreachable!()
        };
        let wall = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap();
        for angles in [[0., 0.25], [0.25, 0.], [-TAU, -TAU + 0.25]] {
            let (limit, travel) = RimLimit::new(&plane, &wall, angles, 1e-4).unwrap();
            assert!((1e-4..1.001e-4).contains(&travel));
            // The trim leaves the rim tangentially at (1,0) then
            // bends inside the wall, well outside the shared sector.
            let arc = |r| limit.arc([1. - r, 0.], [r, 0.], [0., -r], ParameterRange::UNIT);
            assert!(arc(0.125).is_some());
            assert!(arc(1.).is_none());
            assert!(arc(1.125).is_none());
            assert!(limit.line([0., -0.1], [0., -0.9]));
            assert!(!limit.line([0., -0.1], [0., -1.]));
            // Both endpoints are inside but the middle hits the far wall.
            let span = ParameterRange::new(-0.5, 0.5).unwrap();
            assert!(limit.arc([-0.8, 0.], [-0.2, 0.], [0., 0.2], span).is_none());
        }
        assert!(RimLimit::new(&plane, &wall, [0., PI], 1e-4).is_none());
    }

    #[test]
    fn a_partial_edge_cannot_hide_a_longer_common_line() {
        let Surface::Plane(a) = Surface::plane(Placement3::IDENTITY).unwrap() else {
            unreachable!()
        };
        let Surface::Plane(b) =
            Surface::plane(Placement3::rotate_x_then_translate(FRAC_PI_2, 0., 0., 0.)).unwrap()
        else {
            unreachable!()
        };
        let domain = |lo, hi| ParameterDomain {
            u: ParameterRange::new(lo, hi).unwrap(),
            v: ParameterRange::UNIT,
        };
        let planes = [(&a, domain(0., 2.)), (&b, domain(-1., 1.))];
        for (start, end) in [(0., 1.), (1., 0.), (0., 0.8), (0.1, 1.)] {
            let crate::geometry::Curve::Line(line) =
                crate::geometry::Curve::line([start, 0., 0.], [end - start, 0., 0.]).unwrap()
            else {
                unreachable!()
            };
            let covered = covers_section(planes, &line, ParameterRange::UNIT, 1e-9, |_, _| false);
            assert_eq!(covered.is_some(), (end - start).abs() == 1.);
        }
    }

    #[test]
    fn a_slanted_outline_may_overhang_the_edge_away_from_the_section() {
        let Surface::Plane(a) = Surface::plane(Placement3::IDENTITY).unwrap() else {
            unreachable!()
        };
        let Surface::Plane(b) =
            Surface::plane(Placement3::rotate_x_then_translate(FRAC_PI_2, 0., 0., 0.)).unwrap()
        else {
            unreachable!()
        };
        let range = ParameterRange::new(-2., 3.).unwrap();
        let domain = ParameterDomain { u: range, v: range };
        // The planes meet on the x-axis. A trapezoid on the first plane
        // flares past both ends. Only its bottom edge lies on the axis.
        for (start, end) in [(0., 1.), (1., 0.), (0.1, 1.), (0., 0.9)] {
            let crate::geometry::Curve::Line(line) =
                crate::geometry::Curve::line([start, 0., 0.], [end - start, 0., 0.]).unwrap()
            else {
                unreachable!()
            };
            let covered = covers_section(
                [(&a, domain), (&b, domain)],
                &line,
                ParameterRange::UNIT,
                1e-9,
                |i, limit| i == 0 && limit.covers_hull(&[[0., 0.], [1., 0.], [2., 1.], [-1., 1.]]),
            );
            assert_eq!(covered.is_some(), (end - start).abs() == 1.);
        }
    }

    #[test]
    fn a_trim_can_return_to_the_section_between_safe_ends() {
        let axis = |u, v| PlaneProjection {
            origin: Range::exact(0.),
            u: Range::exact(u),
            v: Range::exact(v),
        };
        let limit = SectionLimit {
            margin: axis(1., 0.),
            height: axis(0., 1.),
        };
        // Opposite height signs require a common slope for the whole hull.
        assert!(limit.covers_hull(&[[-1., 1.], [2., -1.]]));
        assert!(!limit.covers_hull(&[[-1., 1.], [0.5, -1.]]));
        assert!(!limit.covers_hull(&[[1., 1.], [-2., 0.], [1., -1.]]));
        let arc = |y| {
            limit.covers_arc(
                [0., y],
                [1., 0.],
                [0., 1.],
                ParameterRange::new(0., TAU).unwrap(),
            )
        };
        assert!(arc(2.) && arc(-2.));
        assert!(!arc(0.) && !arc(1.));
    }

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
    }

    #[test]
    fn the_opposite_ray_needs_the_other_endpoint_across_the_seam() {
        let Surface::Plane(plane) = Surface::plane(Placement3::IDENTITY).unwrap() else {
            unreachable!()
        };
        let wall = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap();
        let domain = ParameterDomain {
            u: ParameterRange::new(-PI, FRAC_PI_2).unwrap(),
            v: ParameterRange::UNIT,
        };
        for ends in [[0., FRAC_PI_2], [FRAC_PI_2, 0.]] {
            let travel = |point| {
                angular_slack(&plane, &wall, domain, ends, |p| Some(p.point(point))).unwrap()
            };
            assert!(travel([1., 0.]) < 1e-12);
            // The ray opposite angle zero is on its radial plane.
            // The other radial plane still detects the overrun.
            assert!(travel([-1., 0.]) >= core::f64::consts::SQRT_2);
        }
    }
}
