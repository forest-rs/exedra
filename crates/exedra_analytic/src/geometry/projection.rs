// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Separating directions for bounded surface charts.

use super::{
    ParameterDomain, ParameterRange, Surface,
    enclosure::{Enclosure as Range, enclosure_dot, norm_upper, project, unit_arc_ends},
};

mod cap;
pub(crate) use cap::{
    cylinder_cap, cylinder_parallel, meridian_distance, narrow_cap, parallel_cap,
};
mod contact;
pub(crate) use contact::ContactBound;
mod plane;
pub(crate) use plane::{
    PlaneProjection, RimLimit, SectionLimit, angular_slack, covers_section, rim_distance,
};

type Axis = [f64; 3];

// Include the domain slack admitted by both explicit and inferred trims.
fn padded(range: ParameterRange) -> Range {
    let [lo, hi] = range.bounds();
    let slack = 256. * f64::EPSILON * lo.abs().max(hi.abs()).max(1.);
    Range::checked((lo - slack).next_down(), (hi + slack).next_up())
}

struct Arc {
    ends: Option<[[Range; 2]; 2]>,
    minor: bool,
}

impl Arc {
    fn new(u: Range) -> Self {
        Self {
            ends: unit_arc_ends([u.lo, u.hi]),
            minor: u.hi - u.lo < core::f64::consts::PI.next_down(),
        }
    }

    fn project(&self, x: Range, y: Range) -> Range {
        let dot = |[a, b]: [Range; 2]| a.mul(x).add(b.mul(y));
        // A direction along the axis can leave subnormal radial terms.
        // If the squared norm cannot be certified, the L1 bound still
        // encloses the projection without squaring either component.
        let reach = norm_upper([x, y]).unwrap_or_else(|| (x.magnitude() + y.magnitude()).next_up());
        let Some([a, b]) = self.ends else {
            return Range::checked(-reach, reach);
        };
        // The maximum lies in direction (x,y), the minimum opposite.
        // A minor arc is the intersection of the two oriented half-planes
        // through its endpoints and the origin. A major arc is their union.
        // Keep either extremum whenever its membership is uncertain.
        let inside = |l, r| if self.minor { l && r } else { l || r };
        let left = a[0].mul(y).sub(a[1].mul(x));
        let right = b[1].mul(x).sub(b[0].mul(y));
        let [p, q] = [a, b].map(dot);
        Range::checked(
            if inside(left.lo <= 0., right.lo <= 0.) {
                -reach
            } else {
                p.lo.min(q.lo)
            },
            if inside(left.hi >= 0., right.hi >= 0.) {
                reach
            } else {
                p.hi.max(q.hi)
            },
        )
    }
}

enum Patch<'a> {
    Spline(&'a [Axis]),
    Plane([Range; 2]),
    Round {
        azimuth: Arc,
        meridian: Arc,
        major: f64,
        minor: f64,
    },
    Linear {
        arc: Arc,
        height: Range,
        radius: Range,
        slope: Range,
    },
}

struct Chart<'a> {
    columns: [Axis; 4],
    patch: Patch<'a>,
    axes: [Axis; 4],
}

impl<'a> Chart<'a> {
    fn new(surface: &'a Surface, domain: ParameterDomain) -> Option<Self> {
        let columns = core::array::from_fn(|i| surface.frame().rows.map(|row| row[i]));
        if let Surface::Spline(net) = surface {
            use exedra_math::{cross, sub};
            // The corner parallelogram only proposes directions. Even
            // trimmed faces must pass the test on every source control.
            let p = net.points();
            let [nu, nv] = net.dimensions();
            let a = p[0];
            let b = p[(nu - 1) * nv];
            let c = p[nv - 1];
            let d = p[p.len() - 1];
            let mid = |a: Axis, b: Axis| core::array::from_fn(|i| a[i].midpoint(b[i]));
            let u = sub(mid(b, d), mid(a, c));
            let v = sub(mid(c, d), mid(a, b));
            return Some(Self {
                columns,
                patch: Patch::Spline(p),
                axes: [cross(u, v), u, v, cross(sub(b, a), sub(c, a))],
            });
        }
        let [x, y, z, _] = columns;
        let u = padded(domain.u);
        let v = padded(domain.v);
        if matches!(surface, Surface::Plane(_)) {
            return Some(Self {
                columns,
                patch: Patch::Plane([u, v]),
                axes: [z, x, y, [0.; 3]],
            });
        }
        // These are candidate directions only. Rounding in the choice
        // of an axis can lose a separation, never manufacture one.
        let [lo, hi] = domain.u.bounds();
        let (s, c) = libm::sincos(lo.midpoint(hi));
        let radial: Axis = core::array::from_fn(|i| c * x[i] + s * y[i]);
        let tangent = core::array::from_fn(|i| c * y[i] - s * x[i]);
        let straight = |radius, slope: f64| {
            let normal = core::array::from_fn(|i| radial[i] - slope * z[i]);
            (
                Patch::Linear {
                    arc: Arc::new(u),
                    height: v,
                    radius: Range::exact(radius),
                    slope: Range::exact(slope),
                },
                normal,
            )
        };
        let round = |major, minor| {
            let [lo, hi] = domain.v.bounds();
            let (s, c) = libm::sincos(lo.midpoint(hi));
            let normal = core::array::from_fn(|i| c * radial[i] + s * z[i]);
            (
                Patch::Round {
                    azimuth: Arc::new(u),
                    meridian: Arc::new(v),
                    major,
                    minor,
                },
                normal,
            )
        };
        let (patch, normal) = match surface {
            Surface::Cylinder(c) => straight(c.radius(), 0.),
            Surface::Cone(c) => straight(c.radius(), c.slope()),
            Surface::Sphere(s) => round(0., s.radius()),
            Surface::Torus(t) => round(t.major_radius(), t.minor_radius()),
            _ => return None,
        };
        Some(Self {
            columns,
            patch,
            axes: [normal, tangent, z, radial],
        })
    }

    // Seed a projected control hull with opposite corners. Visiting
    // the remaining controls can only enlarge it. A partial hull may
    // rule out a separating direction, never establish separation.
    fn initial_projection(&self, direction: [Range; 3]) -> (Range, &'a [Axis]) {
        if let Patch::Spline([first, inner @ .., last]) = self.patch {
            let a = project(direction, *first);
            let b = project(direction, *last);
            (Range::checked(a.lo.min(b.lo), a.hi.max(b.hi)), inner)
        } else {
            (self.project(direction), &[])
        }
    }

    fn project(&self, direction: [Range; 3]) -> Range {
        self.project_with(|col| project(direction, col))
    }

    fn project_with(&self, component: impl Fn(Axis) -> Range) -> Range {
        let [x, y, z, origin] = self.columns.map(&component);
        match &self.patch {
            Patch::Spline(points) => {
                // Positive rational weights make each surface point a
                // convex combination in Euclidean control coordinates.
                let mut hull = component(points[0]);
                for &p in &points[1..] {
                    let q = component(p);
                    hull.lo = hull.lo.min(q.lo);
                    hull.hi = hull.hi.max(q.hi);
                }
                hull
            }
            Patch::Plane([u, v]) => origin.add(x.mul(*u)).add(y.mul(*v)),
            Patch::Round {
                azimuth,
                meridian,
                major,
                minor,
            } => {
                // Fixing the meridian makes the projection affine in
                // the projected radial direction. Test its two extrema
                // over azimuth, keeping the two radius terms correlated.
                let radial = azimuth.project(x, y);
                let [a, b] = [radial.lo, radial.hi].map(|r| {
                    let r = Range::exact(r);
                    origin
                        .add(r.scale(*major))
                        .add(meridian.project(r, z).scale(*minor))
                });
                Range::checked(a.lo.min(b.lo), a.hi.max(b.hi))
            }
            Patch::Linear {
                arc,
                height,
                radius,
                slope,
            } => {
                let radial = arc.project(x, y);
                // Every generator is affine in height. Keep the radius and
                // height correlated, particularly along the cone normal.
                let [a, b] = [height.lo, height.hi].map(|h| {
                    let h = Range::exact(h);
                    origin
                        .add(z.mul(h))
                        .add(radial.mul(radius.add(slope.mul(h))))
                });
                Range::checked(a.lo.min(b.lo), a.hi.max(b.hi))
            }
        }
    }
}

impl super::Line {
    // The gap neighborhood of a finite segment is convex. Cover each
    // corner by a point on the segment, possibly a different one for
    // each corner. This covers the entire box between them.
    pub(crate) fn covers_box(&self, range: ParameterRange, lo: Axis, hi: Axis, gap: f64) -> bool {
        use exedra_math::{dot, sub};
        let d = self.direction();
        let size = dot(d, d);
        let [start, end] = range.bounds();
        let origin = self.origin();
        let r2 = (gap * gap).next_down();
        for mask in 0..8 {
            let p = core::array::from_fn(|i| if mask & (1 << i) == 0 { lo[i] } else { hi[i] });
            let delta = sub(p, origin);
            let t = (dot(delta, d) / size).clamp(start, end);
            if !t.is_finite() {
                return false;
            }
            let mut sum = 0.;
            for i in 0..3 {
                let err = Range::exact(p[i])
                    .sub(Range::exact(origin[i]))
                    .sub(Range::rounded_product(t * d[i]))
                    .magnitude();
                sum = (sum + (err * err).next_up()).next_up();
                if sum > r2 || !sum.is_finite() {
                    return false;
                }
            }
        }
        true
    }
}

pub(crate) fn conic_site(curve: &super::Curve, t: f64) -> Option<[[f64; 3]; 2]> {
    let (frame, [a, b]) = curve.harmonic()?;
    let [x, y] = super::enclosure::unit_angle(t)?;
    let p = frame.rows.map(|r| {
        Range::exact(r[3])
            .add(Range::rounded_product(r[0] * a).mul(x))
            .add(Range::rounded_product(r[1] * b).mul(y))
    });
    p.iter()
        .all(|v| v.finite())
        .then(|| [p.map(|v| v.lo), p.map(|v| v.hi)])
}

// Subdivision across a cylinder's height revisits the same bounded
// arcs. Each entry holds the entire displacement from the axis.
pub(crate) struct ChartBoxes<'a> {
    surface: &'a Surface,
    arcs: [Option<(ParameterRange, [Range; 3])>; 32],
}

impl<'a> ChartBoxes<'a> {
    pub(crate) fn new(surface: &'a Surface) -> Self {
        Self {
            surface,
            arcs: [None; 32],
        }
    }

    pub(crate) fn bounds(&mut self, domain: ParameterDomain) -> Option<[[f64; 3]; 2]> {
        let rows = self.surface.frame().rows;
        let [u, v] = [domain.u, domain.v].map(padded);
        let xyz = match self.surface {
            Surface::Plane(_) => {
                rows.map(|[x, y, _, o]| Range::exact(o).add(u.scale(x)).add(v.scale(y)))
            }
            Surface::Cylinder(c) => {
                // Mix both ends so dyadic intervals with a common
                // endpoint can coexist. Only exact matches are reused.
                let bits = u.lo.to_bits().wrapping_add(u.hi.to_bits().rotate_left(19));
                let high = bits.wrapping_mul(0x9e37_79b9_7f4a_7c15).to_be_bytes()[0];
                let slot = &mut self.arcs[usize::from(high >> 3)];
                let base = if let Some((range, base)) = *slot
                    && range == domain.u
                {
                    base
                } else {
                    let arc = Arc::new(u);
                    let base = rows.map(|[x, y, _, o]| {
                        Range::exact(o).add(
                            arc.project(Range::exact(x), Range::exact(y))
                                .scale(c.radius()),
                        )
                    });
                    *slot = Some((domain.u, base));
                    base
                };
                core::array::from_fn(|i| base[i].add(v.scale(rows[i][2])))
            }
            _ => {
                let chart = Chart::new(self.surface, domain)?;
                core::array::from_fn(|i| chart.project_with(|p| Range::exact(p[i])))
            }
        };
        xyz.iter()
            .all(|r| r.finite())
            .then(|| [xyz.map(|r| r.lo), xyz.map(|r| r.hi)])
    }
}

// For any point on a clamped tensor patch, group its positive rational
// basis weights into the selected side and all other controls. After
// normalization the side group is exactly the natural boundary curve at
// the same running parameter. The other group's weight times the hull
// diameter bounds how far the surface point can leave that curve.
pub(crate) fn side_distance(
    neighbor: (&Surface, ParameterDomain),
    net: &super::NurbsSurface,
    side: usize,
) -> Option<f64> {
    let [nu, nv] = net.dimensions();
    let (normal, base) = if let Surface::Plane(plane) = neighbor.0 {
        let column = |i: usize| plane.frame().rows.map(|r| Range::exact(r[i]));
        let normal = super::enclosure::enclosure_cross(column(0), column(1));
        (normal, enclosure_dot(normal, column(3)))
    } else {
        // Three side controls suggest a direction only. Project the
        // entire neighboring chart and both groups of this net.
        use exedra_math::{cross, sub};
        let (start, stride, count) = match side {
            0 => (0, nv, nu),
            1 => ((nu - 1) * nv, 1, nv),
            2 => (nv - 1, nv, nu),
            3 => (0, 1, nv),
            _ => return None,
        };
        let [a, b, c] = [0, count / 2, count - 1].map(|i| net.points()[start + i * stride]);
        let dir = cross(sub(b, a), sub(c, a));
        if dir == [0.; 3] || !dir.into_iter().all(f64::is_finite) {
            return None;
        }
        let n = dir.map(Range::exact);
        (n, Chart::new(neighbor.0, neighbor.1)?.project(n))
    };
    let mut bounds = [[f64::INFINITY, f64::NEG_INFINITY]; 3];
    let mut heights = [[f64::INFINITY, f64::NEG_INFINITY]; 2];
    for (i, &point) in net.points().iter().enumerate() {
        let on_side = match side {
            0 => i % nv == 0,
            1 => i / nv == nu - 1,
            2 => i % nv == nv - 1,
            3 => i / nv == 0,
            _ => return None,
        };
        let height = project(normal, point).sub(base);
        if !height.finite() {
            return None;
        }
        let h = &mut heights[usize::from(on_side)];
        h[0] = h[0].min(height.lo);
        h[1] = h[1].max(height.hi);
        for (b, p) in bounds.iter_mut().zip(point) {
            b[0] = b[0].min(p);
            b[1] = b[1].max(p);
        }
    }
    let [[lo, hi], [a, b]] = heights;
    let (sep, overrun) = if lo > 0. {
        (lo, -a)
    } else if hi < 0. {
        (-hi, b)
    } else {
        return None;
    };
    let diameter = norm_upper(bounds.map(|[x, y]| Range::exact(y).sub(Range::exact(x))))?;
    // At a common point the signed projection is zero. If the other
    // controls carry weight t, then t * sep <= (1-t) * overrun.
    let fraction = Range::exact(overrun.max(0.)).div(Range::exact(sep))?;
    Some(fraction.scale(diameter).hi)
}

/// Heights in the wall frame that both bounded supports can reach.
/// Project onto the dual height direction. The stored Z column alone
/// need not be perpendicular to every radial displacement.
pub(crate) fn common_heights(
    patch: (&Surface, ParameterDomain),
    wall: (&Surface, ParameterDomain),
    trace: [[f64; 2]; 2],
) -> Option<[f64; 2]> {
    let column = |i: usize| wall.0.frame().rows.map(|r| Range::exact(r[i]));
    let n = super::enclosure::enclosure_cross(column(0), column(1));
    let chart = Chart::new(patch.0, patch.1)?;
    let offset = |d| chart.project(d).sub(enclosure_dot(d, column(3)));
    let heights = offset(n).div(enclosure_dot(n, column(2)))?;
    let range = padded(wall.1.v);
    let mut lo = heights.lo.max(range.lo);
    let mut hi = heights.hi.min(range.hi);
    if let Surface::Cone(c) = wall.0 {
        // The patch may extend past the trace where the cone is too
        // narrow to reach it. Use the smaller-radius end to suggest a
        // direction only. The inequality covers every azimuth at h:
        // min(patch) <= h * dot(d, z) + reach * (radius + slope * h).
        let [a, b] = trace;
        let u = if c.radius_at(a[1])? <= c.radius_at(b[1])? {
            a[0]
        } else {
            b[0]
        };
        let (sin, cos) = libm::sincos(u);
        let d = c
            .frame()
            .rows
            .map(|r| Range::exact(cos * r[0] + sin * r[1]));
        let dot = |i| enclosure_dot(d, column(i));
        if let Some(reach) = norm_upper([dot(0), dot(1)]) {
            let reach = Range::exact(reach);
            let rate = dot(2).add(reach.mul(Range::exact(c.slope())));
            let delta = offset(d).sub(reach.mul(Range::exact(c.radius())));
            if let Some(limit) = delta.div(rate) {
                if rate.lo > 0. {
                    lo = lo.max(limit.lo);
                } else {
                    hi = hi.min(limit.hi);
                }
            }
        }
    }
    (lo <= hi).then_some([lo, hi])
}

/// Prove that every generator outside the trace (plus a small allowance
/// at each end) misses the plane. At a fixed angle the plane equation is
/// affine in height, so the two limiting circles bound the whole sector.
/// Return the maximum lateral travel to a covered angle in model units.
pub(crate) fn sector_slack(
    plane: &super::Plane,
    wall: &Surface,
    domain: ParameterDomain,
    angles: [f64; 2],
    allowance: f64,
    uncertainty: f64,
) -> Option<f64> {
    let radius = match wall {
        Surface::Cylinder(c) => c.radius(),
        Surface::Cone(c) => Range::exact(c.radius())
            .add(padded(domain.v).scale(c.slope()))
            .magnitude(),
        _ => return None,
    };
    let column = |i: usize| plane.frame().rows.map(|r| Range::exact(r[i]));
    let normal = super::enclosure::enclosure_cross(column(0), column(1));
    // A nearly level cut can miss the entire wall by less than the
    // discrepancy of the shared edge. Never use that to certify a
    // short fragment of an otherwise coincident rim.
    let margin = (norm_upper(normal)? * uncertainty).next_up();
    let offset = enclosure_dot(normal, column(3));
    let [a, b] = angles;
    if !(radius > 0. && radius.is_finite() && allowance >= 0. && allowance.is_finite()) {
        return None;
    }
    let du = allowance / radius;
    let u = padded(domain.u);
    let mut travel = 0_f64;
    for (end, limit, sign) in [(a.min(b), u.lo, -1.), (a.max(b), u.hi, 1.)] {
        if sign * (limit - end) <= 0. {
            continue;
        }
        let mut stop = end + sign * du;
        if sign * (limit - stop) <= 0. {
            stop = limit;
        } else {
            let u = ParameterRange::new(stop.min(limit), stop.max(limit)).ok()?;
            let sector = Chart::new(wall, ParameterDomain { u, ..domain })?;
            let residual = sector.project(normal).sub(offset);
            if !residual.finite() || (residual.lo <= margin && residual.hi >= -margin) {
                return None;
            }
        }
        travel = travel.max((stop - end).abs().next_up());
    }
    Some((travel * radius).next_up())
}

/// Which wall coordinate a known section trace spans.
pub(crate) enum Coverage {
    Latitude(f64),
    Azimuth,
    Height {
        angles: [f64; 2],
        plane_domain: ParameterDomain,
    },
}

/// Bound the distance from any other plane intersection on the wall
/// to the trace at the same covered coordinate, per unit of the trace's
/// plane residual. None means another branch cannot be excluded.
pub(crate) fn section_stretch(
    plane: &super::Plane,
    wall: &Surface,
    domain: ParameterDomain,
    coverage: Coverage,
) -> Option<f64> {
    let column = |i: usize| plane.frame().rows.map(|r| Range::exact(r[i]));
    let normal = super::enclosure::enclosure_cross(column(0), column(1));
    let [x, y, z] = [0, 1, 2].map(|i| project(normal, wall.frame().rows.map(|r| r[i])));
    let u = padded(domain.u);
    let distance_from_zero = |r: Range| r.lo.max(-r.hi);
    let (component, length) = match coverage {
        Coverage::Latitude(v) => {
            if !matches!(wall, Surface::Sphere(_) | Surface::Torus(_)) {
                return None;
            }
            // At the same azimuth the chord to any other latitude is
            // parallel to the meridian tangent at the mean latitude.
            let middle = padded(domain.v).add(Range::exact(v)).scale(0.5);
            let radial = Arc::new(u).project(x, y);
            (
                Arc::new(middle).project(z, Range::exact(0.).sub(radial)),
                1.,
            )
        }
        Coverage::Azimuth => {
            let slope = match wall {
                Surface::Cylinder(_) => 0.,
                Surface::Cone(c) => c.slope(),
                _ => return None,
            };
            // Every generator is affine in height. Its projection on
            // the plane normal must stay strictly away from zero.
            let slope = Range::exact(slope);
            (
                z.add(slope.mul(Arc::new(u).project(x, y))),
                norm_upper([Range::exact(1.), slope])?,
            )
        }
        Coverage::Height {
            angles: [lo, hi],
            plane_domain,
        } => {
            match wall {
                // At a fixed meridian parameter the major circle of
                // a ring torus also has strictly positive radius.
                Surface::Cylinder(_) | Surface::Torus(_) => {}
                Surface::Cone(c) => {
                    for v in domain.v.bounds() {
                        c.radius_at(v)?;
                    }
                }
                _ => return None,
            }
            // At equal height the chord from angle a to b is parallel
            // to the tangent at (a+b)/2. This covers even a major arc
            // without assuming monotonicity of the whole projection.
            let component = |angles: Range| {
                let middle = angles.add(Range::checked(lo, hi)).mul(Range::exact(0.5));
                Arc::new(middle).project(y, Range::exact(0.).sub(x))
            };
            let mut bound = component(u);
            // The opposite branch can be inside or just outside the
            // wall, yet far beyond the plane. Either domain gives an
            // independent bound. Use the better conditioned one even
            // when the first excludes zero by a tiny margin. Shifting
            // an angle by a turn only reverses the chord direction.
            if let Some(half) =
                PlaneProjection::half_turn(plane, plane_domain, wall, lo.midpoint(hi))
            {
                let local = component(half);
                if distance_from_zero(local) > distance_from_zero(bound) {
                    bound = local;
                }
            }
            (bound, 1.)
        }
    };
    let minimum = distance_from_zero(component);
    if !component.finite() || minimum <= 0. {
        return None;
    }
    let stretch = Range::exact(norm_upper(normal)?)
        .mul(Range::exact(length))
        .mul(Range::exact(1. + 8. * super::FRAME_TOLERANCE))
        .div(Range::exact(minimum))?;
    Some(stretch.hi)
}

/// Bound the stretch of projection along a cylinder generator onto
/// a cone. For two cone points, the change in radius is slope * dz.
/// By the reverse triangle inequality this is also w · (dx,dy) for
/// some w of length at most one. Hence the chord lies in a plane with
/// local normal (w, -slope). Bound the projection for *every* such plane.
pub(crate) fn cone_stretch(cone: &super::Cone, cylinder: &super::Cylinder) -> Option<f64> {
    use super::enclosure::enclosure_cross;
    let column = |i: usize| cone.frame().rows.map(|r| Range::exact(r[i]));
    let [x, y, z] = [0, 1, 2].map(column);
    let axis = cylinder.frame().rows.map(|r| Range::exact(r[2]));
    // Use the dual basis without dividing out the common determinant.
    let [a, b, c] = [
        enclosure_cross(y, z),
        enclosure_cross(z, x),
        enclosure_cross(x, y),
    ];
    let [dx, dy, dz] = [a, b, c].map(|n| enclosure_dot(n, axis));
    let radial =
        norm_upper([dx, dy]).unwrap_or_else(|| (dx.magnitude() + dy.magnitude()).next_up());
    let slope = Range::exact(cone.slope());
    let axial = slope.mul(dz);
    let minimum = (axial.lo.max(-axial.hi) - radial).next_down();
    if !minimum.is_finite() || minimum <= 0. {
        return None;
    }
    // The normal map uses the cofactors of a checked rigid frame.
    // Bound its norm and the generator length with the frame allowance.
    let length = norm_upper([Range::exact(1.), slope])?;
    let ratio = Range::exact(length)
        .mul(Range::exact(1. + 32. * super::FRAME_TOLERANCE))
        .div(Range::exact(minimum))?;
    Some(ratio.hi)
}

// One gap per trim-to-edge and edge-to-vertex comparison on each
// face, plus the requested clearance.
const CLEARANCE_FACTOR: f64 = 5.;

fn clearance(axis: Axis, gap: f64) -> Option<Range> {
    // The L1 norm projects the clearance box without assuming a unit frame.
    if axis == [0.; 3] || !axis.into_iter().all(f64::is_finite) {
        return None;
    }
    let margin = axis
        .into_iter()
        .fold(Range::exact(0.), |sum, x| sum.add(Range::exact(x.abs())))
        .mul(Range::exact(CLEARANCE_FACTOR))
        .mul(Range::exact(gap));
    Some(margin)
}

pub(crate) fn separated(pair: [(&Surface, ParameterDomain); 2], gap: f64) -> bool {
    let [Some(a), Some(b)] = pair.map(|(s, d)| Chart::new(s, d)) else {
        return false;
    };
    let apart = |axis| {
        let Some(margin) = clearance(axis, gap) else {
            return false;
        };
        let direction = axis.map(Range::exact);
        let (mut x, xs) = a.initial_projection(direction);
        let (mut y, ys) = b.initial_projection(direction);
        let clear = |x: Range, y: Range| x.sub(y).lo > margin.hi || y.sub(x).lo > margin.hi;
        let extend = |span: &mut Range, points: &[Axis], other: Range| {
            points.iter().all(|&point| {
                let v = project(direction, point);
                span.lo = span.lo.min(v.lo);
                span.hi = span.hi.max(v.hi);
                clear(*span, other)
            })
        };
        clear(x, y) && extend(&mut x, xs, y) && extend(&mut y, ys, x)
    };
    if a.axes.into_iter().chain(b.axes).any(apart) {
        return true;
    }
    // Two skew, narrow patches can overlap on every individual frame
    // axis. Cross their span directions to test the common normals.
    // The full charts, including all spline controls, still decide.
    if (matches!(a.patch, Patch::Spline(_)) || matches!(b.patch, Patch::Spline(_)))
        && a.axes[1..3].iter().any(|x| {
            b.axes[1..3]
                .iter()
                .any(|y| apart(exedra_math::cross(*x, *y)))
        })
    {
        return true;
    }
    // The inside of an infinite cylinder is convex. Expanding each
    // control by the same clearance box covers the expanded hull too.
    // The outside is not convex and gives no such test.
    let (net, wall) = match pair.map(|(s, _)| s) {
        [Surface::Spline(n), Surface::Cylinder(w)] | [Surface::Cylinder(w), Surface::Spline(n)] => {
            (n, w)
        }
        _ => return false,
    };
    let residual = super::enclosure::cylinder_residual(wall);
    let origin = wall.frame().rows.map(|row| Range::exact(row[3]));
    let margin = (CLEARANCE_FACTOR * gap).next_up();
    net.points().iter().all(|p| {
        let delta = core::array::from_fn(|i| {
            Range::exact(p[i])
                .sub(origin[i])
                .add(Range::checked(-margin, margin))
        });
        residual(delta).hi < 0.
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use exedra_math::{Placement3, dot};

    #[test]
    fn cylindrical_boxes_reuse_only_the_angular_part() {
        let frame = Placement3::from_axes([1., 0., 0.], [0., 0., 1.], [0., -1., 0.], [4., 3., 2.]);
        let surface = Surface::cylinder(frame, 2.).unwrap();
        let mut boxes = ChartBoxes::new(&surface);
        for (start, height) in [(0., 0.), (0., 2.), (2., 2.), (0., -1.)] {
            let u = ParameterRange::new(start, start + 1.).unwrap();
            let v = ParameterRange::new(height, height + 1.).unwrap();
            let [lo, hi] = boxes.bounds(ParameterDomain { u, v }).unwrap();
            assert!(lo[1] <= 2. - height && hi[1] >= 3. - height && hi[1] - lo[1] < 1.0001);
            for t in [0., 0.25, 0.5, 0.75, 1.] {
                for h in v.bounds() {
                    let p = surface.evaluate([start + t, h]).unwrap().point;
                    assert!((0..3).all(|i| lo[i] <= p[i] && p[i] <= hi[i]));
                }
            }
        }
    }

    #[test]
    fn skew_strips_can_separate_only_along_a_common_normal() {
        use crate::geometry::NurbsSurface;
        let domain = ParameterDomain {
            u: ParameterRange::UNIT,
            v: ParameterRange::UNIT,
        };
        let patch = |point: fn(f64, f64) -> Axis| {
            Surface::spline(
                NurbsSurface::new(
                    [2, 2],
                    core::array::from_fn(|_| alloc::vec![0., 0., 1., 1.]),
                    alloc::vec![
                        point(-1., -0.01),
                        point(-1., 0.01),
                        point(1., -0.01),
                        point(1., 0.01)
                    ],
                    None,
                )
                .unwrap(),
            )
        };
        let a = patch(|u, v| [u, v, 0.]);
        let b = patch(|u, v| [u + v, u - v + 0.1, u - 0.1]);
        let crossing = patch(|u, v| [u + v, u - v, u]);
        let pair = [(&a, domain), (&b, domain)];
        assert!(separated(pair, 1e-6));
        assert!(separated([pair[1], pair[0]], 1e-6));
        assert!(!separated(pair, 0.1));
        assert!(!separated([pair[0], (&crossing, domain)], 1e-6));
    }

    #[test]
    fn a_bowed_side_needs_clearance_from_every_other_control() {
        use crate::geometry::NurbsSurface;
        let domain = ParameterDomain {
            u: ParameterRange::UNIT,
            v: ParameterRange::UNIT,
        };
        let patch = |height: f64, middle: f64| {
            let mut points = alloc::vec::Vec::new();
            for [x, y] in [[0., 0.], [0.5, 1.], [1., 0.]] {
                for z in [0., height / 2., height] {
                    points.push([x, y, z]);
                }
            }
            points[4][2] = middle;
            let mut weights = alloc::vec![1.;9];
            weights[4] = 12.;
            NurbsSurface::new(
                [3, 3],
                core::array::from_fn(|_| alloc::vec![0., 0., 0., 1., 1., 1.]),
                points,
                Some(weights),
            )
            .unwrap()
        };
        let top = patch(1., 0.5);
        let bottom = Surface::spline(patch(-1., -0.5));
        let plane = Surface::plane(Placement3::IDENTITY).unwrap();
        for other in [&plane, &bottom] {
            assert!(side_distance((other, domain), &top, 0).unwrap() < 1e-12);
            // A heavy interior control bends the patch back across the
            // plane. All four boundary curves remain unchanged.
            assert!(side_distance((other, domain), &patch(1., -1.), 0).is_none());
            assert!(side_distance((other, domain), &top, 2).is_none());
        }
        let rising = Surface::spline(patch(-1., 0.1));
        assert!(side_distance((&rising, domain), &top, 0).unwrap() > 0.1);
    }

    #[test]
    fn an_interior_spline_control_can_hide_a_crossing_from_the_outline() {
        use crate::geometry::NurbsSurface;
        let domain = ParameterDomain {
            u: ParameterRange::UNIT,
            v: ParameterRange::UNIT,
        };
        let plane = Surface::plane(Placement3::IDENTITY).unwrap();
        let patch = |height, middle| {
            let mut points = alloc::vec::Vec::new();
            for x in [0., 0.5, 1.] {
                for y in [0., 0.5, 1.] {
                    let z = if x == 0.5 && y == 0.5 { middle } else { height };
                    points.push([x, y, z]);
                }
            }
            let mut weights = alloc::vec![1.;9];
            weights[4] = 4.;
            Surface::spline(
                NurbsSurface::new(
                    [3, 3],
                    core::array::from_fn(|_| alloc::vec![0., 0., 0., 1., 1., 1.]),
                    points,
                    Some(weights),
                )
                .unwrap(),
            )
        };
        let clear = |s: &Surface| separated([(&plane, domain), (s, domain)], 1e-6);
        assert!(clear(&patch(1., 0.01)));
        assert!(!clear(&patch(1., 1e-6)));
        let bowed = patch(1., -1.);
        assert!(bowed.evaluate([0.5; 2]).unwrap().point[2] < 0.);
        assert!(!clear(&bowed));

        // Neither center reaches the other net's corners. Only after
        // extending both projected hulls do we see them overlap.
        let low = patch(0., 0.95);
        let high = patch(1., 0.05);
        for (a, b) in [(&low, &high), (&high, &low)] {
            assert!(!separated([(a, domain), (b, domain)], 1e-6));
        }
        let above = patch(2., 1.25);
        assert!(separated([(&low, domain), (&above, domain)], 1e-6));
    }

    #[test]
    fn a_net_can_clear_the_inside_of_a_wall_without_a_separating_plane() {
        use crate::geometry::NurbsSurface;
        let wall = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap();
        let band = ParameterDomain {
            u: ParameterRange::new(0., core::f64::consts::TAU).unwrap(),
            v: ParameterRange::UNIT,
        };
        let domain = ParameterDomain {
            u: ParameterRange::UNIT,
            v: ParameterRange::UNIT,
        };
        let clear = |middle| {
            let mut points = alloc::vec::Vec::new();
            for x in [-0.5, 0., 0.5] {
                for y in [-0.5, 0., 0.5] {
                    points.push([if x == 0. && y == 0. { middle } else { x }, y, 0.5]);
                }
            }
            let patch = Surface::spline(
                NurbsSurface::new(
                    [3, 3],
                    core::array::from_fn(|_| alloc::vec![0., 0., 0., 1., 1., 1.]),
                    points,
                    None,
                )
                .unwrap(),
            );
            let pair = [(&wall, band), (&patch, domain)];
            let result = separated(pair, 1e-6);
            assert_eq!(result, separated([pair[1], pair[0]], 1e-6));
            result
        };
        assert!(clear(0.));
        assert!(!clear(1. - 4e-6));
        assert!(!clear(5.));
    }

    #[test]
    fn spherical_rim_chords_must_be_transverse_over_the_whole_cap() {
        use core::f64::consts::{FRAC_PI_2, TAU};
        let sphere = Surface::sphere(Placement3::IDENTITY, 1.).unwrap();
        let domain = ParameterDomain {
            u: ParameterRange::new(0., TAU).unwrap(),
            v: ParameterRange::new(0., FRAC_PI_2).unwrap(),
        };
        let stretch = |tilt| {
            let Surface::Plane(plane) =
                Surface::plane(Placement3::rotate_x_then_translate(tilt, 0., 0., 0.)).unwrap()
            else {
                unreachable!()
            };
            section_stretch(&plane, &sphere, domain, Coverage::Latitude(0.))
        };
        // The longest chord joins the equator to the pole.
        let bound = stretch(0.).unwrap();
        assert!((core::f64::consts::SQRT_2..1.415).contains(&bound));
        // Tilting the plane can put that chord in the plane.
        assert_eq!(stretch(FRAC_PI_2 * 0.5), None);
    }

    #[test]
    fn a_meridian_cut_can_meet_the_opposite_side_of_a_torus() {
        use core::f64::consts::{FRAC_PI_2, PI};
        let torus = Surface::torus(Placement3::IDENTITY, 3., 1.).unwrap();
        let Surface::Plane(plane) =
            Surface::plane(Placement3::rotate_x_then_translate(FRAC_PI_2, 0., 0., 0.)).unwrap()
        else {
            unreachable!()
        };
        let stretch = |end| {
            section_stretch(
                &plane,
                &torus,
                ParameterDomain {
                    u: ParameterRange::new(0., end).unwrap(),
                    v: ParameterRange::UNIT,
                },
                Coverage::Height {
                    angles: [0.; 2],
                    plane_domain: ParameterDomain {
                        u: ParameterRange::new(-5., 5.).unwrap(),
                        v: ParameterRange::UNIT,
                    },
                },
            )
        };
        assert!(stretch(FRAC_PI_2).unwrap() < 1.415);
        assert_eq!(stretch(PI), None);
    }

    #[test]
    fn torus_extrema_can_lie_inside_both_parameter_intervals() {
        use core::f64::consts::{PI, SQRT_2};
        let torus = Surface::torus(Placement3::IDENTITY, 3., 1.).unwrap();
        let domain = ParameterDomain {
            u: ParameterRange::new(-0.5, 0.5).unwrap(),
            v: ParameterRange::new(0., PI).unwrap(),
        };
        // x+z peaks at (0, pi/4). Its minimum is at an azimuth
        // endpoint on the inner equator, where the radii subtract.
        let chart = Chart::new(&torus, domain).unwrap();
        let bounds = chart.project([1., 0., 1.].map(Range::exact));
        let low = 2. * libm::cos(0.5);
        let high = 3. + SQRT_2;
        assert!(bounds.hi >= high && bounds.hi < high + 1e-11);
        assert!(bounds.lo <= low && bounds.lo > low - 1e-11);
    }

    #[test]
    fn a_generator_must_cross_the_cone_faster_than_the_radius_can_change() {
        use core::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};
        let Surface::Cone(cone) = Surface::cone(Placement3::IDENTITY, 1., 1.).unwrap() else {
            unreachable!()
        };
        let stretch = |angle| {
            let frame = Placement3::rotate_x_then_translate(angle, 0., 0., 0.);
            let Surface::Cylinder(cylinder) = Surface::cylinder(frame, 1.).unwrap() else {
                unreachable!()
            };
            cone_stretch(&cone, &cylinder)
        };
        for angle in [0., PI, 0.1] {
            let k = stretch(angle).unwrap();
            assert!((core::f64::consts::SQRT_2..1.6).contains(&k));
        }
        // A ruling parallel to the cone side can coincide with it.
        // A horizontal ruling through the axis can meet both sides.
        assert!(stretch(FRAC_PI_4).is_none());
        assert!(stretch(FRAC_PI_2).is_none());
    }

    #[test]
    fn a_plane_can_restrict_either_end_of_a_wall_trace() {
        use core::f64::consts::FRAC_PI_2;
        let wall = Surface::cone(Placement3::IDENTITY, 1., 0.5).unwrap();
        let domain = ParameterDomain {
            u: ParameterRange::UNIT,
            v: ParameterRange::UNIT,
        };
        for z in [-0.25, 0.5, 2.] {
            let plane =
                Surface::plane(Placement3::rotate_x_then_translate(FRAC_PI_2, 0., 0., z)).unwrap();
            let h = common_heights((&plane, domain), (&wall, domain), [[0., 0.], [0., 1.]]);
            if z > 1. {
                assert!(h.is_none());
                continue;
            }
            let [a, b] = h.unwrap();
            assert!(a <= z.max(0.) && a > z.max(0.) - 1e-11);
            assert!(b >= (z + 1.).min(1.) && b < (z + 1.).min(1.) + 1e-11);
        }
    }

    #[test]
    fn the_narrow_end_of_a_cone_can_fall_short_of_the_plane() {
        use core::f64::consts::FRAC_PI_2;
        let domain = ParameterDomain {
            u: ParameterRange::UNIT,
            v: ParameterRange::UNIT,
        };
        // The closest point in each horizontal slice has radius 1.25.
        let plane =
            Surface::plane(Placement3::rotate_x_then_translate(FRAC_PI_2, 1., 0.75, 0.)).unwrap();
        for (radius, slope, far) in [(1., 0.5, 1.), (1.5, -0.5, 0.)] {
            let wall = Surface::cone(Placement3::IDENTITY, radius, slope).unwrap();
            let heights = |angle| {
                common_heights((&plane, domain), (&wall, domain), [[angle, 0.5], [0., far]])
                    .unwrap()
            };
            let [lo, hi] = heights(libm::atan2(0.75, 1.));
            assert!(lo <= 0.5 && hi >= 0.5 && lo <= far && hi >= far);
            assert!(hi - lo < 0.5 + 1e-11);
            // A poor direction cannot be taken as evidence of coverage.
            let [lo, hi] = heights(0.);
            assert!(lo <= 0. && hi >= 1.);
        }
    }

    #[test]
    fn a_finite_cone_can_end_the_section_before_the_sector_side() {
        use core::f64::consts::{FRAC_PI_2, FRAC_PI_6, PI};
        // y = 1 meets the cone where (1 + v) sin(u) = 1. The two
        // branches meet at v = 0, so height cannot isolate one branch.
        let frame = Placement3::rotate_x_then_translate(FRAC_PI_2, 0., 1., 0.);
        let Surface::Plane(plane) = Surface::plane(frame).unwrap() else {
            unreachable!()
        };
        let cone = Surface::cone(Placement3::IDENTITY, 1., 1.).unwrap();
        let check = |start, end, angles| {
            let domain = ParameterDomain {
                u: ParameterRange::new(start, end).unwrap(),
                v: ParameterRange::UNIT,
            };
            sector_slack(&plane, &cone, domain, angles, 1e-7, 1e-10)
        };
        let left = [FRAC_PI_6, FRAC_PI_2];
        let right = [PI - FRAC_PI_6, FRAC_PI_2];
        for angles in [left, [left[1], left[0]]] {
            assert!(check(0., FRAC_PI_2, angles).unwrap() < 1.01e-7);
            // The omitted region contains the second branch.
            assert!(check(0., PI, angles).is_none());
        }
        assert!(check(FRAC_PI_2, PI, right).unwrap() < 1.01e-7);
        // A short trace on a single branch is insufficient too.
        assert!(check(0., FRAC_PI_2, [FRAC_PI_6 + 1e-5, FRAC_PI_2]).is_none());
    }

    #[test]
    fn a_sub_tolerance_offset_cannot_isolate_a_fragment_of_a_level_rim() {
        let frame = Placement3::translate(0., 0., 1. + 1e-11);
        let Surface::Plane(plane) = Surface::plane(frame).unwrap() else {
            unreachable!()
        };
        let cylinder = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap();
        let domain = ParameterDomain {
            u: ParameterRange::UNIT,
            v: ParameterRange::UNIT,
        };
        assert!(sector_slack(&plane, &cylinder, domain, [0.2, 0.3], 1e-7, 1e-10).is_none());
    }

    #[test]
    fn axial_projection_stays_bounded_with_subnormal_radial_components() {
        let arc = Arc {
            ends: None,
            minor: false,
        };
        let tiny = Range::exact(f64::from_bits(1));
        let bound = arc.project(tiny, tiny);
        assert!(bound.hi >= 2. * tiny.hi && bound.lo <= -2. * tiny.hi);
        assert!(bound.magnitude() < f64::MIN_POSITIVE);
    }

    #[test]
    fn projected_chords_require_clearance_over_all_possible_branches() {
        use core::f64::consts::{FRAC_PI_2, PI, TAU};
        let Surface::Plane(plane) =
            Surface::plane(Placement3::rotate_x_then_translate(FRAC_PI_2, 0., 0., 0.)).unwrap()
        else {
            unreachable!()
        };
        let cone = Surface::cone(Placement3::IDENTITY, 1., -0.5).unwrap();
        let test = |end, v, start| {
            section_stretch(
                &plane,
                &cone,
                ParameterDomain {
                    u: ParameterRange::new(TAU, TAU + end).unwrap(),
                    v: ParameterRange::new(0., v).unwrap(),
                },
                Coverage::Height {
                    angles: [TAU, TAU + 0.1],
                    plane_domain: ParameterDomain {
                        u: ParameterRange::new(start, 2.).unwrap(),
                        v: ParameterRange::UNIT,
                    },
                },
            )
        };
        assert!(test(FRAC_PI_2, 1., -2.).unwrap() < 1.6);
        assert!(test(PI, 1., -2.).is_none());
        assert!(test(PI, 1., 0.25).unwrap() < 1.6);
        // The angular extent of the trace adds 0.1 to the chord sum.
        // Stop just shy of the opposite branch, so a full-wall bound
        // exists but would amplify even tiny input errors.
        let near = PI - 0.1 - 1e-8;
        assert!(test(near, 1., -2.).unwrap() > 1e7);
        assert!(test(near, 1., 0.25).unwrap() < 1.6);
        assert!(test(PI, 1., 0.).is_none());
        assert!(test(FRAC_PI_2, 2., -2.).is_none());
        // On a generator parallel to the plane, the projection is
        // constant and a common endpoint cannot exclude a whole line.
        assert!(
            section_stretch(
                &plane,
                &cone,
                ParameterDomain {
                    u: ParameterRange::UNIT,
                    v: ParameterRange::UNIT
                },
                Coverage::Azimuth
            )
            .is_none()
        );
    }

    #[test]
    fn rotated_cone_projections_enclose_minor_major_and_wrapped_arcs() {
        let frame = Placement3::rotate_x_then_translate(0.71, 100., -0.01, 12.);
        for slope in [-0.5, 0.5] {
            let cone = Surface::cone(frame, 1., slope).unwrap();
            for (lo, hi) in [(-0.1, 0.3), (0.7, 5.6), (5.9, 6.9), (-9., -2.), (95., 96.)] {
                let d = ParameterDomain {
                    u: ParameterRange::new(lo, hi).unwrap(),
                    v: ParameterRange::UNIT,
                };
                let chart = Chart::new(&cone, d).unwrap();
                for axis in chart.axes.into_iter().chain([[1., 1., 1.], [-1., 0.1, 0.]]) {
                    let bounds = chart.project(axis.map(Range::exact));
                    assert!(bounds.finite());
                    for i in 0..=128 {
                        let u = lo + (hi - lo) * f64::from(i) / 128.;
                        for v in [0., 0.33, 1.] {
                            let p = cone.evaluate([u, v]).unwrap().point;
                            let t = dot(p, axis);
                            assert!((bounds.lo..=bounds.hi).contains(&t));
                        }
                    }
                }
            }
        }
    }
}
