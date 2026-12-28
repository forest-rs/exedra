// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Separating directions for bounded planar and circular charts.

use super::{
    ParameterDomain, ParameterRange, Surface,
    enclosure::{Enclosure as Range, enclosure_dot, norm_upper, unit_arc_ends},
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

enum Patch {
    Plane([Range; 2]),
    Circular {
        arc: Arc,
        height: Range,
        radius: Range,
        slope: Range,
    },
}

struct Chart {
    columns: [Axis; 4],
    patch: Patch,
    axes: [Axis; 4],
}

impl Chart {
    fn new(surface: &Surface, domain: ParameterDomain) -> Option<Self> {
        let columns = core::array::from_fn(|i| surface.frame().rows.map(|row| row[i]));
        let [x, y, z, _] = columns;
        let u = padded(domain.u);
        let v = padded(domain.v);
        let (radius, slope) = match surface {
            Surface::Plane(_) => {
                return Some(Self {
                    columns,
                    patch: Patch::Plane([u, v]),
                    axes: [z, x, y, [0.; 3]],
                });
            }
            Surface::Cylinder(c) => (c.radius(), 0.),
            Surface::Cone(c) => (c.radius(), c.slope()),
            _ => return None,
        };
        let arc = Arc {
            ends: unit_arc_ends([u.lo, u.hi]),
            minor: u.hi - u.lo < core::f64::consts::PI.next_down(),
        };
        // These are candidate directions only. Rounding in the choice
        // of an axis can lose a separation, never manufacture one.
        let [lo, hi] = domain.u.bounds();
        let (s, c) = libm::sincos(lo.midpoint(hi));
        let radial: Axis = core::array::from_fn(|i| c * x[i] + s * y[i]);
        let tangent = core::array::from_fn(|i| c * y[i] - s * x[i]);
        let normal = core::array::from_fn(|i| radial[i] - slope * z[i]);
        Some(Self {
            columns,
            patch: Patch::Circular {
                arc,
                height: v,
                radius: Range::exact(radius),
                slope: Range::exact(slope),
            },
            axes: [normal, tangent, z, radial],
        })
    }

    fn project(&self, direction: [Range; 3]) -> Range {
        let [x, y, z, origin] = self
            .columns
            .map(|col| enclosure_dot(col.map(Range::exact), direction));
        match &self.patch {
            Patch::Plane([u, v]) => origin.add(x.mul(*u)).add(y.mul(*v)),
            Patch::Circular {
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

pub(crate) fn separated(pair: [(&Surface, ParameterDomain); 2], gap: f64) -> bool {
    let [Some(a), Some(b)] = pair.map(|(s, d)| Chart::new(s, d)) else {
        return false;
    };
    a.axes.into_iter().chain(b.axes).any(|axis| {
        // Allow one gap per trim-to-edge and edge-to-vertex comparison
        // on each face, plus the requested clearance. The L1 norm bounds
        // the projection without assuming a unit frame.
        if axis == [0.; 3] || !axis.into_iter().all(f64::is_finite) {
            return false;
        }
        let margin = axis
            .into_iter()
            .fold(Range::exact(0.), |sum, x| sum.add(Range::exact(x.abs())))
            .mul(Range::exact(5.))
            .mul(Range::exact(gap));
        let direction = axis.map(Range::exact);
        let x = a.project(direction);
        let y = b.project(direction);
        x.sub(y).lo > margin.hi || y.sub(x).lo > margin.hi
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use exedra_math::{Placement3, dot};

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
