// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Explicit parameter correspondence, independent of construction provenance.

mod conic;
mod projection;
mod rim;
mod source;
pub use projection::ProjectedSpline;
pub use rim::ProjectedRim;

use super::{Body, BodyError, FaceId, LoopId, ValidationPolicy, ValidationReport};
use crate::geometry::{Curve, GeometryError, ParameterRange, Surface};
use alloc::vec::Vec;
use exedra_curves::NurbsCurve;
use exedra_math::{Placement3, add, norm, scale, sub};

/// A parameter curve in one owning face's chart.
///
/// Fractions always follow the shared edge's canonical start-to-end direction;
/// [`super::Coedge::reversed`] changes traversal, never this correspondence.
/// Coordinates are surface parameters (radians and/or model units), not texture UVs.
#[derive(Clone, Debug, PartialEq)]
pub enum TrimCurve {
    /// An affine chart segment, including distinct copies of a periodic seam.
    Line {
        /// Parameters at the shared edge's start.
        start: [f64; 2],
        /// Parameters at the shared edge's end.
        end: [f64; 2],
    },
    /// `origin + linear*t + cosine*cos(t) + sine*sin(t)`.
    ///
    /// The bounded increasing `range` maps normalized edge fractions to `t`.
    /// This includes planar ellipses and oblique plane/cylinder intersections,
    /// whose cylindrical chart has affine U and harmonic V.
    Harmonic {
        /// Constant chart coordinates.
        origin: [f64; 2],
        /// Coefficient of the angular parameter.
        linear: [f64; 2],
        /// Cosine coefficients.
        cosine: [f64; 2],
        /// Sine coefficients.
        sine: [f64; 2],
        /// Increasing angular interval, in radians.
        range: ParameterRange,
    },
    /// An angularly ordered spline on a cylinder or cone.
    ProjectedRim {
        /// Source and checked projection for the principal starting angle.
        rim: alloc::boxed::Box<ProjectedRim>,
        /// Whole revolutions added to the angle of this chart copy.
        turns: i32,
    },
    /// A projected spatial spline with no assumption of angular order.
    ProjectedSpline {
        /// Original source and its checked projection.
        projection: alloc::boxed::Box<ProjectedSpline>,
        /// Whole revolutions added to U and V. Use zero for nonperiodic V.
        turns: [i32; 2],
    },
    /// A rational B-spline in the chart over the increasing `range` of its
    /// parameter, which edge fractions map onto. It must not jump inside
    /// the range.
    ///
    /// Planar and cylindrical charts and constant-angle cone generators can
    /// be checked control by control when both splines share a basis.
    Nurbs {
        /// The chart curve.
        curve: NurbsCurve<2>,
        /// Increasing interval of the curve's knot domain.
        range: ParameterRange,
    },
}
fn fixed_coordinate(curve: &NurbsCurve<2>, axis: usize) -> Option<f64> {
    let first = curve.points()[0][axis];
    curve
        .points()
        .iter()
        .all(|uv| uv[axis] == first)
        .then_some(first)
}

impl TrimCurve {
    /// Project a NURBS edge onto a plane, preserving knots, weights and
    /// parameter interval. This only constructs a candidate trim. Check its
    /// agreement with the 3D curve using [`Self::correspondence_bound`] or
    /// [`Body::try_from_parts`].
    ///
    /// # Errors
    /// Returns an error for an out-of-domain interval
    /// or unrepresentable projected control points.
    pub fn from_planar_nurbs(
        plane: &crate::geometry::Plane,
        nurbs: &crate::geometry::Nurbs,
        range: ParameterRange,
    ) -> Result<Self, GeometryError> {
        let surface = Surface::Plane(plane.clone());
        Self::map_nurbs(nurbs, range, |_, p| surface.parameters(p))
    }

    /// Project a whole spline edge using its shared endpoint vertices.
    ///
    /// Supply vertices in curve order, independent of coedge reversal.
    /// At each clamped end the projected vertex replaces the corresponding
    /// endpoint control. Unclamped ends and interior controls use ordinary
    /// projection. The basis, weights and 3D edge remain unchanged.
    /// Validate the entire result with [`Self::correspondence_bound`] or
    /// [`Body::try_from_parts`] before accepting the adjusted chart.
    ///
    /// # Errors
    /// Returns an error for unrepresentable projected controls.
    pub fn from_planar_nurbs_with_vertices(
        plane: &crate::geometry::Plane,
        nurbs: &crate::geometry::Nurbs,
        vertices: [[f64; 3]; 2],
    ) -> Result<Self, GeometryError> {
        let surface = Surface::Plane(plane.clone());
        let curve = nurbs.curve();
        let [lo, hi] = curve.domain();
        let knots = curve.knots();
        Self::map_nurbs(nurbs, nurbs.domain(), |i, p| {
            let point = if i == 0 && knots[0] == lo {
                vertices[0]
            } else if i + 1 == curve.points().len() && knots[knots.len() - 1] == hi {
                vertices[1]
            } else {
                p
            };
            surface.parameters(point)
        })
    }

    /// Construct a candidate trim along a generator of a cylinder or cone.
    ///
    /// Supply the unwrapped angle in radians. A periodic seam can use two
    /// copies separated by one turn. Mapping each control's axial height
    /// with the original knots and weights preserves nonuniform traversal.
    /// Check the result with [`Self::correspondence_bound`] or
    /// [`Body::try_from_parts`] before using it as a boundary. A curve can
    /// lie on the support yet follow a different generator or wind around it.
    ///
    /// Returns `None` for other surfaces, invalid intervals, nonfinite
    /// projections or cone controls at or beyond the apex.
    #[must_use]
    pub fn from_generator_nurbs(
        surface: &Surface,
        angle: f64,
        nurbs: &crate::geometry::Nurbs,
        range: ParameterRange,
    ) -> Option<Self> {
        if !angle.is_finite() || !matches!(surface, Surface::Cylinder(_) | Surface::Cone(_)) {
            return None;
        }
        Self::map_nurbs(nurbs, range, |_, point| {
            let height = crate::geometry::frame_coordinates(surface.frame(), point)?[2];
            if let Surface::Cone(cone) = surface {
                cone.radius_at(height)?;
            }
            Some([angle, height])
        })
        .ok()
    }

    fn map_nurbs(
        nurbs: &crate::geometry::Nurbs,
        range: ParameterRange,
        project: impl Fn(usize, [f64; 3]) -> Option<[f64; 2]>,
    ) -> Result<Self, GeometryError> {
        let [min, max] = range.bounds();
        if !nurbs.domain().contains(min) || !nurbs.domain().contains(max) {
            return Err(GeometryError::Range { min, max });
        }
        let c = nurbs.curve();
        let points = c
            .points()
            .iter()
            .enumerate()
            .map(|(i, &p)| project(i, p).ok_or(GeometryError::NonFinite))
            .collect::<Result<Vec<_>, _>>()?;
        let curve = NurbsCurve::new(
            c.order(),
            c.knots().to_vec(),
            points,
            c.weights().map(<[f64]>::to_vec),
        )
        .map_err(GeometryError::Nurbs)?;
        Ok(Self::Nurbs { curve, range })
    }

    /// Construct a candidate chart for a circle or ellipse on a plane or
    /// cylinder, a circular parallel of a cone, or a parallel or meridian
    /// of a sphere or ring torus. A spherical meridian may end at either
    /// pole but must stay on a single longitude. For oblique spherical
    /// sections use [`Self::from_projected_conic`]. The chart follows the curve's
    /// canonical angular interval. Each periodic coordinate can be shifted by whole
    /// periods to join adjacent trims.
    ///
    /// Returns `None` for unsupported families or an undefined projection.
    /// This operation assumes the curve lies on the support. Pass the result
    /// to [`Body::try_from_parts`] to check the entire correspondence.
    #[must_use]
    pub fn from_conic(surface: &Surface, curve: &Curve, range: ParameterRange) -> Option<Self> {
        use crate::geometry::frame_coordinates;
        const AXIS_EPSILON: f64 = 4. * crate::geometry::FRAME_TOLERANCE;
        let (frame, [a, b]) = curve.harmonic()?;
        let mut axes = surface.frame();
        let center = frame_coordinates(axes, frame.rows.map(|r| r[3]))?;
        for row in &mut axes.rows {
            row[3] = 0.;
        }
        let x = frame_coordinates(axes, frame.rows.map(|r| r[0] * a))?;
        let y = frame_coordinates(axes, frame.rows.map(|r| r[1] * b))?;
        match surface {
            Surface::Plane(_) => Some(Self::Harmonic {
                origin: [center[0], center[1]],
                linear: [0.; 2],
                cosine: [x[0], x[1]],
                sine: [y[0], y[1]],
                range,
            }),
            Surface::Torus(t) if matches!(curve, Curve::Circle(_)) => {
                // A parallel lies in a plane perpendicular to the axis.
                // A meridian spans a radial direction and the axis itself.
                // Use the better conditioned projection to propose the chart.
                // Full harmonic correspondence is checked by the body.
                let (axis, fixed, x, y) = if libm::hypot(x[2], y[2]) < 0.5 * a {
                    let v = libm::atan2(center[2], a - t.major_radius());
                    (0, v, [x[0], x[1]], [y[0], y[1]])
                } else {
                    let r = libm::hypot(center[0], center[1]);
                    if r == 0. || !r.is_finite() {
                        return None;
                    }
                    let radial = |p: [f64; 3]| p[0] * (center[0] / r) + p[1] * (center[1] / r);
                    let u = libm::atan2(center[1], center[0]);
                    (1, u, [radial(x), x[2]], [radial(y), y[2]])
                };
                let det = (x[0] / a) * (y[1] / a) - (x[1] / a) * (y[0] / a);
                if !det.is_finite() || det == 0. {
                    return None;
                }
                let phase = libm::atan2(x[1], x[0]);
                let [start, end] = range.bounds().map(|angle| {
                    let mut uv = [fixed; 2];
                    uv[axis] = phase + det.signum() * angle;
                    uv
                });
                Some(Self::Line { start, end })
            }
            Surface::Cone(_) | Surface::Sphere(_) if !matches!(curve, Curve::Circle(_)) => None,
            Surface::Sphere(sphere) if libm::hypot(x[2], y[2]) > AXIS_EPSILON * a => {
                // An inclined section is a meridian only if its plane
                // contains the polar axis. A loose distance budget can
                // otherwise accept a line that misses adjacent chart ends.
                let normal = frame_coordinates(axes, frame.rows.map(|r| r[2]))?;
                if normal[2].abs() > AXIS_EPSILON
                    || center
                        .iter()
                        .any(|v| v.abs() > AXIS_EPSILON * sphere.radius())
                {
                    return None;
                }

                // Longitude is undefined at either pole. The midpoint of a
                // nonempty single-meridian arc lies strictly between them,
                // even when both endpoints are poles. The axial derivative
                // there gives the sign of latitude travel.
                use core::f64::consts::FRAC_PI_2;
                let (s, c) = libm::sincos(range.at(0.5)?);
                let at = |i: usize| x[i] * c + y[i] * s;
                let r = libm::hypot(at(0), at(1));
                let rise = y[2] * c - x[2] * s;
                if r == 0. || rise == 0. || !r.is_finite() || !rise.is_finite() {
                    return None;
                }
                let u = libm::atan2(at(1), at(0));
                let v = libm::atan2(at(2), r);
                let half = rise.signum() * (0.5 * range.span());
                let point = |v: f64| {
                    let latitude = if (v.abs() - FRAC_PI_2).abs() <= 64. * f64::EPSILON {
                        v.signum() * FRAC_PI_2
                    } else {
                        v
                    };
                    (latitude.abs() <= FRAC_PI_2).then_some([u, latitude])
                };
                Some(Self::Line {
                    start: point(v - half)?,
                    end: point(v + half)?,
                })
            }
            Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) => {
                // An oblique section has circular radial projection. Its
                // unwrapped angle advances at unit speed while height varies.
                let radial = libm::hypot(x[0], x[1]);
                if radial == 0. || !radial.is_finite() {
                    return None;
                }
                let det = x[0] / radial * y[1] - x[1] / radial * y[0];
                if det == 0. || !det.is_finite() {
                    return None;
                }
                let angle = libm::atan2(x[1], x[0]);
                let direction = det.signum();
                if matches!(curve, Curve::Circle(_)) {
                    let v = if matches!(surface, Surface::Sphere(_)) {
                        libm::atan2(center[2], a)
                    } else {
                        center[2]
                    };
                    let [start, end] = range.bounds().map(|t| [angle + direction * t, v]);
                    return Some(Self::Line { start, end });
                }
                Some(Self::Harmonic {
                    origin: [angle, center[2]],
                    linear: [direction, 0.],
                    cosine: [0., x[2]],
                    sine: [0., y[2]],
                    range,
                })
            }
            _ => None,
        }
    }

    /// Bound the model-space distance between this trim on `surface` and a
    /// regular 3D curve over its edge interval. Both follow the same normalized
    /// fraction from start to end. This checks the entire correspondence,
    /// including arithmetic allowance, independently of any loop or face.
    ///
    /// Use this to check alternative parameter curves before choosing a chart
    /// copy for a periodic seam. Returns `None` for an unsupported pairing,
    /// invalid interval or unrepresentable bound. Domain containment, vertex
    /// gaps and loop closure remain checks for [`Body::try_from_parts`].
    /// For matching spline bases on a cylinder the bound includes the
    /// curvature error over the full unwrapped span of control angles.
    /// When a circular edge uses a sloping segment on a cone or torus,
    /// the bound includes its travel away from a constant-coordinate arc.
    /// On a cylinder a subinterval of a single clamped polynomial Bezier
    /// span can also follow a conic. A bound on the second derivative covers the
    /// intervals between residual samples.
    /// A linear spline on a cone or sphere can follow a conic. Its
    /// nonrational spans must cover the full unit interval without jumps.
    #[must_use]
    pub fn correspondence_bound(
        &self,
        surface: &Surface,
        curve: &Curve,
        range: ParameterRange,
    ) -> Option<f64> {
        let gap = match (surface, self, curve) {
            (
                _,
                Self::Nurbs {
                    curve: trim,
                    range: interval,
                },
                Curve::Circle(_) | Curve::Ellipse(_),
            ) => conic::gap(surface, trim, *interval, curve, range)?,
            (
                _,
                Self::Nurbs {
                    curve: trim,
                    range: interval,
                },
                Curve::Nurbs(n),
            ) => {
                let [lo, hi] = n.curve().domain();
                let [a, b] = range.bounds();
                if a < lo || b > hi {
                    return None;
                }
                nurbs_gap(surface, trim, *interval, curve, range)
            }
            (_, Self::ProjectedSpline { projection, turns }, Curve::Nurbs(n)) => {
                projection.gap(surface, n, range, *turns)?
            }
            (_, Self::ProjectedRim { rim, .. }, Curve::Nurbs(n)) => rim.gap(surface, n, range)?,
            (_, _, Curve::Nurbs(_)) => return None,
            (
                Surface::Cylinder(_) | Surface::Cone(_),
                Self::Line { start, end },
                Curve::Line(_),
            ) if start[0] != end[0] => {
                let radius = match surface {
                    Surface::Cylinder(c) => c.radius(),
                    Surface::Cone(c) => c.radius_at(start[1])?.max(c.radius_at(end[1])?),
                    _ => unreachable!(),
                };
                let reference = Self::Line {
                    start: *start,
                    end: [start[0], end[1]],
                };
                let motion = (end[0] - start[0]).abs() * radius;
                composed(surface, &reference)?.gap(&curve_coefficients(curve, range))
                    + motion * (1. + 8. * crate::geometry::FRAME_TOLERANCE)
            }
            (Surface::Torus(t), Self::Line { start, end }, Curve::Circle(_))
                if start[0] != end[0] && start[1] != end[1] =>
            {
                // Freeze one coordinate to get an exact harmonic reference.
                // The two partial speeds are bounded by R+r and r. Pay
                // for the entire drift from that reference at every fraction.
                let speeds = [
                    (t.major_radius() + t.minor_radius()).next_up(),
                    t.minor_radius(),
                ];
                let mut end_ref = *end;
                let axis = usize::from((end[1] - start[1]).abs() < (end[0] - start[0]).abs());
                end_ref[axis] = start[axis];
                let reference = Self::Line {
                    start: *start,
                    end: end_ref,
                };
                let motion = (end[axis] - start[axis]).abs().next_up() * speeds[axis];
                composed(surface, &reference)?.gap(&curve_coefficients(curve, range))
                    + motion * (1. + 8. * crate::geometry::FRAME_TOLERANCE)
            }
            (Surface::Cone(cone), Self::Line { start, end }, Curve::Circle(_))
                if start[1] != end[1] && start[0] != end[0] =>
            {
                // Compare at fixed height, then pay for the full motion
                // along a generator. Its local length per unit height is
                // hypot(1, slope). Both ends must stay above the apex.
                cone.radius_at(end[1])?;
                let reference = Self::Line {
                    start: *start,
                    end: [end[0], start[1]],
                };
                let motion = (end[1] - start[1]).abs() * libm::hypot(1., cone.slope());
                composed(surface, &reference)?.gap(&curve_coefficients(curve, range))
                    + motion * (1. + 8. * crate::geometry::FRAME_TOLERANCE)
            }
            _ => composed(surface, self)?.gap(&curve_coefficients(curve, range)),
        };
        let bound = gap + correspondence_roundoff(surface, self, Some((curve, range)));
        bound.is_finite().then_some(bound)
    }

    /// Evaluates at a canonical edge fraction in `[0,1]` without chart wrapping.
    /// A harmonic trim with no linear drift and a span of exactly one
    /// turn uses its starting phase at both endpoints.
    #[must_use]
    pub fn evaluate(&self, fraction: f64) -> Option<[f64; 2]> {
        if !(0.0..=1.0).contains(&fraction) {
            return None;
        }
        let p = match *self {
            Self::ProjectedSpline {
                ref projection,
                turns,
            } => projection.evaluate(fraction, turns)?,
            Self::ProjectedRim { ref rim, turns } => rim.evaluate(fraction, turns)?,
            Self::Line { start, end } => core::array::from_fn(|i| {
                if fraction == 0.0 || start[i] == end[i] {
                    start[i]
                } else if fraction == 1.0 {
                    end[i]
                } else {
                    (1.0 - fraction) * start[i] + fraction * end[i]
                }
            }),
            Self::Harmonic {
                origin,
                linear,
                cosine,
                sine,
                range,
            } => {
                // A tiny sine residual at a full turn becomes a visible
                // closing gap on a large circle, especially near a zero
                // chart coordinate. Keep partial turns and helices open.
                let t = if fraction == 1.
                    && linear == [0.; 2]
                    && range.span() == core::f64::consts::TAU
                {
                    range.bounds()[0]
                } else {
                    range.at(fraction)?
                };
                let (s, c) = (libm::sin(t), libm::cos(t));
                core::array::from_fn(|i| origin[i] + linear[i] * t + cosine[i] * c + sine[i] * s)
            }
            Self::Nurbs {
                ref curve, range, ..
            } => {
                let t = range.at(fraction)?;
                let [start, end] = curve.domain();
                if !(start <= t && t <= end) {
                    return None;
                }
                curve.view().evaluate(t)
            }
        };
        p.iter().all(|v| v.is_finite()).then_some(p)
    }

    /// Conservative axis-aligned chart bounds over the complete parameter curve.
    /// Returns `None` for non-finite coefficients or unrepresentable arithmetic.
    #[must_use]
    pub fn bounds(&self) -> Option<[[f64; 2]; 2]> {
        let result = match *self {
            Self::ProjectedSpline {
                ref projection,
                turns,
            } => projection.bounds(turns)?,
            Self::ProjectedRim { ref rim, turns } => rim.bounds(turns),
            Self::Line { start, end } => {
                core::array::from_fn(|i| [start[i].min(end[i]), start[i].max(end[i])])
            }
            Self::Nurbs { ref curve, range } => {
                // A complete linear spline lies inside its original control
                // bounds. Avoid padding an exact periodic seam past one turn.
                if curve.order() == 2 && range.bounds() == curve.domain() {
                    return Some(core::array::from_fn(|axis| {
                        curve
                            .points()
                            .iter()
                            .fold([f64::INFINITY, f64::NEG_INFINITY], |[lo, hi], p| {
                                [lo.min(p[axis]), hi.max(p[axis])]
                            })
                    }));
                }
                // The piece's controls hold it.
                let piece = crate::geometry::clamped_piece(curve, range)?;
                core::array::from_fn(|i| {
                    // Padding the angular copy of a seam could make a
                    // full-period domain look wider than one revolution.
                    if let Some(value) = fixed_coordinate(curve, i) {
                        return [value; 2];
                    }
                    let (lo, hi) = piece
                        .points()
                        .iter()
                        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                            (lo.min(p[i]), hi.max(p[i]))
                        });
                    let padding = 32.0 * f64::EPSILON * lo.abs().max(hi.abs());
                    [(lo - padding).next_down(), (hi + padding).next_up()]
                })
            }
            Self::Harmonic {
                origin,
                linear,
                cosine,
                sine,
                range,
            } => {
                if !origin
                    .into_iter()
                    .chain(linear)
                    .chain(cosine)
                    .chain(sine)
                    .all(f64::is_finite)
                {
                    return None;
                }
                let [lo, hi] = range.bounds();
                core::array::from_fn(|i| {
                    let at = |t: f64| {
                        origin[i]
                            + linear[i] * t
                            + cosine[i] * libm::cos(t)
                            + sine[i] * libm::sin(t)
                    };
                    let (a, b) = (at(lo), at(hi));
                    let mut bounds = [a.min(b), a.max(b)];
                    // A signed parameter plus a fixed offset is monotone
                    // even in floating point. Its evaluated endpoints are
                    // authoritative, including across a full turn.
                    if cosine[i] == 0. && sine[i] == 0. && linear[i].abs() == 1. {
                        return bounds;
                    }
                    let radius = libm::hypot(cosine[i], sine[i]);
                    if radius > 0.0 && linear[i].abs() <= radius {
                        // derivative = linear + radius*cos(t + phase).
                        let phase = libm::atan2(cosine[i], sine[i]);
                        let root = libm::acos(-linear[i] / radius);
                        for base in [root - phase, -root - phase] {
                            let first = base
                                + core::f64::consts::TAU
                                    * libm::ceil((lo - base) / core::f64::consts::TAU);
                            let last = base
                                + core::f64::consts::TAU
                                    * libm::floor((hi - base) / core::f64::consts::TAU);
                            for t in [first, last] {
                                if t >= lo && t <= hi {
                                    let value = at(t);
                                    bounds[0] = bounds[0].min(value);
                                    bounds[1] = bounds[1].max(value);
                                }
                            }
                        }
                    }
                    let scale = origin[i].abs()
                        + linear[i].abs() * lo.abs().max(hi.abs())
                        + cosine[i].abs()
                        + sine[i].abs();
                    let padding = 32.0 * f64::EPSILON * scale;
                    [
                        (bounds[0] - padding).next_down(),
                        (bounds[1] + padding).next_up(),
                    ]
                })
            }
        };
        // Explicit checks also reject NaN line endpoints (f64::min ignores NaN).
        self.evaluate(0.0)?;
        self.evaluate(1.0)?;
        result
            .into_iter()
            .flatten()
            .all(f64::is_finite)
            .then_some(result)
    }

    /// Conservative absolute U/V derivatives in normalized edge-fraction units.
    /// Invalid or overflowed coefficients may produce non-finite bounds; callers
    /// must validate the owning body before planning sampling from them.
    #[must_use]
    pub fn derivative_bounds(&self) -> [f64; 2] {
        match *self {
            Self::ProjectedSpline { ref projection, .. } => projection.speed,
            Self::ProjectedRim { ref rim, .. } => rim.speed(),
            Self::Line { start, end } => core::array::from_fn(|i| (end[i] - start[i]).abs()),
            Self::Harmonic {
                linear,
                cosine,
                sine,
                range,
                ..
            } => core::array::from_fn(|i| {
                (linear[i].abs() + libm::hypot(cosine[i], sine[i])) * range.span()
            }),
            Self::Nurbs { ref curve, range } => {
                let speed = curve
                    .view()
                    .prepare()
                    .range_bounds(range.bounds())
                    .map_or(f64::INFINITY, |b| b.first);
                core::array::from_fn(|axis| {
                    if fixed_coordinate(curve, axis).is_some() {
                        0.
                    } else {
                        speed * range.span()
                    }
                })
            }
        }
    }
    // A clamped spline with strictly ordered collinear controls traces its
    // chord exactly once. B-spline basis functions have nonnegative ordered
    // two-by-two minors. Positive weights and row normalization preserve their
    // signs, so the weighted coordinate increases with the parameter. Every
    // active span contains distinct controls. No sampled flatness test suffices.
    pub(crate) fn straight_endpoints(&self) -> Option<[[f64; 2]; 2]> {
        use exedra_math::predicates::{Orientation, orient2d};
        let (curve, range) = match self {
            Self::Line { start, end } => return Some([*start, *end]),
            Self::Nurbs { curve, range } => (curve, range),
            Self::Harmonic { .. } | Self::ProjectedRim { .. } | Self::ProjectedSpline { .. } => {
                return None;
            }
        };
        let knots = curve.knots();
        let [lo, hi] = range.bounds();
        if range.bounds() != curve.domain()
            || knots[0] != lo
            || knots[knots.len() - 1] != hi
            || crate::geometry::continuous(curve).is_err()
        {
            return None;
        }
        let pts = curve.points();
        let (a, b) = (pts[0], pts[pts.len() - 1]);
        let axis = usize::from(a[0] == b[0]);
        pts.windows(2)
            .all(|pair| {
                let [u, v] = [pair[0][axis], pair[1][axis]];
                u != v
                    && (u < v) == (a[axis] < b[axis])
                    && orient2d(a, b, pair[0]) == Orientation::Collinear
            })
            .then_some([a, b])
    }

    fn coefficients(&self) -> Option<Harmonic<2>> {
        match *self {
            Self::Nurbs { .. } | Self::ProjectedRim { .. } | Self::ProjectedSpline { .. } => None,
            Self::Line { start, end } => Some(Harmonic {
                origin: start,
                linear: core::array::from_fn(|i| end[i] - start[i]),
                cosine: [0.0; 2],
                sine: [0.0; 2],
                frequency: 0.0,
            }),
            Self::Harmonic {
                origin,
                linear,
                cosine,
                sine,
                range,
            } => {
                let t = range.bounds()[0];
                let (s, c) = (libm::sin(t), libm::cos(t));
                Some(Harmonic {
                    origin: core::array::from_fn(|i| origin[i] + linear[i] * t),
                    linear: linear.map(|x| x * range.span()),
                    cosine: core::array::from_fn(|i| cosine[i] * c + sine[i] * s),
                    sine: core::array::from_fn(|i| -cosine[i] * s + sine[i] * c),
                    frequency: range.span(),
                })
            }
        }
    }
}

/// Explicit chart curves for every occurrence in a uniquely owned boundary loop.
///
/// A record must have exactly one face owner and exactly one curve per coedge.
/// The same shared edge may have different curves at its two seam occurrences.
/// Missing records mean only support agreement was checked for that loop.
#[derive(Clone, Debug, PartialEq)]
pub struct LoopTrims {
    /// Boundary loop whose occurrence order defines `curves`.
    pub loop_id: LoopId,
    /// Parameter curves in coedge order, each in canonical edge direction.
    pub curves: Vec<TrimCurve>,
}

/// Consecutive parameter endpoints in traversal order, before periodic wrapping.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrimJoin {
    /// End of the incoming coedge.
    pub end: [f64; 2],
    /// Beginning of its successor.
    pub start: [f64; 2],
}

impl TrimJoin {
    /// The chart closure test used by [`Body::validate`]. A whole-turn
    /// discrepancy remains open even when the lifted points coincide.
    #[must_use]
    pub fn is_closed(self) -> bool {
        self.end.into_iter().zip(self.start).all(|(x, y)| {
            x.is_finite()
                && y.is_finite()
                && (x - y).abs() <= 256. * f64::EPSILON * x.abs().max(y.abs()).max(1.)
        })
    }

    /// Euclidean distance between the two lifted endpoints in model units.
    /// This is a measurement, not a correspondence bound on either curve.
    /// Returns `None` when either point or the distance cannot be evaluated.
    #[must_use]
    pub fn distance(self, surface: &Surface) -> Option<f64> {
        let [x, y, z] = sub(
            surface.evaluate(self.end)?.point,
            surface.evaluate(self.start)?.point,
        );
        let d = libm::hypot(libm::hypot(x, y), z);
        d.is_finite().then_some(d)
    }
}

impl LoopTrims {
    /// Inspect the join after a zero-based coedge of the corresponding loop.
    /// Includes the last-to-first join. Returns `None` for mismatched counts,
    /// an absent coedge or an endpoint that cannot be evaluated.
    #[must_use]
    pub fn join(&self, ring: &super::BoundaryLoop, coedge: usize) -> Option<TrimJoin> {
        if ring.coedges.len() != self.curves.len() || coedge >= self.curves.len() {
            return None;
        }
        let next = (coedge + 1) % self.curves.len();
        Some(TrimJoin {
            end: self.curves[coedge].evaluate(if ring.coedges[coedge].reversed {
                0.
            } else {
                1.
            })?,
            start: self.curves[next].evaluate(if ring.coedges[next].reversed { 1. } else { 0. })?,
        })
    }
}

impl<F, E> Body<F, E> {
    pub(super) fn validate_trims(
        &self,
        policy: &ValidationPolicy,
        report: &mut ValidationReport,
    ) -> Result<(), BodyError> {
        // Legacy constructors pay no trim-table or owner-table allocation cost.
        if self.trims().is_empty() {
            return Ok(());
        }
        let mut owners = alloc::vec![None; self.loops().len()];
        let mut multiple = alloc::vec![false; self.loops().len()];
        for (i, face) in self.faces().iter().enumerate() {
            for id in &face.loops {
                if owners[id.index()]
                    .replace(FaceId(crate::usize_to_u32(i)))
                    .is_some()
                {
                    multiple[id.index()] = true;
                }
            }
        }
        let mut seen = alloc::vec![false; self.loops().len()];
        for trims in self.trims() {
            let id = trims.loop_id;
            let fail = |reason| BodyError::TrimStructure {
                loop_id: id,
                reason,
            };
            let ring = self.boundary_loop(id).ok_or_else(|| fail("missing loop"))?;
            let face_id = owners[id.index()].ok_or_else(|| fail("no owning face"))?;
            if multiple[id.index()] {
                return Err(fail("multiple owning face uses"));
            }
            if core::mem::replace(&mut seen[id.index()], true) {
                return Err(fail("duplicate trim record"));
            }
            if ring.coedges.len() != trims.curves.len() {
                return Err(fail("curve count differs from coedge count"));
            }
            let face = &self.faces()[face_id.index()];
            if matches!(face.surface, Surface::Spline(_)) {
                return Err(fail("spline faces require implicit natural boundaries"));
            }
            for (i, (coedge, trim)) in ring.coedges.iter().zip(&trims.curves).enumerate() {
                let bad_domain = || BodyError::TrimDomain {
                    face: face_id,
                    loop_id: id,
                    coedge: i,
                };
                let bounds = trim.bounds().ok_or_else(bad_domain)?;
                for (actual, domain) in bounds.into_iter().zip([face.domain.u, face.domain.v]) {
                    let [lo, hi] = domain.bounds();
                    let roundoff = 128.0 * f64::EPSILON * lo.abs().max(hi.abs()).max(1.0);
                    if actual[0] < lo - roundoff || actual[1] > hi + roundoff {
                        return Err(bad_domain());
                    }
                }
                let edge = &self.edges()[coedge.edge.index()];
                let bound = if let Some((curve, range)) = edge.regular() {
                    trim.correspondence_bound(&face.surface, curve, range)
                        .unwrap_or(f64::INFINITY)
                } else {
                    let point = self.vertices()[edge.start.index()];
                    let gap = if let Some(actual) = composed(&face.surface, trim) {
                        actual.gap(&Harmonic::point(point))
                    } else if let (Surface::Cone(cone), TrimCurve::Line { start, end }) =
                        (&face.surface, trim)
                        && start[1] == end[1]
                        && Some(start[1]) == cone.apex_parameter()
                    {
                        // The cone pole position is meaningful although its normal isn't.
                        cone.apex_point()
                            .map_or(f64::INFINITY, |p| norm(sub(p, point)))
                    } else {
                        f64::INFINITY
                    };
                    gap + correspondence_roundoff(&face.surface, trim, None)
                };
                if !bound.is_finite() || bound > policy.max_gap {
                    return Err(BodyError::TrimCorrespondence {
                        face: face_id,
                        loop_id: id,
                        coedge: i,
                        bound,
                        allowed: policy.max_gap,
                    });
                }
                report.max_trim_gap = report.max_trim_gap.max(bound);
                report.trimmed_coedges += 1;
                if !trims.join(ring, i).ok_or_else(bad_domain)?.is_closed() {
                    return Err(BodyError::TrimClosure {
                        face: face_id,
                        loop_id: id,
                        coedge: i,
                    });
                }
            }
        }
        Ok(())
    }
}

// Retain input-operand scale rather than the potentially cancelled output
// magnitude. Parameter interpolation and phase composition also spend error.
fn correspondence_roundoff(
    surface: &Surface,
    trim: &TrimCurve,
    edge: Option<(&Curve, ParameterRange)>,
) -> f64 {
    let uv_scale = match *trim {
        TrimCurve::ProjectedRim { .. } | TrimCurve::ProjectedSpline { .. } => trim
            .bounds()
            .unwrap_or([[f64::INFINITY; 2]; 2])
            .into_iter()
            .flatten()
            .map(f64::abs)
            .fold(1., f64::max),
        TrimCurve::Line { start, end } => start
            .into_iter()
            .chain(end)
            .map(f64::abs)
            .fold(1.0, f64::max),
        TrimCurve::Harmonic {
            origin,
            linear,
            cosine,
            sine,
            range,
        } => {
            let t = range.bounds().into_iter().map(f64::abs).fold(1.0, f64::max);
            origin
                .into_iter()
                .chain(linear.map(|v| v * t))
                .chain(cosine)
                .chain(sine)
                .map(f64::abs)
                .fold(t, f64::max)
        }
        TrimCurve::Nurbs { ref curve, .. } => curve
            .points()
            .iter()
            .flatten()
            .map(|v| v.abs())
            .fold(1.0, f64::max),
    };
    let surface_scale = match surface {
        Surface::Plane(_) => 1.0,
        Surface::Cylinder(c) => 1.0 + c.radius(),
        Surface::Cone(c) => 1.0 + c.radius() + c.slope().abs(),
        Surface::Sphere(s) => 1.0 + s.radius(),
        Surface::Torus(t) => 1.0 + t.major_radius() + t.minor_radius(),
        Surface::Spline(_) => return f64::INFINITY,
        Surface::Ruled(r) => {
            1.0 + r
                .curves()
                .iter()
                .map(crate::geometry::CurveSpan::magnitude)
                .fold(0.0, f64::max)
        }
    };
    let placement = surface
        .frame()
        .rows
        .into_iter()
        .flatten()
        .map(f64::abs)
        .fold(1.0, f64::max);
    let edge_scale = edge.map_or(0.0, |(curve, range)| {
        let t = range.bounds().into_iter().map(f64::abs).fold(1.0, f64::max);
        match curve {
            Curve::Line(l) => l
                .origin()
                .into_iter()
                .chain(l.direction().map(|v| v * t))
                .map(f64::abs)
                .fold(1.0, f64::max),
            Curve::Nurbs(n) => n
                .curve()
                .points()
                .iter()
                .flatten()
                .map(|v| v.abs())
                .fold(1.0, f64::max),
            _ => {
                let (frame, radii) = curve.harmonic().expect("harmonic");
                frame
                    .rows
                    .into_iter()
                    .flatten()
                    .map(f64::abs)
                    .fold(1.0, f64::max)
                    + radii[0] * t
            }
        }
    });
    1024.0 * f64::EPSILON * (placement + uv_scale * surface_scale + edge_scale)
}

// A plane is affine in the chart. At constant U, cylinders and cones
// are affine in height as well. With identical bases the difference is
// a rational convex combination of control residuals. For varying U on
// a cylinder also bound the error of blending lifted controls.
fn nurbs_gap(
    surface: &Surface,
    trim: &NurbsCurve<2>,
    trim_range: ParameterRange,
    curve: &Curve,
    range: ParameterRange,
) -> f64 {
    let Curve::Nurbs(edge) = curve else {
        return f64::INFINITY;
    };
    let bending = match surface {
        Surface::Plane(_) => 0.,
        Surface::Cone(_) if fixed_coordinate(trim, 0).is_some() => 0.,
        Surface::Cylinder(c) => {
            // Taylor expansion around the weighted mean angle cancels
            // the linear term. The remainder is at most half the maximum
            // second derivative times the variance, which is bounded by
            // one quarter of the squared unwrapped control span.
            let [lo, hi] = trim
                .points()
                .iter()
                .fold([f64::INFINITY, f64::NEG_INFINITY], |[lo, hi], p| {
                    [lo.min(p[0]), hi.max(p[0])]
                });
            if lo == hi {
                0.
            } else {
                let width = (hi - lo).next_up();
                let radius = (c.radius() * (1. + 4. * crate::geometry::FRAME_TOLERANCE)).next_up();
                (((radius * width).next_up() * width).next_up() / 8.).next_up()
            }
        }
        _ => return f64::INFINITY,
    };
    let edge = edge.curve();
    if trim_range != range
        || trim.order() != edge.order()
        || trim.knots() != edge.knots()
        || trim.weights() != edge.weights()
    {
        return f64::INFINITY;
    }
    let residual = trim
        .points()
        .iter()
        .zip(edge.points())
        .map(|(&uv, &p)| {
            surface
                .evaluate(uv)
                .map_or(f64::INFINITY, |mapped| norm(sub(mapped.point, p)))
        })
        .fold(0.0, f64::max);
    if bending == 0. {
        residual
    } else {
        (residual + bending).next_up()
    }
}

#[derive(Clone, Copy)]
struct Harmonic<const N: usize> {
    origin: [f64; N],
    linear: [f64; N],
    cosine: [f64; N],
    sine: [f64; N],
    frequency: f64,
}
impl Harmonic<3> {
    fn point(origin: [f64; 3]) -> Self {
        Self {
            origin,
            linear: [0.0; 3],
            cosine: [0.0; 3],
            sine: [0.0; 3],
            frequency: 0.0,
        }
    }
    fn placed(self, frame: Placement3) -> Self {
        Self {
            origin: frame.transform_point(self.origin),
            linear: frame.transform_vector(self.linear),
            cosine: frame.transform_vector(self.cosine),
            sine: frame.transform_vector(self.sine),
            frequency: self.frequency,
        }
    }
    fn gap(&self, other: &Self) -> f64 {
        let origin = sub(self.origin, other.origin);
        let cosine = sub(self.cosine, other.cosine);
        let c = norm(cosine);
        let s = norm(sub(self.sine, other.sine));
        let mut gap = norm(origin) + c + s;
        // For a short span, the center and cosine residuals can nearly
        // cancel throughout the interval. Anchor at the start and use
        // |sin x| <= |x| and 1 - cos x <= x²/2. Either frequency can
        // serve as the common one before paying for the phase drift.
        let span = self.frequency.abs().max(other.frequency.abs());
        if span < 1. {
            gap = gap.min(norm(add(origin, cosine)) + span * (s + 0.5 * span * c));
        }
        gap += norm(sub(self.linear, other.linear));
        gap += (norm(self.cosine) + norm(self.sine)).min(norm(other.cosine) + norm(other.sine))
            * (self.frequency - other.frequency).abs();
        let magnitude = self
            .origin
            .into_iter()
            .chain(other.origin)
            .map(f64::abs)
            .fold(
                norm(self.cosine)
                    + norm(self.sine)
                    + norm(self.linear)
                    + norm(other.cosine)
                    + norm(other.sine)
                    + norm(other.linear),
                f64::max,
            );
        gap + 512.0 * f64::EPSILON * magnitude
    }
}
fn curve_coefficients(curve: &Curve, range: ParameterRange) -> Harmonic<3> {
    match curve {
        Curve::Line(line) => Harmonic {
            origin: add(line.origin(), scale(line.direction(), range.bounds()[0])),
            linear: scale(line.direction(), range.span()),
            ..Harmonic::point([0.0; 3])
        },
        _ => {
            let (frame, [a, b]) = curve.harmonic().expect("harmonic curve");
            let t = range.bounds()[0];
            let (s, c) = (libm::sin(t), libm::cos(t));
            Harmonic {
                origin: [0.0; 3],
                linear: [0.0; 3],
                cosine: [a * c, b * s, 0.0],
                sine: [-a * s, b * c, 0.0],
                frequency: range.span(),
            }
            .placed(frame)
        }
    }
}
fn composed(surface: &Surface, trim: &TrimCurve) -> Option<Harmonic<3>> {
    let uv = trim.coefficients()?;
    let affine = |axis: usize| uv.cosine[axis] == 0.0 && uv.sine[axis] == 0.0;
    let constant = |axis: usize| affine(axis) && uv.linear[axis] == 0.0;
    let circle = |radius: f64, height: f64, angle: f64, speed: f64| {
        let (s, c) = (libm::sin(angle), libm::cos(angle));
        let sign = if speed < 0.0 { -1.0 } else { 1.0 };
        Harmonic {
            origin: [0.0, 0.0, height],
            linear: [0.0; 3],
            cosine: [radius * c, radius * s, 0.0],
            sine: [-sign * radius * s, sign * radius * c, 0.0],
            frequency: speed.abs(),
        }
    };
    let result = match surface {
        Surface::Plane(_) => Harmonic {
            origin: [uv.origin[0], uv.origin[1], 0.0],
            linear: [uv.linear[0], uv.linear[1], 0.0],
            cosine: [uv.cosine[0], uv.cosine[1], 0.0],
            sine: [uv.sine[0], uv.sine[1], 0.0],
            frequency: uv.frequency,
        },
        Surface::Cylinder(c) if affine(0) && uv.linear[0] != 0.0 => {
            if (!affine(1)) && uv.frequency != uv.linear[0].abs() {
                return None;
            }
            let mut h = circle(c.radius(), uv.origin[1], uv.origin[0], uv.linear[0]);
            h.linear[2] = uv.linear[1];
            h.cosine[2] = uv.cosine[1];
            h.sine[2] = uv.sine[1];
            h
        }
        Surface::Cylinder(c) if constant(0) => {
            let (s, c0) = (libm::sin(uv.origin[0]), libm::cos(uv.origin[0]));
            Harmonic {
                origin: [c.radius() * c0, c.radius() * s, uv.origin[1]],
                linear: [0.0, 0.0, uv.linear[1]],
                cosine: [0.0, 0.0, uv.cosine[1]],
                sine: [0.0, 0.0, uv.sine[1]],
                frequency: uv.frequency,
            }
        }
        Surface::Cone(c) if constant(1) && affine(0) => circle(
            c.radius_at(uv.origin[1])?,
            uv.origin[1],
            uv.origin[0],
            uv.linear[0],
        ),
        Surface::Cone(c) if constant(0) => {
            let (s, co) = (libm::sin(uv.origin[0]), libm::cos(uv.origin[0]));
            let radius = c
                .radius_at(uv.origin[1])
                .or_else(|| (Some(uv.origin[1]) == c.apex_parameter()).then_some(0.0))?;
            let v = |a: f64| [c.slope() * a * co, c.slope() * a * s, a];
            Harmonic {
                origin: [radius * co, radius * s, uv.origin[1]],
                linear: v(uv.linear[1]),
                cosine: v(uv.cosine[1]),
                sine: v(uv.sine[1]),
                frequency: uv.frequency,
            }
        }
        Surface::Sphere(s) if constant(1) && affine(0) => circle(
            s.radius() * libm::cos(uv.origin[1]),
            s.radius() * libm::sin(uv.origin[1]),
            uv.origin[0],
            uv.linear[0],
        ),
        Surface::Sphere(s) if constant(0) && affine(1) => {
            let h = circle(s.radius(), 0.0, uv.origin[1], uv.linear[1]);
            let (su, cu) = (libm::sin(uv.origin[0]), libm::cos(uv.origin[0]));
            let map = |p: [f64; 3]| [p[0] * cu, p[0] * su, p[1]];
            Harmonic {
                origin: map(h.origin),
                linear: map(h.linear),
                cosine: map(h.cosine),
                sine: map(h.sine),
                frequency: h.frequency,
            }
        }
        Surface::Torus(t) if constant(1) && affine(0) => circle(
            t.major_radius() + t.minor_radius() * libm::cos(uv.origin[1]),
            t.minor_radius() * libm::sin(uv.origin[1]),
            uv.origin[0],
            uv.linear[0],
        ),
        Surface::Torus(t) if constant(0) && affine(1) => {
            let h = circle(t.minor_radius(), 0.0, uv.origin[1], uv.linear[1]);
            let (su, cu) = (libm::sin(uv.origin[0]), libm::cos(uv.origin[0]));
            let map = |p: [f64; 3]| [p[0] * cu, p[0] * su, p[1]];
            Harmonic {
                origin: [t.major_radius() * cu, t.major_radius() * su, 0.0],
                linear: [0.0; 3],
                cosine: map(h.cosine),
                sine: map(h.sine),
                frequency: h.frequency,
            }
        }
        _ => return None,
    };
    Some(result.placed(surface.frame()))
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::body::{BodyParts, EdgeId};
    use alloc::vec;
    use core::f64::consts::TAU;
    #[test]
    fn short_arcs_can_agree_despite_different_centers_and_radii() {
        let arc = |radius, frequency| Harmonic {
            origin: [1. - radius, 0., 0.],
            cosine: [radius, 0., 0.],
            sine: [0., 1., 0.],
            frequency,
            linear: [0.; 3],
        };
        // At t=0 the center offset cancels exactly. It reappears as
        // 1 - cos(t) along the arc. Unequal speeds add phase drift.
        let a = arc(1., 0.01);
        for speed in [0.01, 0.010001] {
            let b = arc(2., speed);
            let gap = a.gap(&b);
            assert!(gap < 0.000054);
            assert_eq!(gap, b.gap(&a));
            for i in 0..=32 {
                let t = f64::from(i) / 32.;
                let dx = libm::cos(0.01 * t) + 1. - 2. * libm::cos(speed * t);
                let dy = libm::sin(0.01 * t) - libm::sin(speed * t);
                assert!(libm::hypot(dx, dy) <= gap);
            }
        }
    }

    #[test]
    fn full_ellipses_close_exactly_at_large_scale_without_closing_nearby_arcs() {
        let arc = |lo, hi, linear| TrimCurve::Harmonic {
            origin: [0., 0.],
            linear,
            cosine: [4000., 0.],
            sine: [0., 2000.],
            range: ParameterRange::new(lo, hi).unwrap(),
        };
        for lo in [0., -TAU, -0.5 * TAU] {
            let closed = arc(lo, lo + TAU, [0.; 2]);
            assert_eq!(closed.evaluate(0.), closed.evaluate(1.));
            assert_ne!(closed.evaluate(0.), closed.evaluate(0.5));
        }
        for open in [
            arc(0., TAU.next_down(), [0.; 2]),
            arc(0., TAU.next_up(), [0.; 2]),
            arc(0., TAU, [0., 1.]),
        ] {
            assert_ne!(open.evaluate(0.), open.evaluate(1.));
        }
    }

    #[test]
    fn oblique_and_offset_sections_of_a_sphere_need_projection() {
        let sphere = Surface::sphere(Placement3::IDENTITY, 5.).unwrap();
        let arc = ParameterRange::new(-0.25, 0.25).unwrap();
        // Great circle inclined to the axis, and a smaller circle in a
        // plane parallel to the axis but offset by three units.
        let tilted = Placement3::rotate_x_then_translate(1.2, 0., 0., 0.);
        let offset = Placement3::rotate_x_then_translate(core::f64::consts::FRAC_PI_2, 0., 3., 0.);
        for (frame, radius) in [(tilted, 5.), (offset, 4.)] {
            let circle = Curve::circle(frame, radius).unwrap();
            assert!(TrimCurve::from_conic(&sphere, &circle, arc).is_none());
        }
    }

    #[test]
    fn spherical_meridians_follow_the_arc_even_at_two_poles() {
        use core::f64::consts::{FRAC_PI_2, PI};
        let sphere = Surface::sphere(Placement3::IDENTITY, 2.).unwrap();
        for sign in [1., -1.] {
            let frame =
                Placement3::from_axes([0., 1., 0.], [0., 0., sign], [sign, 0., 0.], [0.; 3]);
            let edge = Curve::circle(frame, 2.).unwrap();
            for (offset, longitude) in [(0., FRAC_PI_2), (PI, -FRAC_PI_2)] {
                let range = ParameterRange::new(offset - FRAC_PI_2, offset + FRAC_PI_2).unwrap();
                let trim = TrimCurve::from_conic(&sphere, &edge, range).unwrap();
                let direction = if offset == 0. { sign } else { -sign };
                assert_eq!(trim.evaluate(0.).unwrap()[1], -direction * FRAC_PI_2);
                assert_eq!(trim.evaluate(1.).unwrap()[1], direction * FRAC_PI_2);
                assert!((trim.evaluate(0.5).unwrap()[0] - longitude).abs() < 1e-14);
                assert!(trim.correspondence_bound(&sphere, &edge, range).unwrap() < 1e-11);
            }
            let crossing = ParameterRange::new(0., FRAC_PI_2 + 1e-6).unwrap();
            assert!(TrimCurve::from_conic(&sphere, &edge, crossing).is_none());
        }
    }

    #[test]
    fn sloping_torus_lines_pay_for_the_entire_angular_drift() {
        let surface = Surface::torus(Placement3::IDENTITY, 3., 1.).unwrap();
        let parallel = Curve::circle(Placement3::IDENTITY, 4.).unwrap();
        let meridian = Curve::circle(
            Placement3::from_axes([1., 0., 0.], [0., 0., 1.], [0., -1., 0.], [3., 0., 0.]),
            1.,
        )
        .unwrap();
        for (curve, end, expected) in [
            (parallel, [1., 0.001], 0.001),
            (meridian, [0.001, 1.], 0.004),
        ] {
            let trim = TrimCurve::Line {
                start: [0., 0.],
                end,
            };
            let gap = trim
                .correspondence_bound(&surface, &curve, ParameterRange::UNIT)
                .unwrap();
            assert!(expected <= gap && gap < expected + 1e-9);
        }
    }
    #[test]
    fn sloping_cone_chord_pays_for_both_radial_and_axial_motion() {
        let frame = Placement3::translate(1., 2., 3.);
        let surface = Surface::cone(frame, 2., 3.).unwrap();
        let circle = Curve::circle(frame, 2.).unwrap();
        let range = ParameterRange::UNIT;
        let gap = |h| {
            TrimCurve::Line {
                start: [0., 0.],
                end: [1., h],
            }
            .correspondence_bound(&surface, &circle, range)
        };
        for h in [0.1, -0.1] {
            let bound = gap(h).unwrap();
            let expected = libm::hypot(h, 3. * h);
            assert!(bound >= expected && bound < expected + 1e-9);
        }
        assert!(gap(-1.).is_none());
    }

    #[test]
    fn torus_circles_keep_phase_and_direction_in_both_parameters() {
        let frame = Placement3::from_axes([0., 1., 0.], [0., 0., 1.], [1., 0., 0.], [5., 7., -3.]);
        let surface = Surface::torus(frame, 4., 1.).unwrap();
        let range = ParameterRange::new(1.4, 5.8).unwrap();
        for (axis, origin, x, y, radius) in [
            (0, [0., 0., 0.], [0., 1., 0.], [1., 0., 0.], 3.),
            (0, [0., 0., 1.], [0., 1., 0.], [-1., 0., 0.], 4.),
            (1, [0., -4., 0.], [0., 0., 1.], [0., -1., 0.], 1.),
            (1, [-4., 0., 0.], [0., 0., 1.], [1., 0., 0.], 1.),
        ] {
            let basis = Placement3::from_axes(x, y, exedra_math::cross(x, y), origin);
            let circle = Curve::circle(frame * basis, radius).unwrap();
            let trim = TrimCurve::from_conic(&surface, &circle, range).unwrap();
            assert!(trim.correspondence_bound(&surface, &circle, range).unwrap() < 1e-9);
            let shifted = Surface::torus(frame, 4.1, 1.).unwrap();
            assert!(trim.correspondence_bound(&shifted, &circle, range).unwrap() >= 0.09);
            let at = |f| trim.evaluate(f).unwrap();
            assert_eq!(at(0.)[1 - axis], at(1.)[1 - axis]);
            for f in [0., 0.125, 0.5, 0.75, 1.] {
                let p = surface.evaluate(at(f)).unwrap().point;
                let q = circle.evaluate(range.at(f).unwrap()).unwrap().point;
                assert!(norm(sub(p, q)) < 1e-13);
            }
        }
    }

    pub(crate) fn cylinder_parts() -> BodyParts {
        let mut parts = crate::body::tests::cylinder_parts();
        let line = |start, end| TrimCurve::Line { start, end };
        parts.trims = vec![
            LoopTrims {
                loop_id: LoopId(0),
                curves: vec![
                    line([0.0, 0.0], [TAU, 0.0]),
                    line([TAU, 0.0], [TAU, 3.0]),
                    line([0.0, 3.0], [TAU, 3.0]),
                    line([0.0, 0.0], [0.0, 3.0]),
                ],
            },
            LoopTrims {
                loop_id: LoopId(1),
                curves: vec![TrimCurve::Harmonic {
                    origin: [0.0; 2],
                    linear: [0.0; 2],
                    cosine: [2.0, 0.0],
                    sine: [0.0, 2.0],
                    range: ParameterRange::new(0.0, TAU).unwrap(),
                }],
            },
            LoopTrims {
                loop_id: LoopId(2),
                curves: vec![TrimCurve::Harmonic {
                    origin: [0.0; 2],
                    linear: [0.0; 2],
                    cosine: [2.0, 0.0],
                    sine: [0.0, 2.0],
                    range: ParameterRange::new(0.0, TAU).unwrap(),
                }],
            },
        ];
        parts
    }

    #[test]
    fn join_diagnostics_preserve_traversal_and_periodic_copies() {
        let mut parts = cylinder_parts();
        let ring = &parts.loops[0];
        let chart = &mut parts.trims[0];
        let surface = &parts.faces[0].surface;
        for i in 0..4 {
            let j = chart.join(ring, i).unwrap();
            assert!(j.is_closed());
            assert_eq!(j.distance(surface), Some(0.));
        }
        assert!(chart.join(ring, 4).is_none());
        let TrimCurve::Line { start, .. } = &mut chart.curves[3] else {
            panic!()
        };
        *start = [TAU, 0.];
        let join = chart.join(ring, 3).unwrap();
        assert_eq!(join.end, [TAU, 0.]);
        assert_eq!(join.start, [0., 0.]);
        assert!(!join.is_closed());
        assert!(join.distance(surface).unwrap() < 1e-14);
        chart.curves.pop();
        assert!(chart.join(ring, 0).is_none());
    }

    pub(crate) fn split_seam_cylinder() -> Body {
        use crate::body::{Coedge, Edge, VertexId};
        let mut parts = cylinder_parts();
        parts.vertices.push([2.0, 0.0, 1.5]);
        let seam = parts.edges[2].regular().unwrap().0.clone();
        parts.edges[2] = Edge::new(
            seam.clone(),
            ParameterRange::new(0.0, 0.5).unwrap(),
            VertexId(0),
            VertexId(2),
            (),
        );
        parts.edges.push(Edge::new(
            seam,
            ParameterRange::new(0.5, 1.0).unwrap(),
            VertexId(2),
            VertexId(1),
            (),
        ));
        parts.loops[0].coedges = vec![
            Coedge {
                edge: EdgeId(0),
                reversed: false,
            },
            Coedge {
                edge: EdgeId(2),
                reversed: false,
            },
            Coedge {
                edge: EdgeId(3),
                reversed: false,
            },
            Coedge {
                edge: EdgeId(1),
                reversed: true,
            },
            Coedge {
                edge: EdgeId(3),
                reversed: true,
            },
            Coedge {
                edge: EdgeId(2),
                reversed: true,
            },
        ];
        let line = |start, end| TrimCurve::Line { start, end };
        parts.trims[0].curves = vec![
            line([0.0, 0.0], [TAU, 0.0]),
            line([TAU, 0.0], [TAU, 1.5]),
            line([TAU, 1.5], [TAU, 3.0]),
            line([0.0, 3.0], [TAU, 3.0]),
            line([0.0, 1.5], [0.0, 3.0]),
            line([0.0, 0.0], [0.0, 1.5]),
        ];
        Body::try_from_parts(parts, &POLICY).unwrap()
    }

    const POLICY: ValidationPolicy = ValidationPolicy { max_gap: 1e-10 };
    #[test]
    fn canonical_curves_retain_distinct_seam_parameters_and_move_roles() {
        let body = Body::try_from_parts(cylinder_parts(), &POLICY).unwrap();
        assert!(body.is_closed());
        assert!(body.has_explicit_trims(FaceId(0)));
        for face in body.faces() {
            for &loop_id in &face.loops {
                for (i, coedge) in body
                    .boundary_loop(loop_id)
                    .unwrap()
                    .coedges
                    .iter()
                    .enumerate()
                {
                    for fraction in [0.0, 0.17, 0.5, 0.89, 1.0] {
                        let uv = body
                            .trim_curve(loop_id, i)
                            .unwrap()
                            .evaluate(fraction)
                            .unwrap();
                        assert!(
                            norm(sub(
                                face.surface.evaluate(uv).unwrap().point,
                                body.edge_point(coedge.edge, fraction).unwrap()
                            )) < 1e-12
                        );
                    }
                }
            }
        }
        assert_eq!(
            body.trim_curve(LoopId(0), 1).unwrap().evaluate(0.5),
            Some([TAU, 1.5])
        );
        assert_eq!(
            body.trim_curve(LoopId(0), 3).unwrap().evaluate(0.5),
            Some([0.0, 1.5])
        );
        let copied = body.clone().map_roles(|()| 42_u32, |()| "edge");
        assert_eq!(copied.trims(), body.trims());
        assert_eq!(copied.faces()[0].role, 42);
        assert_eq!(copied.edges()[EdgeId(2).index()].role, "edge");
    }
    #[test]
    fn projected_vertices_move_only_clamped_controls_and_charge_the_gap() {
        let plane = Surface::plane(Placement3::IDENTITY).unwrap();
        let Surface::Plane(p) = &plane else {
            unreachable!()
        };
        let points = vec![[0., 0., 0.], [1., 1., 0.], [2., 0., 0.]];
        let edge = Curve::nurbs(
            NurbsCurve::new(
                3,
                vec![0., 0., 0., 1., 2., 3.],
                points.clone(),
                Some(vec![1., 2., 1.]),
            )
            .unwrap(),
        )
        .unwrap();
        let Curve::Nurbs(n) = &edge else {
            unreachable!()
        };
        let trim = TrimCurve::from_planar_nurbs_with_vertices(p, n, [[0., 1e-8, 0.], [5., 0., 0.]])
            .unwrap();
        let TrimCurve::Nurbs { curve, .. } = &trim else {
            panic!()
        };
        assert_eq!(curve.points(), [[0., 1e-8], [1., 1.], [2., 0.]]);
        assert_eq!(curve.weights(), n.curve().weights());
        assert_eq!(n.curve().points(), points);
        let gap = trim
            .correspondence_bound(&plane, &edge, n.domain())
            .unwrap();
        assert!((1e-8..1.01e-8).contains(&gap));
    }

    #[test]
    fn cylindrical_spline_lift_pays_for_bending_between_exact_controls() {
        let cylinder = Surface::cylinder(Placement3::IDENTITY, 2.).unwrap();
        let knots = vec![0., 0., 1., 1.];
        let weights = Some(vec![1., 3.]);
        let uv = [[-0.05, 0.], [0.05, 1.]];
        let points = uv.map(|p| cylinder.evaluate(p).unwrap().point);
        let edge = Curve::nurbs(
            NurbsCurve::new(2, knots.clone(), points.to_vec(), weights.clone()).unwrap(),
        )
        .unwrap();
        let bound = |end, weights| {
            TrimCurve::Nurbs {
                curve: NurbsCurve::new(2, knots.clone(), vec![uv[0], [end, 1.]], weights).unwrap(),
                range: ParameterRange::UNIT,
            }
            .correspondence_bound(&cylinder, &edge, ParameterRange::UNIT)
        };
        // At t=1/4 the two rational coefficients are equal.
        let gap = bound(0.05, weights.clone()).unwrap();
        assert!(gap >= 2. * (1. - libm::cos(0.05)) && gap < 0.002501);
        assert!(bound(0.05 + TAU, weights).unwrap() > 2.);
        assert_eq!(bound(0.05, None), None);
    }

    #[test]
    fn cone_generator_requires_the_same_unwrapped_angle_on_every_control() {
        let frame = Placement3::rotate_y_then_translate(0.6, 1., -2., 3.);
        let cone = Surface::cone(frame, 2., -0.5).unwrap();
        let knots = vec![0., 0., 0., 1., 1., 1.];
        let edge = Curve::nurbs(
            NurbsCurve::new(
                3,
                knots.clone(),
                [[2., 0., 0.], [1.875, 0., 0.25], [1., 0., 2.]]
                    .map(|p| frame.transform_point(p))
                    .to_vec(),
                None,
            )
            .unwrap(),
        )
        .unwrap();
        let Curve::Nurbs(n) = &edge else {
            unreachable!()
        };
        let interval = ParameterRange::new(0.1, 0.7).unwrap();
        for angle in [-TAU, 0., TAU] {
            let trim = TrimCurve::from_generator_nurbs(&cone, angle, n, interval).unwrap();
            assert!(trim.correspondence_bound(&cone, &edge, interval).unwrap() < 1e-10);
        }
        // Each control maps to the right position, but the middle one
        // introduces a spurious turn in the interpolated angular coordinate.
        let bad = TrimCurve::Nurbs {
            curve: NurbsCurve::new(3, knots, vec![[0., 0.], [TAU, 0.25], [0., 2.]], None).unwrap(),
            range: interval,
        };
        assert!(bad.correspondence_bound(&cone, &edge, interval).is_none());
        assert!(TrimCurve::from_generator_nurbs(&cone, f64::NAN, n, interval).is_none());
        assert!(
            TrimCurve::from_generator_nurbs(&Surface::plane(frame).unwrap(), 0., n, interval)
                .is_none()
        );
    }

    #[test]
    fn correspondence_checks_whole_curve_despite_equal_endpoints() {
        let mut p = cylinder_parts();
        // Opposite circle traversal has exactly the same shared endpoints.
        if let TrimCurve::Harmonic { sine, .. } = &mut p.trims[1].curves[0] {
            sine[1] = -2.0;
        }
        assert!(matches!(
            Body::try_from_parts(p, &POLICY),
            Err(BodyError::TrimCorrespondence {
                face: FaceId(1),
                coedge: 0,
                ..
            })
        ));
        let mut p = cylinder_parts();
        p.trims[0].curves[0] = TrimCurve::Harmonic {
            origin: [0.0; 2],
            linear: [1.0, 0.0],
            cosine: [0.0, 0.0],
            sine: [0.0, 0.2],
            range: ParameterRange::new(0.0, TAU).unwrap(),
        };
        p.faces[0].domain.v = ParameterRange::new(-0.3, 3.0).unwrap();
        assert!(matches!(
            Body::try_from_parts(p, &POLICY),
            Err(BodyError::TrimCorrespondence {
                face: FaceId(0),
                coedge: 0,
                ..
            })
        ));
    }
    #[test]
    fn chart_domain_closure_and_unique_loop_ownership_are_separate_failures() {
        let mut p = cylinder_parts();
        p.trims[0].curves[1] = TrimCurve::Line {
            start: [0.0, 0.0],
            end: [0.0, 3.0],
        };
        assert!(matches!(
            Body::try_from_parts(p, &POLICY),
            Err(BodyError::TrimClosure { .. })
        ));
        let mut p = cylinder_parts();
        p.faces[0].domain.u = ParameterRange::new(0.0, TAU * 0.9).unwrap();
        assert!(matches!(
            Body::try_from_parts(p, &POLICY),
            Err(BodyError::TrimDomain { .. })
        ));
        let mut p = cylinder_parts();
        p.faces.push(p.faces[0].clone());
        assert!(matches!(
            Body::try_from_parts(p, &POLICY),
            Err(BodyError::TrimStructure {
                reason: "multiple owning face uses",
                ..
            })
        ));
        let mut p = cylinder_parts();
        p.trims.push(p.trims[0].clone());
        assert!(matches!(
            Body::try_from_parts(p, &POLICY),
            Err(BodyError::TrimStructure {
                reason: "duplicate trim record",
                ..
            })
        ));
    }
    #[test]
    fn harmonic_bounds_find_interior_stationary_points() {
        let trim = TrimCurve::Harmonic {
            origin: [2.0, -3.0],
            linear: [0.2, -0.1],
            cosine: [1.5, 0.7],
            sine: [0.6, -2.0],
            range: ParameterRange::new(-0.7, 5.9).unwrap(),
        };
        let bounds = trim.bounds().unwrap();
        for i in 0..=1000 {
            let p = trim.evaluate(f64::from(i) / 1000.0).unwrap();
            for axis in 0..2 {
                assert!(p[axis] >= bounds[axis][0] - 1e-14 && p[axis] <= bounds[axis][1] + 1e-14);
            }
        }
    }
    #[test]
    fn a_cone_generator_pays_for_angular_drift_at_the_largest_radius() {
        let cone = Surface::cone(Placement3::IDENTITY, 1., 1.).unwrap();
        let line = Curve::line([1., 0., 0.], [1., 0., 1.]).unwrap();
        let trim = TrimCurve::Line {
            start: [0., 0.],
            end: [0.001, 1.],
        };
        let gap = trim
            .correspondence_bound(&cone, &line, ParameterRange::UNIT)
            .unwrap();
        assert!((0.002..0.002001).contains(&gap));
    }

    #[test]
    fn an_affine_chart_axis_keeps_its_evaluated_limits_after_cancellation() {
        let trim = TrimCurve::Harmonic {
            origin: [-TAU, 1.],
            linear: [1., 0.],
            cosine: [0., 1.],
            sine: [0., 0.],
            range: ParameterRange::new(TAU, TAU + 0.5).unwrap(),
        };
        assert_eq!(trim.bounds().unwrap()[0], [0., 0.5]);
    }

    #[test]
    fn affine_plus_harmonic_cylinder_section_matches_exact_oblique_ellipse() {
        let c = core::f64::consts::FRAC_1_SQRT_2;
        let curve = Curve::ellipse(
            Placement3::from_axes([c, 0.0, c], [0.0, 1.0, 0.0], [-c, 0.0, c], [0.0, 0.0, 2.0]),
            2.0_f64.sqrt(),
            1.0,
        )
        .unwrap();
        let trim = TrimCurve::Harmonic {
            origin: [0.0, 2.0],
            linear: [1.0, 0.0],
            cosine: [0.0, 1.0],
            sine: [0.0, 0.0],
            range: ParameterRange::new(0.0, TAU).unwrap(),
        };
        let surface = Surface::cylinder(Placement3::IDENTITY, 1.0).unwrap();
        let range = ParameterRange::new(0., TAU).unwrap();
        let derived = TrimCurve::from_conic(&surface, &curve, range).unwrap();
        for f in [0., 0.25, 0.5, 0.75, 1.] {
            let [u, v] = derived.evaluate(f).unwrap();
            let [a, b] = trim.evaluate(f).unwrap();
            assert!((a - u).abs() + (b - v).abs() < 1e-12);
        }
        assert!(
            composed(&surface, &trim).unwrap().gap(&curve_coefficients(
                &curve,
                ParameterRange::new(0.0, TAU).unwrap()
            )) < 1e-11
        );
    }
}
