// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Closed-form surface integrals on retained bodies. See [`Body::mass_properties`].

use crate::body::{Body, FaceId, TrimCurve};
use crate::geometry::{SourceBudget, Surface};
use crate::validation::{
    BoundaryValidationError, BoundaryValidationPolicy, TrimValidation, UnsupportedTrim,
    inferred_planar_trim,
};
use core::f64::consts::TAU;
use exedra_math::{Placement3, add, dot, scale, sub};

/// Geometric properties of one uniformly filled solid in body-local coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MassProperties {
    /// Total area of the material boundary in squared model units.
    pub surface_area: f64,
    /// Material volume in cubed model units. Multiply by density in matching units for mass.
    pub volume: f64,
    /// Center of mass for constant density, in model units.
    pub centroid: [f64; 3],
}

/// Why a retained body could not be measured.
#[derive(Clone, Debug, PartialEq)]
pub enum MassPropertiesError {
    /// Local geometry, topology, arrangement or work checks failed.
    Boundary(BoundaryValidationError),
    /// A single shell is required. Nested shells need a separate containment check.
    ShellCount {
        /// Number of connected shells.
        found: usize,
    },
    /// The boundary inspector could not establish the face's trim arrangement.
    UncheckedTrim {
        /// Native face.
        face: FaceId,
        /// Missing evidence.
        reason: UnsupportedTrim,
    },
    /// No closed-form integral is provided for this support or trim family.
    UnsupportedFace {
        /// Native face.
        face: FaceId,
    },
    /// The signed volume is nonpositive or finite arithmetic cannot resolve the result.
    Unresolved,
}

impl core::fmt::Display for MassPropertiesError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "analytic mass properties: {self:?}")
    }
}
impl core::error::Error for MassPropertiesError {}

impl<F, E> Body<F, E> {
    /// Measures one closed, outward-oriented shell without tessellation.
    ///
    /// Supports planar faces with straight segments and elliptic or circular
    /// arcs, cylinders or cones with explicit circular rims and straight
    /// generators, and full-turn spherical zones bounded by parallels and
    /// meridians. Oppositely wound holes contribute with their own sign.
    /// The surface integrals use the same native charts as [`Self::validate_boundary`].
    /// Evaluation uses f64 arithmetic and inherits the input's allowed geometric
    /// gaps. The policy bounds validation work and geometric agreement.
    /// It provides no error bound on volume, area or centroid.
    ///
    /// Callers must supply a regular solid without global self-intersections.
    /// Local checks and positive signed volume do not establish that premise.
    ///
    /// For example, use the volume directly for a homogeneous part. This
    /// example assumes model coordinates in metres and density in kg/m³.
    ///
    /// ```
    /// # use exedra_analytic::{body::Body, measure::MassPropertiesError, validation::BoundaryValidationPolicy};
    /// # fn mass(body: &Body, density: f64) -> Result<f64, MassPropertiesError> {
    /// let properties = body.mass_properties(&BoundaryValidationPolicy::default())?;
    /// let kilograms = properties.volume * density;
    /// # Ok(kilograms)
    /// # }
    /// ```
    ///
    /// # Errors
    /// Returns [`MassPropertiesError`] on a failed boundary check, multiple
    /// shells, uncertified or unsupported faces, or unresolved arithmetic.
    pub fn mass_properties(
        &self,
        policy: &BoundaryValidationPolicy,
    ) -> Result<MassProperties, MassPropertiesError> {
        use MassPropertiesError as Error;
        let checked = self
            .indexed_boundary(policy, &mut SourceBudget::with_work(policy.max_source_work))
            .map_err(Error::Boundary)?;
        if checked.report.shells.len() != 1 {
            return Err(Error::ShellCount {
                found: checked.report.shells.len(),
            });
        }
        // Translate before taking moments. Detached vertices are allowed and
        // may be arbitrarily far from the boundary.
        let first = self.loops()[self.faces()[0].loops[0].index()].coedges[0];
        let origin = self.vertices()[self.edges()[first.edge.index()].start.index()];
        let mut total = Integrals::default();
        for (i, f) in self.faces().iter().enumerate() {
            let face = FaceId(crate::usize_to_u32(i));
            if let TrimValidation::Unsupported(reason) = checked.report.face_trims[i] {
                return Err(Error::UncheckedTrim { face, reason });
            }
            let unsupported = || Error::UnsupportedFace { face };
            let frame = f.surface.frame();
            let offset = sub(frame.rows.map(|r| r[3]), origin);
            let mut local = Integrals::default();
            for &id in &f.loops {
                for (j, co) in self.loops()[id.index()].coedges.iter().enumerate() {
                    let inferred;
                    let trim = if let Some(record) = checked.trims[id.index()] {
                        &record.curves[j]
                    } else {
                        inferred = inferred_planar_trim(&f.surface, &self.edges()[co.edge.index()])
                            .ok_or_else(unsupported)?;
                        &inferred
                    };
                    let direction = if co.reversed { -1. } else { 1. };
                    let base = f.domain.v.bounds()[0];
                    match &f.surface {
                        Surface::Plane(_) => local.plane(frame, offset, trim, direction),
                        Surface::Cylinder(c) => {
                            local.band(frame, offset, c.radius(), 0., base, trim, direction)
                        }
                        Surface::Cone(c) => {
                            local.band(frame, offset, c.radius(), c.slope(), base, trim, direction)
                        }
                        Surface::Sphere(s) => {
                            local.zone(frame, offset, s.radius(), base, trim, direction)
                        }
                        _ => None,
                    }
                    .ok_or_else(unsupported)?;
                }
            }
            let area = f.sense.sign() * local.area.value();
            if !(area.is_finite() && area > 0.) {
                return Err(Error::Unresolved);
            }
            total.record(area, local.flux.value(), local.moment.map(Sum::value));
        }
        // div(x) = 3 and div(x_i x) = 4 x_i in coordinates relative to origin.
        let surface_area = total.area.value();
        let volume = total.flux.value() / 3.;
        if !surface_area.is_finite() || !volume.is_finite() || volume <= 0. {
            return Err(Error::Unresolved);
        }
        let centroid = add(origin, total.moment.map(|s| s.value() * 0.25 / volume));
        if !centroid.into_iter().all(f64::is_finite) {
            return Err(Error::Unresolved);
        }
        Ok(MassProperties {
            surface_area,
            volume,
            centroid,
        })
    }
}

// Neumaier summation keeps small contributions from holes and thin steps.
#[derive(Default)]
struct Sum {
    sum: f64,
    remainder: f64,
}
impl Sum {
    fn push(&mut self, term: f64) {
        let next = self.sum + term;
        self.remainder += if self.sum.abs() >= term.abs() {
            (self.sum - next) + term
        } else {
            (term - next) + self.sum
        };
        self.sum = next;
    }
    fn value(self) -> f64 {
        self.sum + self.remainder
    }
}

#[derive(Default)]
struct Integrals {
    area: Sum,
    flux: Sum,
    moment: [Sum; 3],
}
impl Integrals {
    fn record(&mut self, area: f64, flux: f64, moment: [f64; 3]) {
        self.area.push(area);
        self.flux.push(flux);
        for (sum, x) in self.moment.iter_mut().zip(moment) {
            sum.push(x);
        }
    }

    // Fan each chord to the projection of the local origin. Add the
    // signed elliptic segment between each chord and its arc.
    fn plane(
        &mut self,
        frame: Placement3,
        offset: [f64; 3],
        trim: &TrimCurve,
        direction: f64,
    ) -> Option<()> {
        let axis = frame.rows.map(|r| r[2]);
        let distance = dot(offset, axis);
        let x = frame.rows.map(|r| r[0]);
        let y = frame.rows.map(|r| r[1]);
        let shift = [dot(offset, x), dot(offset, y)];
        let translate = |[u, v]: [f64; 2]| [u + shift[0], v + shift[1]];
        let [a, b] = [translate(trim.evaluate(0.)?), translate(trim.evaluate(1.)?)];
        let det = |p: [f64; 2], q: [f64; 2]| p[0] * q[1] - p[1] * q[0];
        let mut area = 0.5 * det(a, b);
        let mut first = core::array::from_fn::<_, 2, _>(|i| area * (a[i] + b[i]) / 3.);
        match *trim {
            TrimCurve::Line { .. } => {}
            TrimCurve::Harmonic {
                origin,
                linear: [0., 0.],
                cosine,
                sine,
                range,
            } => {
                // Affine image of a unit circular segment. Its first moment
                // about the center is 2/3 sin³(half angle) along the bisector.
                let center = translate(origin);
                let factor = det(cosine, sine);
                let angle = range.span();
                if angle == TAU {
                    // Avoid magnifying sin(2π) roundoff by the lever arm of
                    // a small hole located far from the integration origin.
                    area = 0.5 * factor * TAU;
                    first = center.map(|v| area * v);
                } else {
                    let segment = 0.5 * factor * (angle - libm::sin(angle));
                    let (s, c) = libm::sincos(range.at(0.5)?);
                    let h = libm::sin(0.5 * angle);
                    for i in 0..2 {
                        let radial = c * cosine[i] + s * sine[i];
                        first[i] += segment * center[i] + factor * (2. / 3.) * h * h * h * radial;
                    }
                    area += segment;
                }
            }
            _ => return None,
        }
        let flux = distance * direction;
        let moment = add(
            scale(axis, distance * area),
            add(scale(x, first[0]), scale(y, first[1])),
        );
        self.record(direction * area, flux * area, scale(moment, flux));
        Some(())
    }

    // On a sphere the area element is r² du dt with t = sin(latitude).
    // Integrate from the bottom latitude to each oriented horizontal rim.
    // Over a full turn the transverse normal averages to zero and its
    // two transverse squared components each average to (1 - t²) / 2.
    fn zone(
        &mut self,
        frame: Placement3,
        offset: [f64; 3],
        radius: f64,
        base: f64,
        trim: &TrimCurve,
        direction: f64,
    ) -> Option<()> {
        let TrimCurve::Line { start, end } = *trim else {
            return None;
        };
        let angle = end[0] - start[0];
        if angle == 0. {
            return Some(());
        }
        if angle.abs() != TAU || start[1] != end[1] {
            return None;
        }
        let v = start[1];
        let (a, ca) = libm::sincos(base);
        let (b, cb) = libm::sincos(v);
        // A difference of sines loses the area of shallow polar caps.
        let height = 2. * libm::cos((base + v) / 2.) * libm::sin((v - base) / 2.);
        let area = -direction * angle * radius * radius * height;
        let mean = (a + b) / 2.;
        let axis = frame.rows.map(|r| r[2]);
        let axial = dot(offset, axis);
        let transverse = sub(offset, scale(axis, axial));
        // Center the normal before taking the moment. For x = offset + r n,
        // E[x (x · n)] = E[x] E[x · n] + r Cov(n) offset. This keeps a
        // shallow cap's axial moment from disappearing in cancellation.
        let variance = height * height / 12.;
        let radial_variance = (ca * ca + cb * cb) / 4. + variance;
        let density = radius + axial * mean;
        let z = axial + radius * mean;
        let moment = add(
            scale(axis, z * density + radius * axial * variance),
            scale(transverse, density + radius * radial_variance),
        );
        self.record(area, area * density, scale(moment, area));
        Some(())
    }

    // Green's theorem on the (angle,height) chart. Integrate in height
    // first, leaving only horizontal rims. Axial seams have zero d(angle).
    fn band(
        &mut self,
        frame: Placement3,
        offset: [f64; 3],
        radius: f64,
        slope: f64,
        base: f64,
        trim: &TrimCurve,
        direction: f64,
    ) -> Option<()> {
        match *trim {
            TrimCurve::Line { .. }
            | TrimCurve::Harmonic {
                linear: [_, 0.],
                cosine: [0., 0.],
                sine: [0., 0.],
                ..
            } => {}
            _ => return None,
        }
        let [start, v] = trim.evaluate(0.)?;
        let [end, w] = trim.evaluate(1.)?;
        if start == end {
            return Some(());
        }
        if v != w {
            return None;
        }
        let axis = frame.rows.map(|row| row[2]);
        let center = add(offset, scale(axis, base));
        let z = v - base;
        let r0 = radius + slope * base;
        let r1 = radius + slope * v;
        // Height integrals of r, r² and z r for affine radius. Using the
        // bottom of the chart as datum keeps shallow steps local.
        let radial_weight = z * (r0 + r1) * 0.5;
        let square_weight = z * (r0 * r0 + r0 * r1 + r1 * r1) / 3.;
        let axial_weight = z * z * (r0 + 2. * r1) / 6.;
        let angle = end - start;
        let (s, c) = libm::sincos(start + 0.5 * angle);
        let u = frame.transform_vector([c, s, 0.]);
        let t = frame.transform_vector([-s, c, 0.]);
        // For radial unit n the area vector is r(n - slope*axis).
        // Thus x·(n - slope*axis) = intercept + center·n, independent
        // of height. The integral of n nᵀ is diagonal in the (u,t) basis.
        let intercept = r0 - slope * dot(center, axis);
        let (half_sine, sine) = if angle.abs() == TAU {
            (0., 0.)
        } else {
            (libm::sin(0.5 * angle), libm::sin(angle))
        };
        let radial = scale(u, 2. * half_sine);
        let projection = add(
            scale(u, 0.5 * (angle + sine) * dot(center, u)),
            scale(t, 0.5 * (angle - sine) * dot(center, t)),
        );
        let flux = intercept * angle + dot(center, radial);
        let moment = add(
            scale(
                add(scale(center, radial_weight), scale(axis, axial_weight)),
                flux,
            ),
            scale(add(scale(radial, intercept), projection), square_weight),
        );
        let area = angle * radial_weight * libm::hypot(1., slope);
        self.record(
            -direction * area,
            -direction * radial_weight * flux,
            scale(moment, -direction),
        );
        Some(())
    }
}

#[cfg(test)]
mod tests;
