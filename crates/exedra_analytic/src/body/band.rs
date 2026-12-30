// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Construct a periodic face from closed circular sections.

use super::{
    BodyParts, BoundaryLoop, Coedge, Edge, EdgeId, Face, FaceId, LoopId, LoopTrims, Sense,
    TrimCurve, ValidationPolicy, VertexId,
};
use crate::geometry::{Curve, ParameterDomain, ParameterRange, Surface};
use alloc::vec;
use core::f64::consts::{FRAC_PI_2, TAU};

/// Why two rim uses could not form one circular band.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CircularBandError {
    /// Expected a cylinder, cone or sphere and a finite, nonnegative gap allowance.
    InvalidInput,
    /// The edge or vertex is missing, or the edge is neither a closed circle nor a surface pole.
    InvalidRim(EdgeId),
    /// The rims must be at distinct heights with at least one regular circle.
    Height,
    /// Traversal must agree with the face normal on both rims.
    Winding(EdgeId),
    /// The rim does not follow the support from the selected common meridian.
    Correspondence(EdgeId),
    /// Adding an edge, loop or face would exceed the local index range.
    Capacity,
}
impl core::fmt::Display for CircularBandError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "circular band: {self:?}")
    }
}
impl core::error::Error for CircularBandError {}

struct Rim {
    co: Coedge,
    vertex: VertexId,
    angle: Option<f64>,
    height: f64,
    increasing: bool,
}

impl<F, E> BodyParts<F, E> {
    /// Append a full turn of a cylinder, cone or sphere between circular sections.
    /// For a cone tip or spherical cap, supply one [collapsed edge](Edge::collapsed)
    /// at the pole. Its canonical trim runs in increasing angular order. As
    /// for a circle in that direction, reverse its use on the upper rim
    /// of a forward face or the lower rim of a reverse face.
    /// A complete sphere takes two collapsed edges at opposite poles.
    /// With no circular rim to set the seam, it uses longitude zero.
    ///
    /// Supply the two oriented rim uses in either order. Their existing vertices
    /// must lie on a common meridian. The new edge runs from lower to upper
    /// rim and occurs twice in the loop, one turn apart in the chart. The
    /// caller supplies its role separately from the face role.
    ///
    /// No vertices move and neither rim is split. Both rim curves must agree
    /// with the common chart over their whole intervals within `policy.max_gap`.
    /// Finish with [`super::Body::try_from_parts`] to check the stored vertices,
    /// seam and remaining body.
    ///
    /// # Errors
    /// Returns [`CircularBandError`] without changing the tables on failure.
    pub fn push_circular_band(
        &mut self,
        surface: Surface,
        sense: Sense,
        rims: [Coedge; 2],
        face_role: F,
        seam_role: E,
        policy: &ValidationPolicy,
    ) -> Result<(FaceId, EdgeId), CircularBandError> {
        use CircularBandError as Error;
        if !matches!(
            surface,
            Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_)
        ) || !policy.max_gap.is_finite()
            || policy.max_gap < 0.
        {
            return Err(Error::InvalidInput);
        }
        let rim = |co: Coedge| {
            let invalid = Error::InvalidRim(co.edge);
            let edge = self.edges.get(co.edge.index()).ok_or(invalid)?;
            if edge.start != edge.end || edge.start.index() >= self.vertices.len() {
                return Err(invalid);
            }
            if edge.is_collapsed() {
                let point = self.vertices[edge.start.index()];
                let (height, gap) = match &surface {
                    Surface::Cone(c) => {
                        let v = c.apex_parameter().ok_or(invalid)?;
                        (v, crate::geometry::cone_pole_gap(c, v, point))
                    }
                    Surface::Sphere(s) => {
                        let upper = co.reversed == (sense == Sense::Forward);
                        let v = if upper { FRAC_PI_2 } else { -FRAC_PI_2 };
                        (v, crate::geometry::sphere_pole_gap(s, v, point))
                    }
                    _ => return Err(invalid),
                };
                if !gap.is_some_and(|gap| gap <= policy.max_gap) {
                    return Err(Error::Correspondence(co.edge));
                }
                return Ok(Rim {
                    co,
                    vertex: edge.start,
                    angle: None,
                    height,
                    increasing: true,
                });
            }
            let (curve @ Curve::Circle(_), range) = edge.regular().ok_or(invalid)? else {
                return Err(invalid);
            };
            if (range.span() - TAU).abs() > 64. * f64::EPSILON * TAU {
                return Err(invalid);
            }
            let Some(TrimCurve::Line { start, end }) =
                TrimCurve::from_conic(&surface, curve, range)
            else {
                return Err(invalid);
            };
            Ok(Rim {
                co,
                vertex: edge.start,
                angle: Some(start[0]),
                height: start[1],
                increasing: end[0] > start[0],
            })
        };
        let [a, b] = rims;
        let (mut lo, mut hi) = (rim(a)?, rim(b)?);
        if hi.height < lo.height {
            core::mem::swap(&mut lo, &mut hi);
        }
        let v = ParameterRange::new(lo.height, hi.height).map_err(|_| Error::Height)?;
        if let Surface::Cone(c) = &surface
            && [&lo, &hi]
                .iter()
                .any(|r| r.angle.is_some() && c.radius_at(r.height).is_none())
        {
            return Err(Error::Height);
        }
        // Straddle zero so that adding a turn does not round the chart
        // width up past the periodic validation limit.
        let phase = libm::fmod(lo.angle.or(hi.angle).unwrap_or(0.), TAU);
        let left = if phase > 0. { phase - TAU } else { phase };
        let right = left + TAU;
        let u = ParameterRange::new(left, right).map_err(|_| Error::Height)?;
        let trim = |rim: &Rim, forward: bool| {
            if (rim.increasing != rim.co.reversed) != forward {
                return Err(Error::Winding(rim.co.edge));
            }
            let [a, b] = if rim.increasing {
                [left, right]
            } else {
                [right, left]
            };
            let line = TrimCurve::Line {
                start: [a, rim.height],
                end: [b, rim.height],
            };
            if let Some((curve, range)) = self.edges[rim.co.edge.index()].regular()
                && !line
                    .correspondence_bound(&surface, curve, range)
                    .is_some_and(|gap| gap <= policy.max_gap)
            {
                return Err(Error::Correspondence(rim.co.edge));
            }
            Ok(line)
        };
        let forward = sense == Sense::Forward;
        let lower = trim(&lo, forward)?;
        let upper = trim(&hi, !forward)?;
        let (curve, range) = if let Surface::Sphere(sphere) = &surface {
            // Latitude is the angle of a great circle in the plane
            // spanned by the starting radial direction and the polar axis.
            let frame = sphere.frame();
            let (sin, cos) = libm::sincos(left);
            let meridian = exedra_math::Placement3::from_axes(
                frame.transform_vector([cos, sin, 0.]),
                frame.rows.map(|r| r[2]),
                frame.transform_vector([sin, -cos, 0.]),
                frame.rows.map(|r| r[3]),
            );
            (
                Curve::circle(meridian, sphere.radius()).map_err(|_| Error::Height)?,
                v,
            )
        } else {
            let a = self.vertices[lo.vertex.index()];
            let b = self.vertices[hi.vertex.index()];
            (
                Curve::line(a, exedra_math::sub(b, a)).map_err(|_| Error::Height)?,
                ParameterRange::UNIT,
            )
        };
        let index = |n| u32::try_from(n).map_err(|_| Error::Capacity);
        let edge = EdgeId(index(self.edges.len())?);
        let loop_id = LoopId(index(self.loops.len())?);
        let face = FaceId(index(self.faces.len())?);
        let seam = |u| TrimCurve::Line {
            start: [u, lo.height],
            end: [u, hi.height],
        };
        let (up, down) = if forward {
            (right, left)
        } else {
            (left, right)
        };
        self.edges
            .push(Edge::new(curve, range, lo.vertex, hi.vertex, seam_role));
        self.loops.push(BoundaryLoop {
            coedges: vec![
                lo.co,
                Coedge {
                    edge,
                    reversed: false,
                },
                hi.co,
                Coedge {
                    edge,
                    reversed: true,
                },
            ],
        });
        self.trims.push(LoopTrims {
            loop_id,
            curves: vec![lower, seam(up), upper, seam(down)],
        });
        self.faces.push(Face {
            surface,
            domain: ParameterDomain { u, v },
            sense,
            loops: vec![loop_id],
            role: face_role,
        });
        Ok((face, edge))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::{Body, tests::cylinder_parts};
    use exedra_math::Placement3;

    fn rings() -> [Coedge; 2] {
        [
            Coedge {
                edge: EdgeId(1),
                reversed: true,
            },
            Coedge {
                edge: EdgeId(0),
                reversed: false,
            },
        ]
    }

    #[test]
    fn two_rims_supply_the_wall_of_a_closed_solid() {
        for slope in [0., 0.5] {
            let mut parts = cylinder_parts();
            parts.edges.pop();
            parts.loops.remove(0);
            parts.faces.remove(0);
            for f in &mut parts.faces {
                f.loops[0].0 -= 1;
            }
            let surface = if slope == 0. {
                Surface::cylinder(Placement3::IDENTITY, 2.).unwrap()
            } else {
                parts.vertices[1][0] = 3.5;
                *parts.edges[1].regular_mut().unwrap().0 =
                    Curve::circle(Placement3::translate(0., 0., 3.), 3.5).unwrap();
                let span = ParameterRange::new(-3.5, 3.5).unwrap();
                parts.faces[1].domain = ParameterDomain { u: span, v: span };
                Surface::cone(Placement3::IDENTITY, 2., slope).unwrap()
            };
            let policy = ValidationPolicy { max_gap: 1e-9 };
            let (face, seam) = parts
                .push_circular_band(surface, Sense::Forward, rings(), (), (), &policy)
                .unwrap();
            let body = Body::try_from_parts(parts, &policy).unwrap();
            assert!(body.is_closed());
            assert_eq!(body.edge(seam).unwrap().start, VertexId(0));
            assert_eq!(body.face(face).unwrap().domain.u.span(), TAU);
            assert!(
                body.validate_boundary(&crate::validation::BoundaryValidationPolicy::default())
                    .unwrap()
                    .all_trims_checked()
            );
            let mesh = body
                .realize(
                    Placement3::IDENTITY,
                    &crate::realize::RealizationPolicy::default(),
                )
                .unwrap();
            assert!(mesh.mesh.boundary_loops().unwrap().is_empty());
        }
    }

    #[test]
    fn opposite_poles_bound_a_complete_sphere_in_either_sense() {
        for sense in [Sense::Forward, Sense::Reverse] {
            let mut parts = BodyParts {
                vertices: vec![[0., 0., -2.], [0., 0., 2.]],
                edges: vec![
                    Edge::collapsed(VertexId(0), ()),
                    Edge::collapsed(VertexId(1), ()),
                ],
                ..Default::default()
            };
            let mut uses = rings();
            if sense == Sense::Reverse {
                for co in &mut uses {
                    co.reversed = !co.reversed;
                }
            }
            let policy = ValidationPolicy { max_gap: 1e-9 };
            let surface = Surface::sphere(Placement3::IDENTITY, 2.).unwrap();
            let mut wrong = uses;
            wrong[0].reversed = !wrong[0].reversed;
            assert!(
                parts
                    .push_circular_band(surface.clone(), sense, wrong, (), (), &policy)
                    .is_err()
            );
            assert_eq!(parts.edges.len(), 2);
            let (face, seam) = parts
                .push_circular_band(surface, sense, uses, (), (), &policy)
                .unwrap();
            let body = Body::try_from_parts(parts, &policy).unwrap();
            assert!(body.is_closed());
            assert_eq!(body.face(face).unwrap().domain.u.bounds(), [0., TAU]);
            assert_eq!(body.edge(seam).unwrap().start, VertexId(0));
            assert_eq!(body.edge(seam).unwrap().end, VertexId(1));
            body.validate_boundary(&crate::validation::BoundaryValidationPolicy::default())
                .unwrap();
        }
    }

    #[test]
    fn a_collapsed_upper_rim_must_be_at_the_cone_apex() {
        let policy = ValidationPolicy { max_gap: 1e-9 };
        for sense in [Sense::Forward, Sense::Reverse] {
            let mut parts = cylinder_parts();
            parts.edges.pop();
            parts.edges[1] = Edge::collapsed(VertexId(1), ());
            parts.faces.clear();
            parts.loops.clear();
            let mut uses = rings();
            if sense == Sense::Reverse {
                for co in &mut uses {
                    co.reversed = !co.reversed;
                }
            }
            let append = |p: &mut BodyParts| {
                p.push_circular_band(
                    Surface::cone(Placement3::IDENTITY, 2., -2. / 3.).unwrap(),
                    sense,
                    uses,
                    (),
                    (),
                    &policy,
                )
            };
            let original = parts.clone();
            assert_eq!(
                append(&mut parts),
                Err(CircularBandError::Correspondence(EdgeId(1)))
            );
            assert_eq!(parts, original);
            parts.vertices[1] = [0., 0., 3.];
            let (_, seam) = append(&mut parts).unwrap();
            let body = Body::try_from_parts(parts, &policy).unwrap();
            assert_eq!(body.edge(seam).unwrap().end, VertexId(1));
            assert_eq!(body.validate(&policy).unwrap().trimmed_coedges, 4);
        }
    }

    #[test]
    fn bad_rim_pairs_do_not_mutate_the_tables() {
        let mut parts = cylinder_parts();
        let try_band = |p: &mut BodyParts, rims| {
            p.push_circular_band(
                Surface::cylinder(Placement3::IDENTITY, 2.).unwrap(),
                Sense::Forward,
                rims,
                (),
                (),
                &ValidationPolicy { max_gap: 1e-9 },
            )
        };
        let original = parts.clone();
        let mut bad = rings();
        bad[0].reversed = false;
        assert_eq!(
            try_band(&mut parts, bad),
            Err(CircularBandError::Winding(EdgeId(1)))
        );
        assert_eq!(
            try_band(&mut parts, [bad[0]; 2]),
            Err(CircularBandError::Height)
        );
        bad[0].edge = EdgeId(2);
        assert_eq!(
            try_band(&mut parts, bad),
            Err(CircularBandError::InvalidRim(EdgeId(2)))
        );
        assert_eq!(parts, original);

        // The two start vertices are a quarter turn apart. A chord
        // across the interior would not be a generator.
        parts.vertices[1] = [0., 2., 3.];
        *parts.edges[1].regular_mut().unwrap().1 =
            ParameterRange::new(TAU / 4., 1.25 * TAU).unwrap();
        let original = parts.clone();
        assert_eq!(
            try_band(&mut parts, rings()),
            Err(CircularBandError::Correspondence(EdgeId(1)))
        );
        assert_eq!(parts, original);
    }
}
