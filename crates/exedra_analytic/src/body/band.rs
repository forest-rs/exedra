// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Construct a periodic face from closed circular sections.

use super::{
    BodyParts, BoundaryLoop, Coedge, Edge, EdgeId, Face, FaceId, LoopId, LoopTrims, Sense,
    TrimCurve, ValidationPolicy, VertexId,
};
use crate::geometry::{Curve, ParameterDomain, ParameterRange, Surface};
use alloc::vec;
use core::f64::consts::TAU;

/// Why two rim uses could not form one circular band.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CircularBandError {
    /// Expected a cylinder or cone and a finite, nonnegative gap allowance.
    InvalidInput,
    /// The edge or vertex is missing, or the edge is not one closed circle.
    InvalidRim(EdgeId),
    /// The rims must be at distinct heights on the regular support.
    Height,
    /// Traversal must agree with the face normal on both rims.
    Winding(EdgeId),
    /// The rim does not follow the support from the selected common generator.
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
    angle: f64,
    height: f64,
    increasing: bool,
}

impl<F, E> BodyParts<F, E> {
    /// Append a full cylinder or truncated cone wall between two closed circles.
    ///
    /// Supply the two oriented rim uses in either order. Their existing vertices
    /// must lie on a common generator. The new edge runs from lower to upper
    /// rim and occurs twice in the loop, one turn apart in the chart. The
    /// caller supplies its role separately from the face role.
    ///
    /// No vertices move and neither rim is split. Both rim curves must agree
    /// with the common chart over their whole intervals within `policy.max_gap`.
    /// Finish with [`super::Body::try_from_parts`] to check the stored vertices,
    /// generator and remaining body.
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
        if !matches!(surface, Surface::Cylinder(_) | Surface::Cone(_))
            || !policy.max_gap.is_finite()
            || policy.max_gap < 0.
        {
            return Err(Error::InvalidInput);
        }
        let rim = |co: Coedge| {
            let invalid = Error::InvalidRim(co.edge);
            let edge = self.edges.get(co.edge.index()).ok_or(invalid)?;
            let (curve @ Curve::Circle(_), range) = edge.regular().ok_or(invalid)? else {
                return Err(invalid);
            };
            if edge.start != edge.end
                || edge.start.index() >= self.vertices.len()
                || (range.span() - TAU).abs() > 64. * f64::EPSILON * TAU
            {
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
                angle: start[0],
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
            && [lo.height, hi.height]
                .iter()
                .any(|&z| c.radius_at(z).is_none())
        {
            return Err(Error::Height);
        }
        // Straddle zero so that adding a turn does not round the chart
        // width up past the periodic validation limit.
        let phase = libm::fmod(lo.angle, TAU);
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
            let (curve, range) = self.edges[rim.co.edge.index()].regular().unwrap();
            if !line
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
        let a = self.vertices[lo.vertex.index()];
        let b = self.vertices[hi.vertex.index()];
        let line = Curve::line(a, exedra_math::sub(b, a)).map_err(|_| Error::Height)?;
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
        self.edges.push(Edge::new(
            line,
            ParameterRange::UNIT,
            lo.vertex,
            hi.vertex,
            seam_role,
        ));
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
