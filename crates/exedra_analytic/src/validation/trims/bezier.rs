// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Exact conversion of piecewise Bezier trims to a planar profile.
//! No knot insertion, fitting or adjustment at a shared vertex.

use super::*;
use crate::geometry::{NurbsCurve, ParameterRange};
use exedra_curves::profile::{Bezier, LoopRef, ProfileError};

// Endpoint knots occur order times. Each interior knot must occur
// degree times, making adjacent Bezier spans share exactly one control.
pub(super) fn pieces<const N: usize>(
    curve: &NurbsCurve<N>,
    range: ParameterRange,
) -> Option<usize> {
    let order = curve.order() as usize;
    let degree = order - 1;
    let knots = curve.knots();
    let [lo, hi] = curve.domain();
    if [lo, hi] != range.bounds()
        || knots[0] != lo
        || knots.last() != Some(&hi)
        || order > exedra_curves::intersect::MAX_ORDER
    {
        return None;
    }
    let runs = knots[order..knots.len() - order].chunks_exact(degree);
    if !runs.remainder().is_empty() {
        return None;
    }
    let count = runs.len() + 1;
    let mut last = lo;
    for run in runs {
        if run[0] <= last || run[0] != run[degree - 1] || run[0] >= hi {
            return None;
        }
        last = run[0];
    }
    Some(count)
}

fn ring(curves: &[TrimCurve], uses: &[Coedge], reverse: bool) -> Option<Loop> {
    let mut segments: Vec<Segment> = Vec::with_capacity(curves.len());
    let mut first = None;
    for i in 0..curves.len() {
        let i = if reverse { curves.len() - 1 - i } else { i };
        let backwards = uses[i].reversed != reverse;
        let mut join = |point| {
            first.get_or_insert(point);
            segments.last().is_none_or(|s| s.to == point).then_some(())
        };
        match &curves[i] {
            TrimCurve::Line { start, end } => {
                let (a, b) = if backwards {
                    (*end, *start)
                } else {
                    (*start, *end)
                };
                join(a)?;
                segments.push(Segment::line(b));
            }
            TrimCurve::Nurbs { curve, range } => {
                let count = pieces(curve, *range)?;
                let degree = curve.order() as usize - 1;
                let points = curve.points();
                join(points[if backwards { points.len() - 1 } else { 0 }])?;
                for j in 0..count {
                    let span = if backwards { count - 1 - j } else { j };
                    let start = span * degree;
                    let end = start + degree;
                    let to = points[if backwards { start } else { end }];
                    if degree == 1 {
                        segments.push(Segment::line(to));
                        continue;
                    }
                    let mut interior = points[start + 1..end].to_vec();
                    let mut weights = curve.weights().map(|w| w[start..=end].to_vec());
                    if backwards {
                        interior.reverse();
                        if let Some(w) = &mut weights {
                            w.reverse();
                        }
                    }
                    segments.push(Segment::bezier(to, Bezier::new(interior, weights)));
                }
            }
            _ => return None,
        }
    }
    if first? != segments.last()?.to {
        return None;
    }
    Loop::new(segments).ok()
}

pub(super) fn check<F, E>(
    body: &Body<F, E>,
    face: FaceId,
    charts: &[Cow<'_, [TrimCurve]>],
    policy: &BoundaryValidationPolicy,
) -> Result<TrimValidation, Error> {
    let f = &body.faces()[face.index()];
    let mut loops = charts.iter().zip(&f.loops).map(|(chart, id)| {
        ring(
            chart,
            &body.loops()[id.index()].coedges,
            f.sense.sign() < 0.,
        )
    });
    let (Some(Some(outer)), Some(holes)) = (loops.next(), loops.collect::<Option<Vec<_>>>()) else {
        return Ok(TrimValidation::Unsupported(UnsupportedTrim::CurveFamily));
    };
    match Profile::new(outer, holes, &profile_policy(policy)) {
        Ok(_) => Ok(TrimValidation::Certified(TrimProof::PlanarBezier)),
        Err(ProfileError::WrongWinding { loop_ref }) => Err(Error::Winding {
            face,
            loop_id: f.loops[match loop_ref {
                LoopRef::Outer => 0,
                LoopRef::Hole(i) => i + 1,
            }],
        }),
        Err(ProfileError::Unresolved { .. } | ProfileError::UnresolvedWinding { .. }) => Ok(
            TrimValidation::Unsupported(UnsupportedTrim::SeparationUnresolved),
        ),
        Err(error) => Err(Error::PolygonArrangement { face, error }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::{
        BodyParts, BoundaryLoop, Edge, EdgeId, Face, Sense, ValidationPolicy, VertexId,
    };
    use crate::geometry::ParameterDomain;
    use exedra_math::Placement3;

    // Two oppositely oriented planar charts sharing both rational rims.
    // Exercises local incidence only. The coincident faces enclose no volume.
    #[test]
    fn count_and_validate_every_piece_of_both_rims() {
        let mut parts = BodyParts::default();
        let range = ParameterRange::new(0., 4.).unwrap();
        for (id, r) in [(0, 3.), (1, 1.)] {
            let vertex = VertexId(id);
            parts.vertices.push([r, 0., 0.]);
            let points = vec![
                [r, 0., 0.],
                [r, 0.4 * r, 0.],
                [0.7 * r, 0.7 * r, 0.],
                [0.4 * r, r, 0.],
                [0., r, 0.],
                [-r, r, 0.],
                [-r, 0., 0.],
                [-r, -r, 0.],
                [0., -r, 0.],
                [r, -r, 0.],
                [r, 0., 0.],
            ];
            let knots = vec![0., 0., 0., 0.5, 0.5, 1., 1., 2., 2., 3., 3., 4., 4., 4.];
            let curve = NurbsCurve::new(
                3,
                knots,
                points,
                Some(vec![1., 0.8, 0.9, 0.8, 1., 0.7, 1., 0.6, 1., 0.9, 1.]),
            )
            .unwrap();
            parts.edges.push(Edge::new(
                Curve::nurbs(curve).unwrap(),
                range,
                vertex,
                vertex,
                (),
            ));
        }
        let extent = ParameterRange::new(-4., 4.).unwrap();
        for (i, sense) in [(0, Sense::Forward), (2, Sense::Reverse)] {
            for edge in [0, 1] {
                parts.loops.push(BoundaryLoop {
                    coedges: vec![Coedge {
                        edge: EdgeId(edge),
                        reversed: (edge == 1) != (i == 2),
                    }],
                });
            }
            parts.faces.push(Face {
                surface: Surface::plane(Placement3::IDENTITY).unwrap(),
                domain: ParameterDomain {
                    u: extent,
                    v: extent,
                },
                sense,
                loops: vec![LoopId(i), LoopId(i + 1)],
                role: (),
            });
        }
        let local = ValidationPolicy { max_gap: 1e-9 };
        let body = Body::try_from_parts(parts, &local).unwrap();
        let mut policy = BoundaryValidationPolicy::default();
        let report = body.validate_boundary(&policy).unwrap();
        assert_eq!(
            report.face_trims,
            [TrimValidation::Certified(TrimProof::PlanarBezier); 2]
        );
        assert_eq!(report.coedges, 4);
        // Five pieces per rim exceed the usual four-piece minimum.
        assert_eq!(report.pair_test_bound, 200);
        policy.max_pair_tests = 199;
        assert!(matches!(
            body.validate_boundary(&policy),
            Err(Error::WorkLimit { .. })
        ));
        let mut parts = body.into_parts();
        parts.faces[0].sense = Sense::Reverse;
        assert!(matches!(
            Body::try_from_parts(parts, &local)
                .unwrap()
                .validate_boundary(&BoundaryValidationPolicy::default()),
            Err(Error::Winding {
                face: FaceId(0),
                ..
            })
        ));
    }

    #[test]
    fn reject_a_smooth_knot_a_jump_or_a_partial_interval() {
        let range = ParameterRange::new(0., 2.).unwrap();
        for copies in 1..=3 {
            let mut knots = vec![0.; 3];
            knots.extend(core::iter::repeat_n(1., copies));
            knots.extend([2.; 3]);
            let curve = NurbsCurve::new(3, knots, vec![[0.; 2]; 3 + copies], None).unwrap();
            assert_eq!(pieces(&curve, range), (copies == 2).then_some(2));
            assert_eq!(pieces(&curve, ParameterRange::UNIT), None);
        }
    }
}
