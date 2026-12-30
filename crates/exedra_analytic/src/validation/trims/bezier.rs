// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Decompose clamped trims into rational Bezier spans for the planar profile.
//! Keep original edge endpoints. No sampling, fitting or gap closure.

use super::*;
use crate::geometry::{NurbsCurve, ParameterRange};
use exedra_curves::profile::{Bezier, LoopRef, ProfileError};

// Count nonempty spans without allocating or extracting controls. A jump
// at a full-multiplicity interior knot cannot belong to a single edge.
pub(super) fn pieces<const N: usize>(
    curve: &NurbsCurve<N>,
    range: ParameterRange,
) -> Option<usize> {
    let order = curve.order() as usize;
    let knots = curve.knots();
    let [lo, hi] = curve.domain();
    if [lo, hi] != range.bounds()
        || knots[0] != lo
        || knots.last() != Some(&hi)
        || order > exedra_curves::intersect::MAX_ORDER
    {
        return None;
    }
    crate::geometry::continuous(curve).ok()?;
    Some(knots.windows(2).filter(|w| w[0] < w[1]).count())
}

// The profile needs one shared control at every join. Borrow a curve
// already in this form. Otherwise use the kernel's homogeneous blossom
// and require adjacent spans to agree before dropping the duplicate.
pub(super) struct Spans<'a, const N: usize> {
    pub(super) points: Cow<'a, [[f64; N]]>,
    weights: Option<Cow<'a, [f64]>>,
}

impl<'a, const N: usize> Spans<'a, N> {
    pub(super) fn new(curve: &'a NurbsCurve<N>, count: usize) -> Option<Self> {
        let len = count
            .checked_mul(curve.order() as usize - 1)?
            .checked_add(1)?;
        if curve.points().len() == len {
            return Some(Self {
                points: Cow::Borrowed(curve.points()),
                weights: curve.weights().map(Cow::Borrowed),
            });
        }
        let prepared = curve.view().prepare();
        let mut points = Vec::with_capacity(len);
        let mut weights = curve.weights().map(|_| Vec::with_capacity(len));
        let mut previous = None;
        for span in prepared.controls().chunks_exact(prepared.order()) {
            let skip = usize::from(previous.is_some());
            if previous.is_some_and(|p| p != span[0]) {
                return None;
            }
            previous = span.last().copied();
            points.extend(span[skip..].iter().map(|p| p.point()));
            if let Some(w) = &mut weights {
                w.extend(span[skip..].iter().map(|p| p.weight));
            }
        }
        // Multiplying a clamped endpoint by its weight and dividing
        // back can move it by an ulp and disconnect the next edge.
        points[0] = curve.points()[0];
        points[len - 1] = *curve.points().last()?;
        Some(Self {
            points: Cow::Owned(points),
            weights: weights.map(Cow::Owned),
        })
    }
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
                let spans = Spans::new(curve, count)?;
                let points = &spans.points;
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
                    let mut weights = spans.weights.as_ref().map(|w| w[start..=end].to_vec());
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
            let mut points = vec![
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
            let mut knots = vec![0., 0., 0., 0.5, 0.5, 1., 1., 2., 2., 3., 3., 4., 4., 4.];
            let mut weights = vec![1., 0.8, 0.9, 0.8, 1., 0.7, 1., 0.6, 1., 0.9, 1.];
            // The outer loop stores Bezier pieces directly. The inner
            // loop has a smooth join at 0.5 and runs backwards.
            if id == 1 {
                knots.remove(4);
                points.remove(2);
                weights.remove(2);
            }
            let curve = NurbsCurve::new(3, knots, points, Some(weights)).unwrap();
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
    fn count_smooth_and_corner_knots_but_reject_jumps_and_partial_intervals() {
        let range = ParameterRange::new(0., 2.).unwrap();
        for copies in 1..=3 {
            let mut knots = vec![0.; 3];
            knots.extend(core::iter::repeat_n(1., copies));
            knots.extend([2.; 3]);
            let curve = NurbsCurve::new(3, knots, vec![[0.; 2]; 3 + copies], None).unwrap();
            assert_eq!(pieces(&curve, range), (copies < 3).then_some(2));
            assert_eq!(pieces(&curve, ParameterRange::UNIT), None);
        }
    }
}
