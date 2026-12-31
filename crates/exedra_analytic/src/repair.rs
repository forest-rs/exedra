// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Explicit, bounded changes to face trims. The source body stays unchanged.

use crate::{
    body::{Body, Coedge, EdgeId, FaceId, LoopId, TrimCurve},
    geometry::Surface,
    validation::{BoundaryInspection, BoundaryValidationError, BoundaryValidationPolicy},
};
use alloc::{vec, vec::Vec};

/// How to open a nearly tangent return between consecutive planar trims.
/// Both fractions must be finite and strictly between zero and one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ArcAdjustment {
    /// Reduce the selected arc's bulge toward its chord by this fraction.
    Inset(f64),
    /// Increase bulge instead when the shorter chord belongs to the
    /// flatter of two arcs bending toward the same side.
    Offset(f64),
}

impl ArcAdjustment {
    /// Requested magnitude before endpoint rounding and direction selection.
    #[must_use]
    pub const fn fraction(self) -> f64 {
        match self {
            Self::Inset(f) | Self::Offset(f) => f,
        }
    }
}

/// A changed occurrence. All identifiers also index the unmodified body.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ArcEdit {
    /// Face owning the outer loop.
    pub face: FaceId,
    /// Outer loop containing the changed chart curve.
    pub loop_id: LoopId,
    /// Zero-based coedge in the loop.
    pub occurrence: usize,
    /// Unchanged shared spatial edge.
    pub edge: EdgeId,
    /// Signed bulge reduction. A negative value increases bulge.
    pub applied_fraction: f64,
    /// Upper bound on deviation from the 3D edge over its complete range.
    pub edge_gap: f64,
    /// Upper bound on spatial movement from the old trim at equal fractions.
    /// Includes both trims' disagreement with their common edge.
    pub displacement: f64,
}

/// A separately inspected candidate. Check [`BoundaryInspection::status`]
/// before use. An adjustment can leave unsupported trims or expose a violation.
#[derive(Debug)]
pub struct AdjustedBoundary<F, E> {
    /// Body with the same topology, supports, roles and spatial edges.
    pub body: Body<F, E>,
    /// Changed occurrences in trim table order.
    pub edits: Vec<ArcEdit>,
    /// Fresh evidence for this candidate, independent of source findings.
    pub report: BoundaryInspection,
}

/// Why a planar adjustment could not produce a candidate.
#[derive(Debug)]
pub enum AdjustmentError {
    /// Fraction outside the open unit interval.
    InvalidFraction,
    /// Unknown face or two requested faces claiming the same outer loop.
    InvalidFace(FaceId),
    /// Opposite ends of one arc request incompatible changes.
    Conflict(FaceId),
    /// Rounding would change a corner or leave the curve unchanged.
    Endpoint(FaceId, EdgeId),
    /// The whole-curve bound exceeds the policy gap or could not be computed.
    Gap(FaceId, EdgeId, Option<f64>),
    /// The candidate could not be inspected within policy.
    Inspection(BoundaryValidationError),
}
impl core::fmt::Display for AdjustmentError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "planar return adjustment: {self:?}")
    }
}
impl core::error::Error for AdjustmentError {}

impl<F: Clone, E: Clone> Body<F, E> {
    /// Try to open nearly tangent returns on the selected planar outer loops.
    ///
    /// Select faces explicitly, for example from unresolved separation findings.
    /// Only explicit chart arcs shorter than a turn are eligible. Consecutive
    /// curves must share an exact evaluated endpoint and their departing unit
    /// tangents must differ by less than the requested fraction. An arc beside
    /// a line or the arc with the shorter chord is adjusted. Lines never move.
    ///
    /// Both evaluated endpoints must survive rounding exactly. Every adjusted
    /// trim must stay within `policy.max_gap` of its unchanged spatial edge,
    /// which bounds correspondence, not the change relative to an old trim.
    /// Returns `Ok(None)` if no arc qualifies. Inspection covers the entire
    /// candidate and does not establish global absence of intersections.
    ///
    /// # Errors
    /// Fails atomically for invalid selection or fraction, conflicting changes,
    /// lost endpoints, unproved agreement or a refused inspection.
    pub fn adjust_planar_returns(
        &self,
        faces: &[FaceId],
        mode: ArcAdjustment,
        policy: &BoundaryValidationPolicy,
    ) -> Result<Option<AdjustedBoundary<F, E>>, AdjustmentError> {
        use AdjustmentError as Error;
        let f = mode.fraction();
        if !(0. < f && f < 1.) {
            return Err(Error::InvalidFraction);
        }
        if faces.is_empty() {
            return Ok(None);
        }
        let mut owners = vec![None; self.loops().len()];
        for &id in faces {
            let face = self.face(id).ok_or(Error::InvalidFace(id))?;
            if matches!(face.surface, Surface::Plane(_))
                && let Some(outer) = face.loops.first()
                && owners[outer.index()].replace(id).is_some()
            {
                return Err(Error::InvalidFace(id));
            }
        }
        let mut candidate = None;
        let mut edits = Vec::new();
        for (slot, chart) in self.trims().iter().enumerate() {
            let loop_id = chart.loop_id;
            let Some(face) = owners[loop_id.index()] else {
                continue;
            };
            let uses = &self.loops()[loop_id.index()].coedges;
            let selected = select(&chart.curves, uses, mode).ok_or(Error::Conflict(face))?;
            for (occurrence, amount) in selected.into_iter().enumerate() {
                if amount == 0. {
                    continue;
                }
                let edge = uses[occurrence].edge;
                let (changed, applied_fraction) =
                    offset(&chart.curves[occurrence], amount).ok_or(Error::Endpoint(face, edge))?;
                let surface = &self.faces()[face.index()].surface;
                let gap = |trim: &TrimCurve| {
                    self.edges()[edge.index()]
                        .regular()
                        .and_then(|(curve, range)| trim.correspondence_bound(surface, curve, range))
                };
                let bound = gap(&changed);
                let edge_gap = bound
                    .filter(|g| *g <= policy.max_gap)
                    .ok_or(Error::Gap(face, edge, bound))?;
                let displacement = gap(&chart.curves[occurrence])
                    .map(|old| (old + edge_gap).next_up())
                    .filter(|d| d.is_finite())
                    .ok_or(Error::Gap(face, edge, None))?;
                edits.push(ArcEdit {
                    displacement,
                    face,
                    loop_id,
                    occurrence,
                    edge,
                    applied_fraction,
                    edge_gap,
                });
                let copy = candidate.get_or_insert_with(|| self.clone());
                copy.parts.trims[slot].curves[occurrence] = changed;
            }
        }
        let Some(body) = candidate else {
            return Ok(None);
        };
        let report = body.inspect_boundary(policy).map_err(Error::Inspection)?;
        Ok(Some(AdjustedBoundary {
            body,
            edits,
            report,
        }))
    }
}

struct Bend {
    chord: f64,
    curvature: f64,
}

// Ray leaving a common corner, and the local bend of an editable
// arc. A straight edge can establish a return but never moves.
fn ray(curve: &TrimCurve, at_end: bool) -> Option<([f64; 2], Option<Bend>)> {
    if let TrimCurve::Line { start, end } = *curve {
        let (a, b) = if at_end { (end, start) } else { (start, end) };
        let [x, y] = [b[0] - a[0], b[1] - a[1]];
        let length = libm::hypot(x, y);
        return length.is_normal().then(|| ([x / length, y / length], None));
    }
    let TrimCurve::Harmonic {
        linear,
        cosine,
        sine,
        range,
        ..
    } = *curve
    else {
        return None;
    };
    let [a, b] = range.bounds();
    if linear != [0.; 2] || range.span() >= core::f64::consts::TAU {
        return None;
    }
    let (s, c) = exedra_math::Real::sin_cos(if at_end { b } else { a });
    let sign = if at_end { -1. } else { 1. };
    let [x, y]: [f64; 2] = core::array::from_fn(|i| sign * (c * sine[i] - s * cosine[i]));
    let length = libm::hypot(x, y);
    if !length.is_normal() {
        return None;
    }
    let [a, b] = [curve.evaluate(0.)?, curve.evaluate(1.)?];
    let chord = libm::hypot(b[0] - a[0], b[1] - a[1]);
    // Signed curvature in the direction *away* from this endpoint.
    let curvature = sign * (cosine[0] * sine[1] - cosine[1] * sine[0]) / (length * length * length);
    if !chord.is_normal() || !curvature.is_normal() {
        return None;
    }
    Some(([x / length, y / length], Some(Bend { chord, curvature })))
}

fn select(curves: &[TrimCurve], uses: &[Coedge], mode: ArcAdjustment) -> Option<Vec<f64>> {
    let fraction = mode.fraction();
    let mut selected = vec![0.; curves.len()];
    for i in 0..curves.len() {
        let j = (i + 1) % curves.len();
        let end = curves[i].evaluate(if uses[i].reversed { 0. } else { 1. });
        let start = curves[j].evaluate(if uses[j].reversed { 1. } else { 0. });
        if end.is_some()
            && end == start
            && let Some(([x, y], a)) = ray(&curves[i], !uses[i].reversed)
            && let Some(([u, v], b)) = ray(&curves[j], uses[j].reversed)
            && libm::hypot(x - u, y - v) < fraction
        {
            let (index, amount) = match (a, b) {
                (Some(_), None) => (i, fraction),
                (None, Some(_)) => (j, fraction),
                (Some(a), Some(b)) if a.chord != b.chord => {
                    let (index, short, long) = if a.chord < b.chord {
                        (i, a, b)
                    } else {
                        (j, b, a)
                    };
                    // For nested bends, insetting the flatter arc would
                    // rotate its departure toward the tighter neighbor.
                    let outward = matches!(mode, ArcAdjustment::Offset(_))
                        && short.curvature.signum() == long.curvature.signum()
                        && short.curvature.abs() < long.curvature.abs();
                    (index, if outward { -fraction } else { fraction })
                }
                _ => continue,
            };
            if selected[index] != 0. && selected[index] != amount {
                return None;
            }
            selected[index] = amount;
        }
    }
    Some(selected)
}

// Adjust the radial coefficient in the mid-angle basis. In the
// original parameter t the correction is proportional to
// cos(half span) - cos(t - middle), zero at both endpoints.
// Require exact endpoint reproduction after rounding as well.
fn offset(curve: &TrimCurve, fraction: f64) -> Option<(TrimCurve, f64)> {
    let TrimCurve::Harmonic {
        origin,
        cosine,
        sine,
        linear,
        range,
    } = *curve
    else {
        return None;
    };
    let (s, c) = exedra_math::Real::sin_cos(range.at(0.5)?);
    let half = exedra_math::Real::sin_cos(range.span() * 0.5).1;
    let radial: [f64; 2] = core::array::from_fn(|i| cosine[i] * c + sine[i] * s);
    let start = curve.evaluate(0.)?;
    let end = curve.evaluate(1.)?;
    // First preserve the midpoint sum. If rounding moves an end,
    // try adding the displacement directly at the requested fraction,
    // then at most 64 smaller steps at coefficient precision.
    let direct = (0..=64).map(|step| {
        (
            fraction.signum() * (fraction.abs() - f64::from(step) * f64::EPSILON),
            false,
        )
    });
    for (f, preserve_mid) in core::iter::once((fraction, true)).chain(direct) {
        if f == 0. || f.signum() != fraction.signum() {
            break;
        }
        let adjust = |v: [f64; 2], k: f64| {
            core::array::from_fn(|i| {
                if preserve_mid {
                    (v[i] + radial[i] * k) - radial[i] * (1. - f) * k
                } else {
                    v[i] + f * radial[i] * k
                }
            })
        };
        let candidate = TrimCurve::Harmonic {
            origin: adjust(origin, half),
            cosine: adjust(cosine, -c),
            sine: adjust(sine, -s),
            linear,
            range,
        };
        if candidate != *curve
            && candidate.evaluate(0.) == Some(start)
            && candidate.evaluate(1.) == Some(end)
        {
            return Some((candidate, f));
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        body::EdgeId,
        geometry::{Curve, ParameterRange},
    };
    use exedra_math::Placement3;

    #[test]
    fn a_returning_line_selects_only_the_arc_in_either_direction() {
        let arc = TrimCurve::Harmonic {
            origin: [0.; 2],
            linear: [0.; 2],
            cosine: [1., 0.],
            sine: [0., 1.],
            range: ParameterRange::new(-0.5, 0.5).unwrap(),
        };
        let [x, y] = arc.evaluate(1.).unwrap();
        let line = |scale| TrimCurve::Line {
            start: [x, y],
            end: [x + scale * y, y - scale * x],
        };
        for length in [0.1, 10.] {
            let mut curves = [arc.clone(), line(length)];
            let mut uses = [0, 1].map(|i| Coedge {
                edge: EdgeId(i),
                reversed: false,
            });
            assert_eq!(
                select(&curves, &uses, ArcAdjustment::Inset(0.001)).unwrap(),
                [0.001, 0.]
            );
            curves[1] = line(-length);
            assert_eq!(
                select(&curves, &uses, ArcAdjustment::Inset(0.001)).unwrap(),
                [0., 0.]
            );
            curves[1] = line(length);
            curves.reverse();
            for co in &mut uses {
                co.reversed = true;
            }
            assert_eq!(
                select(&curves, &uses, ArcAdjustment::Inset(0.001)).unwrap(),
                [0., 0.001]
            );
        }
        let stationary = TrimCurve::Line {
            start: [x, y],
            end: [x, y],
        };
        assert!(ray(&stationary, false).is_none());
    }

    #[test]
    fn an_off_center_arc_keeps_its_phase_and_both_corners() {
        let range = ParameterRange::new(0., core::f64::consts::FRAC_PI_2).unwrap();
        let arc = TrimCurve::Harmonic {
            origin: [3., 4.],
            linear: [0.; 2],
            cosine: [2., 0.],
            sine: [0., 1.],
            range,
        };
        let (candidate, f) = offset(&arc, 0.001).unwrap();
        assert!((0.001 - f).abs() <= 64. * f64::EPSILON);
        assert!(matches!(candidate, TrimCurve::Harmonic{range:r,..} if r == range));
        let [a, b] = [0., 1.].map(|t| arc.evaluate(t).unwrap());
        assert_eq!(candidate.evaluate(0.), Some(a));
        assert_eq!(candidate.evaluate(1.), Some(b));
        let mid = arc.evaluate(0.5).unwrap();
        let moved = candidate.evaluate(0.5).unwrap();
        for i in 0..2 {
            let expected = mid[i] + f * (a[i].midpoint(b[i]) - mid[i]);
            assert!((moved[i] - expected).abs() < 1e-14);
        }
    }

    #[test]
    fn the_flatter_arc_can_need_more_bulge_even_with_a_shorter_chord() {
        let arc = |r: f64, span| TrimCurve::Harmonic {
            origin: [3., 4. + r],
            linear: [0.; 2],
            cosine: [0., -r],
            sine: [r, 0.],
            range: ParameterRange::new(0., span).unwrap(),
        };
        let mut curves = [arc(2., 0.2), arc(1., 1.2)];
        let uses = [true, false].map(|reversed| Coedge {
            edge: EdgeId(0),
            reversed,
        });
        let choose = ArcAdjustment::Offset(0.001);
        assert_eq!(select(&curves, &uses, choose).unwrap(), [-0.001, 0.]);
        let flat = &curves[0];
        let (candidate, f) = offset(flat, -0.001).unwrap();
        assert!(f < 0.);
        for t in [0., 1.] {
            assert_eq!(flat.evaluate(t), candidate.evaluate(t));
        }
        assert!(candidate.evaluate(0.5).unwrap()[1] < flat.evaluate(0.5).unwrap()[1]);
        curves.reverse();
        assert_eq!(select(&curves, &uses, choose).unwrap(), [0., -0.001]);
        assert_eq!(
            select(&curves, &uses, ArcAdjustment::Inset(0.001)).unwrap(),
            [0., 0.001]
        );
    }

    #[test]
    fn nested_arcs_keep_their_corner_and_only_the_short_arc_moves() {
        let half = 0.5;
        let range = ParameterRange::new(-half, half).unwrap();
        let (s, c) = exedra_math::Real::sin_cos(half);
        let plane = Surface::plane(Placement3::IDENTITY).unwrap();
        let arc = |r: f64| {
            Curve::circle(
                Placement3::from_axes(
                    [1., 0., 0.],
                    [0., 1., 0.],
                    [0., 0., 1.],
                    [-r * c, r * s, 0.],
                ),
                r,
            )
            .unwrap()
        };
        let project = |r| TrimCurve::from_conic(&plane, &arc(r), range).unwrap();
        let mut curves = [project(8.), project(1.)];
        let mut uses = [0, 1].map(|i| Coedge {
            edge: EdgeId(i),
            reversed: i == 0,
        });
        assert_eq!(
            select(&curves, &uses, ArcAdjustment::Inset(0.001)).unwrap(),
            [0., 0.001]
        );
        let short = &curves[1];
        let (candidate, _) = offset(short, 0.001).unwrap();
        for t in [0., 1.] {
            assert_eq!(candidate.evaluate(t), short.evaluate(t));
        }
        let movement = short.evaluate(0.5).unwrap()[0] - candidate.evaluate(0.5).unwrap()[0];
        let bound = candidate
            .correspondence_bound(&plane, &arc(1.), range)
            .unwrap();
        assert!((movement - 0.001 * (1. - c)).abs() < 1e-14);
        assert!(movement < bound && bound < 0.003);
        curves.reverse();
        assert_eq!(
            select(&curves, &uses, ArcAdjustment::Inset(0.001)).unwrap(),
            [0.001, 0.]
        );
        uses[0].reversed = false;
        assert_eq!(
            select(&curves, &uses, ArcAdjustment::Inset(0.001)).unwrap(),
            [0., 0.]
        );
    }

    #[test]
    fn adjustment_is_atomic_and_checks_the_whole_candidate() {
        use crate::{body::LoopTrims, extrusion::Extrusion, validation::inferred_planar_trim};
        use exedra_curves::profile::{Loop, Profile, ProfilePolicy, Segment};
        // A shallow circular segment returns along its chord.
        let (s, c) = libm::sincos(0.02);
        let outline = Loop::new(vec![
            Segment::line([1., 0.]),
            Segment::arc_centered([c, s], [0., 0.], false),
        ])
        .unwrap();
        let profile = Profile::new(outline, vec![], &ProfilePolicy::new(1e-10)).unwrap();
        let mut body = Extrusion::new(profile, Placement3::IDENTITY, 1.)
            .unwrap()
            .body()
            .clone();
        let id = FaceId(0);
        let cap = body.face(id).unwrap();
        let loop_id = cap.loops[0];
        let curves = body.loops()[loop_id.index()]
            .coedges
            .iter()
            .map(|co| inferred_planar_trim(&cap.surface, body.edge(co.edge).unwrap()).unwrap())
            .collect();
        body.parts.trims.push(LoopTrims { loop_id, curves });
        let before = body.clone();
        let mode = ArcAdjustment::Offset(0.02);
        let mut policy = BoundaryValidationPolicy {
            max_gap: 1e-5,
            ..Default::default()
        };
        body.validate_boundary(&policy).unwrap();
        for f in [0., -0.1, 1., f64::NAN, f64::INFINITY] {
            assert!(matches!(
                body.adjust_planar_returns(&[id], ArcAdjustment::Offset(f), &policy),
                Err(AdjustmentError::InvalidFraction)
            ));
        }
        assert!(
            body.adjust_planar_returns(&[], mode, &policy)
                .unwrap()
                .is_none()
        );
        assert!(matches!(
            body.adjust_planar_returns(&[id, id], mode, &policy),
            Err(AdjustmentError::InvalidFace(_))
        ));
        assert!(matches!(
            body.adjust_planar_returns(
                &[id],
                mode,
                &BoundaryValidationPolicy {
                    max_coedges: 1,
                    ..policy
                }
            ),
            Err(AdjustmentError::Inspection(
                BoundaryValidationError::WorkLimit { .. }
            ))
        ));
        let result = body
            .adjust_planar_returns(&[id], mode, &policy)
            .unwrap()
            .unwrap();
        assert_eq!(
            result.report,
            result.body.inspect_boundary(&policy).unwrap()
        );
        assert_eq!(result.edits.len(), 1);
        let edit = result.edits[0];
        assert_eq!((edit.face, edit.loop_id), (id, loop_id));
        assert!(edit.edge_gap > 0. && edit.edge_gap <= policy.max_gap);
        let trim = |b: &Body<_, _>| b.trim_curve(loop_id, edit.occurrence).unwrap().clone();
        assert_ne!(trim(&body), trim(&result.body));
        for t in [0., 1.] {
            assert_eq!(trim(&body).evaluate(t), trim(&result.body).evaluate(t));
        }
        for i in 0..=32 {
            let t = f64::from(i) / 32.;
            let old = trim(&body).evaluate(t).unwrap();
            let new = trim(&result.body).evaluate(t).unwrap();
            assert!(libm::hypot(new[0] - old[0], new[1] - old[1]) <= edit.displacement);
        }
        assert_eq!(body.edges(), result.body.edges());
        assert_eq!(body.faces(), result.body.faces());
        policy.max_gap = edit.edge_gap.next_down();
        assert!(
            matches!(body.adjust_planar_returns(&[id],mode,&policy),Err(AdjustmentError::Gap(f,e,Some(_))) if f==id && e==edit.edge)
        );
        assert_eq!(body, before);
    }
}
