// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Diagnostic trial on inferred planar trims after recording the source verdict.

use super::*;
use exedra_analytic::{
    body::{Body, Coedge, TrimCurve, ValidationPolicy},
    geometry::Surface,
};

#[derive(Clone, Copy)]
pub(super) enum Mode {
    Inset(f64),
    Offset(f64),
}

impl Mode {
    fn fraction(self) -> f64 {
        match self {
            Self::Inset(f) | Self::Offset(f) => f,
        }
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
        let length = x.hypot(y);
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
    if linear != [0.; 2] || range.span() >= std::f64::consts::TAU {
        return None;
    }
    let (s, c) = exedra_math::Real::sin_cos(if at_end { b } else { a });
    let sign = if at_end { -1. } else { 1. };
    let [x, y]: [f64; 2] = std::array::from_fn(|i| sign * (c * sine[i] - s * cosine[i]));
    let length = x.hypot(y);
    if !length.is_normal() {
        return None;
    }
    let [a, b] = [curve.evaluate(0.)?, curve.evaluate(1.)?];
    let chord = (b[0] - a[0]).hypot(b[1] - a[1]);
    // Signed curvature in the direction *away* from this endpoint.
    let curvature = sign * (cosine[0] * sine[1] - cosine[1] * sine[0]) / length.powi(3);
    Some(([x / length, y / length], Some(Bend { chord, curvature })))
}

fn select(curves: &[TrimCurve], uses: &[Coedge], mode: Mode) -> Option<Vec<f64>> {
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
            && (x - u).hypot(y - v) < fraction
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
                    let outward = matches!(mode, Mode::Offset(_))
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
    let radial: [f64; 2] = std::array::from_fn(|i| cosine[i] * c + sine[i] * s);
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
    for (f, preserve_mid) in std::iter::once((fraction, true)).chain(direct) {
        if f == 0. || f.signum() != fraction.signum() {
            break;
        }
        let adjust = |v: [f64; 2], k: f64| {
            std::array::from_fn(|i| {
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

pub(super) fn run(
    source: InspectedBoundary,
    policy: &BoundaryValidationPolicy,
    mode: Mode,
    check: impl FnOnce(&InspectedBoundary) -> Value,
) -> Value {
    let fraction = mode.fraction();
    let mut parts = source.body.into_parts();
    let mut owners = vec![None; parts.loops.len()];
    for (face, trim) in parts.faces.iter().zip(&source.report.face_trims) {
        if matches!(face.surface, Surface::Plane(_))
            && matches!(
                trim,
                Some(TrimValidation::Unsupported(
                    UnsupportedTrim::SeparationUnresolved
                ))
            )
            && let Some(outer) = face.loops.first()
        {
            owners[outer.index()] = Some(face);
        }
    }
    let mut edits = Vec::new();
    for chart in &mut parts.trims {
        let Some(face) = owners[chart.loop_id.index()] else {
            continue;
        };
        let uses = &parts.loops[chart.loop_id.index()].coedges;
        let Some(selected) = select(&chart.curves, uses, mode) else {
            return json!({"fraction":fraction,"status":"refused","code":"conflicting_offsets","face":face.role});
        };
        for (i, curve) in chart.curves.iter_mut().enumerate() {
            if selected[i] == 0. {
                continue;
            }
            let edge = &parts.edges[uses[i].edge.index()];
            let Some((candidate, applied)) = offset(curve, selected[i]) else {
                return json!({"fraction":fraction,"status":"refused","code":"endpoint","face":face.role,"edge":edge.role});
            };
            let bound = edge
                .regular()
                .and_then(|(c, r)| candidate.correspondence_bound(&face.surface, c, r));
            if !bound.is_some_and(|g| g <= policy.max_gap) {
                return json!({"fraction":fraction,"status":"refused","code":"gap","face":face.role,"edge":edge.role,"bound_m":bound});
            }
            let mut edit =
                json!({"face":face.role,"edge":edge.role,"occurrence":i,"bound_m":bound});
            if applied != fraction {
                edit["applied_fraction"] = json!(applied);
            }
            edits.push(edit);
            *curve = candidate;
        }
    }
    if edits.is_empty() {
        return json!({"fraction":fraction,"status":"skipped"});
    }
    let Ok(body) = Body::try_from_parts_with_source_work(
        parts,
        &ValidationPolicy {
            max_gap: policy.max_gap,
        },
        policy.max_source_work,
    ) else {
        return json!({"fraction":fraction,"status":"refused","code":"geometry","edits":edits});
    };
    let report = match body.inspect_boundary(policy) {
        Ok(report) => report,
        Err(e) => {
            return json!({"fraction":fraction,"status":"refused","code":issue_code(&e),"edits":edits});
        }
    };
    let mut result = check(&InspectedBoundary {
        body,
        report,
        ..source
    });
    result["fraction"] = json!(fraction);
    result["edits"] = Value::Array(edits);
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use exedra_analytic::{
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
                select(&curves, &uses, Mode::Inset(0.001)).unwrap(),
                [0.001, 0.]
            );
            curves[1] = line(-length);
            assert_eq!(
                select(&curves, &uses, Mode::Inset(0.001)).unwrap(),
                [0., 0.]
            );
            curves[1] = line(length);
            curves.reverse();
            for co in &mut uses {
                co.reversed = true;
            }
            assert_eq!(
                select(&curves, &uses, Mode::Inset(0.001)).unwrap(),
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
        let range = ParameterRange::new(0., std::f64::consts::FRAC_PI_2).unwrap();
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
        let choose = Mode::Offset(0.001);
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
            select(&curves, &uses, Mode::Inset(0.001)).unwrap(),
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
            select(&curves, &uses, Mode::Inset(0.001)).unwrap(),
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
            select(&curves, &uses, Mode::Inset(0.001)).unwrap(),
            [0.001, 0.]
        );
        uses[0].reversed = false;
        assert_eq!(
            select(&curves, &uses, Mode::Inset(0.001)).unwrap(),
            [0., 0.]
        );
    }
}
