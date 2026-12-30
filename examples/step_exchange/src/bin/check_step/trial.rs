// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Diagnostic trial on inferred planar trims after recording the source verdict.

use super::*;
use exedra_analytic::{
    body::{Body, Coedge, TrimCurve, ValidationPolicy},
    geometry::Surface,
};

// Ray leaving a common corner, and the chord length for an editable
// arc. A straight edge can establish a return but never moves.
fn ray(curve: &TrimCurve, at_end: bool) -> Option<([f64; 2], Option<f64>)> {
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
    if linear != [0.; 2] || a != -b || b >= std::f64::consts::PI {
        return None;
    }
    let (s, c) = exedra_math::Real::sin_cos(b);
    let sign = if at_end { -1. } else { 1. };
    let [x, y]: [f64; 2] = std::array::from_fn(|i| s * cosine[i] + sign * c * sine[i]);
    let length = x.hypot(y);
    if !length.is_normal() {
        return None;
    }
    Some((
        [x / length, y / length],
        Some(2. * s * sine[0].hypot(sine[1])),
    ))
}

fn select(curves: &[TrimCurve], uses: &[Coedge], fraction: f64) -> Vec<bool> {
    let mut selected = vec![false; curves.len()];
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
            match (a, b) {
                (Some(_), None) => selected[i] = true,
                (None, Some(_)) => selected[j] = true,
                (Some(a), Some(b)) if a != b => selected[if a < b { i } else { j }] = true,
                _ => {}
            }
        }
    }
    selected
}

// The two ends share origin + cosine*cos(half). Keep that sum and
// the sine coefficient fixed. Require exact endpoint reproduction.
fn inset(curve: &TrimCurve, fraction: f64) -> Option<TrimCurve> {
    let TrimCurve::Harmonic {
        mut origin,
        mut cosine,
        sine,
        linear,
        range,
    } = *curve
    else {
        return None;
    };
    let c = exedra_math::Real::sin_cos(range.bounds()[1]).1;
    for i in 0..2 {
        let mid = origin[i] + cosine[i] * c;
        cosine[i] *= 1. - fraction;
        origin[i] = mid - cosine[i] * c;
    }
    let candidate = TrimCurve::Harmonic {
        origin,
        cosine,
        sine,
        linear,
        range,
    };
    for t in [0., 1.] {
        if candidate.evaluate(t)? != curve.evaluate(t)? {
            return None;
        }
    }
    (candidate != *curve).then_some(candidate)
}

pub(super) fn run(
    source: InspectedBoundary,
    policy: &BoundaryValidationPolicy,
    fraction: f64,
    check: impl FnOnce(&InspectedBoundary) -> Value,
) -> Value {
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
        let selected = select(&chart.curves, uses, fraction);
        for (i, curve) in chart.curves.iter_mut().enumerate() {
            if !selected[i] {
                continue;
            }
            let edge = &parts.edges[uses[i].edge.index()];
            let Some(candidate) = inset(curve, fraction) else {
                return json!({"fraction":fraction,"status":"refused","code":"endpoint","face":face.role,"edge":edge.role});
            };
            let bound = edge
                .regular()
                .and_then(|(c, r)| candidate.correspondence_bound(&face.surface, c, r));
            if !bound.is_some_and(|g| g <= policy.max_gap) {
                return json!({"fraction":fraction,"status":"refused","code":"gap","face":face.role,"edge":edge.role,"bound_m":bound});
            }
            edits.push(json!({"face":face.role,"edge":edge.role,"occurrence":i,"bound_m":bound}));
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
            assert_eq!(select(&curves, &uses, 0.001), [true, false]);
            curves[1] = line(-length);
            assert_eq!(select(&curves, &uses, 0.001), [false, false]);
            curves[1] = line(length);
            curves.reverse();
            for co in &mut uses {
                co.reversed = true;
            }
            assert_eq!(select(&curves, &uses, 0.001), [false, true]);
        }
        let stationary = TrimCurve::Line {
            start: [x, y],
            end: [x, y],
        };
        assert!(ray(&stationary, false).is_none());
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
        assert_eq!(select(&curves, &uses, 0.001), [false, true]);
        let short = &curves[1];
        let candidate = inset(short, 0.001).unwrap();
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
        assert_eq!(select(&curves, &uses, 0.001), [true, false]);
        uses[0].reversed = false;
        assert_eq!(select(&curves, &uses, 0.001), [false, false]);
    }
}
