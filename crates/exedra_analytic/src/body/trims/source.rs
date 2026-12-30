// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Source binding shared by ordered rims and general spline projections.

use super::{Curve, ParameterRange, Surface, TrimCurve};
use crate::geometry::{Nurbs, SourceBudget};
use alloc::{borrow::Cow, boxed::Box};

#[derive(Clone, Debug, PartialEq)]
pub(super) struct ProjectionSource {
    // All chart queries use this spline. The original ends bind an
    // adjusted chart to its edge without retaining another control net.
    pub(super) spline: Nurbs,
    original_ends: Option<Box<[[f64; 3]; 2]>>,
    pub(super) range: ParameterRange,
    pub(super) gap: f64,
    pub(super) target: f64,
}

impl ProjectionSource {
    pub(super) fn new(
        curve: Cow<'_, Curve>,
        range: ParameterRange,
        gap: f64,
        target: f64,
    ) -> Option<Self> {
        // An adjusted chart already owns the replacement controls,
        // knots and weights. Copy only for a borrowed spatial edge.
        let Curve::Nurbs(spline) = curve.into_owned() else {
            return None;
        };
        Some(Self {
            spline,
            original_ends: None,
            range,
            gap,
            target,
        })
    }

    pub(super) fn chart_vertices(&self) -> Option<[[f64; 3]; 2]> {
        self.original_ends.as_ref()?;
        let p = self.spline.curve().points();
        Some([p[0], p[p.len() - 1]])
    }

    pub(super) fn matches_source(&self, n: &Nurbs) -> bool {
        let Some(ends) = self.original_ends.as_deref() else {
            return &self.spline == n;
        };
        let (a, b) = (self.spline.curve(), n.curve());
        let last = a.points().len() - 1;
        a.order() == b.order()
            && a.knots() == b.knots()
            && a.weights() == b.weights()
            && a.points().len() == b.points().len()
            && [b.points()[0], b.points()[last]] == *ends
            && a.points()[1..last] == b.points()[1..last]
    }
}

// For fixed positive weights, moving both clamped ends moves every
// point by at most the larger displacement. Reserve that amount before
// rebuilding the entire projection and its derivative bounds.
pub(super) fn anchored(
    surface: &Surface,
    curve: &Curve,
    range: ParameterRange,
    vertices: [[f64; 3]; 2],
    max_gap: f64,
    project: impl FnOnce(&Surface, Cow<'_, Curve>, ParameterRange, f64) -> Option<TrimCurve>,
) -> Option<TrimCurve> {
    use exedra_curves::{NurbsCurve, enclosure::PointEnclosure};
    let Curve::Nurbs(n) = curve else {
        return None;
    };
    let c = n.curve();
    let [lo, hi] = c.domain();
    if range.bounds() != [lo, hi]
        || c.knots()[0] != lo
        || c.knots().last() != Some(&hi)
        || c.points().len() < 2
        || !max_gap.is_finite()
        || max_gap < 0.
    {
        return None;
    }
    let last = c.points().len() - 1;
    let ends = [c.points()[0], c.points()[last]];
    if ends == vertices {
        let trim = project(surface, Cow::Borrowed(curve), range, max_gap)?;
        return (trim.correspondence_bound(surface, curve, range)? <= max_gap).then_some(trim);
    }
    let mut movement = 0_f64;
    for (p, q) in ends.into_iter().zip(vertices) {
        movement = movement.max(PointEnclosure::point(p).ok()?.distance_bounds(q).ok()?[1]);
    }
    let remaining = (max_gap - movement).next_down();
    if remaining <= 0. {
        return None;
    }
    SourceBudget::default().admit_controls(c.points().len())?;
    let mut controls = c.points().to_vec();
    controls[0] = vertices[0];
    controls[last] = vertices[1];
    let chart = Curve::nurbs(
        NurbsCurve::new(
            c.order(),
            c.knots().to_vec(),
            controls,
            c.weights().map(<[f64]>::to_vec),
        )
        .ok()?,
    )
    .ok()?;
    let mut trim = project(surface, Cow::Owned(chart), range, remaining)?;
    let source = match &mut trim {
        TrimCurve::ProjectedRim { rim, .. } => &mut rim.source,
        TrimCurve::ProjectedSpline { projection, .. } => &mut projection.source,
        _ => return None,
    };
    source.original_ends = Some(Box::new(ends));
    source.target = max_gap;
    source.gap = (source.gap + movement).next_up();
    (trim.correspondence_bound(surface, curve, range)? <= max_gap).then_some(trim)
}
