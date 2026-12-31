// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Decode the explicit knot representation before imposing edge semantics.

use super::*;
use crate::Value;
use exedra_analytic::geometry::NurbsCurve;

pub(super) const KNOTS: &str = "B_SPLINE_CURVE_WITH_KNOTS";
const BASE: &str = "B_SPLINE_CURVE";
const RATIONAL: &str = "RATIONAL_B_SPLINE_CURVE";

mod surface;

fn is_knot_type(v: Value<'_>) -> bool {
    matches!(
        v.text(),
        ".UNSPECIFIED." | ".UNIFORM_KNOTS." | ".QUASI_UNIFORM_KNOTS." | ".PIECEWISE_BEZIER_KNOTS."
    )
}

impl<'a> Entity<'a> {
    pub(super) fn revolution(
        self,
        unit: f64,
        work: &mut usize,
    ) -> Result<exedra_analytic::geometry::NurbsSurface> {
        let axis = self.follow("SURFACE_OF_REVOLUTION", 2)?;
        let origin = axis
            .follow("AXIS1_PLACEMENT", 1)?
            .coordinates("CARTESIAN_POINT")?;
        let dir = axis
            .follow("AXIS1_PLACEMENT", 2)?
            .coordinates("DIRECTION")?;
        let profile =
            self.follow("SURFACE_OF_REVOLUTION", 1)?
                .read_spline([unit; 3], true, Some(work))?;
        let count = profile.points().len().saturating_mul(9);
        for order in [3, profile.order()] {
            charge(self, work, count, order)?;
        }
        exedra_analytic::geometry::NurbsSurface::revolution(&profile, scale(origin, unit), dir)
            .ok_or_else(|| {
                self.problem(Problem::Expected(
                    "finite spline revolution about a nonzero axis",
                ))
            })
    }

    fn spline_list(self, value: Value<'_>) -> Result<()> {
        if value.kind() != Kind::List {
            return Err(self.problem(Problem::Expected("spline list")));
        }
        Ok(())
    }

    fn spline_number(self, v: Value<'_>) -> Result<f64> {
        v.text()
            .parse::<f64>()
            .ok()
            .filter(|v| v.is_finite())
            .ok_or_else(|| self.problem(Problem::Expected("finite spline number")))
    }

    fn spline_order(self, degree: Value<'_>) -> Result<u32> {
        degree
            .text()
            .parse::<u32>()
            .ok()
            .and_then(|d| d.checked_add(1))
            .filter(|&n| n >= 2)
            .ok_or_else(|| self.problem(Problem::Expected("positive spline degree")))
    }

    fn expanded_knots(
        self,
        mult: Value<'_>,
        values: Value<'_>,
        count: usize,
        order: u32,
    ) -> Result<Vec<f64>> {
        let invalid = |reason| self.problem(Problem::Expected(reason));
        self.spline_list(mult)?;
        self.spline_list(values)?;
        let distinct = values.children().len();
        if distinct < 2 || mult.children().len() != distinct {
            return Err(invalid("paired knots and multiplicities"));
        }
        // Allocation is derived from the indexed list, never a file-supplied
        // multiplicity. Bound each run before expanding it.
        let expected = count
            .checked_add(order as usize)
            .ok_or_else(|| invalid("bounded spline size"))?;
        let mut expanded = Vec::with_capacity(expected);
        for (i, (m, t)) in mult.children().zip(values.children()).enumerate() {
            let t = self.spline_number(t)?;
            if expanded.last().is_some_and(|&last| last >= t) {
                return Err(invalid("strictly increasing knots"));
            }
            let limit = order as usize - usize::from(i > 0 && i + 1 < distinct);
            let run = m
                .text()
                .parse::<usize>()
                .ok()
                .filter(|&n| n > 0 && n <= limit && n <= expected - expanded.len())
                .ok_or_else(|| invalid("bounded positive knot multiplicity"))?;
            expanded.extend(core::iter::repeat_n(t, run));
        }
        if expanded.len() != expected {
            return Err(invalid("knot count equal to controls plus order"));
        }
        Ok(expanded)
    }

    /// Read a 2D or 3D B-spline with explicit knots in its source coordinates.
    ///
    /// This decodes a curve entity independently of edge use, placement or
    /// representation context. Control points retain file units, including
    /// mixed parameter units for 2D curves. The degree, knot domain, knot
    /// multiplicities and optional positive rational weights are preserved.
    /// Use the returned curve's `domain()` and `view().evaluate(t)`. No claim
    /// about closure, simplicity or correspondence to an edge is inferred
    /// from STEP's descriptive flags.
    ///
    /// # Errors
    /// Returns a source-specific error for malformed or unsupported components,
    /// control dimensions other than `N = 2` or `3`, unresolved points or
    /// numbers outside the native curve's representable range.
    pub fn spline_curve<const N: usize>(self) -> Result<NurbsCurve<N>> {
        self.read_spline([1.; N], true, None)
    }

    // Simple entities flatten inherited fields. Complex entities store
    // each set of fields on its declaring component.
    fn spline_fields(self) -> Result<(&'static str, usize, usize, Option<Value<'a>>)> {
        let invalid = |reason| self.problem(Problem::Expected(reason));
        let knots = self.find(KNOTS)?.ok_or_else(|| invalid(KNOTS))?;
        Ok(if self.components().len() == 1 {
            if knots.children().len() != 9 || self.arg(KNOTS, 0)?.kind() != Kind::String {
                return Err(invalid("named B-spline with explicit knots"));
            }
            (KNOTS, 1, 6, None)
        } else {
            // Never discard a weight component or silently interpret a
            // different complex subtype as a non-rational spline.
            let weights = self.find(RATIONAL)?;
            if self.components().len() != 6 + usize::from(weights.is_some())
                || knots.children().len() != 3
                || self.find(BASE)?.is_none_or(|c| c.children().len() != 5)
                || self
                    .find("REPRESENTATION_ITEM")?
                    .is_none_or(|v| v.children().len() != 1)
                || self.arg("REPRESENTATION_ITEM", 0)?.kind() != Kind::String
                || weights.is_some_and(|v| v.children().len() != 1)
            {
                return Err(invalid("complete B-spline components"));
            }
            for name in ["BOUNDED_CURVE", "CURVE", "GEOMETRIC_REPRESENTATION_ITEM"] {
                if self.find(name)?.is_none_or(|v| v.children().len() != 0) {
                    return Err(invalid(name));
                }
            }
            (BASE, 0, 0, weights.map(|v| v.children().next().unwrap()))
        })
    }

    pub(super) fn read_spline<const N: usize>(
        self,
        unit: [f64; N],
        forward: bool,
        work: Option<&mut usize>,
    ) -> Result<NurbsCurve<N>> {
        let invalid = |reason| self.problem(Problem::Expected(reason));
        if !matches!(N, 2 | 3) {
            return Err(invalid("two or three spline coordinates"));
        }
        let (base, offset, knot_offset, weights) = self.spline_fields()?;
        let order = self.spline_order(self.arg(base, offset)?)?;
        let controls = self.arg(base, offset + 1)?;
        self.spline_list(controls)?;
        let count = controls.children().len();
        if count < order as usize {
            return Err(invalid("at least degree + 1 control points"));
        }
        if !matches!(
            self.arg(base, offset + 2)?.text(),
            ".UNSPECIFIED."
                | ".POLYLINE_FORM."
                | ".CIRCULAR_ARC."
                | ".ELLIPTIC_ARC."
                | ".PARABOLIC_ARC."
                | ".HYPERBOLIC_ARC."
        ) || !is_knot_type(self.arg(KNOTS, knot_offset + 2)?)
        {
            return Err(invalid("spline form and knot type"));
        }
        for index in [offset + 3, offset + 4] {
            if !matches!(self.arg(base, index)?.text(), ".T." | ".F." | ".U.") {
                return Err(invalid("logical spline flags"));
            }
        }
        if let Some(remaining) = work {
            charge(self, remaining, count, order)?;
        }
        let mut expanded = self.expanded_knots(
            self.arg(KNOTS, knot_offset)?,
            self.arg(KNOTS, knot_offset + 1)?,
            count,
            order,
        )?;
        let mut weights = weights
            .map(|v| {
                self.spline_list(v)?;
                if v.children().len() != count {
                    return Err(invalid("one weight per control point"));
                }
                v.children()
                    .map(|w| {
                        let value = self.spline_number(w)?;
                        if value <= 0. {
                            return Err(invalid("positive spline weights"));
                        }
                        Ok(value)
                    })
                    .collect::<Result<Vec<_>>>()
            })
            .transpose()?;
        let mut points = Vec::with_capacity(count);
        for p in controls.children() {
            let value = self.resolve(p)?.coordinates::<N>("CARTESIAN_POINT")?;
            points.push(core::array::from_fn(|i| value[i] * unit[i]));
        }
        if !forward {
            // t -> -t is exact even when the knot vector has a large offset.
            // Reflecting about the midpoint can round distinct knots together.
            expanded.reverse();
            for t in &mut expanded {
                *t = -*t;
            }
            points.reverse();
            if let Some(w) = &mut weights {
                w.reverse();
            }
        }
        NurbsCurve::new(order, expanded, points, weights)
            .map_err(|_| invalid("representable spline with a nonempty domain"))
    }
}

// A closed edge may start away from the first control. Search only when
// the original clamped ends coincide and fail the vertex check. A failed
// proposal leaves the original curve for the ordinary endpoint diagnostic.
pub(super) fn align_seam(
    source: Entity<'_>,
    curve: NurbsCurve,
    vertex: [f64; 3],
    gap: f64,
    work: &mut usize,
) -> Result<NurbsCurve> {
    const SPLITS: u32 = 64;
    let [lo, hi] = curve.domain();
    let first = curve.points()[0];
    if curve.knots()[0] != lo
        || curve.knots().last() != Some(&hi)
        || curve.points().last() != Some(&first)
        || exedra_math::norm(sub(first, vertex)) <= gap
        || !vertex.iter().all(|x| x.is_finite())
        || lo.abs().max(hi.abs()) > f64::MAX / 2.
    {
        return Ok(curve);
    }
    charge(
        source,
        work,
        curve.points().len().saturating_add(SPLITS as usize),
        curve.order(),
    )?;
    let prepared = curve.view().prepare();
    // Require a single run of nearby spans and one strictly advancing
    // coordinate across their control polygons. Do not choose a branch
    // of a self-intersection just because it sorts first.
    let mut last = None;
    let mut increasing = [true; 3];
    let mut decreasing = [true; 3];
    for i in 0..prepared.spans() {
        if prepared
            .span_distance_lower(i, vertex)
            .is_some_and(|d| d > gap)
        {
            continue;
        }
        if last.is_some_and(|j| i != j + 1) {
            return Ok(curve);
        }
        last = Some(i);
        for pair in prepared.span_controls(i).unwrap().windows(2) {
            let [a, b] = [pair[0].point(), pair[1].point()];
            for k in 0..3 {
                increasing[k] &= a[k] < b[k];
                decreasing[k] &= a[k] > b[k];
            }
        }
    }
    if last.is_none() || !increasing.into_iter().chain(decreasing).any(|v| v) {
        return Ok(curve);
    }
    let best = prepared.closest(vertex, gap * 1e-6, SPLITS);
    if best.certain
        && best.distance <= gap
        && let Some(moved) = curve.with_seam(best.parameter)
        && exedra_math::norm(sub(moved.points()[0], vertex)) <= gap
    {
        return Ok(moved);
    }
    Ok(curve)
}

// A degree-sensitive work limit for body construction. Bound each retained
// curve and each projected or explicit trim, even on repeated edge uses.
pub(super) fn charge(
    entity: Entity<'_>,
    remaining: &mut usize,
    count: usize,
    order: u32,
) -> Result<()> {
    *remaining = count
        .checked_mul(order as usize)
        .and_then(|n| n.checked_mul(order as usize))
        .and_then(|c| remaining.checked_sub(c))
        .ok_or_else(|| entity.problem(Problem::Expected("spline work within budget")))?;
    Ok(())
}

impl Entity<'_> {
    pub(super) fn spline_pcurve(
        self,
        units: [f64; 2],
        same: bool,
        work: &mut usize,
    ) -> Result<TrimCurve> {
        let curve = self.read_spline(units, same, Some(work))?;
        let [lo, hi] = curve.domain();
        let range = ParameterRange::new(lo, hi)
            .map_err(|_| self.problem(Problem::Expected("spline pcurve interval")))?;
        Ok(TrimCurve::Nurbs { curve, range })
    }
}

impl Chart<'_> {
    pub(super) fn spline_trim(
        self,
        project: impl FnOnce() -> Result<TrimCurve>,
        source: Entity<'_>,
        n: &exedra_analytic::geometry::Nurbs,
        same: bool,
        unit: f64,
        work: &mut usize,
    ) -> Result<TrimCurve> {
        Ok(match self {
            Self::Projected => {
                let c = n.curve();
                charge(source, work, c.points().len(), c.order())?;
                project()?
            }
            Self::Explicit(p) => p.spline_pcurve([unit; 2], same, work)?,
            Self::Seam(..) => {
                return Err(source.problem(Problem::Expected("non-seam planar pcurve")));
            }
        })
    }
}

#[test]
fn explicit_parameter_curve_matches_a_reversed_nonuniform_edge_in_metres() {
    use crate::{Document, Limits};
    let text = crate::tests::file(
        "
#1=CARTESIAN_POINT('',(0.,2.,0.)); #2=CARTESIAN_POINT('',(3.,4.,0.));
#3=CARTESIAN_POINT('',(5.,-1.,0.)); #4=CARTESIAN_POINT('',(6.,-2.,0.));
#5=CARTESIAN_POINT('',(0.,2.)); #6=CARTESIAN_POINT('',(3.,4.));
#7=CARTESIAN_POINT('',(5.,-1.)); #8=CARTESIAN_POINT('',(6.,-2.));
#9=B_SPLINE_CURVE_WITH_KNOTS('',2,(#1,#2,#3,#4),.UNSPECIFIED.,.F.,.U.,
 (3,1,3),(-3.,-1.,4.),.UNSPECIFIED.);
#10=B_SPLINE_CURVE_WITH_KNOTS('',2,(#5,#6,#7,#8),.UNSPECIFIED.,.F.,.U.,
 (3,1,3),(-3.,-1.,4.),.UNSPECIFIED.);",
    );
    let surface = Surface::plane(exedra_math::Placement3::IDENTITY).unwrap();
    for (s, valid) in [
        (text.clone(), true),
        (text.replace("(3.,4.)", "(3.,4.5)"), false),
        (text.replacen("(-3.,-1.,4.)", "(-3.,1.,4.)", 1), false),
    ] {
        let doc = Document::parse(&s, &Limits::default()).unwrap();
        let src = doc.entity(9).unwrap();
        let mut budget = 72;
        let curve = Curve::nurbs(
            src.read_spline([0.001; 3], false, Some(&mut budget))
                .unwrap(),
        )
        .unwrap();
        let Curve::Nurbs(n) = &curve else {
            unreachable!()
        };
        assert_eq!(n.domain().bounds(), [-4., 3.]);
        let trim = Chart::Explicit(doc.entity(10).unwrap())
            .spline_trim(
                || panic!("explicit curve must not be projected"),
                src,
                n,
                false,
                0.001,
                &mut budget,
            )
            .unwrap();
        assert_eq!(budget, 0);
        assert_eq!(
            trim.correspondence_bound(&surface, &curve, n.domain())
                .is_some_and(|gap| gap < 1e-9),
            valid
        );
    }
}

#[test]
fn only_a_direct_closed_edge_can_move_its_seam() {
    use crate::{Document, Limits};
    let text = crate::tests::file(
        "
#1=CARTESIAN_POINT('',(0.,0.,0.)); #2=CARTESIAN_POINT('',(2.,0.,0.));
#3=CARTESIAN_POINT('',(0.,2.,0.)); #4=CARTESIAN_POINT('',(0.5,0.,0.));
#5=B_SPLINE_CURVE_WITH_KNOTS('',1,(#1,#2,#3,#1),.UNSPECIFIED.,.T.,.F.,
 (2,1,1,2),(0.,1.,2.,3.),.UNSPECIFIED.);
#6=VERTEX_POINT('',#4); #7=VERTEX_POINT('',#4);
#8=EDGE_CURVE('',#6,#6,#5,.T.); #9=EDGE_CURVE('',#6,#7,#5,.T.);",
    );
    let doc = Document::parse(&text, &Limits::default()).unwrap();
    let source = doc.entity(5).unwrap();
    let read = |id, forward, direct, work| {
        let mut reader = Reader {
            unit: 1.,
            max_gap: 1e-8,
            spline_work: work,
            ..Reader::default()
        };
        let edge = reader.edge(doc.entity(id).unwrap(), source, forward, direct)?;
        Ok::<_, DataError>(reader.parts.edges.swap_remove(edge.index()))
    };
    for forward in [false, true] {
        let edge = read(8, forward, true, 1000).unwrap();
        assert_eq!(edge.start, edge.end);
        assert_eq!(edge.role, 8);
        let (c, r) = edge.regular().unwrap();
        let [a, b] = r.bounds();
        for t in [a, b] {
            assert_eq!(c.evaluate(t).unwrap().point, [0.5, 0., 0.]);
        }
        let x = c.evaluate(a + 0.125).unwrap().point[0];
        assert_eq!(x, if forward { 0.75 } else { 0.25 });
    }
    for (id, direct) in [(8, false), (9, true)] {
        let edge = read(id, true, direct, 16).unwrap();
        assert_eq!(edge.regular().unwrap().1.bounds(), [0., 3.]);
    }
    assert!(read(8, true, true, 16).is_err());
    // Two disjoint parameter intervals pass through the requested point.
    let crossing = NurbsCurve::new(
        2,
        alloc::vec![0., 0., 1., 2., 3., 4., 4.],
        alloc::vec![[0.; 3], [1., 1., 0.], [0., 1., 0.], [1., 0., 0.], [0.; 3]],
        None,
    )
    .unwrap();
    let retained = align_seam(source, crossing.clone(), [0.5, 0.5, 0.], 1e-8, &mut 1000).unwrap();
    assert_eq!(retained, crossing);
}
