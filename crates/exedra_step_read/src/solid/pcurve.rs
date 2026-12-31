// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Resolve each coedge's chart independently of the shared 3D edge.

use super::*;
use core::f64::consts::TAU;

#[derive(Clone, Copy)]
pub(super) enum Chart<'a> {
    Projected,
    Explicit(Entity<'a>),
    Seam(Entity<'a>, Entity<'a>),
}

impl<'a> Entity<'a> {
    pub(super) fn require_radians(self) -> Result<()> {
        let mut found = false;
        for v in self.arg("GLOBAL_UNIT_ASSIGNED_CONTEXT", 0)?.children() {
            let e = self.resolve(v)?;
            if e.find("PLANE_ANGLE_UNIT")?.is_some() {
                if found
                    || e.arg("SI_UNIT", 0)?.text() != "$"
                    || e.arg("SI_UNIT", 1)?.text() != ".RADIAN."
                {
                    return Err(e.problem(Problem::Expected("one radian unit")));
                }
                found = true;
            }
        }
        if !found {
            return Err(self.problem(Problem::Expected("radian unit")));
        }
        Ok(())
    }

    fn segment(self, units: [f64; 2], same: bool, work: &mut usize) -> Result<[[f64; 2]; 2]> {
        let c = self.read_spline(units, same, Some(work))?;
        if c.weights().is_some_and(|w| w[0] != w[1]) {
            return Err(self.problem(Problem::Expected("affine pcurve")));
        }
        c.points()
            .try_into()
            .map_err(|_| self.problem(Problem::Expected("two linear pcurve controls")))
    }

    pub(super) fn sphere_meridian(self, same: bool, work: &mut usize) -> Result<TrimCurve> {
        use core::f64::consts::FRAC_PI_2;
        let [mut start, mut end] = self.segment([1.; 2], same, work)?;
        for p in [&mut start, &mut end] {
            if (p[1].abs() - FRAC_PI_2).abs() <= 1e-12 {
                p[1] = p[1].signum() * FRAC_PI_2;
            }
        }
        if start[0] != end[0] || start[1] == end[1] || start[1].abs().max(end[1].abs()) > FRAC_PI_2
        {
            return Err(self.problem(Problem::Expected("spherical meridian")));
        }
        Ok(TrimCurve::Line { start, end })
    }

    fn cylinder_segment(
        self,
        unit: f64,
        same: bool,
        mut ends: [[f64; 2]; 2],
        fixed: usize,
        work: &mut usize,
    ) -> Result<(TrimCurve, f64)> {
        let spline = self.read_spline([1., unit], same, Some(work))?;
        let points = spline.points();
        let (a, b) = (points[0], points[points.len() - 1]);
        let moving = 1 - fixed;
        let [lo, hi] = ends.map(|p| p[moving]);
        let (x, y) = (a[moving], b[moving]);
        let shift = if moving == 0 {
            let delta = x.midpoint(y) - lo.midpoint(hi);
            f64::from(round::nearest_copy(delta)) * TAU
        } else {
            0.
        };
        let invalid = || self.problem(Problem::Expected("directed cylinder segment"));
        // Interior multiplicities are below the order by construction.
        // Ordered controls and positive weights traverse the moving
        // coordinate once. The convex hull bounds drift on the other.
        let knots = spline.knots();
        if a[fixed] != b[fixed]
            || spline.domain() != [knots[0], knots[knots.len() - 1]]
            || !points
                .windows(2)
                .all(|w| (hi - lo) * (w[1][moving] - w[0][moving]) > 0.)
        {
            return Err(invalid());
        }
        let drift = points
            .iter()
            .map(|p| (p[fixed] - a[fixed]).abs())
            .fold(0., f64::max);
        for p in &mut ends {
            p[fixed] = a[fixed];
            p[moving] = (p[moving] + shift).clamp(x.min(y), x.max(y));
        }
        if ends[0] == ends[1] {
            return Err(invalid());
        }
        Ok((
            TrimCurve::Line {
                start: ends[0],
                end: ends[1],
            },
            drift,
        ))
    }

    // A finite linear pcurve can extend beyond either edge vertex.
    // Keep the authored offset and direction and restrict the projection
    // to the curve domain. Body validation checks the whole 3D correspondence.
    fn planar_line(
        self,
        unit: f64,
        same: bool,
        ends: [[f64; 2]; 2],
        work: &mut usize,
    ) -> Result<TrimCurve> {
        let (origin, dir, extent) = if self.find(spline::KNOTS)?.is_some() {
            let [[x, y], [u, v]] = self.segment([unit; 2], same, work)?;
            let delta = [u - x, v - y, 0.];
            let dir = normalize(delta).ok_or_else(|| self.problem(Problem::Axes))?;
            ([x, y, 0.], dir, Some(exedra_math::norm(delta)))
        } else {
            let (origin, dir) = self.line::<2>(unit, same)?;
            (origin, dir, None)
        };
        let [a, b] = ends.map(|[u, v]| {
            let t = dot(sub([u, v, 0.], origin), dir);
            extent.map_or(t, |length| t.clamp(0., length))
        });
        if a >= b {
            return Err(self.problem(Problem::Expected("forward chart line")));
        }
        let [start, end] = [a, b].map(|t| {
            let [u, v, _] = add(origin, scale(dir, t));
            [u, v]
        });
        Ok(TrimCurve::Line { start, end })
    }

    pub(super) fn edge_geometry(self, support: Self) -> Result<(Self, Chart<'a>)> {
        let kind = if self.find("SEAM_CURVE")?.is_some() {
            "SEAM_CURVE"
        } else if self.find("SURFACE_CURVE")?.is_some() {
            "SURFACE_CURVE"
        } else {
            return Ok((self, Chart::Projected));
        };
        let curve = self.follow(kind, 1)?;
        let associated = self.arg(kind, 2)?;
        if associated.kind() != Kind::List
            || associated.children().len() != 2
            || !matches!(
                self.arg(kind, 3)?.text(),
                ".CURVE_3D." | ".PCURVE_S1." | ".PCURVE_S2."
            )
        {
            return Err(self.problem(Problem::Expected("two pcurves")));
        }
        let mut charts = associated.children().map(|item| {
            let p = self.resolve(item)?;
            if p.follow("PCURVE", 1)?.number() != support.number() {
                return Ok(None);
            }
            p.follow("PCURVE", 2)?
                .single("DEFINITIONAL_REPRESENTATION", 1)
                .map(Some)
        });
        let chart = match (kind, charts.next().unwrap()?, charts.next().unwrap()?) {
            ("SEAM_CURVE", Some(a), Some(b)) => Chart::Seam(a, b),
            ("SURFACE_CURVE", Some(p), None) | ("SURFACE_CURVE", None, Some(p)) => {
                Chart::Explicit(p)
            }
            _ => return Err(self.problem(Problem::Expected("matching face pcurves"))),
        };
        Ok((curve, chart))
    }
}

// A closed chain of equal-angle rational quadratic spans is another
// encoding of a complete circle or ellipse. Verify its whole control polygon, not
// just points sampled on the trimmed interval. Its phase is independent
// of the 3D edge and rational parameters do not advance at unit speed.
fn conic_chart(
    spline: &exedra_analytic::geometry::NurbsCurve<2>,
    origin: [f64; 2],
    cosine: [f64; 2],
    sine: [f64; 2],
    gap: f64,
) -> Option<()> {
    let points = spline.points();
    let weights = spline.weights()?;
    let spans = (points.len() - 1) / 2;
    if spline.order() != 3 || spans < 3 || points.len() != 2 * spans + 1 {
        return None;
    }
    // Each join, including the active domain ends, must interpolate its
    // control. End knots outside the active domain need not be clamped.
    let knots = spline.knots();
    for i in 0..=spans {
        if knots[2 * i + 1] != knots[2 * i + 2] {
            return None;
        }
    }
    let [x, y] = cosine;
    let [u, v] = sine;
    let [dx, dy] = [points[0][0] - origin[0], points[0][1] - origin[1]];
    let det = x * v - y * u;
    let [c, s, _] = normalize([(dx * v - dy * u) / det, (dy * x - dx * y) / det, 0.])?;
    let half = TAU / (2 * spans) as f64;
    let (sin_half, middle) = exedra_math::Real::sin_cos(half);
    let radius = exedra_math::norm([x, y, 0.]).max(exedra_math::norm([u, v, 0.]));
    // Each ideal middle weight is at least one half. Keep the perturbed
    // denominator away from zero and reserve the model-space residual
    // of the projected trim before comparing the two rational blends.
    // Also keep the perturbation small compared to a span on the
    // short axis, even for a very flat ellipse or a loose policy.
    let short = det.abs() / (2. * radius);
    let allowance = (short * sin_half).min(gap) * 0.125;
    for (i, (&point, &weight)) in points.iter().zip(weights).enumerate() {
        let w = if i % 2 == 0 { 1. } else { middle };
        let (sin, cos) = exedra_math::Real::sin_cos(i as f64 * half);
        let a = (c * cos - s * sin) / w;
        let b = (s * cos + c * sin) / w;
        let delta = [
            origin[0] + a * x + b * u - point[0],
            origin[1] + a * y + b * v - point[1],
            0.,
        ];
        let error = exedra_math::norm(delta) + 4. * radius * (weight / weights[0] / w - 1.).abs();
        if !error.is_finite() || error > allowance {
            return None;
        }
    }
    Some(())
}

// The supporting pcurve may continue beyond either end of the ellipse.
// A strictly monotone azimuth spanning less than one turn identifies at
// most one parameter for each vertex. Keep the original knots and poles.
// Body admission still checks the lifted residual over the entire interval.
fn restrict_azimuth(
    source: Entity<'_>,
    trim: &mut TrimCurve,
    angles: [f64; 2],
    work: &mut usize,
) -> Result<()> {
    let TrimCurve::Nurbs { curve, range } = trim else {
        return Ok(());
    };
    let order = curve.order();
    let points = curve.points();
    let [lo, hi] = curve.domain();
    if order < 3
        || order as usize != points.len()
        || curve.weights().is_some()
        || !curve.knots()[..points.len()].iter().all(|&t| t == lo)
        || !curve.knots()[points.len()..].iter().all(|&t| t == hi)
    {
        return Ok(());
    }
    let start = points[0][0];
    let end = points[points.len() - 1][0];
    let increasing = start < end;
    // Keep an authored endpoint when the inferred angle only differs at
    // frame precision. Replacing it can open an exactly joined chart.
    let slack = 8. * exedra_analytic::geometry::FRAME_TOLERANCE;
    if (end - start).abs() >= TAU - 2. * slack
        || !points.windows(2).all(|p| {
            if increasing {
                p[0][0] < p[1][0]
            } else {
                p[0][0] > p[1][0]
            }
        })
    {
        return Ok(());
    }
    let mid = start.midpoint(end);
    let targets = angles.map(|u| u + TAU * f64::from(round::nearest_copy(mid - u)));
    let mut limits = [lo, hi];
    let mut scratch = Vec::new();
    for (i, target) in targets.into_iter().enumerate() {
        if (target - [start, end][i]).abs() <= slack
            || target <= start.min(end)
            || target >= start.max(end)
        {
            continue;
        }
        // Bisect in normalized span coordinates. Reuse scalar de Casteljau
        // storage for both roots, including orders above the stack capacity.
        const STEPS: usize = 54;
        spline::charge(source, work, STEPS, order)?;
        let (mut a, mut b) = (0_f64, 1_f64);
        for _ in 0..STEPS {
            let m = a.midpoint(b);
            scratch.clear();
            scratch.extend(points.iter().map(|p| p[0]));
            for n in (1..points.len()).rev() {
                for j in 0..n {
                    scratch[j] = (1. - m) * scratch[j] + m * scratch[j + 1];
                }
            }
            if (scratch[0] < target) == increasing {
                a = m;
            } else {
                b = m;
            }
        }
        limits[i] = range
            .at(a.midpoint(b))
            .ok_or_else(|| source.problem(Problem::NonFinite))?;
    }
    if let Ok(interval) = ParameterRange::new(limits[0], limits[1]) {
        *range = interval;
    }
    Ok(())
}

impl Chart<'_> {
    pub(super) fn trim(
        self,
        reader: &mut Reader,
        surface: &Surface,
        edge: EdgeId,
        same: bool,
        projected: TrimCurve,
    ) -> Result<TrimCurve> {
        let chart = match self {
            Self::Projected => return Ok(projected),
            Self::Explicit(p) | Self::Seam(p, _) => p,
        };
        let invalid = || chart.problem(Problem::Expected("compatible face pcurve"));
        let (curve, range) = reader.parts.edges[edge.index()].regular().unwrap();
        match (self, surface, curve, projected) {
            (
                Self::Explicit(_),
                Surface::Sphere(_),
                Curve::Circle(_),
                TrimCurve::Line { mut start, mut end },
            ) => {
                let ([_, v, _], [du, dv, _]) = chart.line::<2>(1., same)?;
                if dv != 0.
                    || (end[0] - start[0]) * du <= 0.
                    || v.abs() > core::f64::consts::FRAC_PI_2
                {
                    return Err(invalid());
                }
                start[1] = v;
                end[1] = v;
                Ok(TrimCurve::Line { start, end })
            }

            (Self::Explicit(_), Surface::Cylinder(_), Curve::Ellipse(_), _)
                if chart.find(spline::KNOTS)?.is_some() =>
            {
                let mut trim =
                    chart.spline_pcurve([1., reader.unit], same, &mut reader.spline_work)?;
                let e = &reader.parts.edges[edge.index()];
                if let [Some(a), Some(b)] =
                    [e.start, e.end].map(|v| surface.parameters(reader.parts.vertices[v.index()]))
                {
                    restrict_azimuth(chart, &mut trim, [a[0], b[0]], &mut reader.spline_work)?;
                }
                Ok(trim)
            }

            (
                Self::Explicit(_),
                Surface::Plane(_),
                Curve::Line(_),
                TrimCurve::Line { start, end },
            ) => chart.planar_line(reader.unit, same, [start, end], &mut reader.spline_work),
            (
                Self::Explicit(_),
                Surface::Plane(_),
                Curve::Circle(_) | Curve::Ellipse(_),
                projected @ TrimCurve::Harmonic {
                    origin,
                    cosine,
                    sine,
                    ..
                },
            ) => {
                if chart.find(spline::KNOTS)?.is_some() {
                    let spline =
                        chart.read_spline([reader.unit; 2], same, Some(&mut reader.spline_work))?;
                    let residual = projected
                        .correspondence_bound(surface, curve, range)
                        .ok_or_else(invalid)?;
                    conic_chart(&spline, origin, cosine, sine, reader.max_gap - residual)
                        .ok_or_else(invalid)?;
                    return Ok(projected);
                }
                // A 2D circle is positive around +Z. Rephase it at the
                // projected start without changing its center or radius.
                let ellipse = matches!(curve, Curve::Ellipse(_));
                let kind = if ellipse { "ELLIPSE" } else { "CIRCLE" };
                let axis = chart.follow(kind, 1)?;
                let center = axis
                    .follow("AXIS2_PLACEMENT_2D", 1)?
                    .coordinates::<2>("CARTESIAN_POINT")?
                    .map(|v| v * reader.unit);
                let dir = axis
                    .follow("AXIS2_PLACEMENT_2D", 2)?
                    .coordinates::<2>("DIRECTION")?;
                if dir == [0.; 2] {
                    return Err(axis.problem(Problem::Axes));
                }
                let radius = chart.radius(kind, reader.unit)?;
                if ellipse {
                    let [x, y, _] = normalize([dir[0], dir[1], 0.]).ok_or_else(invalid)?;
                    let minor = chart
                        .arg(kind, 3)?
                        .text()
                        .parse::<f64>()
                        .map_err(|_| invalid())?
                        * reader.unit;
                    if !(minor > 0. && minor <= radius) {
                        return Err(invalid());
                    }
                    let b = if same { minor } else { -minor };
                    return Ok(TrimCurve::Harmonic {
                        origin: center,
                        linear: [0.; 2],
                        cosine: [x * radius, y * radius],
                        sine: [-y * b, x * b],
                        range,
                    });
                }
                let [x, y, _] = normalize([
                    origin[0] - center[0] + cosine[0],
                    origin[1] - center[1] + cosine[1],
                    0.,
                ])
                .ok_or_else(invalid)?;
                let [x, y] = [x * radius, y * radius];
                Ok(TrimCurve::Harmonic {
                    origin: center,
                    linear: [0.; 2],
                    cosine: [x, y],
                    sine: if same { [-y, x] } else { [y, -x] },
                    range,
                })
            }
            (
                Self::Explicit(_),
                Surface::Cylinder(c),
                Curve::Circle(_) | Curve::Line(_),
                TrimCurve::Line { start, end },
            ) if chart.find(spline::KNOTS)?.is_some() => {
                let rim = matches!(curve, Curve::Circle(_));
                let (trim, drift) = chart.cylinder_segment(
                    reader.unit,
                    same,
                    [start, end],
                    usize::from(rim),
                    &mut reader.spline_work,
                )?;
                let scale = if rim { 1. } else { c.radius() };
                if drift > 0.
                    && !trim
                        .correspondence_bound(surface, curve, range)
                        .is_some_and(|gap| gap + 2. * scale * drift <= reader.max_gap)
                {
                    return Err(invalid());
                }
                Ok(trim)
            }
            (
                Self::Explicit(_),
                Surface::Cylinder(_),
                Curve::Circle(_),
                TrimCurve::Line { mut start, mut end },
            ) => {
                let ([_, v, _], [du, dv, _]) = chart.line::<2>(reader.unit, same)?;
                if dv != 0. || (end[0] - start[0]) * du <= 0. {
                    return Err(invalid());
                }
                start[1] = v;
                end[1] = v;
                Ok(TrimCurve::Line { start, end })
            }
            (_, Surface::Torus(_), Curve::Circle(_), TrimCurve::Line { start, end }) => {
                let fixed = usize::from(start[0] != end[0]);
                let moving = 1 - fixed;
                let check = |p: Entity<'_>| {
                    let (origin, dir) = p.line::<2>(1., same)?;
                    if dir[fixed] != 0. || (end[moving] - start[moving]) * dir[moving] <= 0. {
                        return Err(p.problem(Problem::Expected("directed torus parameter line")));
                    }
                    let (mut start, mut end) = (start, end);
                    start[fixed] = origin[fixed];
                    end[fixed] = origin[fixed];
                    let candidate = TrimCurve::Line { start, end };
                    if !candidate
                        .correspondence_bound(surface, curve, range)
                        .is_some_and(|gap| gap <= reader.max_gap)
                    {
                        return Err(p.problem(Problem::Expected("torus pcurve on edge")));
                    }
                    Ok(origin[fixed])
                };
                let a = check(chart)?;
                if let Self::Seam(_, other) = self {
                    let b = check(other)?;
                    if ((a - b).abs() - TAU).abs() > 1e-12 {
                        return Err(other.problem(Problem::Expected("seam one turn apart")));
                    }
                }
                // The two serialized seam copies can differ by a rounded
                // period. After checking both, use the projected chart to
                // keep a full turn exactly one period wide.
                Ok(TrimCurve::Line { start, end })
            }
            (_, Surface::Cylinder(_), Curve::Line(_), TrimCurve::Line { mut start, mut end }) => {
                let axial = |p: Entity<'_>| {
                    let ([u, _, _], [du, dv, _]) = p.line::<2>(1., same)?;
                    if du != 0. || (end[1] - start[1]) * dv <= 0. {
                        return Err(p.problem(Problem::Expected("axial pcurve")));
                    }
                    Ok(u)
                };
                let u = axial(chart)?;
                if let Self::Seam(_, other) = self {
                    let second = axial(other)?;
                    // A writer can round the period when printing decimals.
                    // Check both lines against the entire straight edge
                    // before choosing chart copies by loop continuity.
                    if ((u - second).abs() - TAU).abs() > 1e-12 {
                        return Err(other.problem(Problem::Expected("seam one turn apart")));
                    }
                    for (p, angle) in [(chart, u), (other, second)] {
                        for (t, v) in range.bounds().into_iter().zip([start[1], end[1]]) {
                            let a = curve.evaluate(t).ok_or_else(invalid)?.point;
                            let b = surface.evaluate([angle, v]).ok_or_else(invalid)?.point;
                            if exedra_math::norm(sub(a, b)) > reader.max_gap {
                                return Err(p.problem(Problem::Expected("seam on edge")));
                            }
                        }
                    }
                } else {
                    start[0] = u;
                    end[0] = u;
                }
                Ok(TrimCurve::Line { start, end })
            }
            _ => Err(invalid()),
        }
    }
}

#[test]
fn finite_planar_pcurves_keep_their_extent_offset_and_direction() {
    let text = crate::tests::file(
        "
#1=B_SPLINE_CURVE_WITH_KNOTS('',1,(#2,#3),.UNSPECIFIED.,.F.,.F.,(2,2),(4.,9.),.UNSPECIFIED.);
#2=CARTESIAN_POINT('',(2.,8.)); #3=CARTESIAN_POINT('',(2.,0.));
#4=B_SPLINE_CURVE_WITH_KNOTS('',2,(#2,#5,#3),.UNSPECIFIED.,.F.,.F.,(3,3),(4.,9.),.UNSPECIFIED.);
#5=CARTESIAN_POINT('',(3.,4.));
",
    );
    let doc = crate::Document::parse(&text, &crate::Limits::default()).unwrap();
    let curve = doc.entity(1).unwrap();
    let ends = [[0.9, 1.], [0.9, 2.]];
    let mut work = 8;
    let trim = curve.planar_line(0.5, false, ends, &mut work).unwrap();
    assert_eq!(work, 0);
    assert_eq!(trim.evaluate(0.), Some([1., 1.]));
    assert_eq!(trim.evaluate(1.), Some([1., 2.]));
    assert!(curve.planar_line(0.5, false, ends, &mut work).is_err());
    assert!(curve.planar_line(0.5, true, ends, &mut 8).is_err());
    assert!(
        curve
            .planar_line(0.5, false, [[1., 5.], [1., 6.]], &mut 8)
            .is_err()
    );
    assert!(
        doc.entity(4)
            .unwrap()
            .planar_line(0.5, false, ends, &mut 27)
            .is_err()
    );
}

#[test]
fn conic_pcurves_require_a_full_turn_in_the_edge_direction() {
    use exedra_analytic::geometry::NurbsCurve;
    let matches = |middle: f64, weight: f64, sign: f64, height: f64| {
        let h = height * exedra_math::Real::sqrt(3.);
        let spline = NurbsCurve::new(
            3,
            alloc::vec![-1., 0., 0., 1., 1., 2., 2., 3., 3., 4.],
            alloc::vec![
                [1., 0.],
                [1., h],
                [-0.5, 0.5 * h],
                [middle, 0.],
                [-0.5, -0.5 * h],
                [1., -h],
                [1., 0.]
            ],
            Some(alloc::vec![1., 0.5, 1., weight, 1., 0.5, 1.]),
        )
        .unwrap();
        // The 3D edge starts at a different phase on the same conic.
        conic_chart(&spline, [0.; 2], [0., height], [sign, 0.], 1e-6).is_some()
    };
    for height in [1., 0.25] {
        assert!(matches(-2., 0.5, -1., height));
        assert!(!matches(-2., 0.5, 1., height));
        assert!(!matches(-1.99, 0.5, -1., height));
        assert!(!matches(-2., 0.51, -1., height));
    }
}

#[test]
fn axial_segments_and_arc_charts_use_radians_and_local_lengths() {
    let text = crate::tests::file(
        "
#1=B_SPLINE_CURVE_WITH_KNOTS('',1,(#2,#3),.UNSPECIFIED.,.F.,.F.,(2,2),(0.,1.),.UNSPECIFIED.);
#2=CARTESIAN_POINT('',(4.,2.)); #3=CARTESIAN_POINT('',(4.,6.));
#4=B_SPLINE_CURVE_WITH_KNOTS('',1,(#2,#5),.UNSPECIFIED.,.F.,.F.,(2,2),(0.,1.),.UNSPECIFIED.);
#5=CARTESIAN_POINT('',(6.,2.));
#6=B_SPLINE_CURVE_WITH_KNOTS('',2,(#2,#7,#3),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);
#7=CARTESIAN_POINT('',(4.00001,4.));
#8=B_SPLINE_CURVE_WITH_KNOTS('',2,(#2,#9,#3),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);
#9=CARTESIAN_POINT('',(4.,9.));",
    );
    let doc = crate::Document::parse(&text, &crate::Limits::default()).unwrap();
    let axial = doc.entity(1).unwrap();
    let arc = doc.entity(4).unwrap();
    let height = [[4. - TAU, 0.005], [4. - TAU, 0.003]];
    let (trim, _) = axial
        .cylinder_segment(0.001, false, height, 0, &mut 8)
        .unwrap();
    assert_eq!(trim.evaluate(0.), Some([4., 0.005]));
    assert!(
        arc.cylinder_segment(0.001, false, height, 0, &mut 8)
            .is_err()
    );
    let (curved, drift) = doc
        .entity(6)
        .unwrap()
        .cylinder_segment(0.001, false, height, 0, &mut 27)
        .unwrap();
    assert_eq!(curved.evaluate(0.5), trim.evaluate(0.5));
    assert!((drift - 1e-5).abs() < 1e-15);
    assert!(
        doc.entity(8)
            .unwrap()
            .cylinder_segment(0.001, false, height, 0, &mut 27)
            .is_err()
    );
    let ends = [[4.5 - TAU, 0.002], [5.5 - TAU, 0.002]];
    let (trim, _) = arc.cylinder_segment(0.001, true, ends, 1, &mut 8).unwrap();
    assert_eq!(trim.evaluate(0.5), Some([5., 0.002]));
    let spline = arc.spline_pcurve([1., 0.001], true, &mut 8).unwrap();
    assert_eq!(spline.evaluate(0.5), Some([5., 0.002]));
}

#[test]
fn cut_a_monotone_azimuth_on_either_copy_without_rewriting_controls() {
    use crate::{Document, Limits};
    use exedra_analytic::geometry::NurbsCurve;
    let text = crate::tests::file("#1=CARTESIAN_POINT('',(0.,0.));");
    let doc = Document::parse(&text, &Limits::default()).unwrap();
    let source = doc.entity(1).unwrap();
    let full = ParameterRange::new(2., 6.).unwrap();
    let make = |angles: [f64; 3]| TrimCurve::Nurbs {
        curve: NurbsCurve::new(
            3,
            alloc::vec![2., 2., 2., 6., 6., 6.],
            angles.into_iter().map(|u| [u, 0.]).collect(),
            None,
        )
        .unwrap(),
        range: full,
    };
    for sign in [-1., 1.] {
        let mut trim = make([0., sign, 3. * sign]);
        let mut work = 1000;
        // U(t) = sign * (2t + t²) on normalized span coordinates.
        restrict_azimuth(
            source,
            &mut trim,
            [0.5625, 2.0625].map(|a| sign * (a - TAU)),
            &mut work,
        )
        .unwrap();
        let TrimCurve::Nurbs { curve, range } = trim else {
            unreachable!()
        };
        assert_eq!(curve.domain(), full.bounds());
        for (t, e) in range.bounds().into_iter().zip([3., 5.]) {
            assert!((t - e).abs() < 1e-13);
        }
        assert!(work < 1000);
    }
    for angles in [[0., 2., 1.], [0., 1., TAU], [0., 1., 2.]] {
        let mut trim = make(angles);
        let before = trim.clone();
        let mut work = 0;
        restrict_azimuth(source, &mut trim, [1e-13, 2. - 1e-13], &mut work).unwrap();
        assert_eq!(trim, before);
    }
    let mut trim = make([0., 1., 2.]);
    let before = trim.clone();
    let mut work = 500;
    assert!(restrict_azimuth(source, &mut trim, [0.5, 1.5], &mut work).is_err());
    assert_eq!(trim, before);
}
