// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! One complete revolution cut at a shared seam.

use super::{Coedge, Surface, TrimCurve};
use core::f64::consts::TAU;

// Use the same arithmetic allowance as explicit chart closure. A model
// gap must never turn two different generators into a periodic seam.
pub(super) fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 256. * f64::EPSILON * a.abs().max(b.abs()).max(1.)
}

pub(super) fn winding(
    surface: &Surface,
    curves: &[TrimCurve],
    uses: &[Coedge],
    gap: f64,
) -> Option<f64> {
    if !matches!(
        surface,
        Surface::Cylinder(_) | Surface::Cone(_) | Surface::Torus(_)
    ) || curves.len() < 4
    {
        return None;
    }
    let mut cuts = [0; 2];
    let mut count = 0;
    let mut projected = false;
    for (i, c) in curves.iter().enumerate() {
        match c {
            TrimCurve::Line { start, end } if close(start[0], end[0]) => {
                *cuts.get_mut(count)? = i;
                count += 1;
            }
            TrimCurve::Line { .. } => (),
            TrimCurve::ProjectedRim { .. } => projected = true,
            TrimCurve::ProjectedSpline { projection, .. } if projection.ordered_u => {
                projected = true;
            }
            _ => return None,
        }
    }
    let [a, b] = cuts;
    if count != 2
        || !projected
        || uses[a].edge != uses[b].edge
        || uses[a].reversed == uses[b].reversed
    {
        return None;
    }
    let [u, v] = curves[a].evaluate(0.)?;
    let [w, z] = curves[b].evaluate(0.)?;
    let direction = (w - u).signum();
    if !close(u + direction * TAU, w) || !close(v, z) {
        return None;
    }
    let p = curves[a].evaluate(1.)?;
    let q = curves[b].evaluate(1.)?;
    if !close(p[0] + direction * TAU, q[0]) || !close(p[1], q[1]) || (p[1] - v).abs() <= gap {
        return None;
    }
    // Closure has already been checked. Strict advance on each piece
    // makes each chain a graph. Check their full V ranges, including
    // the interior of every spline, before using the lower rim's sense.
    let chain = |start: usize, stop: usize, sign: f64| {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for k in start + 1..stop {
            let i = k % curves.len();
            let c = &curves[i];
            let [x, y] = [c.evaluate(0.)?[0], c.evaluate(1.)?[0]];
            let advance = if uses[i].reversed { x - y } else { y - x };
            if sign * advance <= gap {
                return None;
            }
            let [_, [l, h]] = c.bounds()?;
            lo = lo.min(l);
            hi = hi.max(h);
        }
        (lo <= hi).then_some([lo, hi])
    };
    let [l, h] = chain(a, b, direction)?;
    let [m, n] = chain(b, a + curves.len(), -direction)?;
    let scale = u
        .abs()
        .max(w.abs())
        .max(l.abs())
        .max(m.abs())
        .max(n.abs())
        .max(h.abs())
        .max(1.);
    if 4096. * f64::EPSILON * scale > 0.25 * gap
        || (matches!(surface, Surface::Torus(_)) && h.max(n) - l.min(m) >= TAU - gap)
    {
        return None;
    }
    if h + gap < m {
        Some(direction)
    } else if n + gap < l {
        Some(-direction)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        body::EdgeId,
        geometry::{Curve, NurbsCurve, ParameterRange},
    };
    use alloc::vec;
    use core::f64::consts::{FRAC_1_SQRT_2, PI};
    use exedra_math::Placement3;

    #[test]
    fn torus_parallel_needs_one_ordered_turn_and_the_same_cut() {
        let surface = Surface::torus(Placement3::IDENTITY, 3., 1.).unwrap();
        let line = |start, end| TrimCurve::Line { start, end };
        let mut curves = vec![];
        let mut p = [-4., 0.];
        for _ in 0..4 {
            let [x, y] = p;
            p = [-y, x];
            let c = Curve::nurbs(
                NurbsCurve::new(
                    3,
                    vec![0., 0., 0., 1., 1., 1.],
                    vec![[x, y, 0.], [x - y, y + x, 0.], [-y, x, 0.]],
                    Some(vec![1., FRAC_1_SQRT_2, 1.]),
                )
                .unwrap(),
            )
            .unwrap();
            let mut t =
                TrimCurve::from_projected_nurbs(&surface, &c, ParameterRange::UNIT, 1e-8).unwrap();
            if t.evaluate(0.).unwrap()[0] > PI * 0.9
                && let TrimCurve::ProjectedSpline { turns, .. } = &mut t
            {
                turns[0] = -1;
            }
            curves.push(t);
        }
        curves.extend([
            line([PI, 0.], [PI, 1.]),
            line([PI, 1.], [-PI, 1.]),
            line([-PI, 0.], [-PI, 1.]),
        ]);
        let mut uses = [0, 1, 2, 3, 4, 5, 4].map(|i| Coedge {
            edge: EdgeId(i),
            reversed: false,
        });
        uses[6].reversed = true;
        let check = |c: &[TrimCurve], co: &[Coedge]| winding(&surface, c, co, 1e-8);
        for _ in 0..curves.len() {
            assert_eq!(check(&curves, &uses), Some(1.));
            curves.rotate_left(1);
            uses.rotate_left(1);
        }
        uses[6].edge = EdgeId(6);
        assert_eq!(check(&curves, &uses), None);
        uses[6].edge = EdgeId(4);
        for (u, v) in [(PI + 1e-9, 1.), (PI + TAU, 1.), (PI, TAU), (PI, 1e-9)] {
            let mut invalid = curves.clone();
            invalid[4] = line([u, 0.], [u, v]);
            invalid[5] = line([u, v], [-PI, v]);
            invalid[6] = line([-PI, 0.], [-PI, v]);
            assert_eq!(check(&invalid, &uses), None);
        }
        uses.reverse();
        curves.reverse();
        for co in &mut uses {
            co.reversed = !co.reversed;
        }
        assert_eq!(check(&curves, &uses), Some(-1.));
    }
}
