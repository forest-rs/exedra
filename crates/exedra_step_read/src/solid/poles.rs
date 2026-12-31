// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Restore chart sides omitted at singular points of a surface of revolution.

use super::*;
use core::f64::consts::{FRAC_PI_2, TAU};

impl Reader {
    // Two meridians form a lune, or one seam traversed twice on a
    // complete sphere. The ascending traversal runs along the right
    // side of a forward face. Never infer the smaller of the two lunes.
    pub(super) fn polar_pair(
        &mut self,
        face: Entity<'_>,
        sense: Sense,
        uses: &mut Vec<Coedge>,
        curves: &mut Vec<TrimCurve>,
    ) -> Result<()> {
        if curves.len() != 2 {
            return Ok(());
        }
        let meridian = |i: usize| {
            let TrimCurve::Line { start, end } = curves[i] else {
                return None;
            };
            if start[0] != end[0] || start[1].abs() != FRAC_PI_2 || start[1] != -end[1] {
                return None;
            }
            Some((start[0], (start[1] < end[1]) != uses[i].reversed))
        };
        let (Some((a, up)), Some((b, other))) = (meridian(0), meridian(1)) else {
            return Ok(());
        };
        if up == other {
            return Err(face.problem(Problem::Expected("oppositely traversed meridians")));
        }
        let first_right = up == (sense == Sense::Forward);
        let (mut left, mut right) = if first_right { (b, a) } else { (a, b) };
        if uses[0].edge == uses[1].edge {
            if left > 0. {
                left -= TAU;
            }
            right = left + TAU;
        } else if right < left {
            right += TAU;
        }
        let angles = if first_right {
            [right, left]
        } else {
            [left, right]
        };
        for i in (0..2).rev() {
            let TrimCurve::Line { start, end } = &mut curves[i] else {
                unreachable!()
            };
            start[0] = angles[i];
            end[0] = angles[i];
            let v = if uses[i].reversed { start[1] } else { end[1] };
            self.insert_pole(face, uses, curves, i, [angles[i], angles[1 - i]], v)?;
        }
        Ok(())
    }

    // A complete parallel followed by the two uses of one
    // meridian is an explicitly seamed cap with its pole omitted.
    pub(super) fn polar_cap(
        &mut self,
        face: Entity<'_>,
        surface: &Surface,
        uses: &mut Vec<Coedge>,
        curves: &mut Vec<TrimCurve>,
    ) -> Result<bool> {
        if uses.len() != 3 || !matches!(surface, Surface::Sphere(_) | Surface::Cone(_)) {
            return Ok(false);
        }
        let Some(rim) = (0..3).find(|&k| uses[(k + 1) % 3].edge == uses[(k + 2) % 3].edge) else {
            return Ok(false);
        };
        let (i, j) = ((rim + 1) % 3, (rim + 2) % 3);
        let ring = &self.parts.edges[uses[rim].edge.index()];
        if ring.start != ring.end || uses[i].reversed == uses[j].reversed {
            return Ok(false);
        }
        let TrimCurve::Line { mut start, mut end } = curves[rim] else {
            return Ok(false);
        };
        if start[1] != end[1] || ((start[0] - end[0]).abs() - TAU).abs() > 64. * f64::EPSILON * TAU
        {
            return Ok(false);
        }
        if uses[rim].reversed {
            core::mem::swap(&mut start, &mut end);
        }
        let TrimCurve::Line { start: p, end: q } = curves[i] else {
            return Ok(false);
        };
        if p[0] != q[0] {
            return Ok(false);
        }
        let tip = if uses[i].reversed { p[1] } else { q[1] };
        let v = match surface {
            Surface::Sphere(_) if tip.abs() == FRAC_PI_2 => tip,
            Surface::Cone(c) => c
                .apex_parameter()
                .ok_or_else(|| face.problem(Problem::Expected("finite cone apex")))?,
            _ => return Ok(false),
        };
        // Both copies must follow the same original edge in canonical
        // order. Body admission checks the complete trim on each copy.
        for (k, corner) in [(i, end), (j, start)] {
            let tip = [corner[0], v];
            let [start, end] = if uses[k].reversed == (k == i) {
                [tip, corner]
            } else {
                [corner, tip]
            };
            curves[k] = TrimCurve::Line { start, end };
        }
        self.insert_pole(face, uses, curves, i, [end[0], start[0]], v)?;
        Ok(true)
    }

    // Two meridians can end at the same pole with distinct longitudes.
    // Their other ends bound an oriented parallel on the same chart copy.
    pub(super) fn polar_corner(
        &mut self,
        face: Entity<'_>,
        uses: &mut Vec<Coedge>,
        curves: &mut Vec<TrimCurve>,
    ) -> Result<()> {
        if uses.len() != 3 {
            return Ok(());
        }
        let side = |i: usize| {
            let TrimCurve::Line { start, end } = curves[i] else {
                return None;
            };
            Some(if uses[i].reversed {
                [end, start]
            } else {
                [start, end]
            })
        };
        for k in 0..3 {
            let (i, j) = ((k + 1) % 3, (k + 2) % 3);
            let (Some([a, b]), Some([c, d]), Some([e, f])) = (side(k), side(i), side(j)) else {
                return Ok(());
            };
            if a[1] != b[1]
                || c[0] != d[0]
                || e[0] != f[0]
                || d[1] != e[1]
                || d[1].abs() != FRAC_PI_2
                || c[1] != b[1]
                || f[1] != a[1]
            {
                continue;
            }
            // Choose copies at the two ends of the parallel independently.
            // Never unwrap across the discontinuous longitude at the pole.
            let u = f[0] + TAU * f64::from(round::nearest_copy(a[0] - f[0]));
            let v = c[0] + TAU * f64::from(round::nearest_copy(b[0] - c[0]));
            if (u - v) * (a[0] - b[0]) <= 0. || (u - v).abs() >= TAU {
                return Err(face.problem(Problem::Expected("directed spherical parallel")));
            }
            for (slot, mut start, mut end) in [
                (k, [u, a[1]], [v, b[1]]),
                (i, [v, c[1]], [v, d[1]]),
                (j, [u, e[1]], [u, f[1]]),
            ] {
                if uses[slot].reversed {
                    core::mem::swap(&mut start, &mut end);
                }
                curves[slot] = TrimCurve::Line { start, end };
            }
            return self.insert_pole(face, uses, curves, i, [v, u], d[1]);
        }
        Ok(())
    }

    fn insert_pole(
        &mut self,
        face: Entity<'_>,
        uses: &mut Vec<Coedge>,
        curves: &mut Vec<TrimCurve>,
        i: usize,
        [a, b]: [f64; 2],
        v: f64,
    ) -> Result<()> {
        let edge = &self.parts.edges[uses[i].edge.index()];
        let vertex = if uses[i].reversed {
            edge.start
        } else {
            edge.end
        };
        let co = self.collapsed_rim(face, vertex, a > b)?;
        uses.insert(i + 1, co);
        curves.insert(
            i + 1,
            TrimCurve::Line {
                start: [a.min(b), v],
                end: [a.max(b), v],
            },
        );
        Ok(())
    }
}
