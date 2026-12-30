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
