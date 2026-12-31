// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Enclosed source points that can witness contact at a native feature.

use super::{Bounds, Point};
use crate::geometry::{Curve, ParameterRange};
use alloc::vec::Vec;
use exedra_curves::enclosure::EnclosureScratch;

#[derive(Default, Debug)]
pub(super) struct Sites {
    points: Vec<Bounds>,
    axis: usize,
}

pub(super) const MAX_INTERVALS: u16 = 512;

impl Sites {
    pub(super) fn vertices(&mut self, points: impl Iterator<Item = Point>) {
        self.axis = 0;
        self.points.clear();
        self.points.extend(points.map(|p| [p; 2]));
        self.sort();
    }

    fn sort(&mut self) {
        let k = self.axis;
        self.points
            .sort_unstable_by(|x, y| x[0][k].total_cmp(&y[0][k]));
    }

    pub(super) fn generate(
        &mut self,
        curve: &Curve,
        range: ParameterRange,
        gap: f64,
        rows: &mut Option<EnclosureScratch>,
        order: &mut usize,
    ) -> Option<()> {
        use exedra_curves::enclosure::{
            PreparationLimits, PreparedNurbsEnclosure, SourceRange, line_enclosure,
        };
        let source = SourceRange {
            parameters: range.bounds(),
            reversed: false,
        };
        if let Curve::Nurbs(n) = curve
            && (n.curve().points().len() > 1024 || n.curve().order() > 16)
        {
            return None;
        }
        // Sampled length only selects witness density and sort order.
        // Each witness below encloses an actual point of the source curve.
        let mut widest = [0.; 3];
        let mut length = 0.;
        let mut prev = curve.evaluate(range.bounds()[0])?.point;
        for i in 1..=8 {
            let p = curve.evaluate(range.at(f64::from(i) / 8.)?)?.point;
            let delta = exedra_math::sub(p, prev);
            length += exedra_math::norm(delta);
            for j in 0..3 {
                widest[j] += delta[j].abs();
            }
            prev = p;
        }
        self.axis = (0..3).max_by(|&i, &j| widest[i].total_cmp(&widest[j]))?;
        let mut count = 1_u32;
        while length > gap * f64::from(count) * 0.75 && count < u32::from(MAX_INTERVALS) {
            count *= 2;
        }
        let prepared = if let Curve::Nurbs(n) = curve {
            let q = PreparedNurbsEnclosure::prepare(
                n.curve().view(),
                source,
                PreparationLimits {
                    max_controls: 1024,
                    max_work: 65536,
                },
            )
            .ok()?;
            if q.order() > *order {
                *rows = Some(EnclosureScratch::new(q.order()).ok()?);
                *order = q.order();
            }
            Some(q)
        } else {
            None
        };
        self.points.clear();
        self.points.reserve((count + 1) as usize);
        for i in 0..=count {
            let t = f64::from(i) / f64::from(count);
            let p = match curve {
                Curve::Line(l) => line_enclosure(l.origin(), l.direction(), source, [t, t])
                    .ok()?
                    .bounds(),
                Curve::Nurbs(_) => prepared
                    .as_ref()?
                    .enclose([t, t], rows.as_mut()?, || true)
                    .ok()?
                    .bounds(),
                _ => crate::geometry::conic_site(
                    curve,
                    range
                        .at(t)?
                        .clamp(source.parameters[0], source.parameters[1]),
                )?,
            };
            self.points.push(p);
        }
        self.sort();
        Some(())
    }

    // Require one witness to cover the farthest possible corner of
    // the entire overlap, allowing for uncertainty in the witness too.
    // Never interpolate across gaps between sites.
    pub(super) fn contains(&self, lo: Point, hi: Point, gap: f64) -> bool {
        let k = self.axis;
        if self.points.is_empty() || (0..3).any(|i| hi[i] - lo[i] > 2. * gap) {
            return false;
        }
        let start = self
            .points
            .partition_point(|p| p[0][k] < (hi[k] - gap).next_down());
        for &[a, b] in &self.points[start..] {
            if a[k] > (lo[k] + gap).next_up() {
                break;
            }
            let m = |i: usize| (hi[i] - a[i]).abs().max((lo[i] - b[i]).abs()).next_up();
            let d = [m(0), m(1), m(2)]
                .into_iter()
                .fold(0., |x, t| (x + (t * t).next_up()).next_up());
            if d <= (gap * gap).next_down() && d.is_finite() {
                return true;
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_overlap_must_fit_one_ball_including_witness_uncertainty() {
        let mut sites = Sites::default();
        sites.vertices([[-1., 0., 0.], [1., 0., 0.]].into_iter());
        // The vertices are not joined by an edge.
        assert!(!sites.contains([0.; 3], [0.; 3], 0.1));
        assert!(sites.contains([1., 0., 0.], [1., 0.06, 0.06], 0.1));
        assert!(!sites.contains([1., 0., 0.], [1., 0.08, 0.08], 0.1));
        sites.points[1][1][0] = 1.05;
        assert!(!sites.contains([0.94, 0., 0.], [1., 0., 0.], 0.1));
    }

    #[test]
    fn a_circle_witness_does_not_cover_its_chord_or_the_gap_between_sites() {
        let mut sites = Sites::default();
        let curve = Curve::circle(exedra_math::Placement3::IDENTITY, 1.).unwrap();
        let range = ParameterRange::new(0., core::f64::consts::TAU).unwrap();
        let gap = 1e-4;
        sites
            .generate(&curve, range, gap, &mut None, &mut 0)
            .unwrap();
        let p = [0., 1., 0.];
        assert!(sites.contains(p, p, gap));
        assert!(!sites.contains([0.; 3], [0.; 3], gap));
        let between = curve
            .evaluate(core::f64::consts::PI / f64::from(MAX_INTERVALS))
            .unwrap()
            .point;
        assert!(!sites.contains(between, between, gap));
    }
}
