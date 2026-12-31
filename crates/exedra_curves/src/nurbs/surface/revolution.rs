// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{NurbsCurve, NurbsSurface, Vec};
use core::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI, TAU};
use exedra_math::{add, cross, normalize, sub};

impl NurbsSurface {
    /// Revolve a spatial profile one full turn around the directed line
    /// through `origin` along `axis`, following the right-hand rule.
    ///
    /// U traverses four rational quadratic quarters. Its knots are angles
    /// in radians, but the speed within a quarter is **not** constant.
    /// V retains the profile's parameters and both seam copies retain its
    /// control points. The surface can have singularities or self-intersections.
    ///
    /// Returns `None` for an unusable axis or unrepresentable net.
    #[must_use]
    pub fn revolution(profile: &NurbsCurve, origin: [f64; 3], axis: [f64; 3]) -> Option<Self> {
        let axis = normalize(axis)?;
        let n = profile.points().len();
        let count = n.checked_mul(9)?;
        let mut points = Vec::new();
        let mut weights = Vec::new();
        points.try_reserve_exact(count).ok()?;
        weights.try_reserve_exact(count).ok()?;
        points.resize(count, [0.; 3]);
        weights.resize(count, 0.);
        for (j, &p) in profile.points().iter().enumerate() {
            let d = sub(p, origin);
            let y = cross(axis, d);
            let x = cross(y, axis);
            let center = sub(p, x);
            let opposite = sub(center, x);
            // Each middle control is the intersection of the two tangents.
            // Rotation about a fixed axis is affine, so its control map
            // commutes with the rational blend along the profile.
            let ring = [
                p,
                add(p, y),
                add(center, y),
                add(opposite, y),
                opposite,
                sub(opposite, y),
                sub(center, y),
                sub(p, y),
                p,
            ];
            let w = profile.weights().map_or(1., |ws| ws[j]);
            for (i, q) in ring.into_iter().enumerate() {
                points[i * n + j] = q;
                weights[i * n + j] = if i % 2 == 0 { w } else { w * FRAC_1_SQRT_2 };
            }
        }
        let a = FRAC_PI_2;
        let u = alloc::vec![0., 0., 0., a, a, PI, PI, 3. * a, 3. * a, TAU, TAU, TAU];
        Self::new(
            [3, profile.order()],
            [u, profile.knots().to_vec()],
            points,
            Some(weights),
        )
        .ok()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec;

    #[test]
    fn revolution_keeps_rational_profile_and_turns_about_an_offset_axis() {
        let profile = NurbsCurve::new(
            2,
            vec![4., 4., 8., 8.],
            vec![[2., 6., 3.], [5., 8., 3.]],
            Some(vec![2., 1.]),
        )
        .unwrap();
        let origin = [1., 4., 3.];
        assert!(NurbsSurface::revolution(&profile, origin, [0.; 3]).is_none());
        let net = NurbsSurface::revolution(&profile, origin, [-2., 0., 0.]).unwrap();
        for u in [0., TAU] {
            assert_eq!(net.iso_u(u).unwrap(), profile);
        }
        for v in [4., 5., 7., 8.] {
            let [x, y, _] = profile.view().evaluate(v);
            for u in [0., 0.13, FRAC_PI_2, 3., 5., TAU] {
                let [a, b, c] = net.evaluate([u, v]).unwrap();
                assert!((a - x).abs() < 1e-13);
                let r = y - 4.;
                assert!(((b - 4.) * (b - 4.) + (c - 3.) * (c - 3.) - r * r).abs() < 1e-12);
                if u == FRAC_PI_2 {
                    assert!((3. - c - r).abs() < 1e-13);
                }
            }
        }
    }
}
