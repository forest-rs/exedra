// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{H, NurbsSurface};
use alloc::vec::Vec;

impl NurbsSurface {
    /// Restrict this surface to a parameter rectangle, clamping both axes
    /// at the new ends. The result keeps the original knot parameters,
    /// interior knots, orders and rational form. No fitting or sampling.
    ///
    /// The net describes the same surface up to floating-point rounding.
    /// At a discontinuous knot each cut takes the limit from inside the
    /// retained rectangle. No boundary is snapped to a nearby knot.
    /// A very short remaining knot span can amplify control rounding in
    /// derivatives, even to the point of a zero tangent. Check regularity
    /// before relying on normals at such a cut.
    ///
    /// Returns `None` for an empty, reversed or out-of-domain interval,
    /// or if the resulting controls cannot be represented.
    #[must_use]
    pub fn restrict(&self, domain: [[f64; 2]; 2]) -> Option<Self> {
        let mut first = [0; 2];
        let mut dims = [0; 2];
        let mut knots = [Vec::new(), Vec::new()];
        for (axis, [a, b]) in domain.into_iter().enumerate() {
            let [lo, hi] = self.domain()[axis];
            if !(lo <= a && a < b && b <= hi) {
                return None;
            }
            let k = &self.knots[axis];
            let order = self.orders[axis] as usize;
            // Only basis functions whose support intersects (a,b) survive.
            first[axis] = k.partition_point(|&t| t <= a) - order;
            let end = k.partition_point(|&t| t < b);
            dims[axis] = end - first[axis];
            knots[axis] = k[first[axis]..end + order].to_vec();
        }
        let [nu, nv] = dims;
        let stride = self.dimensions()[1];
        let mut net = Vec::with_capacity(nu * nv);
        for u in first[0]..first[0] + nu {
            let start = u * stride + first[1];
            for i in start..start + nv {
                net.push(H::new(self.points[i], self.weights().map_or(1., |w| w[i])));
            }
        }
        // Both axes operate on the same homogeneous net. Each blend is
        // shared across the parallel rows, with no scratch per curve.
        for axis in 0..2 {
            let order = self.orders[axis] as usize;
            let steps = [nv, 1];
            let k = &mut knots[axis];
            for (side, t) in domain[axis].into_iter().enumerate() {
                let index = |i: usize, len| if side == 0 { i } else { len - 1 - i };
                let knot = |i| k[index(i, k.len())];
                // Inward half of Boehm insertion. Each pass discards
                // the outside polygon and fixes one more control in place.
                let outside = (0..order).take_while(|&i| knot(i) != t).count();
                for pass in 1..outside {
                    for i in 0..outside - pass {
                        let left = knot(i + pass);
                        let alpha = (t - left) / (knot(i + order) - left);
                        let a = index(i, dims[axis]) * steps[axis];
                        let b = index(i + 1, dims[axis]) * steps[axis];
                        for j in 0..dims[1 - axis] {
                            let offset = j * steps[1 - axis];
                            net[a + offset] = H::lerp(net[a + offset], net[b + offset], alpha);
                        }
                    }
                }
                let start = if side == 0 { 0 } else { dims[axis] };
                k[start..start + order].fill(t);
            }
        }
        let weights = self
            .weights()
            .map(|_| net.iter().map(|h| h.weight).collect());
        let points = net
            .into_iter()
            .map(|h| {
                if self.weights.is_some() {
                    h.point()
                } else {
                    h.weighted
                }
            })
            .collect();
        Self::new(self.orders, knots, points, weights).ok()
    }
}
