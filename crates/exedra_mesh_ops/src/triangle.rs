// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Triangle tests shared by junction validation and direct measurement.

use exedra_math::predicates::{Orientation, orient2d};

/// True for three collinear or coincident points in the predicate envelope.
pub(crate) fn collinear(p: [f64; 3], q: [f64; 3], r: [f64; 3]) -> bool {
    (0..3).all(|axis| {
        let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
        let project = |x: [f64; 3]| [x[u], x[v]];
        orient2d(project(p), project(q), project(r)) == Orientation::Collinear
    })
}

/// Closed boxes. A shared coordinate on an axis permits contact.
pub(crate) fn bounds_overlap(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> bool {
    (0..3).all(|axis| {
        let low = |t: &[[f64; 3]; 3]| t.iter().map(|p| p[axis]).fold(f64::INFINITY, f64::min);
        let high = |t: &[[f64; 3]; 3]| t.iter().map(|p| p[axis]).fold(f64::NEG_INFINITY, f64::max);
        low(a) <= high(b) && low(b) <= high(a)
    })
}
