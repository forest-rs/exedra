// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use alloc::vec::Vec;

/// Twice the oriented area on each coordinate plane. Mesh coordinates have
/// at most 24 significant bits. The usual face-relative fan keeps small
/// details accurate far from the origin. If its sign is uncertain, sum the
/// edge products of the original coordinates, which are exact in f64.
pub(crate) fn area_vector<I>(points: impl Fn() -> I) -> Option<[f64; 3]>
where
    I: Iterator<Item = Option<[f32; 3]>>,
{
    area_vector_with_scratch(points, &mut Vec::new())
}

/// Reuse expansion storage across faces with uncertain area signs.
pub(crate) fn area_vector_with_scratch<I>(
    points: impl Fn() -> I,
    partials: &mut Vec<f64>,
) -> Option<[f64; 3]>
where
    I: Iterator<Item = Option<[f32; 3]>>,
{
    let mut vertices = points();
    let first = vertices.next()??;
    let origin = first.map(f64::from);
    let relative =
        |point: [f32; 3]| core::array::from_fn::<_, 3, _>(|i| f64::from(point[i]) - origin[i]);
    let mut a = relative(vertices.next()??);
    let mut area = [0.0_f64; 3];
    let mut magnitude = [0.0_f64; 3];
    let mut triangles = 0_u64;
    for vertex in vertices {
        let b = relative(vertex?);
        for k in 0..3 {
            let (u, v) = ((k + 1) % 3, (k + 2) % 3);
            let left = a[u] * b[v];
            let right = a[v] * b[u];
            area[k] += left - right;
            magnitude[k] += left.abs() + right.abs();
        }
        a = b;
        triangles += 1;
    }
    if !area.iter().all(|x| x.is_finite()) {
        return None;
    }
    for k in 0..3 {
        // Bound roundoff in the coordinate differences, products and sum.
        let error = magnitude[k] * (triangles + 8) as f64 * f64::EPSILON;
        if magnitude[k] > 0.0 && area[k].abs() <= error {
            let (u, v) = ((k + 1) % 3, (k + 2) % 3);
            partials.clear();
            let mut a = origin;
            for vertex in points().skip(1).chain(core::iter::once(Some(first))) {
                let b = vertex?.map(f64::from);
                add_exact(partials, a[u] * b[v]);
                add_exact(partials, -(a[v] * b[u]));
                a = b;
            }
            area[k] = partials.iter().sum();
        }
    }
    Some(area)
}

// Grow a nonoverlapping expansion, retaining the exact rounding remainder
// of each addition. The larger operand must come first in FastTwoSum.
fn add_exact(partials: &mut Vec<f64>, mut term: f64) {
    let mut keep = 0;
    for i in 0..partials.len() {
        let mut part = partials[i];
        if term.abs() < part.abs() {
            core::mem::swap(&mut term, &mut part);
        }
        let sum = term + part;
        let remainder = part - (sum - term);
        if remainder != 0.0 {
            partials[keep] = remainder;
            keep += 1;
        }
        term = sum;
    }
    partials.truncate(keep);
    partials.push(term);
}
