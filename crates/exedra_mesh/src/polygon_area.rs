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
            // Each edge adds two products. A triangle or quad therefore
            // fits in eight terms even if every addition leaves a remainder.
            let mut local = [0.0; 8];
            let mut used = 0;
            partials.clear();
            let mut a = origin;
            for vertex in points().skip(1).chain(core::iter::once(Some(first))) {
                let b = vertex?.map(f64::from);
                for term in [a[u] * b[v], -(a[v] * b[u])] {
                    if triangles <= 2 {
                        used = add_exact(&mut local, used, term);
                    } else {
                        partials.push(0.0);
                        used = add_exact(partials, used, term);
                        partials.truncate(used);
                    }
                }
                a = b;
            }
            let terms = if triangles <= 2 {
                &local[..used]
            } else {
                &partials[..]
            };
            area[k] = terms.iter().sum();
        }
    }
    Some(area)
}

// Grow a nonoverlapping expansion, retaining the exact rounding remainder
// of each addition. The larger operand must come first in FastTwoSum.
fn add_exact(partials: &mut [f64], used: usize, mut term: f64) -> usize {
    let mut keep = 0;
    for i in 0..used {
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
    partials[keep] = term;
    keep + 1
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cancelling_edge_products_preserve_the_same_area_with_and_without_subdivision() {
        let start = [0.0, 0.0, 0.0];
        let end = [2.0, 2.0, 4.0];
        let a = [1.0, 1.0, 0.0];
        let b = [1.0, 1.0, 4.0];
        let mut scratch = Vec::new();
        let mut area = |points: &[[f32; 3]]| {
            area_vector_with_scratch(|| points.iter().copied().map(Some), &mut scratch).unwrap()
        };
        let quad = area(&[start, a, end, b]);
        assert_eq!(quad, [8., -8., 0.]);
        assert_eq!(quad, area(&[start, [0.5, 0.5, 0.0], a, end, b]));
    }
}
