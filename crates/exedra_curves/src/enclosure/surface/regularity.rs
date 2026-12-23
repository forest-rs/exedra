// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Nonzero, locally consistent normals on tensor-product knot cells.

use super::{Control, EnclosureScratch, Error, I, NurbsSurface, Piece, alpha};
use crate::enclosure::checked;
use core::array::from_fn;

type Rect = [[f64; 2]; 2];
type Cell<'a> = [Piece<'a>; 2];

/// Local differential check on a spline's full parameter rectangle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SurfaceRegularity {
    /// Every smooth piece has independent partials except on the listed
    /// sides. At a crease the incident one-sided normals share a strictly
    /// signed component. The partials themselves need not agree there.
    Regular {
        /// For U and V respectively, whether fixing the parameter at
        /// its minimum or maximum collapses the side to a single point.
        collapsed: [[bool; 2]; 2],
    },
    /// Rank or orientation could not be established here. The rectangle
    /// can contain a fold, a singular point or just a loose interval bound.
    Unresolved {
        /// Closed U and V intervals in source knot units.
        range: [[f64; 2]; 2],
    },
}

fn charge(admit: &mut impl FnMut() -> bool) -> Result<(), Error> {
    admit().then_some(()).ok_or(Error::WorkLimit)
}

impl NurbsSurface {
    /// Check piecewise regularity over the entire net using outward bounds
    /// on U cross V. Size the reusable scratch for the larger order.
    ///
    /// Checks both limits across interior tangent breaks. Exact collapsed
    /// sides with clamped knots are allowed, with the vanishing parameter
    /// factor removed before testing the adjacent interior. The result
    /// says nothing about identifying opposite seams, the shape of a pole
    /// after gluing, global self-intersection, trims or shell orientation.
    ///
    /// No allocation. Admission precedes knot and boundary scans, source
    /// loads, differences and blends. Inconclusive cells are bisected up
    /// to 24 levels. Use the callback to bound total work independently.
    ///
    /// # Errors
    /// Rejects full-multiplicity interior breaks, insufficient scratch,
    /// exhausted work or arithmetic that cannot maintain finite bounds.
    pub fn regularity(
        &self,
        scratch: &mut EnclosureScratch,
        mut admit: impl FnMut() -> bool,
    ) -> Result<SurfaceRegularity, Error> {
        let orders = self.orders().map(|n| n as usize);
        if scratch.row.len() < orders[0].max(orders[1]) {
            return Err(Error::Capacity);
        }
        let mut collapsed = [[false; 2]; 2];
        let dims = self.dimensions();
        let domain = self.domain();
        let knots = self.knots();
        for axis in 0..2 {
            let k = knots[axis];
            let n = orders[axis];
            for i in n..dims[axis] {
                charge(&mut admit)?;
                if k[i] == k[i + 1 - n] && k[i] > domain[axis][0] && k[i] < domain[axis][1] {
                    return Err(Error::InvalidInput);
                }
            }
            let strides = [dims[1], 1];
            for end in 0..2 {
                if k[end * (k.len() - 1)] != domain[axis][end] {
                    continue;
                }
                let first = end * (dims[axis] - 1) * strides[axis];
                let mut same = true;
                for j in 1..dims[1 - axis] {
                    charge(&mut admit)?;
                    if self.points()[first] != self.points()[first + j * strides[1 - axis]] {
                        same = false;
                        break;
                    }
                }
                collapsed[axis][end] = same;
            }
        }
        let mut query = Query {
            net: self,
            scratch,
            collapsed,
            admit,
        };
        let spans = |axis: usize| orders[axis] - 1..dims[axis];
        for u in spans(0) {
            charge(&mut query.admit)?;
            if knots[0][u] == knots[0][u + 1] {
                continue;
            }
            for v in spans(1) {
                charge(&mut query.admit)?;
                if knots[1][v] == knots[1][v + 1] {
                    continue;
                }
                let cell = from_fn(|i| {
                    let index = [u, v][i];
                    let k = knots[i];
                    Piece {
                        knots: k,
                        index,
                        parameter: I {
                            lo: k[index],
                            hi: k[index + 1],
                        },
                    }
                });
                if let Some(range) = query.inspect(cell)? {
                    return Ok(SurfaceRegularity::Unresolved { range });
                }
            }
        }
        Ok(SurfaceRegularity::Regular { collapsed })
    }
}

struct Query<'a, F> {
    net: &'a NurbsSurface,
    scratch: &'a mut EnclosureScratch,
    collapsed: [[bool; 2]; 2],
    admit: F,
}

impl<F: FnMut() -> bool> Query<'_, F> {
    fn inspect(&mut self, mut cell: Cell<'_>) -> Result<Option<Rect>, Error> {
        if self.net.weights().is_none() && self.oriented(cell, Self::control_normal)? {
            return Ok(None);
        }
        // One pending right child per level. No recursion on file data.
        let mut pending = [([[0.; 2]; 2], 0); 24];
        let mut len = 0;
        let mut depth = 0;
        loop {
            if self.oriented(cell, Self::normal)? {
                if len == 0 {
                    return Ok(None);
                }
                len -= 1;
                let (next, level) = pending[len];
                depth = level;
                for (piece, [lo, hi]) in cell.iter_mut().zip(next) {
                    piece.parameter = I { lo, hi };
                }
                continue;
            }
            let mut range = cell.map(|p| [p.parameter.lo, p.parameter.hi]);
            if depth == pending.len() {
                return Ok(Some(range));
            }
            let Some(axis) = [depth % 2, 1 - depth % 2].into_iter().find(|&i| {
                let r = cell[i].parameter;
                r.lo < r.mid() && r.mid() < r.hi
            }) else {
                return Ok(Some(range));
            };
            let mid = cell[axis].parameter.mid();
            range[axis][0] = mid;
            cell[axis].parameter.hi = mid;
            depth += 1;
            pending[len] = (range, depth);
            len += 1;
        }
    }

    fn oriented(
        &mut self,
        cell: Cell<'_>,
        mut bound: impl FnMut(&mut Self, Cell<'_>) -> Result<[I; 3], Error>,
    ) -> Result<bool, Error> {
        let mut normal = bound(self, cell)?;
        if !normal.iter().any(|x| x.excludes_zero()) {
            return Ok(false);
        }
        // At the lower edge of a span, also include the left limit
        // if multiplicity equals the degree. At a crossing include
        // all four incident pieces. Lower multiplicity implies C1.
        let mut previous = [None; 2];
        for i in 0..2 {
            let p = cell[i];
            let degree = self.net.orders()[i] as usize - 1;
            let t = p.parameter.lo;
            if t > self.net.domain()[i][0] && p.knots[p.index + 1 - degree] == t {
                previous[i] = Some(Piece {
                    index: p.index - degree,
                    parameter: I::p(t),
                    ..p
                });
            }
        }
        if let Some(u) = previous[0] {
            let left = bound(self, [u, cell[1]])?;
            normal = from_fn(|i| normal[i].union(left[i]));
        }
        if let Some(v) = previous[1] {
            for u in [Some(cell[0]), previous[0]].into_iter().flatten() {
                let below = bound(self, [u, v])?;
                normal = from_fn(|i| normal[i].union(below[i]));
            }
        }
        Ok(normal.iter().any(|x| x.excludes_zero()))
    }

    // On a polynomial span each partial is a positive combination of
    // consecutive control differences. The knot widths affect only the
    // positive scale. Try the hull of directions before evaluating bases.
    fn control_normal(&mut self, cell: Cell<'_>) -> Result<[I; 3], Error> {
        let [nu, nv] = self.net.orders().map(|n| n as usize);
        let stride = self.net.dimensions()[1];
        let first = (cell[0].index + 1 - nu) * stride + (cell[1].index + 1 - nv);
        let p = self.net.points();
        let mut tangents = [[I::ZERO; 3]; 2];
        for (axis, step) in [stride, 1].into_iter().enumerate() {
            for i in 0..nu - usize::from(axis == 0) {
                for j in 0..nv - usize::from(axis == 1) {
                    charge(&mut self.admit)?;
                    let k = first + i * stride + j;
                    let a = p[k];
                    charge(&mut self.admit)?;
                    let b = p[k + step];
                    for c in 0..3 {
                        let d = checked(I::p(b[c]) - I::p(a[c]))?;
                        let slot = &mut tangents[axis][c];
                        *slot = if i == 0 && j == 0 { d } else { slot.union(d) };
                    }
                }
            }
        }
        cross(tangents)
    }

    fn normal(&mut self, cell: Cell<'_>) -> Result<[I; 3], Error> {
        let domain = self.net.domain();
        // Either control corner is a valid local origin. Favor the one
        // toward this subcell to reduce cancellation in X' - X W'/W.
        let mut origin: [usize; 2] = from_fn(|i| {
            let p = cell[i];
            let span = I {
                lo: p.knots[p.index],
                hi: p.knots[p.index + 1],
            };
            if p.parameter.mid() > span.mid() {
                p.index
            } else {
                p.index + 1 - self.net.orders()[i] as usize
            }
        });
        let mut pole = None;
        for axis in 0..2 {
            let r = cell[axis].parameter;
            for (end, t) in [r.lo, r.hi].into_iter().enumerate() {
                if self.collapsed[axis][end] && t == domain[axis][end] {
                    origin[axis] = end * (self.net.dimensions()[axis] - 1);
                    pole = Some((axis, end));
                }
            }
        }
        charge(&mut self.admit)?;
        let o = self.net.points()[origin[0] * self.net.dimensions()[1] + origin[1]];
        let d = [
            self.partial(cell, o, [true, false])?,
            self.partial(cell, o, [false, true])?,
        ];
        // H = (X,W) relative to a local origin. W is strictly positive.
        // Drop the common 1/W from both Euclidean derivatives.
        let h = if self.net.weights().is_some() {
            Some(self.partial(cell, o, [false, false])?)
        } else {
            None
        };
        let tangent = |a: Control, b: Control, i: usize| -> Result<[I; 3], Error> {
            let Some(h) = h else { return Ok(a.point) };
            let q = checked(d[i].weight / h.weight)?;
            Ok(from_fn(|j| a.point[j] - b.point[j] * q))
        };
        let mut t = [d[0].point, d[1].point];
        if let Some(h) = h {
            for i in 0..2 {
                t[i] = tangent(d[i], h, i)?;
            }
        }
        if let Some((axis, end)) = pole {
            // At e.g. V = v0, X and Xu vanish identically because the
            // origin is the pole. Over this cell the mean value theorem
            // bounds X/(v-v0) by Xv, and Xu/(v-v0) by Xuv. Divide the
            // U tangent by |v-v0|, preserving orientation for v != v0.
            let mixed = self.partial(cell, o, [true, true])?;
            let other = 1 - axis;
            t[other] = tangent(mixed, d[axis], other)?;
            if end == 1 {
                t[other] = t[other].map(|x| -x);
            }
        }
        cross(t)
    }

    // The scratch point and weight slots hold homogeneous coordinates
    // throughout this computation, including signed derivative weights.
    fn partial(
        &mut self,
        [u, v]: Cell<'_>,
        origin: [f64; 3],
        [du, dv]: [bool; 2],
    ) -> Result<Control, Error> {
        let [nu, nv] = self.net.orders().map(|n| n as usize);
        let stride = self.net.dimensions()[1];
        let rows = &mut self.scratch.left[..nu - usize::from(du)];
        let row = &mut self.scratch.row[..nv];
        let admit = &mut self.admit;
        let points = self.net.points();
        let weights = self.net.weights();
        let load = |k: usize| {
            let Some(weights) = weights else {
                // Polynomial partials only need differences.
                return Control {
                    point: points[k].map(I::p),
                    weight: I::ONE,
                };
            };
            let weight = I::p(weights[k]);
            let point = from_fn(|j| {
                let x = points[k][j];
                if x == origin[j] {
                    I::ZERO
                } else {
                    (I::p(x) - I::p(origin[j])) * weight
                }
            });
            Control { point, weight }
        };
        for (i, out) in rows.iter_mut().enumerate() {
            let first = (u.index + 1 - nu + i) * stride + (v.index + 1 - nv);
            for (j, slot) in row.iter_mut().enumerate() {
                charge(admit)?;
                *slot = load(first + j);
            }
            if du {
                let scale = u.derivative_scale(nu, i)?;
                for (j, slot) in row.iter_mut().enumerate() {
                    charge(admit)?;
                    let b = load(first + stride + j);
                    charge(admit)?;
                    *slot = difference(*slot, b, scale);
                }
            }
            if dv {
                for j in 0..nv - 1 {
                    charge(admit)?;
                    row[j] = difference(row[j], row[j + 1], v.derivative_scale(nv, j)?);
                }
            }
            *out = v.homogeneous(&mut row[..nv - usize::from(dv)], admit)?;
        }
        u.homogeneous(rows, admit)
    }
}

fn cross(t: [[I; 3]; 2]) -> Result<[I; 3], Error> {
    let [a, b] = t;
    let normal = from_fn(|i| {
        let j = (i + 1) % 3;
        let k = (i + 2) % 3;
        a[j] * b[k] - a[k] * b[j]
    });
    for x in normal {
        checked(x)?;
    }
    Ok(normal)
}

fn difference(a: Control, b: Control, scale: I) -> Control {
    Control {
        point: from_fn(|i| (b.point[i] - a.point[i]) * scale),
        weight: (b.weight - a.weight) * scale,
    }
}

impl Piece<'_> {
    // On this nonempty span, degree times consecutive differences
    // divided by their knot widths are the derivative controls. With
    // one fewer control the same span index in homogeneous() skips
    // the first knot, as required by the lower-degree basis.
    fn derivative_scale(self, order: usize, i: usize) -> Result<I, Error> {
        let k = self.index + i + 1;
        checked(I::p((order - 1) as f64) / (I::p(self.knots[k]) - I::p(self.knots[k + 1 - order])))
    }
    fn homogeneous(
        self,
        row: &mut [Control],
        admit: &mut impl FnMut() -> bool,
    ) -> Result<Control, Error> {
        let n = row.len();
        for r in 1..n {
            for j in (r..n).rev() {
                charge(admit)?;
                let t = alpha(
                    self.parameter,
                    self.knots[j + self.index + 1 - n],
                    self.knots[j + self.index + 1 - r],
                )?;
                let (a, b) = (row[j - 1], row[j]);
                row[j] = Control {
                    point: from_fn(|i| a.point[i].lerp(b.point[i], t)),
                    weight: a.weight.lerp(b.weight, t),
                };
            }
        }
        Ok(row[n - 1])
    }
}

#[cfg(test)]
mod tests;
