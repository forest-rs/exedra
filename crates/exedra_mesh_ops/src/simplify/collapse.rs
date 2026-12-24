// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{Point, Row, SimplifyOptions, SimplifyStats, normal};
use alloc::{vec, vec::Vec};
use exedra_math::{add, cross, dot, norm, promote, scale, sub};

// Sum of squared distances to the incident input planes. Store this
// polynomial in coordinates relative to the current vertex to avoid
// subtracting squared world coordinates when evaluating a small edit.
// Q(x) = x' A x + 2 b' x + c, with symmetric A.
#[derive(Clone, Default)]
struct Quadric {
    diagonal: Point,
    off: Point, // xy, yz, zx
    linear: Point,
    constant: f64,
}

impl Quadric {
    fn plane(n: Point) -> Self {
        let [x, y, z] = scale(n, 1. / norm(n));
        Self {
            diagonal: [x * x, y * y, z * z],
            off: [x * y, y * z, z * x],
            ..Self::default()
        }
    }

    fn apply(&self, [x, y, z]: Point) -> Point {
        let [xx, yy, zz] = self.diagonal;
        let [xy, yz, zx] = self.off;
        [
            xx * x + xy * y + zx * z,
            xy * x + yy * y + yz * z,
            zx * x + yz * y + zz * z,
        ]
    }

    fn evaluate(&self, d: Point) -> f64 {
        (dot(d, add(self.apply(d), scale(self.linear, 2.))) + self.constant).max(0.)
    }

    fn translated(&self, d: Point) -> Self {
        Self {
            linear: add(self.linear, self.apply(d)),
            constant: self.evaluate(d),
            ..*self
        }
    }

    fn merge(&mut self, q: &Self) {
        self.diagonal = add(self.diagonal, q.diagonal);
        self.off = add(self.off, q.off);
        self.linear = add(self.linear, q.linear);
        self.constant += q.constant;
    }
}

struct Candidate {
    cost: f64,
    length: f64,
    from: u32,
    to: u32,
}

// Intrusive lists of incident corners. Each pass rebuilds them in the
// same two allocations, even when the number of incident faces changes.
struct Stars {
    first: Vec<usize>,
    next: Vec<usize>,
}

impl Stars {
    fn rebuild(&mut self, rows: &[Row]) {
        self.first.fill(usize::MAX);
        for (i, t) in rows.iter().enumerate() {
            for (j, &id) in t.ids.iter().enumerate() {
                let c = 3 * i + j;
                self.next[c] = self.first[id as usize];
                self.first[id as usize] = c;
            }
        }
    }

    fn at(&self, id: u32) -> impl Iterator<Item = (usize, usize)> + '_ {
        let mut c = self.first[id as usize];
        core::iter::from_fn(move || {
            if c == usize::MAX {
                return None;
            }
            let current = c;
            c = self.next[current];
            Some((current / 3, current % 3))
        })
    }

    // The endpoints are interior vertices of a consistently wound
    // manifold. Each neighbor occurs exactly once as an outgoing edge.
    // Their common neighbors must be just the two opposite vertices.
    // A shared *edge* in both links would be the opposite edge of a
    // tetrahedron, which in this case forces both valences to be three.
    fn link_ok(&self, rows: &[Row], from: u32, to: u32, marked: &mut [bool]) -> bool {
        let mut degree = 0;
        for (i, j) in self.at(from) {
            marked[rows[i].ids[(j + 1) % 3] as usize] = true;
            degree += 1;
        }
        let mut other_degree = 0;
        let mut common = 0;
        for (i, j) in self.at(to) {
            other_degree += 1;
            common += usize::from(marked[rows[i].ids[(j + 1) % 3] as usize]);
        }
        for (i, j) in self.at(from) {
            marked[rows[i].ids[(j + 1) % 3] as usize] = false;
        }
        common == 2 && (degree != 3 || other_degree != 3)
    }

    fn orientation_ok(&self, positions: &[[f32; 3]], rows: &[Row], from: u32, to: u32) -> bool {
        self.at(from).all(|(i, j)| {
            let row = &rows[i];
            if row.ids.contains(&to) {
                return true;
            }
            let mut ids = row.ids;
            ids[j] = to;
            let Some(n) = normal(positions, ids) else {
                return false;
            };
            let [a, b, c] = row.ids.map(|id| promote(positions[id as usize]));
            dot(n, row.original) > 0. && dot(n, cross(sub(b, a), sub(c, a))) > 0.
        })
    }

    // At each removed coface, two previously separated triangles
    // become neighbors. Individually valid normals can still produce
    // a flat fold here (for example when reducing a small closed shell).
    fn joined_edges_ok(&self, positions: &[[f32; 3]], rows: &[Row], from: u32, to: u32) -> bool {
        use exedra_math::predicates::{Orientation3d, orient3d};
        let other = |v, common| {
            self.at(v)
                .find_map(|(i, _)| {
                    let ids = rows[i].ids;
                    if !ids.contains(&common) {
                        return None;
                    }
                    ids.into_iter()
                        .find(|&id| id != from && id != to && id != common)
                })
                .expect("each interior edge has two incident faces")
        };
        for (i, _) in self.at(from) {
            let ids = rows[i].ids;
            if !ids.contains(&to) {
                continue;
            }
            let common = ids.into_iter().find(|&id| id != from && id != to).unwrap();
            let [p, q, a, b] = [to, common, other(from, common), other(to, common)]
                .map(|v| promote(positions[v as usize]));
            let edge = sub(q, p);
            if dot(cross(edge, sub(a, p)), cross(edge, sub(b, p))) > 0.
                && orient3d(p, q, a, b) == Orientation3d::Coplanar
            {
                return false;
            }
        }
        true
    }

    fn sample(&self, rows: &[Row], to: u32) -> usize {
        // The destination is unlocked. Its entire fan represents one
        // attribute chart by contract. Pick a deterministic sample.
        let c = self.first[to as usize];
        rows[c / 3].corners[c % 3]
    }

    fn contract(&self, rows: &mut [Row], from: u32, to: u32, sample: usize, dirty: &mut [bool]) {
        dirty[from as usize] = true;
        for (i, j) in self.at(from) {
            let row = &mut rows[i];
            // No later candidate in this pass may read an altered star.
            dirty[row.ids[(j + 1) % 3] as usize] = true;
            row.ids[j] = to;
            row.corners[j] = sample;
        }
    }
}

pub(super) fn reduce(
    positions: &[[f32; 3]],
    rows: &mut Vec<Row>,
    locked: &[bool],
    options: &SimplifyOptions<'_>,
    stats: &mut SimplifyStats,
) {
    let n = positions.len();
    let mut quadrics = vec![Quadric::default(); n];
    for row in rows.iter() {
        let plane = Quadric::plane(row.original);
        for id in row.ids {
            quadrics[id as usize].merge(&plane);
        }
    }
    let mut travel = vec![0.0_f64; n];
    let mut stars = Stars {
        first: vec![usize::MAX; n],
        next: vec![usize::MAX; 3 * rows.len()],
    };
    let mut marked = vec![false; n];
    let mut dirty = vec![false; n];
    let mut candidates = Vec::with_capacity(3 * rows.len());
    let delta = |from: usize, to: usize| sub(promote(positions[to]), promote(positions[from]));
    while rows.len() > options.target_triangles {
        stats.passes += 1;
        candidates.clear();
        for row in rows.iter() {
            for j in 0..3 {
                let from = row.ids[j];
                let to = row.ids[(j + 1) % 3];
                let (a, b) = (from as usize, to as usize);
                if locked[a] || locked[b] {
                    continue;
                }
                let d = delta(a, b);
                let length = norm(d);
                if travel[a] + length > options.max_displacement {
                    stats.displacement_rejections += 1;
                    continue;
                }
                candidates.push(Candidate {
                    cost: quadrics[a].evaluate(d) + quadrics[b].constant,
                    length,
                    from,
                    to,
                });
            }
        }
        let compare = |a: &Candidate, b: &Candidate| {
            a.cost
                .total_cmp(&b.cost)
                .then_with(|| a.length.total_cmp(&b.length))
                .then_with(|| (a.from, a.to).cmp(&(b.from, b.to)))
        };
        stars.rebuild(rows);
        dirty.fill(false);
        let mut remaining = rows.len();
        // Rank the cheapest eighth first. After a productive batch, newly
        // available short edges can cost far less than the old tail. Refresh
        // their costs before contracting in higher-curvature regions.
        let split = candidates.len() - candidates.len() / 8;
        if split < candidates.len() {
            candidates.select_nth_unstable_by(split, |a, b| compare(b, a));
        }
        // Give the second batch room for comparable costs, including
        // exact ties on flat sheets. This is a ranking heuristic, never
        // an error bound. Fall back to the full tail if the cheap edges
        // cannot retire even 1/64 of the rows, to avoid tiny passes.
        let ceiling = candidates.get(split).map_or(f64::INFINITY, |c| 2. * c.cost);
        let refresh_at = rows.len() - rows.len().div_ceil(64);
        for start in [split, 0] {
            if start == 0 {
                candidates.retain(|c| {
                    !dirty[c.from as usize]
                        && !dirty[c.to as usize]
                        && (remaining > refresh_at || c.cost <= ceiling)
                });
            }
            candidates[start..].sort_unstable_by(compare);
            for &Candidate {
                from,
                to,
                length,
                cost,
            } in &candidates[start..]
            {
                if remaining <= refresh_at && cost > ceiling {
                    break;
                }
                let (a, b) = (from as usize, to as usize);
                if dirty[a] || dirty[b] {
                    continue;
                }
                if !stars.link_ok(rows, from, to, &mut marked) {
                    stats.link_rejections += 1;
                    continue;
                }
                if !stars.orientation_ok(positions, rows, from, to)
                    || !stars.joined_edges_ok(positions, rows, from, to)
                {
                    stats.orientation_rejections += 1;
                    continue;
                }
                let sample = stars.sample(rows, to);
                if !options.protected_uvs.is_empty()
                    && stars.at(from).any(|(i, j)| {
                        let row = &rows[i];
                        !row.ids.contains(&to)
                            && options
                                .protected_uvs
                                .iter()
                                .any(|uv| !uv.preserves(row, j, to, sample))
                    })
                {
                    stats.uv_rejections += 1;
                    continue;
                }
                if !options.uv_quality.is_empty()
                    && stars.at(from).any(|(i, j)| {
                        let mut ids = rows[i].ids;
                        if ids.contains(&to) {
                            return false;
                        }
                        let mut corners = rows[i].corners;
                        ids[j] = to;
                        corners[j] = sample;
                        options.uv_quality.iter().any(|q| {
                            if let Err(issue) =
                                q.check(&options.protected_uvs[q.set], positions, ids, corners)
                            {
                                stats.first_uv_quality_rejection.get_or_insert(
                                    super::UvQualityRejection {
                                        set: q.set,
                                        face: rows[i].face,
                                        source_corners: corners,
                                        issue,
                                    },
                                );
                                return true;
                            }
                            false
                        })
                    })
                {
                    stats.uv_quality_rejections += 1;
                    continue;
                }
                let merged = quadrics[a].translated(delta(a, b));
                quadrics[b].merge(&merged);
                travel[b] = travel[b].max(travel[a] + length);
                stats.max_displacement = stats.max_displacement.max(travel[b]);
                stars.contract(rows, from, to, sample, &mut dirty);
                stats.collapses += 1;
                remaining -= 2;
                if remaining <= options.target_triangles {
                    break;
                }
            }
            candidates.truncate(start);
            if remaining <= options.target_triangles {
                break;
            }
        }
        if remaining == rows.len() {
            break;
        }
        rows.retain(|row| {
            let [a, b, c] = row.ids;
            a != b && b != c && c != a
        });
        debug_assert_eq!(
            remaining,
            rows.len(),
            "each interior collapse removes two faces"
        );
    }
}
