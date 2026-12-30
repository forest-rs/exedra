// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Deterministic constrained-Delaunay edge legalization.

use crate::TriError;
use alloc::{collections::BinaryHeap, vec::Vec};
use core::cmp::Reverse;

use exedra_math::predicates::{InCircle, Orientation, incircle, orient2d};

#[derive(Copy, Clone, Debug, Eq, PartialEq, Ord, PartialOrd)]
struct Edge {
    vertices: [u32; 2],
}

impl Edge {
    const fn new(a: u32, b: u32) -> Self {
        if a < b {
            Self { vertices: [a, b] }
        } else {
            Self { vertices: [b, a] }
        }
    }
}

/// A checked cover has at most two triangles incident to an edge.
/// Keep the count and queue flag next to the two inline slots.
struct EdgeRecord {
    key: Edge,
    triangles: [usize; 2],
    count: u8,
    queued: bool,
}

impl EdgeRecord {
    fn new(key: Edge) -> Self {
        Self {
            key,
            triangles: [0; 2],
            count: 0,
            queued: false,
        }
    }

    fn incident(&self) -> &[usize] {
        &self.triangles[..usize::from(self.count)]
    }

    fn insert(&mut self, triangle: usize) {
        if let Err(position) = self.incident().binary_search(&triangle) {
            assert!(self.count < 2, "legalization requires a manifold cover");
            self.triangles
                .copy_within(position..usize::from(self.count), position + 1);
            self.triangles[position] = triangle;
            self.count += 1;
        }
    }

    fn remove(&mut self, triangle: usize) {
        if let Ok(position) = self.incident().binary_search(&triangle) {
            self.triangles
                .copy_within(position + 1..usize::from(self.count), position);
            self.count -= 1;
        }
    }
}

/// Flat adjacency is prepared once. Flips reuse the old diagonal's slot;
/// perimeter edge slots and triangle identities remain stable.
struct Adjacency {
    edges: Vec<EdgeRecord>,
    triangle_edges: Vec<[usize; 3]>,
}

impl Adjacency {
    fn new(triangles: &[[u32; 3]]) -> Self {
        Self::build::<false>(triangles).expect("checked cover")
    }

    fn build<const CHECK: bool>(triangles: &[[u32; 3]]) -> Result<Self, TriError> {
        let mut entries = Vec::with_capacity(triangles.len() * 3);
        for (triangle, &vertices) in triangles.iter().enumerate() {
            for (slot, [a, b]) in triangle_edges(vertices).into_iter().enumerate() {
                // One corner offset preserves (triangle, slot) sort order.
                entries.push((Edge::new(a, b), 3 * triangle + slot));
            }
        }
        entries.sort_unstable();
        if CHECK {
            for pair in entries.windows(2) {
                let [(a, i), (b, j)] = [pair[0], pair[1]];
                if a == b
                    && triangle_edges(triangles[i / 3])[i % 3]
                        == triangle_edges(triangles[j / 3])[j % 3]
                {
                    return Err(TriError::InvalidTriangle { triangle: j / 3 });
                }
            }
        }
        let edge_count = usize::from(!entries.is_empty())
            + entries
                .windows(2)
                .filter(|pair| pair[0].0 != pair[1].0)
                .count();
        let mut edges: Vec<EdgeRecord> = Vec::with_capacity(edge_count);
        let mut triangle_edges = alloc::vec![[0; 3]; triangles.len()];
        for (key, corner) in entries {
            let (triangle, slot) = (corner / 3, corner % 3);
            if edges.last().is_none_or(|record| record.key != key) {
                edges.push(EdgeRecord::new(key));
            }
            let edge = edges.len() - 1;
            if CHECK && edges[edge].count == 2 {
                return Err(TriError::InvalidTriangle { triangle });
            }
            edges[edge].insert(triangle);
            triangle_edges[triangle][slot] = edge;
        }
        Ok(Self {
            edges,
            triangle_edges,
        })
    }
}

/// Merge the initial sorted scan with a minimum heap of revisits.
/// Only a popped diagonal can change its key. All slots at or after
/// `next` therefore still have their original keys in sorted order.
/// Each earlier slot can be queued once, so flips never allocate.
struct Worklist {
    next: usize,
    heap: BinaryHeap<Reverse<(Edge, usize)>>,
}

impl Worklist {
    fn new(edges: &[EdgeRecord]) -> Self {
        let interior = edges.iter().filter(|e| e.count == 2).count();
        Self {
            next: 0,
            heap: BinaryHeap::with_capacity(interior),
        }
    }

    fn insert(&mut self, edge: usize, edges: &mut [EdgeRecord]) {
        if edge >= self.next || edges[edge].queued || edges[edge].count != 2 {
            return;
        }
        edges[edge].queued = true;
        self.heap.push(Reverse((edges[edge].key, edge)));
    }

    fn pop(&mut self, edges: &mut [EdgeRecord]) -> Option<usize> {
        while self.next < edges.len() && edges[self.next].count != 2 {
            self.next += 1;
        }
        if self.next < edges.len()
            && self
                .heap
                .peek()
                .is_none_or(|&Reverse((key, _))| edges[self.next].key < key)
        {
            self.next += 1;
            return Some(self.next - 1);
        }
        let Reverse((key, edge)) = self.heap.pop()?;
        debug_assert_eq!(
            key, edges[edge].key,
            "queued diagonal changed before its visit"
        );
        edges[edge].queued = false;
        Some(edge)
    }
}

/// Legalizes unconstrained interior edges and returns the number of flips.
///
/// Boundary edges occur once and cannot enter the worklist. Hole-bridge edges
/// occur twice in the ear-clipped cover, so they correctly behave like other
/// interior edges rather than becoming artificial constraints.
///
/// # Termination and uniqueness
///
/// A strictly illegal edge flips when the opposite vertex lies strictly inside
/// the circumcircle. An exactly cocircular quadrilateral flips only toward the
/// diagonal that contains the lowest input index of its four corners (see
/// [`is_illegal`]). That tie rule is the exact-arithmetic answer for a
/// symbolic perturbation of the standard paraboloid lift, where each vertex is
/// lowered by an infinitesimal amount that decreases with its index: the
/// lowest-index vertex of any cocircular set lies inside every circle through
/// the others. Strict decisions are unchanged by an infinitesimal perturbation,
/// so every flip performed here is a legal Lawson flip on a point set with no
/// cocircular quadruples. Lawson's argument then gives termination, and the
/// constrained Delaunay triangulation of a fixed boundary is unique in general
/// position, so the resulting triangle set does not depend on the ear-clipped
/// cover it started from.
pub(crate) fn legalize_edges(points: &[[f64; 2]], triangles: &mut [[u32; 3]]) -> usize {
    flip_edges(points, triangles, Adjacency::new(triangles))
}

/// Restore the constrained Delaunay property after refining a planar
/// triangulation. Returns the number of diagonal flips.
///
/// Supply a nonoverlapping counter-clockwise cover. Every edge with one
/// incident triangle stays fixed. Every interior diagonal is eligible for
/// flipping. Vertices stay in place and keep their indices. Triangle order
/// and corner order can change even with zero flips.
///
/// # Errors
/// Rejects nonfinite or out-of-range coordinates, invalid indices,
/// nonpositive triangle orientations and inconsistent edge incidence
/// before modifying any triangle. The caller remains responsible for
/// global embedding, including crossings between unrelated triangles.
pub fn legalize(points: &[[f64; 2]], triangles: &mut [[u32; 3]]) -> Result<usize, TriError> {
    if points.len() > u32::MAX as usize {
        return Err(TriError::TooManyVertices);
    }
    crate::validate_coordinates(points, None)?;
    for (triangle, &ids) in triangles.iter().enumerate() {
        if ids.iter().any(|&i| i as usize >= points.len()) {
            return Err(TriError::InvalidTriangle { triangle });
        }
        let [a, b, c] = ids.map(|i| points[i as usize]);
        if orient2d(a, b, c) != Orientation::Ccw {
            return Err(TriError::InvalidTriangle { triangle });
        }
    }
    let adjacency = Adjacency::build::<true>(triangles)?;
    Ok(flip_edges(points, triangles, adjacency))
}

fn flip_edges(points: &[[f64; 2]], triangles: &mut [[u32; 3]], mut adjacency: Adjacency) -> usize {
    let mut worklist = Worklist::new(&adjacency.edges);

    let mut flips = 0;
    while let Some(edge) = worklist.pop(&mut adjacency.edges) {
        let Some(candidate) = flip_candidate(&adjacency, triangles, edge) else {
            continue;
        };
        if !is_illegal(points, triangles, adjacency.edges[edge].key, candidate) {
            continue;
        }
        replace_edge(points, triangles, &mut adjacency, &mut worklist, candidate);
        flips += 1;
    }
    for triangle in &mut *triangles {
        *triangle = canonical_triangle(*triangle);
    }
    triangles.sort_unstable();
    flips
}

#[derive(Copy, Clone, Debug)]
struct Flip {
    edge: usize,
    first_triangle: usize,
    second_triangle: usize,
    first_opposite: u32,
    second_opposite: u32,
}

fn flip_candidate(adjacency: &Adjacency, triangles: &[[u32; 3]], edge: usize) -> Option<Flip> {
    let record = &adjacency.edges[edge];
    let [first_triangle, second_triangle] = *record.incident() else {
        return None;
    };
    Some(Flip {
        edge,
        first_triangle,
        second_triangle,
        first_opposite: opposite_vertex(triangles[first_triangle], record.key)?,
        second_opposite: opposite_vertex(triangles[second_triangle], record.key)?,
    })
}

/// Reports whether `candidate` must flip.
///
/// The quadrilateral must be strictly convex, which the ear-clipped cover and
/// every prior flip already guarantee for a strictly illegal edge; the check
/// keeps degenerate covers from producing inverted triangles. Cocircular ties
/// prefer the diagonal containing the lowest index of the four corners, which
/// the lexicographic edge comparison expresses because the four indices are
/// distinct.
fn is_illegal(points: &[[f64; 2]], triangles: &[[u32; 3]], edge: Edge, candidate: Flip) -> bool {
    let [u, v] = edge.vertices;
    let a = candidate.first_opposite;
    let b = candidate.second_opposite;
    if a == b
        || !strictly_opposite(
            points[a as usize],
            points[b as usize],
            points[u as usize],
            points[v as usize],
        )
    {
        return false;
    }

    let triangle = triangles[candidate.first_triangle];
    let position = incircle(
        points[triangle[0] as usize],
        points[triangle[1] as usize],
        points[triangle[2] as usize],
        points[b as usize],
    );
    match position {
        InCircle::Inside => true,
        InCircle::Outside => false,
        InCircle::Cocircular => Edge::new(a, b) < edge,
    }
}

fn strictly_opposite(a: [f64; 2], b: [f64; 2], u: [f64; 2], v: [f64; 2]) -> bool {
    matches!(
        (orient2d(a, b, u), orient2d(a, b, v)),
        (Orientation::Ccw, Orientation::Cw) | (Orientation::Cw, Orientation::Ccw)
    )
}

fn replace_edge(
    points: &[[f64; 2]],
    triangles: &mut [[u32; 3]],
    adjacency: &mut Adjacency,
    worklist: &mut Worklist,
    candidate: Flip,
) {
    let [u, v] = adjacency.edges[candidate.edge].key.vertices;
    let a = candidate.first_opposite;
    let b = candidate.second_opposite;
    let first = ccw_triangle(points, [a, b, u]);
    let second = ccw_triangle(points, [b, a, v]);
    let old_first = adjacency.triangle_edges[candidate.first_triangle];
    let old_second = adjacency.triangle_edges[candidate.second_triangle];
    let affected = [
        old_first[0],
        old_first[1],
        old_first[2],
        old_second[0],
        old_second[1],
        old_second[2],
    ];

    // Only the popped diagonal changes key. Perimeter edges still
    // awaiting their first visit keep their place in the sorted scan.
    debug_assert!(
        candidate.edge < worklist.next && !adjacency.edges[candidate.edge].queued,
        "only the popped diagonal may change key"
    );
    for (triangle, edges) in [
        (candidate.first_triangle, old_first),
        (candidate.second_triangle, old_second),
    ] {
        for edge in edges {
            adjacency.edges[edge].remove(triangle);
        }
    }
    adjacency.edges[candidate.edge].key = Edge::new(a, b);
    for (index, vertices) in [
        (candidate.first_triangle, first),
        (candidate.second_triangle, second),
    ] {
        triangles[index] = vertices;
        for (slot, [left, right]) in triangle_edges(vertices).into_iter().enumerate() {
            let key = Edge::new(left, right);
            let edge = *affected
                .iter()
                .find(|&&edge| adjacency.edges[edge].key == key)
                .expect("flipped triangle uses only its diagonal and perimeter");
            adjacency.edges[edge].insert(index);
            adjacency.triangle_edges[index][slot] = edge;
        }
    }
    for edge in affected {
        worklist.insert(edge, &mut adjacency.edges);
    }
}

fn ccw_triangle(points: &[[f64; 2]], mut triangle: [u32; 3]) -> [u32; 3] {
    if orient2d(
        points[triangle[0] as usize],
        points[triangle[1] as usize],
        points[triangle[2] as usize],
    ) == Orientation::Cw
    {
        triangle.swap(1, 2);
    }
    debug_assert_eq!(
        orient2d(
            points[triangle[0] as usize],
            points[triangle[1] as usize],
            points[triangle[2] as usize],
        ),
        Orientation::Ccw,
        "a convex edge flip must emit nondegenerate triangles"
    );
    triangle
}

const fn triangle_edges([a, b, c]: [u32; 3]) -> [[u32; 2]; 3] {
    [[a, b], [b, c], [c, a]]
}

fn opposite_vertex(triangle: [u32; 3], edge: Edge) -> Option<u32> {
    triangle
        .into_iter()
        .find(|vertex| !edge.vertices.contains(vertex))
}

const fn canonical_triangle([a, b, c]: [u32; 3]) -> [u32; 3] {
    if a < b && a < c {
        [a, b, c]
    } else if b < c {
        [b, c, a]
    } else {
        [c, a, b]
    }
}

/// Counts edges the legalization loop would still flip.
///
/// Zero means every unconstrained interior edge is locally Delaunay under the
/// crate's cocircular tie rule; the count is a test oracle for the property
/// [`legalize_edges`] claims to establish.
#[cfg(test)]
pub(crate) fn illegal_edge_count(points: &[[f64; 2]], triangles: &[[u32; 3]]) -> usize {
    let adjacency = Adjacency::new(triangles);
    adjacency
        .edges
        .iter()
        .enumerate()
        .filter(|&(edge, record)| {
            flip_candidate(&adjacency, triangles, edge)
                .is_some_and(|candidate| is_illegal(points, triangles, record.key, candidate))
        })
        .count()
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::collections::BTreeSet;

    #[test]
    fn worklist_merges_rekeyed_diagonals_with_the_unvisited_edges_in_order() {
        let mut edges: Vec<_> = (0..32)
            .map(|i| {
                let mut edge = EdgeRecord::new(Edge::new(i * 32, 100_000 + i));
                edge.insert(0);
                if i % 5 != 0 {
                    edge.insert(1);
                }
                edge
            })
            .collect();
        let mut queue = Worklist::new(&edges);
        let capacity = queue.heap.capacity();
        let mut expected: BTreeSet<_> = edges
            .iter()
            .enumerate()
            .filter(|(_, e)| e.count == 2)
            .map(|(i, e)| (e.key, i))
            .collect();
        let mut random = 0x8b1c_8d4f_29a1_7f03_u64;
        for _ in 0..4096 {
            random ^= random << 13;
            random ^= random >> 7;
            random ^= random << 17;
            let (_, diagonal) = expected.pop_first().unwrap();
            assert_eq!(queue.pop(&mut edges), Some(diagonal));
            edges[diagonal].key.vertices[0] = (random % 1024) as u32;
            for edge in [diagonal, (random % 32) as usize, diagonal] {
                queue.insert(edge, &mut edges);
                if edges[edge].count == 2 {
                    expected.insert((edges[edge].key, edge));
                }
            }
            assert_eq!(queue.heap.capacity(), capacity);
            for &Reverse((key, edge)) in &queue.heap {
                assert_eq!(key, edges[edge].key);
                assert!(edge < queue.next && edges[edge].queued);
                assert!(expected.contains(&(edges[edge].key, edge)));
            }
        }
        while let Some((_, wanted)) = expected.pop_first() {
            assert_eq!(queue.pop(&mut edges), Some(wanted));
        }
        assert_eq!(queue.pop(&mut edges), None);
    }

    use crate::TriError;
    use alloc::vec::Vec;

    /// Rational-rotation near-circle: convex, no exactly cocircular quadruple
    /// is guaranteed, but many near-ties exercise the exact incircle path.
    fn near_circle(count: usize) -> Vec<[f64; 2]> {
        let step = 4.0 / count as f64;
        let mut points = Vec::with_capacity(count);
        let (mut x, mut y) = (10.0_f64, 0.0_f64);
        for _ in 0..count {
            points.push([x, y]);
            let next_x = x - y * step;
            let next_y = y + x * step;
            x = next_x;
            y = next_y;
        }
        points
    }

    fn fan(count: u32, apex: u32) -> Vec<[u32; 3]> {
        (1..count - 1)
            .map(|offset| {
                let b = (apex + offset) % count;
                let c = (apex + offset + 1) % count;
                [apex, b, c]
            })
            .collect()
    }

    #[test]
    fn legalized_result_is_independent_of_the_initial_cover() {
        // Uniqueness under the symbolic perturbation: every fan of the same
        // convex ring legalizes to one triangle set, and that set has no
        // remaining illegal edge.
        for count in [5_u32, 8, 13, 16, 29] {
            let points = near_circle(count as usize);
            let mut reference = fan(count, 0);
            legalize_edges(&points, &mut reference);
            assert_eq!(illegal_edge_count(&points, &reference), 0);
            for apex in 1..count {
                let mut triangles = fan(count, apex);
                legalize_edges(&points, &mut triangles);
                assert_eq!(triangles, reference, "count {count} apex {apex}");
                assert_eq!(legalize_edges(&points, &mut triangles), 0, "idempotent");
            }
        }
    }

    #[test]
    fn exactly_cocircular_fans_agree_on_the_lowest_index_rule() {
        // Eight exactly cocircular points: integer coordinates on the circle
        // of radius five. Every fan must legalize to the fan from vertex 0.
        let points = [
            [5.0, 0.0],
            [4.0, 3.0],
            [3.0, 4.0],
            [0.0, 5.0],
            [-3.0, 4.0],
            [-4.0, 3.0],
            [-5.0, 0.0],
            [0.0, -5.0],
        ];
        let expected = fan(8, 0);
        for apex in 0..8 {
            let mut triangles = fan(8, apex);
            legalize_edges(&points, &mut triangles);
            assert_eq!(triangles, expected, "apex {apex}");
            assert_eq!(illegal_edge_count(&points, &triangles), 0);
        }
    }

    #[test]
    fn checked_legalization_rejects_invalid_covers_before_flipping() {
        let points = [[4.9, 4.9], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0], [8., 8.]];
        for bad in [[0, 1, 5], [0, 0, 1], [1, 0, 3], [3, 0, 4], [3, 1, 4]] {
            let source = [[3, 0, 1], [3, 1, 2], bad];
            let mut cover = source;
            assert_eq!(
                legalize(&points, &mut cover),
                Err(TriError::InvalidTriangle { triangle: 2 })
            );
            assert_eq!(source, cover);
        }
        let mut cover = [[3, 0, 1], [3, 1, 2]];
        assert_eq!(legalize(&points, &mut cover), Ok(1));
        assert_eq!(cover, [[0, 1, 2], [0, 2, 3]]);
        assert_eq!(legalize(&points, &mut cover), Ok(0));
    }

    #[test]
    fn flips_an_illegal_diagonal() {
        // This asymmetric convex quad starts on the strictly illegal
        // diagonal, which must flip exactly once to the legal alternative.
        let points = [[4.9, 4.9], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]];
        let mut triangles = [[3, 0, 1], [3, 1, 2]];
        assert_eq!(legalize_edges(&points, &mut triangles), 1);
        assert_eq!(triangles, [[0, 1, 2], [0, 2, 3]]);
    }

    #[test]
    fn exact_cocircular_tie_chooses_the_lower_diagonal() {
        // A square makes both diagonals geometrically legal, so the stable
        // lowest-index tie rule must pick one and then be idempotent.
        let points = [[1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0]];
        let mut triangles = [[3, 0, 1], [1, 2, 3]];
        assert_eq!(legalize_edges(&points, &mut triangles), 1);
        assert_eq!(triangles, [[0, 1, 2], [0, 2, 3]]);

        assert_eq!(legalize_edges(&points, &mut triangles), 0);
        assert_eq!(triangles, [[0, 1, 2], [0, 2, 3]]);
    }

    #[test]
    fn boundary_and_concave_union_edges_do_not_flip() {
        // The only shared edge borders a non-convex union of two triangles;
        // treating it as a flip candidate would invert the replacement.
        let points = [[0.0, 0.0], [2.0, 0.0], [1.0, 0.5], [0.0, 2.0]];
        let mut triangles = [[0, 1, 2], [0, 2, 3]];
        assert_eq!(legalize_edges(&points, &mut triangles), 0);
    }
}
