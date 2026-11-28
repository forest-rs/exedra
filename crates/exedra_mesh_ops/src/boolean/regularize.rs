// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Edge-contact regularization of assembled Boolean faces.
//!
//! A Boolean result can be two regions of solid that touch only along an edge:
//! the union of boxes sharing an edge, or a difference that cuts one region
//! into two pieces meeting along a line. Four selected faces then use that
//! edge, which a half-edge mesh cannot represent. The regularized solid is
//! still well defined, though: around the edge, solid and empty wedges
//! alternate, and each solid wedge is bounded by two consecutive faces. Pairing
//! the faces by wedge and giving each wedge its own copies of the edge's
//! vertices yields closed shells that touch geometrically but not
//! topologically, which is what the regularized set operation means.
//!
//! The pairing uses the faces' outward normals: a face whose loop runs along
//! the edge direction has its solid on the clockwise side when viewed down
//! that direction, so it pairs with the face before it in counter-clockwise
//! order, which must run the other way. Vertices are then split by fans: two
//! corners at a vertex belong to one fan when paired faces share an edge
//! there. Every fan after the first receives a new vertex at the same
//! position. Any contact the pairing cannot order unambiguously is refused.

use alloc::vec::Vec;

use exedra_math::predicates::{Orientation, orient2d};
use exedra_math::{cross, dot, promote, sub};
use hashbrown::HashMap;

/// Splits shared vertices so that every edge of `loops` has exactly two
/// incident faces.
///
/// `positions` holds one stored position per builder vertex; copies are
/// appended to it. Returns, for each appended vertex, the builder vertex it
/// copies, or `None` when an edge contact cannot be regularized.
pub(super) fn separate_edge_contacts(
    loops: &mut [Vec<u32>],
    positions: &mut Vec<[f32; 3]>,
) -> Option<Vec<u32>> {
    let mut offsets = Vec::with_capacity(loops.len() + 1);
    let mut total = 0_usize;
    for face_loop in loops.iter() {
        offsets.push(total);
        total += face_loop.len();
    }
    offsets.push(total);

    // Directed uses of each undirected edge, in face-loop order.
    let mut uses: HashMap<(u32, u32), Vec<EdgeUse>> = HashMap::new();
    for (face, face_loop) in loops.iter().enumerate() {
        for k in 0..face_loop.len() {
            let (a, b) = (face_loop[k], face_loop[(k + 1) % face_loop.len()]);
            uses.entry((a.min(b), a.max(b)))
                .or_default()
                .push((face, k));
        }
    }
    let mut edges: Vec<_> = uses.into_iter().collect();
    edges.sort_unstable_by_key(|(key, _)| *key);

    let mut parents: Vec<usize> = (0..total).collect();
    let corner = |face: usize, k: usize| offsets[face] + k % loops[face].len();
    for ((low, high), edge_uses) in &edges {
        let forward = |&(face, k): &EdgeUse| loops[face][k] == *low;
        let pairs = if edge_uses.len() == 2 {
            alloc::vec![(edge_uses[0], edge_uses[1])]
        } else {
            pair_by_wedge(loops, positions, *low, *high, edge_uses)?
        };
        for (first, second) in pairs {
            if forward(&first) == forward(&second) {
                return None;
            }
            // `first` runs p -> q at corners k, k + 1; `second` runs q -> p.
            union(
                &mut parents,
                corner(first.0, first.1),
                corner(second.0, second.1 + 1),
            );
            union(
                &mut parents,
                corner(first.0, first.1 + 1),
                corner(second.0, second.1),
            );
        }
    }

    // Each fan beyond a vertex's first gets its own copy, in corner order.
    let mut copies = Vec::new();
    let mut fan_vertex: HashMap<usize, u32> = HashMap::new();
    let mut claimed: HashMap<u32, usize> = HashMap::new();
    for face in 0..loops.len() {
        for k in 0..loops[face].len() {
            let root = find(&mut parents, offsets[face] + k);
            let vertex = loops[face][k];
            let target = *fan_vertex.entry(root).or_insert_with(|| {
                if claimed.contains_key(&vertex) {
                    let copy = u32::try_from(positions.len()).expect("builder index fits u32");
                    positions.push(positions[vertex as usize]);
                    copies.push(vertex);
                    copy
                } else {
                    claimed.insert(vertex, root);
                    vertex
                }
            });
            loops[face][k] = target;
        }
    }

    // A contact whose fans do not separate at either end cannot be expressed
    // without a multi-edge; refuse instead of returning a non-manifold loop set.
    let mut counts: HashMap<(u32, u32), u32> = HashMap::new();
    for face_loop in loops.iter() {
        for k in 0..face_loop.len() {
            let (a, b) = (face_loop[k], face_loop[(k + 1) % face_loop.len()]);
            let count = counts.entry((a.min(b), a.max(b))).or_default();
            *count += 1;
            if *count > 2 {
                return None;
            }
        }
    }
    Some(copies)
}

/// One directed use of an edge: face slot and the loop position it starts at.
type EdgeUse = (usize, usize);

/// Pairs the faces around one edge by the solid wedge between them.
fn pair_by_wedge(
    loops: &[Vec<u32>],
    positions: &[[f32; 3]],
    low: u32,
    high: u32,
    edge_uses: &[EdgeUse],
) -> Option<Vec<(EdgeUse, EdgeUse)>> {
    if !edge_uses.len().is_multiple_of(2) {
        return None;
    }
    let origin = promote(positions[low as usize]);
    let direction = sub(promote(positions[high as usize]), origin);
    let reference = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        .into_iter()
        .min_by(|a, b| {
            dot(*a, direction)
                .abs()
                .total_cmp(&dot(*b, direction).abs())
        })
        .expect("three axes");
    let first_axis = cross(direction, reference);
    let second_axis = cross(direction, first_axis);
    let mut around: Vec<(f64, bool, EdgeUse)> = Vec::with_capacity(edge_uses.len());
    for &(face, k) in edge_uses {
        let forward = loops[face][k] == low;
        let along = if forward {
            direction
        } else {
            sub([0.0; 3], direction)
        };
        let wing = cross(newell_normal(&loops[face], positions), along);
        let angle = pseudo_angle(dot(wing, first_axis), dot(wing, second_axis))?;
        around.push((angle, forward, (face, k)));
    }
    around.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
    if around.windows(2).any(|pair| pair[0].0 == pair[1].0) {
        // Coincident wings: overlapping faces, not a regularizable contact.
        return None;
    }
    let count = around.len();
    let mut pairs = Vec::with_capacity(count / 2);
    for (index, &(_, forward, edge_use)) in around.iter().enumerate() {
        if !forward {
            continue;
        }
        let (_, previous_forward, previous) = around[(index + count - 1) % count];
        if previous_forward {
            return None;
        }
        pairs.push((edge_use, previous));
    }
    (pairs.len() * 2 == count).then_some(pairs)
}

fn newell_normal(face_loop: &[u32], positions: &[[f32; 3]]) -> [f64; 3] {
    let mut normal = [0.0_f64; 3];
    for (index, &vertex) in face_loop.iter().enumerate() {
        let a = promote(positions[vertex as usize]);
        let b = promote(positions[face_loop[(index + 1) % face_loop.len()] as usize]);
        normal[0] += (a[1] - b[1]) * (a[2] + b[2]);
        normal[1] += (a[2] - b[2]) * (a[0] + b[0]);
        normal[2] += (a[0] - b[0]) * (a[1] + b[1]);
    }
    normal
}

/// A monotone stand-in for `atan2(y, x)` over `[0, 4)`, free of trigonometry.
fn pseudo_angle(x: f64, y: f64) -> Option<f64> {
    let norm = x.abs() + y.abs();
    if norm == 0.0 || !norm.is_finite() {
        return None;
    }
    let (x, y) = (x / norm, y / norm);
    Some(if y >= 0.0 { 1.0 - x } else { 3.0 + x })
}

fn find(parents: &mut [usize], mut index: usize) -> usize {
    while parents[index] != index {
        parents[index] = parents[parents[index]];
        index = parents[index];
    }
    index
}

fn union(parents: &mut [usize], left: usize, right: usize) {
    let (left, right) = (find(parents, left), find(parents, right));
    if left != right {
        let (root, child) = (left.min(right), left.max(right));
        parents[child] = root;
    }
}

/// Inserts boundary vertices that lie exactly on a face edge they are not
/// part of, where the opposite side of that edge reaches its far end only
/// through them. Returns whether any face changed.
///
/// A directed edge `x -> y` with no reverse is matched when unmatched edges
/// lead from `y` back to `x` through vertices exactly collinear with, and
/// strictly between, `x` and `y`; those vertices then join the face loop.
pub(super) fn close_seam_t_junctions(loops: &mut [Vec<u32>], positions: &[[f32; 3]]) -> bool {
    let mut directed: HashMap<(u32, u32), (usize, usize)> = HashMap::new();
    for (face, face_loop) in loops.iter().enumerate() {
        for k in 0..face_loop.len() {
            directed.insert(
                (face_loop[k], face_loop[(k + 1) % face_loop.len()]),
                (face, k),
            );
        }
    }
    let unmatched: Vec<(u32, u32)> = {
        let mut edges: Vec<_> = directed
            .keys()
            .copied()
            .filter(|&(x, y)| !directed.contains_key(&(y, x)))
            .collect();
        edges.sort_unstable();
        edges
    };
    let mut outgoing: HashMap<u32, Vec<u32>> = HashMap::new();
    for &(x, y) in &unmatched {
        outgoing.entry(x).or_default().push(y);
    }
    let between = |x: u32, y: u32, w: u32| {
        let [a, b, p] = [x, y, w].map(|index| promote(positions[index as usize]));
        p != a
            && p != b
            && (0..3).all(|axis| (a[axis].min(b[axis])..=a[axis].max(b[axis])).contains(&p[axis]))
            && [(0, 1), (1, 2), (2, 0)].into_iter().all(|(u, v)| {
                orient2d([a[u], a[v]], [b[u], b[v]], [p[u], p[v]]) == Orientation::Collinear
            })
    };
    let mut insertions: Vec<(usize, usize, Vec<u32>)> = Vec::new();
    for &(x, y) in &unmatched {
        // Walk unmatched edges from y towards x along the segment.
        let mut path = Vec::new();
        let mut current = y;
        let mut found = false;
        for _ in 0..unmatched.len() {
            let Some(next) = outgoing.get(&current).and_then(|nexts| {
                nexts
                    .iter()
                    .copied()
                    .find(|&next| next == x || between(x, y, next))
            }) else {
                break;
            };
            if next == x {
                found = true;
                break;
            }
            path.push(next);
            current = next;
        }
        if found && !path.is_empty() {
            let (face, k) = directed[&(x, y)];
            path.reverse();
            insertions.push((face, k, path));
        }
    }
    if insertions.is_empty() {
        return false;
    }
    // Insert from the back of each loop so earlier positions stay valid.
    insertions.sort_unstable_by_key(|insertion| core::cmp::Reverse((insertion.0, insertion.1)));
    for (face, k, path) in insertions {
        let at = k + 1;
        loops[face].splice(at..at, path);
    }
    true
}

/// Number of edge-connected face components of `mesh`.
#[cfg(test)]
pub(super) fn shell_count(mesh: &exedra_mesh::Mesh) -> usize {
    let faces: Vec<_> = mesh.faces().collect();
    let slot = |face: exedra_mesh::FaceId| faces.iter().position(|&f| f == face);
    let mut seen = alloc::vec![false; faces.len()];
    let mut shells = 0;
    for start in 0..faces.len() {
        if seen[start] {
            continue;
        }
        shells += 1;
        seen[start] = true;
        let mut stack = alloc::vec![start];
        while let Some(index) = stack.pop() {
            for half_edge in mesh.face_loop(faces[index]) {
                let Some(next) = mesh
                    .twin(half_edge)
                    .and_then(|twin| mesh.face(twin))
                    .and_then(slot)
                else {
                    continue;
                };
                if !seen[next] {
                    seen[next] = true;
                    stack.push(next);
                }
            }
        }
    }
    shells
}
