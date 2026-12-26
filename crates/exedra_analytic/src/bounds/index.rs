// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{Body, Bounds, BoundsError, Curve, FaceId};
use alloc::vec::Vec;

type Enclosure = [[f64; 3]; 2];

/// A snapshot of one body's face enclosures for repeated pair searches.
///
/// Each leaf includes the complete support rectangle, incident 3D curves and
/// authoritative vertices. These can differ within the modelling tolerance.
/// Full orbits and control hulls can make the enclosures loose. Keep the
/// body's revision with the index. Construction needs no mesh or closed shell.
#[derive(Debug)]
pub struct FaceIndex {
    // Leaves occupy the first n slots in source order. Branches follow
    // their children, so the last slot is always the root.
    nodes: Vec<Node>,
}

#[derive(Debug)]
struct Node {
    bounds: Enclosure,
    kind: Kind,
}

#[derive(Debug, Clone, Copy)]
enum Kind {
    Leaf(FaceId),
    Branch([usize; 2]),
}

/// Work performed by a face-pair search.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct FacePairWork {
    /// Box comparisons, including internal nodes and rejections.
    pub box_tests: usize,
    /// Distinct leaf pairs delivered to the caller.
    pub candidates: usize,
}

/// Why a face-pair search could not complete.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FacePairError {
    /// The gap was negative or non-finite.
    InvalidGap,
    /// Another comparison was needed. Already visited pairs are incomplete.
    SearchLimit(FacePairWork),
}

impl core::fmt::Display for FacePairError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidGap => f.write_str("face search needs a finite non-negative gap"),
            Self::SearchLimit(work) => write!(
                f,
                "face search incomplete after {} box tests and {} candidates",
                work.box_tests, work.candidates
            ),
        }
    }
}
impl core::error::Error for FacePairError {}

fn enclose<F, E>(body: &Body<F, E>, id: FaceId) -> Result<Enclosure, BoundsError> {
    let face = &body.faces()[id.index()];
    let mut bounds = Bounds(face.surface.conservative_bounds(face.domain)?);
    for &loop_id in &face.loops {
        for coedge in &body.loops()[loop_id.index()].coedges {
            let edge = &body.edges()[coedge.edge.index()];
            bounds.point(body.vertices()[edge.start.index()])?;
            bounds.point(body.vertices()[edge.end.index()])?;
            match edge.regular() {
                // Retain the positive-weight hull without knot insertion
                // or rounded intermediate controls on a subrange.
                Some((Curve::Nurbs(n), _)) => {
                    for &p in n.curve().points() {
                        bounds.point(p)?;
                    }
                }
                Some((curve, range)) => bounds.include(curve.conservative_bounds(range)?)?,
                None => {} // Collapsed boundary at an authoritative vertex.
            }
        }
    }
    // Apply the evaluation allowance to the complete box, including raw
    // spline controls outside the supporting domain.
    bounds.finish()
}

impl FaceIndex {
    /// Enclose all faces of one body in body-local coordinates.
    ///
    /// # Errors
    /// Returns [`BoundsError`] for an empty body or the first unrepresentable
    /// face in source order. No face is silently omitted.
    pub fn build<F, E>(body: &Body<F, E>) -> Result<Self, BoundsError> {
        let n = body.faces().len();
        if n == 0 {
            return Err(BoundsError::EmptyBody);
        }
        let mut nodes = Vec::with_capacity(2 * n - 1);
        for i in 0..n {
            let id = FaceId(crate::usize_to_u32(i));
            let bounds =
                enclose(body, id).map_err(|_| BoundsError::NumericLimit { face: Some(id) })?;
            nodes.push(Node {
                bounds,
                kind: Kind::Leaf(id),
            });
        }
        let mut order: Vec<_> = (0..n).collect();
        build(&mut nodes, &mut order);
        Ok(Self { nodes })
    }

    /// Closed lower and upper corners for an original face, if present.
    #[must_use]
    pub fn bounds(&self, face: FaceId) -> Option<[[f64; 3]; 2]> {
        let node = self.nodes.get(face.index())?;
        matches!(node.kind, Kind::Leaf(_)).then_some(node.bounds)
    }

    /// Retained heap capacity in bytes, excluding temporary build storage.
    #[must_use]
    pub fn capacity_bytes(&self) -> usize {
        self.nodes.capacity() * size_of::<Node>()
    }

    /// Visit each potentially close pair of distinct faces once, without allocation.
    ///
    /// A pair is rejected only when some coordinate separates the boxes by
    /// more than the requested gap in body units. Touching boxes and adjacent
    /// faces are included. A candidate implies neither intersection nor proximity.
    /// Each pair has increasing IDs. Traversal is deterministic for the same
    /// input, but the sequence follows the tree rather than source order.
    ///
    /// # Errors
    /// A negative or non-finite gap fails before visiting any pairs.
    /// The budget counts all box comparisons, including rejected branches.
    /// On exhaustion the visitor has seen only a prefix. Discard any conclusion
    /// requiring completeness.
    pub fn visit_pairs(
        &self,
        gap: f64,
        max_box_tests: usize,
        visit: impl FnMut([FaceId; 2]),
    ) -> Result<FacePairWork, FacePairError> {
        if !gap.is_finite() || gap < 0.0 {
            return Err(FacePairError::InvalidGap);
        }
        let mut search = Search {
            nodes: &self.nodes,
            gap,
            max_box_tests,
            work: FacePairWork::default(),
            visit,
        };
        search.within(self.nodes.len() - 1)?;
        Ok(search.work)
    }
}

fn build(nodes: &mut Vec<Node>, rows: &mut [usize]) -> usize {
    if rows.len() == 1 {
        return rows[0];
    }
    let mut bounds = nodes[rows[0]].bounds;
    for &i in &rows[1..] {
        let [lo, hi] = nodes[i].bounds;
        for k in 0..3 {
            bounds[0][k] = bounds[0][k].min(lo[k]);
            bounds[1][k] = bounds[1][k].max(hi[k]);
        }
    }
    let width = |k: usize| bounds[1][k] - bounds[0][k];
    let axis = (0..3)
        .max_by(|&i, &j| width(i).total_cmp(&width(j)))
        .unwrap();
    let center = |i: usize| {
        let [lo, hi] = nodes[i].bounds;
        lo[axis].midpoint(hi[axis])
    };
    // A total order and median split bound depth even on coincident faces.
    let mid = rows.len() / 2;
    rows.select_nth_unstable_by(mid, |&i, &j| {
        center(i).total_cmp(&center(j)).then(i.cmp(&j))
    });
    let (a, b) = rows.split_at_mut(mid);
    let children = [build(nodes, a), build(nodes, b)];
    nodes.push(Node {
        bounds,
        kind: Kind::Branch(children),
    });
    nodes.len() - 1
}

struct Search<'a, V> {
    nodes: &'a [Node],
    gap: f64,
    max_box_tests: usize,
    work: FacePairWork,
    visit: V,
}

impl<V: FnMut([FaceId; 2])> Search<'_, V> {
    // Each pair belongs to the unique branch separating its two leaves.
    fn within(&mut self, i: usize) -> Result<(), FacePairError> {
        if let Kind::Branch([a, b]) = self.nodes[i].kind {
            self.within(a)?;
            self.within(b)?;
            self.between(a, b)?;
        }
        Ok(())
    }

    fn between(&mut self, a: usize, b: usize) -> Result<(), FacePairError> {
        if self.work.box_tests == self.max_box_tests {
            return Err(FacePairError::SearchLimit(self.work));
        }
        self.work.box_tests += 1;
        let (x, y) = (&self.nodes[a], &self.nodes[b]);
        // Round the separation down. At zero gap a direct comparison
        // also handles distinct coordinates one subnormal apart.
        let apart =
            |lo: f64, hi: f64| lo > hi && (self.gap == 0.0 || (lo - hi).next_down() > self.gap);
        for k in 0..3 {
            if apart(x.bounds[0][k], y.bounds[1][k]) || apart(y.bounds[0][k], x.bounds[1][k]) {
                return Ok(());
            }
        }
        match (x.kind, y.kind) {
            (Kind::Leaf(i), Kind::Leaf(j)) => {
                self.work.candidates += 1;
                (self.visit)([i.min(j), i.max(j)]);
            }
            (Kind::Branch([l, r]), _) => {
                self.between(b, l)?;
                self.between(b, r)?;
            }
            (_, Kind::Branch([l, r])) => {
                self.between(a, l)?;
                self.between(a, r)?;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec;

    fn index(boxes: &[Enclosure]) -> FaceIndex {
        let mut nodes: Vec<_> = boxes
            .iter()
            .enumerate()
            .map(|(i, &bounds)| Node {
                bounds,
                kind: Kind::Leaf(FaceId(crate::usize_to_u32(i))),
            })
            .collect();
        build(&mut nodes, &mut (0..boxes.len()).collect::<Vec<_>>());
        FaceIndex { nodes }
    }

    #[test]
    fn spatial_search_matches_all_pairs_and_refuses_incomplete_results() {
        let boxes: Vec<_> = (0..257)
            .map(|i| {
                let p = [f64::from(i % 17), f64::from(i / 17), f64::from(i % 3)];
                [p, p.map(|v| v + 1.)]
            })
            .collect();
        let tree = index(&boxes);
        for gap in [0., 0.5, 1., 3.] {
            let mut expected = Vec::new();
            for (i, a) in boxes.iter().enumerate() {
                for (j, b) in boxes.iter().enumerate().skip(i + 1) {
                    if (0..3).all(|k| a[0][k] <= b[1][k] + gap && b[0][k] <= a[1][k] + gap) {
                        expected.push([i, j]);
                    }
                }
            }
            let mut pairs = Vec::new();
            let work = tree
                .visit_pairs(gap, usize::MAX, |p| pairs.push(p.map(FaceId::index)))
                .unwrap();
            assert_eq!(work.candidates, expected.len());
            if gap == 0. {
                assert!(work.box_tests < boxes.len() * (boxes.len() - 1) / 2);
            }
            let mut repeated = Vec::new();
            assert_eq!(
                tree.visit_pairs(gap, work.box_tests, |p| repeated.push(p.map(FaceId::index))),
                Ok(work)
            );
            assert_eq!(repeated, pairs);
            repeated.clear();
            let result = tree.visit_pairs(gap, work.box_tests - 1, |p| {
                repeated.push(p.map(FaceId::index));
            });
            assert_eq!(
                result,
                Err(FacePairError::SearchLimit(FacePairWork {
                    box_tests: work.box_tests - 1,
                    candidates: repeated.len(),
                }))
            );
            assert!(pairs.starts_with(&repeated));
            pairs.sort_unstable();
            assert_eq!(pairs, expected);
        }
    }

    #[test]
    fn coincident_boxes_do_not_drop_pairs_or_confuse_branch_and_face_indices() {
        let b = [[-1.; 3], [1.; 3]];
        let tree = index(&vec![b; 65]);
        assert_eq!(tree.bounds(FaceId(64)), Some(b));
        assert_eq!(tree.bounds(FaceId(65)), None);
        assert_eq!(
            tree.visit_pairs(0., usize::MAX, |_| {}).unwrap().candidates,
            65 * 64 / 2
        );
        assert_eq!(
            index(&[b]).visit_pairs(0., 0, |_| panic!()),
            Ok(FacePairWork::default())
        );
        for gap in [-1., f64::INFINITY, f64::NAN] {
            assert_eq!(
                tree.visit_pairs(gap, 0, |_| panic!()),
                Err(FacePairError::InvalidGap)
            );
        }
    }

    #[test]
    fn exact_contact_subnormal_separation_and_overflow() {
        let dots = |x: f64, y: f64| index(&[[[x; 3]; 2], [[y; 3]; 2]]);
        for (a, b, gap, count) in [
            (-0., 0., 0., 1),
            (0., f64::from_bits(1), 0., 0),
            (0., f64::from_bits(1), f64::from_bits(1), 1),
            (1., 1.25, 0.25, 1),
            (-f64::MAX, f64::MAX, 1., 0),
            (f64::MAX, f64::MAX, 0., 1),
        ] {
            assert_eq!(
                dots(a, b).visit_pairs(gap, 1, |_| {}).unwrap().candidates,
                count
            );
        }
    }
}
