// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Confine possible contact by subdividing bounded parameter rectangles.

mod cuts;
mod sites;

use super::{
    Body, EdgeId, FaceId, SectionContact, SectionContactError, Surface, VertexId,
    outline::{self, Feature},
};
use crate::geometry::{Curve, NurbsSurface, ParameterDomain, ParameterRange};
use crate::validation::spline::Patch;
use alloc::vec::Vec;
use cuts::Cuts;
use exedra_curves::enclosure::{EnclosureScratch, SurfaceEnclosureCache};
use sites::Sites;

const EDGE_TESTS: u16 = 8192;
const PATCH_TESTS: u16 = 1024;

type Uv = [f64; 2];
type Rect = [Uv; 2];
type Point = [f64; 3];
type Bounds = [Point; 2];

#[derive(Clone, Copy, Debug)]
struct Cell {
    rect: Rect,
    bounds: Bounds,
    child: usize,
}

struct PatchView<'a, 'b> {
    surface: &'a Surface,
    cuts: Option<&'b Cuts>,
    speed: [f64; 2],
    boxes: crate::geometry::ChartBoxes<'a>,
}

impl<'a> PatchView<'a, '_> {
    fn cell(
        &mut self,
        mut rect: Rect,
        rows: &mut Option<EnclosureScratch>,
        work: &mut usize,
        cache: &mut SurfaceEnclosureCache<'a>,
    ) -> Option<Cell> {
        if let Some(cuts) = self.cuts {
            rect = cuts.clip(rect).unwrap_or(rect);
        }
        let bounds = if let Surface::Spline(net) = self.surface {
            let scratch = rows.as_mut()?;
            cache
                .enclose(net, rect, scratch, || {
                    let permitted = *work > 0;
                    *work = work.saturating_sub(1);
                    permitted
                })
                .ok()?
                .bounds()
        } else {
            let [u, v] = rect.map(|[a, b]| ParameterRange::new(a, b).ok());
            self.boxes.bounds(ParameterDomain { u: u?, v: v? })?
        };
        Some(Cell {
            child: 0,
            bounds,
            rect,
        })
    }
}

#[derive(Default, Debug)]
pub(super) struct Search<'a> {
    cache: SurfaceEnclosureCache<'a>,
    splines: Vec<(FaceId, Cuts)>,
    ids: Vec<(VertexId, Option<EdgeId>)>,
    rows: Option<EnclosureScratch>,
    order: usize,
    stack: Vec<[usize; 2]>,
    nodes: Vec<Cell>,
    trims: [Cuts; 2],
    sites: Sites,
}

impl<'a> Search<'a> {
    pub(super) fn retain(&mut self, id: FaceId, net: &NurbsSurface, patch: &Patch) {
        if let Some(cuts) = Cuts::spline(net, patch) {
            // Admission walks faces in table order.
            debug_assert!(
                self.splines.last().is_none_or(|(last, _)| *last < id),
                "spline faces must arrive in table order"
            );
            self.splines.push((id, cuts));
        }
    }

    pub(super) fn classify<F, E>(
        &mut self,
        body: &'a Body<F, E>,
        faces: [FaceId; 2],
        records: &[Option<&crate::body::LoopTrims>],
        gap: f64,
        remaining: usize,
    ) -> Result<(Option<SectionContact>, u16), SectionContactError> {
        // Bound the topology lookup even for charts whose cheap projection
        // test is independent of their outline complexity.
        for face in faces {
            let mut uses = 0;
            for id in &body.faces()[face.index()].loops {
                uses += body.loops()[id.index()].coedges.len();
                if uses > 256 {
                    return Ok((None, 0));
                }
            }
        }
        let Some(feature) = outline::shared_feature(body, faces, &mut self.ids) else {
            return Ok((None, 0));
        };
        let (limit, cost) = match feature {
            Feature::Chain(_) => return Ok((None, 0)),
            Feature::Edge(_) => (EDGE_TESTS, EDGE_TESTS + sites::MAX_INTERVALS + 1),
            _ => (PATCH_TESTS, PATCH_TESTS),
        };
        if remaining < usize::from(cost) {
            return Err(SectionContactError::WorkLimit);
        }
        Ok((self.prove(body, faces, feature, records, gap, limit), cost))
    }

    fn prove<F, E>(
        &mut self,
        body: &'a Body<F, E>,
        faces: [FaceId; 2],
        feature: Feature,
        records: &[Option<&crate::body::LoopTrims>],
        gap: f64,
        limit: u16,
    ) -> Option<SectionContact> {
        let (answer, margin) = match feature {
            Feature::Edge(id) => {
                let (curve, range) = body.edge(id)?.regular()?;
                self.sites
                    .generate(curve, range, gap, &mut self.rows, &mut self.order)?;
                let result = if matches!(curve, Curve::Line(_)) {
                    SectionContact::SharedEdge(id)
                } else {
                    SectionContact::SharedRim(id)
                };
                (result, 0.)
            }
            Feature::NoVertex => {
                self.sites.vertices(core::iter::empty());
                (SectionContact::Separated, (5. * gap).next_up())
            }
            Feature::Vertex(v) => {
                self.sites
                    .vertices(core::iter::once(body.vertices()[v.index()]));
                (SectionContact::SharedVertex(v), 0.)
            }
            Feature::Vertices => {
                self.sites
                    .vertices(self.ids.iter().map(|(v, _)| body.vertices()[v.index()]));
                (SectionContact::MultipleSharedVertices, 0.)
            }
            Feature::Chain(_) => return None,
        };
        let explicit = [0, 1].map(|i| {
            let f = &body.faces()[faces[i].index()];
            !matches!(f.surface, Surface::Spline(_))
                && records[f.loops[0].index()]
                    .is_some_and(|record| self.trims[i].explicit(record).is_some())
        });
        // Pool control visits and rational blends across both surfaces.
        // A root box can straddle many spans while its descendants are cheap.
        let mut work = usize::from(limit) * 256;
        let [Some(first), Some(second)] = [0, 1].map(|i| {
            let f = &body.faces()[faces[i].index()];
            let (cuts, root) = if let Surface::Spline(n) = &f.surface {
                let cuts = self
                    .splines
                    .binary_search_by_key(&faces[i], |(id, _)| *id)
                    .ok()
                    .map(|k| &self.splines[k].1);
                let [u, v] = n.orders();
                let order = u.max(v) as usize;
                if order > 16 || n.points().len() > 1024 {
                    return None;
                }
                if order > self.order {
                    self.rows = Some(EnclosureScratch::new(order).ok()?);
                    self.order = order;
                }
                (cuts, n.domain())
            } else {
                let rect = [f.domain.u, f.domain.v].map(|axis| {
                    let [lo, hi] = axis.bounds();
                    let pad = 256. * f64::EPSILON * lo.abs().max(hi.abs()).max(1.);
                    [(lo - pad).next_down(), (hi + pad).next_up()]
                });
                (explicit[i].then_some(&self.trims[i]), rect)
            };
            let sample = f.surface.evaluate(root.map(|[a, b]| a.midpoint(b)))?;
            let speed = [sample.du, sample.dv].map(exedra_math::norm);
            let mut view = PatchView {
                boxes: crate::geometry::ChartBoxes::new(&f.surface),
                surface: &f.surface,
                cuts,
                speed,
            };
            let cell = view.cell(root, &mut self.rows, &mut work, &mut self.cache)?;
            Some((view, cell))
        }) else {
            return None;
        };
        // Pending pairs cover everything that has not been proved yet.
        // Either reject a complete pair of cells or replace it by both
        // halves. Only an empty stack after rejection permits a result.
        let mut views = [first.0, second.0];
        self.nodes.clear();
        self.nodes.extend([first.1, second.1]);
        let mut pair = [0, 1];
        self.stack.clear();
        for _ in 0..limit {
            let cells = pair.map(|id| self.nodes[id]);
            let [a, b] = cells.map(|c| c.bounds);
            let lo: Point = core::array::from_fn(|i| a[0][i].max(b[0][i]));
            let hi: Point = core::array::from_fn(|i| a[1][i].min(b[1][i]));
            if (0..3).any(|i| (lo[i] - hi[i]).next_down() > margin)
                || self.sites.contains(lo, hi, gap)
            {
                if let Some(next) = self.stack.pop() {
                    pair = next;
                    continue;
                }
                return Some(answer);
            }
            if self.stack.len() >= 80 {
                return None;
            }
            // Speed affects the split order only. A cell always chooses
            // the same local axis, so its children can be reused against
            // every other cell without storing a tree per candidate pair.
            let size = |k: usize| {
                let [x, y] = cells[k / 2].rect[k % 2];
                views[k / 2].speed[k % 2] * (y - x)
            };
            let k = (0..4).max_by(|&i, &j| size(i).total_cmp(&size(j)))?;
            let (i, j) = (k / 2, k % 2);
            let mut child = cells[i].child;
            if child == 0 {
                let mut r = cells[i].rect;
                let [x, y] = r[j];
                let mid = x.midpoint(y);
                if mid <= x || mid >= y {
                    return None;
                }
                child = self.nodes.len();
                self.nodes[pair[i]].child = child;
                for half in [[x, mid], [mid, y]] {
                    r[j] = half;
                    self.nodes.push(views[i].cell(
                        r,
                        &mut self.rows,
                        &mut work,
                        &mut self.cache,
                    )?);
                }
            }
            pair[i] = child + 1;
            self.stack.push(pair);
            pair[i] = child;
        }
        None
    }
}
