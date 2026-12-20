// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{Aabb3, ClearanceOccurrence, nearby_distance};
use crate::{EvaluationSnapshot, InstancePath, PartId, RegionRange};
use SurfaceClearanceError as Error;
use alloc::{collections::BTreeMap, vec::Vec};
use core::fmt;
use exedra_constructive::ir::Placement3;
use exedra_mesh_ops::measure::{
    PlacedSurface, SurfaceDistanceError, SurfaceIndex, SurfaceWitness, TriangleRelation,
};

mod graph;
mod tree;
pub use graph::{ClearanceDecision, ClearanceGraph, ClearanceUpdate};

/// A two-level index of the base render triangles in an evaluation snapshot.
///
/// Each placed occurrence occupies one leaf. Instances and placement sets
/// share a local triangle hierarchy per nonempty (part, body). Paths and
/// region ranges borrow the snapshot. Build a new index when geometry,
/// membership or source correspondence changes.
///
/// Use [`Self::set_world`] to preview movement and [`Self::query`] with
/// that occurrence to replace just its incident pairs. Neither changes the
/// snapshot. Results describe a single pose, never the swept path.
#[derive(Debug)]
pub struct ClearanceIndex<'a> {
    bodies: Vec<Vec<Body<'a>>>,
    entries: Vec<Entry<'a>>,
    nodes: Vec<tree::Node>,
}

#[derive(Debug)]
struct Body<'a> {
    id: u32,
    regions: &'a [RegionRange],
    surface: SurfaceIndex<'static>,
}

#[derive(Debug)]
struct Entry<'a> {
    key: ClearanceOccurrence<'a>,
    part: PartId,
    geometry: usize,
    world: Placement3,
    leaf: usize,
}

/// Inclusive budgets for a single [`ClearanceIndex::query`]. Zero permits
/// no work of the corresponding kind.
#[derive(Clone, Copy, Debug)]
pub struct SurfaceClearanceLimits {
    /// Top-level node pair and body box comparisons combined.
    pub max_box_tests: usize,
    /// Total triangle pairs across all body searches.
    pub max_triangle_pairs: usize,
    /// Maximum occurrence pairs to retain.
    pub max_hits: usize,
}

/// One end of a measured gap, traceable to a compiled triangle and region.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClearanceWitness<'a> {
    /// Path and optional placement-set index in the source snapshot.
    pub occurrence: ClearanceOccurrence<'a>,
    /// Assembly-local part.
    pub part: PartId,
    /// Index into the compiled part's bodies.
    pub body: u32,
    /// Region containing the witness triangle.
    pub region: u32,
    /// World point and barycentrics in compiled triangle order.
    pub surface: SurfaceWitness,
}

/// Closest pair of triangle witnesses for two distinct occurrences.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfaceClearance<'a> {
    /// Earlier occurrence in path and placement order.
    pub first: ClearanceWitness<'a>,
    /// Later occurrence.
    pub second: ClearanceWitness<'a>,
    /// Unsigned separation in world model units.
    pub distance: f64,
    /// Contact classification of the selected triangle pair.
    pub relation: TriangleRelation,
}

/// Complete measurements and work counts. No intermediate pair list is stored.
#[derive(Debug, Default, PartialEq)]
#[non_exhaustive]
pub struct SurfaceClearanceReport<'a> {
    /// Node and body box tests, including rejections.
    pub box_tests: usize,
    /// Distinct occurrence pairs passing the top-level box test.
    pub candidates: usize,
    /// Triangle pairs actually measured across all candidates.
    pub triangle_pairs: usize,
    /// One result per qualifying pair in occurrence order.
    pub hits: Vec<SurfaceClearance<'a>>,
}

/// Owned location of a measurement failure. Errors can outlive the
/// snapshot without cloning paths on successful queries.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ClearanceBody {
    /// Instance or placement-set path.
    pub path: InstancePath,
    /// Index within the placement set, if applicable.
    pub placement: Option<u32>,
    /// Index into the compiled part's bodies.
    pub body: u32,
}

impl ClearanceBody {
    fn new(key: ClearanceOccurrence<'_>, body: u32) -> Self {
        Self {
            path: key.path.clone(),
            placement: key.placement,
            body,
        }
    }
}

impl fmt::Display for ClearanceBody {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let key = ClearanceOccurrence {
            path: &self.path,
            placement: self.placement,
        };
        write!(f, "{key} body {}", self.body)
    }
}

/// Refusal to index, move or measure geometry. No partial results are returned.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub enum SurfaceClearanceError {
    /// Negative or nonfinite threshold.
    InvalidClearance,
    /// A requested minimum plus tolerance exceeds the graph's search radius.
    InsufficientRadius,
    /// No nonempty occurrence with this path and set index.
    UnknownOccurrence,
    /// Invalid local geometry, placement or pair measurement. During a
    /// search the second operand is present. Row indices in the cause refer
    /// to the corresponding compiled body.
    Surface {
        /// First occurrence and compiled body index.
        first: ClearanceBody,
        /// Other operand for pair measurements.
        second: Option<ClearanceBody>,
        /// Numerical or input failure.
        cause: SurfaceDistanceError,
    },
    /// A node or body box comparison exceeded the budget.
    BoxLimit,
    /// Another triangle pair would exceed the global budget.
    TriangleLimit,
    /// Another result would exceed the storage budget.
    HitLimit,
}

impl fmt::Display for SurfaceClearanceError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidClearance => f.write_str("clearance must be finite and nonnegative"),
            Self::InsufficientRadius => {
                f.write_str("clearance graph does not cover the decision band")
            }
            Self::UnknownOccurrence => f.write_str("unknown clearance occurrence"),
            Self::Surface {
                first,
                second,
                cause,
            } => {
                write!(f, "{first}")?;
                if let Some(other) = second {
                    write!(f, " against {other}")?;
                }
                write!(f, ": {cause}")
            }
            Self::BoxLimit => f.write_str("clearance box test limit exceeded"),
            Self::TriangleLimit => f.write_str("clearance triangle pair limit exceeded"),
            Self::HitLimit => f.write_str("clearance hit limit exceeded"),
        }
    }
}
impl core::error::Error for SurfaceClearanceError {}

impl<'a> ClearanceIndex<'a> {
    /// Build from matching compiled geometry and world placements. Empty
    /// bodies and occurrences with no triangles are omitted. Construction
    /// stores one f64 triangle copy per used body, independent of placement count.
    ///
    /// # Errors
    ///
    /// Rejects invalid local triangles or world bounds under the numerical
    /// contract of [`SurfaceIndex`].
    pub fn new(snapshot: &'a EvaluationSnapshot) -> Result<Self, Error> {
        let mut parts = BTreeMap::new();
        let mut bodies = Vec::new();
        let render = snapshot.render();
        let count = render.items.iter().filter(|i| i.body == 0).count()
            + render
                .batches
                .iter()
                .filter(|b| b.body == 0)
                .map(|b| b.world.len())
                .sum::<usize>();
        let mut entries = Vec::with_capacity(count);
        let mut add = |key, part, world| -> Result<(), Error> {
            let geometry = *parts.entry(part).or_insert(bodies.len());
            if geometry == bodies.len() {
                let mut group = Vec::new();
                let compiled = snapshot
                    .compiled()
                    .part(part)
                    .expect("snapshot render part");
                for (i, body) in compiled.bodies.iter().enumerate() {
                    let mesh = &body.tri;
                    if mesh.indices.is_empty() {
                        continue;
                    }
                    let id = crate::len_u32(i);
                    let rows = mesh
                        .indices
                        .as_chunks::<3>()
                        .0
                        .iter()
                        .map(|row| row.map(|index| mesh.positions[index as usize].map(f64::from)))
                        .collect();
                    let surface =
                        SurfaceIndex::from_owned(rows).map_err(|cause| Error::Surface {
                            first: ClearanceBody::new(key, id),
                            second: None,
                            cause,
                        })?;
                    group.push(Body {
                        id,
                        regions: &body.regions,
                        surface,
                    });
                }
                bodies.push(group);
            }
            if !bodies[geometry].is_empty() {
                entries.push(Entry {
                    key,
                    part,
                    geometry,
                    world,
                    leaf: 0,
                });
            }
            Ok(())
        };
        // Snapshot flattening emits exactly one row per compiled body.
        // Body zero carries the common pose even when it has no triangles.
        for item in &render.items {
            if item.body == 0 {
                add(
                    ClearanceOccurrence {
                        path: &item.path,
                        placement: None,
                    },
                    item.part,
                    item.world,
                )?;
            }
        }
        for batch in &render.batches {
            if batch.body == 0 {
                for (i, &world) in batch.world.iter().enumerate() {
                    add(
                        ClearanceOccurrence {
                            path: &batch.path,
                            placement: Some(crate::len_u32(i)),
                        },
                        batch.part,
                        world,
                    )?;
                }
            }
        }
        entries.sort_unstable_by_key(|e| e.key);
        let mut rows = Vec::with_capacity(entries.len());
        for (i, e) in entries.iter().enumerate() {
            rows.push((i, bounds(&bodies[e.geometry], e.key, e.world)?));
        }
        let mut nodes = Vec::with_capacity((2 * entries.len()).saturating_sub(1));
        if !rows.is_empty() {
            tree::build(&mut nodes, &mut entries, &mut rows, 0);
        }
        Ok(Self {
            bodies,
            entries,
            nodes,
        })
    }

    /// Number of local body hierarchies shared across all placements.
    #[must_use]
    pub fn indexed_bodies(&self) -> usize {
        self.bodies.iter().map(Vec::len).sum()
    }

    fn lookup(&self, key: ClearanceOccurrence<'_>) -> Result<usize, Error> {
        self.entries
            .binary_search_by(|e| e.key.cmp(&key))
            .map_err(|_| Error::UnknownOccurrence)
    }

    /// Get the current world transform, including any preview move.
    #[must_use]
    pub fn world(&self, key: ClearanceOccurrence<'_>) -> Option<Placement3> {
        self.lookup(key).ok().map(|i| self.entries[i].world)
    }

    /// Replace one absolute world placement. Returns the number of boxes
    /// written, including the leaf. Work is linear in this part's body count
    /// plus logarithmic in occurrence count. Large moves can loosen internal
    /// boxes. Rebuild if box tests grow too expensive.
    ///
    /// # Errors
    ///
    /// Unknown keys and invalid placements leave the index unchanged.
    pub fn set_world(
        &mut self,
        key: ClearanceOccurrence<'_>,
        world: Placement3,
    ) -> Result<usize, Error> {
        let i = self.lookup(key)?;
        let e = &mut self.entries[i];
        let b = bounds(&self.bodies[e.geometry], e.key, world)?;
        let leaf = e.leaf;
        e.world = world;
        Ok(self.refit(leaf, b))
    }

    /// Measure every occurrence pair within an inclusive world distance.
    /// Pass a focus to restrict the result to pairs involving that occurrence.
    /// Ties favor stronger contact (overlap, crossing, touching), then earlier
    /// body indices and the [`PlacedSurface::distance`] triangle tie rules.
    ///
    /// Distances use rounded render geometry. They cannot certify analytic
    /// clearances, penetration depth or containment. Overlapping hierarchies
    /// can require quadratic work. Only the sorted hits allocate storage.
    ///
    /// # Errors
    ///
    /// Rejects unknown keys, invalid distances, exceeded limits or failed
    /// triangle measurements. A failed query never returns a partial report.
    pub fn query(
        &self,
        focus: Option<ClearanceOccurrence<'_>>,
        clearance: f64,
        limits: SurfaceClearanceLimits,
    ) -> Result<SurfaceClearanceReport<'a>, Error> {
        let mut report = SurfaceClearanceReport::default();
        self.query_into(focus, clearance, limits, &mut report)?;
        Ok(report)
    }

    /// Run [`Self::query`] while reusing the previous hit buffer. Repeated
    /// searches allocate nothing once its capacity covers the result.
    ///
    /// # Errors
    ///
    /// On any query error the report is cleared, retaining its capacity.
    pub fn query_into(
        &self,
        focus: Option<ClearanceOccurrence<'_>>,
        clearance: f64,
        limits: SurfaceClearanceLimits,
        report: &mut SurfaceClearanceReport<'a>,
    ) -> Result<(), Error> {
        report.clear();
        if !clearance.is_finite() || clearance < 0. {
            return Err(Error::InvalidClearance);
        }
        let start = match focus {
            Some(key) => self.entries[self.lookup(key)?].leaf,
            None => 0,
        };
        let mut query = Query {
            index: self,
            clearance,
            limits,
            report,
        };
        if !self.nodes.is_empty()
            && let Err(e) = query.visit(start, 0)
        {
            report.clear();
            return Err(e);
        }
        query
            .report
            .hits
            .sort_unstable_by_key(|h| (h.first.occurrence, h.second.occurrence));
        Ok(())
    }
}

impl SurfaceClearanceReport<'_> {
    fn clear(&mut self) {
        self.hits.clear();
        self.box_tests = 0;
        self.triangle_pairs = 0;
        self.candidates = 0;
    }
}

fn bounds(
    bodies: &[Body<'_>],
    key: ClearanceOccurrence<'_>,
    world: Placement3,
) -> Result<Aabb3, Error> {
    let mut bounds = Aabb3::EMPTY;
    for b in bodies {
        let (min, max) = b
            .surface
            .placed(world)
            .map_err(|cause| Error::Surface {
                first: ClearanceBody::new(key, b.id),
                second: None,
                cause,
            })?
            .bounds();
        bounds.union(&Aabb3 { min, max });
    }
    Ok(bounds)
}

struct Query<'q, 'a> {
    index: &'q ClearanceIndex<'a>,
    clearance: f64,
    limits: SurfaceClearanceLimits,
    report: &'q mut SurfaceClearanceReport<'a>,
}

impl Query<'_, '_> {
    fn charge_box(&mut self) -> Result<(), Error> {
        if self.report.box_tests == self.limits.max_box_tests {
            return Err(Error::BoxLimit);
        }
        self.report.box_tests += 1;
        Ok(())
    }

    fn measure(&mut self, i: usize, j: usize) -> Result<(), Error> {
        self.report.candidates += 1;
        let (a, b) = (&self.index.entries[i], &self.index.entries[j]);
        let mut best: Option<SurfaceClearance<'_>> = None;
        for left in &self.index.bodies[a.geometry] {
            let first = left.surface.placed(a.world).expect("validated placement");
            for right in &self.index.bodies[b.geometry] {
                self.charge_box()?;
                let second = right.surface.placed(b.world).expect("validated placement");
                let world_box = |view: &PlacedSurface<'_>| {
                    let (min, max) = view.bounds();
                    Aabb3 { min, max }
                };
                if nearby_distance(&world_box(&first), &world_box(&second), self.clearance)
                    .is_none()
                {
                    continue;
                }
                let budget = self.limits.max_triangle_pairs - self.report.triangle_pairs;
                let gap = first
                    .distance(&second, budget)
                    .map_err(|cause| match cause {
                        SurfaceDistanceError::SearchLimit { .. } => Error::TriangleLimit,
                        _ => Error::Surface {
                            first: ClearanceBody::new(a.key, left.id),
                            second: Some(ClearanceBody::new(b.key, right.id)),
                            cause,
                        },
                    })?;
                self.report.triangle_pairs += gap.pairs_examined;
                if gap.distance <= self.clearance
                    && best.as_ref().is_none_or(|old| {
                        gap.distance < old.distance
                            || (gap.distance == old.distance && gap.relation > old.relation)
                    })
                {
                    best = Some(SurfaceClearance {
                        first: left.witness(a, gap.first),
                        second: right.witness(b, gap.second),
                        distance: gap.distance,
                        relation: gap.relation,
                    });
                }
            }
        }
        if let Some(hit) = best {
            if self.report.hits.len() == self.limits.max_hits {
                return Err(Error::HitLimit);
            }
            self.report.hits.push(hit);
        }
        Ok(())
    }
}

impl Body<'_> {
    fn witness<'a>(&self, e: &Entry<'a>, surface: SurfaceWitness) -> ClearanceWitness<'a> {
        let index = surface.triangle * 3;
        let range = self.regions.partition_point(|r| r.start as usize <= index) - 1;
        ClearanceWitness {
            occurrence: e.key,
            part: e.part,
            body: self.id,
            region: self.regions[range].region,
            surface,
        }
    }
}
