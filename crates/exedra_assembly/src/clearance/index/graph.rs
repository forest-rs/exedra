// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{
    BTreeMap, ClearanceIndex, ClearanceOccurrence, Error, Placement3, SurfaceClearance,
    SurfaceClearanceLimits, SurfaceClearanceReport, Vec,
};
pub use exedra_mesh_ops::clearance::ClearanceDecision;

/// All measured surface pairs within an inclusive radius at the current pose.
///
/// The graph holds exclusive access to its index so moves and measurements
/// cannot diverge. Dropping it releases the index at its latest successful
/// pose. The source snapshot never changes. Pairs describe triangle surfaces
/// only. Even a positive distance can occur between nested solids.
///
/// For k retained pairs, the graph stores k witness pairs and 2k adjacency
/// entries. A dense assembly can require quadratic storage. Limit that with
/// [`SurfaceClearanceLimits::max_hits`]. Traversal order is independent of
/// the edit history.
#[derive(Debug)]
pub struct ClearanceGraph<'i, 'a> {
    index: &'i mut ClearanceIndex<'a>,
    radius: f64,
    // Both directions refer to a single dense row. Keys are indices into
    // the snapshot's sorted occurrences, stable across placement changes.
    links: BTreeMap<(usize, usize), usize>,
    rows: Vec<SurfaceClearance<'a>>,
    before: Vec<SurfaceClearance<'a>>,
    after: SurfaceClearanceReport<'a>,
}

/// Incident pairs on both sides of one successful graph edit. A consumer
/// replacing all `before` pairs with `after.hits` also drops old neighbors
/// that have left the search radius.
#[derive(Debug)]
pub struct ClearanceUpdate<'g, 'a> {
    /// Previous incident measurements, sorted by occurrence pair.
    pub before: &'g [SurfaceClearance<'a>],
    /// New incident measurements and the work spent finding them.
    pub after: &'g SurfaceClearanceReport<'a>,
    /// Number of top-level boxes rewritten, including the moved leaf.
    pub refit_nodes: usize,
}

impl<'i, 'a> ClearanceGraph<'i, 'a> {
    /// Measure the full index once and retain pairs within `radius`.
    /// Choose a radius covering the largest minimum plus decision tolerance
    /// you intend to test. Use [`ClearanceIndex::query`] for one-off reports.
    ///
    /// # Errors
    ///
    /// Propagates query errors. A failed build leaves the index unchanged.
    pub fn new(
        index: &'i mut ClearanceIndex<'a>,
        radius: f64,
        limits: SurfaceClearanceLimits,
    ) -> Result<Self, Error> {
        let rows = index.query(None, radius, limits)?.hits;
        let mut graph = Self {
            index,
            radius,
            rows,
            links: BTreeMap::new(),
            before: Vec::new(),
            after: SurfaceClearanceReport::default(),
        };
        for row in 0..graph.rows.len() {
            link(&mut graph.links, ids(graph.index, &graph.rows[row]), row);
        }
        Ok(graph)
    }

    /// Current placement index, available for read-only queries.
    #[must_use]
    pub fn index(&self) -> &ClearanceIndex<'a> {
        self.index
    }

    /// Largest included world distance.
    #[must_use]
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// Each pair once in the same order as a fresh query. Supply a focus
    /// to visit only its neighbors in logarithmic lookup plus output time.
    /// An isolated occurrence has no neighbors.
    ///
    /// # Errors
    ///
    /// Returns [`Error::UnknownOccurrence`] for an absent focus.
    pub fn pairs(
        &self,
        focus: Option<ClearanceOccurrence<'_>>,
    ) -> Result<impl Iterator<Item = &SurfaceClearance<'a>>, Error> {
        let row = focus.map(|key| self.index.lookup(key)).transpose()?;
        let start = (row.unwrap_or(0), 0);
        let end = (row.unwrap_or(usize::MAX), usize::MAX);
        Ok(self
            .links
            .range(start..=end)
            .filter(move |((i, j), _)| row.is_some() || i < j)
            .map(|(_, row)| &self.rows[*row]))
    }

    /// Classify the retained measurements without another geometric search.
    /// Distances in the closed interval `[minimum - tolerance, minimum + tolerance]`
    /// are [`ClearanceDecision::WithinTolerance`]. This application policy
    /// never changes distances or contact relations. Unlisted pairs are
    /// outside the upper end of this band for the selected scope. Pass a
    /// focus to reclassify just its neighbors after a move.
    ///
    /// # Errors
    ///
    /// Requires finite nonnegative inputs. Returns [`Error::InsufficientRadius`]
    /// if a pair outside the graph could qualify for the requested band,
    /// or [`Error::UnknownOccurrence`] if the focus is absent.
    pub fn assess(
        &self,
        focus: Option<ClearanceOccurrence<'_>>,
        minimum: f64,
        tolerance: f64,
    ) -> Result<impl Iterator<Item = (&SurfaceClearance<'a>, ClearanceDecision)>, Error> {
        if !minimum.is_finite() || !tolerance.is_finite() || minimum < 0. || tolerance < 0. {
            return Err(Error::InvalidClearance);
        }
        let (lo, hi) = (minimum - tolerance, minimum + tolerance);
        if hi > self.radius {
            return Err(Error::InsufficientRadius);
        }
        Ok(self.pairs(focus)?.map(move |gap| {
            let decision = if gap.distance < lo {
                ClearanceDecision::Violated
            } else if gap.distance > hi {
                ClearanceDecision::Satisfied
            } else {
                ClearanceDecision::WithinTolerance
            };
            (gap, decision)
        }))
    }

    /// Move one occurrence and replace only its incident pairs. Box and
    /// triangle limits apply to the focused search. The hit limit applies
    /// to the entire resulting graph. The caller can raise it on retry.
    ///
    /// The search reuses scratch space proportional to the largest incident
    /// set seen so far. Graph maintenance visits only the old and new
    /// neighbors, with logarithmic lookups per pair.
    ///
    /// # Errors
    ///
    /// Any placement, measurement or budget error leaves both graph and
    /// index at their previous pose.
    pub fn set_world(
        &mut self,
        key: ClearanceOccurrence<'_>,
        world: Placement3,
        mut limits: SurfaceClearanceLimits,
    ) -> Result<ClearanceUpdate<'_, 'a>, Error> {
        let i = self.index.lookup(key)?;
        let old = self.index.entries[i].world;
        self.before.clear();
        self.before.extend(
            self.links
                .range((i, 0)..=(i, usize::MAX))
                .map(|(_, row)| self.rows[*row]),
        );
        let unchanged = self.rows.len() - self.before.len();
        limits.max_hits = limits
            .max_hits
            .checked_sub(unchanged)
            .ok_or(Error::HitLimit)?;
        let refit_nodes = self.index.set_world(key, world)?;
        if let Err(error) = self
            .index
            .query_into(Some(key), self.radius, limits, &mut self.after)
        {
            self.index
                .set_world(key, old)
                .expect("previously indexed pose");
            return Err(error);
        }
        // Keep existing slots for continuing contacts. This also avoids
        // tree allocation churn when moving within the same neighborhood.
        for old in &self.before {
            if self
                .after
                .hits
                .binary_search_by_key(&pair(old), pair)
                .is_err()
            {
                let (a, b) = ids(self.index, old);
                let row = self.links.remove(&(a, b)).unwrap();
                self.links.remove(&(b, a));
                self.rows.swap_remove(row);
                if row < self.rows.len() {
                    let (x, y) = ids(self.index, &self.rows[row]);
                    link(&mut self.links, (x, y), row);
                }
            }
        }
        for hit in &self.after.hits {
            let (a, b) = ids(self.index, hit);
            if let Some(&row) = self.links.get(&(a, b)) {
                self.rows[row] = *hit;
            } else {
                let row = self.rows.len();
                self.rows.push(*hit);
                link(&mut self.links, (a, b), row);
            }
        }
        Ok(ClearanceUpdate {
            before: &self.before,
            after: &self.after,
            refit_nodes,
        })
    }
}

fn pair<'a>(gap: &SurfaceClearance<'a>) -> (ClearanceOccurrence<'a>, ClearanceOccurrence<'a>) {
    (gap.first.occurrence, gap.second.occurrence)
}

fn ids(index: &ClearanceIndex<'_>, gap: &SurfaceClearance<'_>) -> (usize, usize) {
    let (a, b) = pair(gap);
    (
        index.lookup(a).expect("indexed pair"),
        index.lookup(b).expect("indexed pair"),
    )
}

fn link(links: &mut BTreeMap<(usize, usize), usize>, (a, b): (usize, usize), row: usize) {
    links.insert((a, b), row);
    links.insert((b, a), row);
}
