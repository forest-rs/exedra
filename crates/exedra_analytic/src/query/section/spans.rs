// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Combine boundary events from two independently trimmed faces on one
//! parameter axis. The sweep knows nothing about the supporting surfaces.

use crate::body::{EdgeId, VertexId};
use alloc::vec::Vec;
use core::f64::consts::TAU;

/// Native feature that delimits a section on one face.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SectionSite {
    /// A corner, including both end uses of a closed edge.
    Vertex(VertexId),
    /// A hit strictly inside an edge.
    Edge(EdgeId),
}

/// An endpoint in the common section parameter.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SectionEnd {
    /// Parameter on the section curve.
    pub parameter: f64,
    /// Numerical allowance used for ordering, in parameter units.
    /// A spline crossing can be enclosed more loosely than the model gap.
    /// Check this value before using a representative for a precision edit.
    pub uncertainty: f64,
    /// Incident boundary features in face order. An absent site means
    /// this face did not introduce the event.
    pub sites: [Option<SectionSite>; 2],
}

/// A closed common span between consecutive boundary events.
/// Equal endpoints denote an isolated contact.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SectionSpan {
    /// Lower and upper ends in curve order.
    pub ends: [SectionEnd; 2],
    /// For each face, the edge supporting the open span, or `None` for
    /// the face interior. For an isolated point use the endpoint sites.
    pub edges: [Option<EdgeId>; 2],
}

#[derive(Debug)]
pub(super) struct Event {
    pub face: usize,
    pub parameter: f64,
    pub uncertainty: f64,
    pub site: SectionSite,
    // Each incident end contributes half a crossing. Two ends approaching
    // from the same side cancel. A boundary run carries half winding.
    pub delta: i8,
    pub along: Option<EdgeId>,
}

#[derive(Default, Copy, Clone)]
struct State {
    winding: i8,
    boundary: Option<EdgeId>,
}

impl State {
    fn advance(&mut self, events: &[Event], face: usize) -> Option<Option<SectionSite>> {
        let mut site = None;
        let mut count = 0;
        let mut next = None;
        let mut previous = self.boundary;
        for e in events.iter().filter(|e| e.face == face) {
            if site.is_some_and(|s| s != e.site) {
                return None;
            }
            count += 1;
            site = Some(e.site);
            self.winding = self.winding.checked_add(e.delta)?;
            if let Some(edge) = e.along {
                if previous == Some(edge) {
                    previous = None;
                } else if next.replace(edge).is_some() {
                    return None;
                }
            }
        }
        let Some(source) = site else {
            return Some(None);
        };
        let expected = match source {
            SectionSite::Vertex(_) => 2,
            SectionSite::Edge(_) => 1,
        };
        if count != expected || previous.is_some() {
            return None;
        }
        self.boundary = next;
        match (self.winding.unsigned_abs(), self.boundary) {
            (0 | 2, None) | (1, Some(_)) => Some(site),
            _ => None,
        }
    }
}

#[derive(Default, Debug)]
pub(crate) struct Sweep {
    pub(super) events: Vec<Event>,
    spans: Vec<SectionSpan>,
}

impl Sweep {
    pub(crate) fn begin_turn(&mut self) {
        self.events.clear();
    }

    pub(crate) fn crossing(
        &mut self,
        face: usize,
        edge: EdgeId,
        angle: f64,
        uncertainty: f64,
    ) -> Option<()> {
        if !angle.is_finite() || !uncertainty.is_finite() || angle.abs() > 64. {
            return None;
        }
        self.events.push(Event {
            face,
            site: SectionSite::Edge(edge),
            parameter: angle - TAU * libm::floor(angle / TAU),
            uncertainty: uncertainty + 1024. * f64::EPSILON,
            delta: 0,
            along: None,
        });
        Some(())
    }

    // Transverse roots toggle one face each. Classify a single point
    // between the last and first root, then traverse a complete cycle.
    // The artificial seam never splits a connected span.
    pub(crate) fn periodic(
        &mut self,
        seed: impl FnOnce(f64) -> Option<[bool; 2]>,
    ) -> Option<&[SectionSpan]> {
        self.spans.clear();
        self.events
            .sort_unstable_by(|a, b| a.parameter.total_cmp(&b.parameter));
        let events = &self.events;
        if events.is_empty() {
            if seed(0.)? == [true; 2] {
                self.spans.push(SectionSpan {
                    ends: [0., TAU].map(|parameter| SectionEnd {
                        parameter,
                        uncertainty: 0.,
                        sites: [None; 2],
                    }),
                    edges: [None; 2],
                });
            }
            return Some(&self.spans);
        }
        let first = events.first()?;
        let last = events.last()?;
        let lo = last.parameter + last.uncertainty;
        let hi = first.parameter + TAU - first.uncertainty;
        if lo >= hi {
            return None;
        }
        let initial = seed(lo.midpoint(hi) % TAU)?;
        let mut inside = initial;
        for (i, event) in events.iter().enumerate() {
            let next = &events[(i + 1) % events.len()];
            let shift = if i + 1 == events.len() { TAU } else { 0. };
            if event.parameter + event.uncertainty >= next.parameter + shift - next.uncertainty {
                return None;
            }
            inside[event.face] = !inside[event.face];
            if inside == [true; 2] {
                let end = |e: &Event, shift: f64| {
                    let mut sites = [None; 2];
                    sites[e.face] = Some(e.site);
                    SectionEnd {
                        parameter: e.parameter + shift,
                        uncertainty: e.uncertainty,
                        sites,
                    }
                };
                self.spans.push(SectionSpan {
                    ends: [end(event, 0.), end(next, shift)],
                    edges: [None; 2],
                });
            }
        }
        (inside == initial).then_some(&self.spans)
    }

    /// No partial spans escape an unresolved event order. Only identical
    /// native vertices may combine, never two merely close parameters.
    pub(super) fn common(&mut self) -> Option<&[SectionSpan]> {
        self.spans.clear();
        self.events
            .sort_unstable_by(|a, b| a.parameter.total_cmp(&b.parameter));
        let mut rest = self.events.as_slice();
        let mut states = [State::default(); 2];
        let mut last = None;
        let mut limit = f64::NEG_INFINITY;
        while let Some(first) = rest.first() {
            let mut n = 1;
            if matches!(first.site, SectionSite::Vertex(_)) {
                while n < rest.len() && rest[n].site == first.site {
                    n += 1;
                }
            }
            let (group, tail) = rest.split_at(n);
            rest = tail;
            let t = first.parameter;
            let mut uncertainty = 0_f64;
            for e in group {
                let diff = e.parameter - t;
                if diff > first.uncertainty + e.uncertainty {
                    return None;
                }
                uncertainty = uncertainty.max(diff + e.uncertainty);
            }
            if !t.is_finite() || !uncertainty.is_finite() || t - uncertainty <= limit {
                return None;
            }
            limit = t + uncertainty;
            let before = states;
            let sites = [states[0].advance(group, 0)?, states[1].advance(group, 1)?];
            let end = SectionEnd {
                parameter: t,
                uncertainty,
                sites,
            };
            let occupied = |s: [State; 2]| s.iter().all(|state| state.winding != 0);
            if occupied(before) {
                self.spans.push(SectionSpan {
                    ends: [last?, end],
                    edges: before.map(|s| s.boundary),
                });
            } else if !occupied(states)
                && (0..2).all(|i| sites[i].is_some() || states[i].winding != 0)
            {
                self.spans.push(SectionSpan {
                    ends: [end; 2],
                    edges: [None; 2],
                });
            }
            last = Some(end);
        }
        states.iter().all(|s| s.winding == 0).then_some(&self.spans)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn push(
        sweep: &mut Sweep,
        face: usize,
        t: f64,
        site: SectionSite,
        delta: i8,
        along: Option<EdgeId>,
    ) {
        sweep.events.push(Event {
            face,
            parameter: t,
            uncertainty: 1e-6,
            site,
            delta,
            along,
        });
    }

    #[test]
    fn periodic_order_checks_the_seam_and_requires_even_parity() {
        let mut s = Sweep::default();
        let push = |s: &mut Sweep, t| s.crossing(0, EdgeId(1), t, 1e-6).unwrap();
        let seed = |_| Some([true, true]);
        push(&mut s, 0.2);
        assert!(s.periodic(seed).is_none());
        push(&mut s, -0.2);
        let [arc] = s.periodic(seed).unwrap() else {
            panic!()
        };
        assert_eq!(arc.ends.map(|e| e.parameter), [TAU - 0.2, TAU + 0.2]);
        s.begin_turn();
        push(&mut s, -1e-7);
        push(&mut s, 1e-7);
        assert!(s.periodic(seed).is_none());
    }

    #[test]
    fn a_shared_boundary_run_does_not_end_the_search() {
        let mut sweep = Sweep::default();
        let shared = EdgeId(7);
        for face in [0, 1] {
            for (t, v, d) in [(0., VertexId(0), 1), (1., VertexId(1), -1)] {
                push(&mut sweep, face, t, SectionSite::Vertex(v), d, None);
                push(&mut sweep, face, t, SectionSite::Vertex(v), 0, Some(shared));
            }
            let site = SectionSite::Edge(EdgeId(10 + crate::usize_to_u32(face)));
            let offset = face as f64;
            push(&mut sweep, face, 2. + offset, site, 2, None);
            push(&mut sweep, face, 4. + offset, site, -2, None);
        }
        let [boundary, inside] = sweep.common().unwrap() else {
            panic!()
        };
        assert_eq!(boundary.edges, [Some(shared); 2]);
        assert_eq!(inside.edges, [None; 2]);
        assert_eq!(inside.ends.map(|e| e.parameter), [3., 4.]);
    }

    #[test]
    fn a_vertex_touch_survives_and_close_unrelated_hits_are_not_welded() {
        let mut sweep = Sweep::default();
        let edge = SectionSite::Edge(EdgeId(1));
        let vertex = SectionSite::Vertex(VertexId(4));
        push(&mut sweep, 0, -1., edge, 2, None);
        push(&mut sweep, 0, 1., edge, -2, None);
        push(&mut sweep, 1, 0., vertex, 1, None);
        push(&mut sweep, 1, 0., vertex, -1, None);
        let [point] = sweep.common().unwrap() else {
            panic!()
        };
        assert_eq!(point.ends[0], point.ends[1]);
        assert_eq!(point.ends[0].sites, [None, Some(vertex)]);
        push(&mut sweep, 1, 1. + 1e-8, edge, 2, None);
        push(&mut sweep, 1, 3., edge, -2, None);
        assert!(sweep.common().is_none());
    }
}
