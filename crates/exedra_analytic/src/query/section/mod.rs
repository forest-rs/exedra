// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Bounded intersections of trimmed faces in one common parameter.
//! The sweep produces geometry before any decision about contact.

mod spans;
use spans::Event;
pub(crate) use spans::Sweep;
pub use spans::{SectionEnd, SectionSite, SectionSpan};

use crate::{
    body::{Body, Coedge, FaceId, LoopTrims, TrimCurve, VertexId},
    geometry::{
        Curve, Surface,
        intersection::{
            ChartLine, PlanePlaneSection,
            axis::{self, Segment},
            plane_plane,
        },
    },
    validation::inferred_planar_trim,
};

/// A transverse plane intersection clipped against both faces. The
/// geometry and endpoint sites use the order supplied to the query.
#[derive(Debug)]
pub struct PlanarSection<'a> {
    /// A shared signed distance parameter in 3D and on both planes.
    pub support: PlanePlaneSection,
    /// All common spans in increasing order. Empty means a complete miss.
    /// The slice borrows reusable query scratch.
    pub spans: &'a [SectionSpan],
}

/// A transverse plane/cylinder section. Parameters are increasing ellipse
/// angles in radians. A span crossing zero continues past one turn.
/// Reduce modulo one turn before calling the support's angle mapping.
#[derive(Debug)]
pub struct CylindricalSection<'a> {
    /// Ellipse and its correspondence to the cylinder.
    pub support: crate::geometry::intersection::PlaneCylinderSection,
    /// Intervals inside both faces. Sites follow input face order. A
    /// complete turn has no endpoint sites and runs from zero to TAU.
    pub spans: &'a [SectionSpan],
}

/// Intervals of a plane section on a truncated cone. Parameters are
/// increasing cone azimuths in radians. An arc across the seam continues
/// past one turn. Use the unwrapped parameter directly on the support.
#[derive(Debug)]
pub struct ConicalSection<'a> {
    /// Plane and cone correspondence, independent of input order.
    pub support: crate::geometry::intersection::PlaneConeSection,
    /// Disjoint common arcs in increasing order. Endpoint sites follow
    /// input face order. A complete turn has no endpoint sites.
    pub spans: &'a [SectionSpan],
}

pub(crate) fn planar_support<F, E>(
    body: &Body<F, E>,
    pair: [FaceId; 2],
) -> Option<(PlanePlaneSection, f64)> {
    let faces = pair.map(|id| &body.faces()[id.index()]);
    let [Surface::Plane(a), Surface::Plane(b)] = faces.map(|f| &f.surface) else {
        return None;
    };
    let support = plane_plane(a, b)?;
    let scale = faces
        .iter()
        .flat_map(|f| {
            f.domain
                .u
                .bounds()
                .into_iter()
                .chain(f.domain.v.bounds())
                .chain(f.surface.frame().rows.map(|r| r[3]))
        })
        .chain(support.line().origin())
        .map(f64::abs)
        .fold(1., f64::max);
    // Roundoff and support uncertainty are magnified by shallow cuts.
    // Only snap endpoints at arithmetic scale. A nearby unrelated vertex
    // cannot supply the identity of an event on the line.
    let roundoff = 1024. * f64::EPSILON * scale / support.sine();
    Some((support, roundoff))
}

pub(crate) fn clip<'a, F, E>(
    body: &Body<F, E>,
    trims: &[Option<&LoopTrims>],
    sweep: &'a mut Sweep,
    pair: [FaceId; 2],
    gap: f64,
) -> Option<PlanarSection<'a>> {
    let faces = pair.map(|id| &body.faces()[id.index()]);
    let (support, roundoff) = planar_support(body, pair)?;
    let guard = roundoff + 5. * gap / support.sine();
    if !guard.is_finite() || roundoff > gap {
        return None;
    }
    sweep.events.clear();
    for (face, (f, chart)) in faces.into_iter().zip(support.charts()).enumerate() {
        let cut = Cut {
            face,
            chart,
            guard,
            roundoff,
        };
        for &id in &f.loops {
            let record = trims[id.index()];
            for (k, co) in body.loops()[id.index()].coedges.iter().enumerate() {
                let edge = &body.edges()[co.edge.index()];
                let inferred;
                let trim = if let Some(record) = record {
                    &record.curves[k]
                } else {
                    if let (Curve::Nurbs(n), range) = edge.regular()? {
                        let hit = axis::spline(
                            n.curve(),
                            range,
                            |p| Some(chart.point(f.surface.parameters(p)?)),
                            guard,
                            roundoff,
                        )?;
                        cut.spline(sweep, *co, [edge.start, edge.end], hit);
                        continue;
                    }
                    inferred = inferred_planar_trim(&f.surface, edge)?;
                    &inferred
                };
                cut.events(sweep, *co, [edge.start, edge.end], trim)?;
            }
        }
    }
    Some(PlanarSection {
        support,
        spans: sweep.common()?,
    })
}

struct Cut {
    face: usize,
    chart: ChartLine,
    guard: f64,
    roundoff: f64,
}

impl Cut {
    fn hit(&self, sweep: &mut Sweep, co: Coedge, vertices: [VertexId; 2], h: axis::Hit) {
        let (site, weight) = match h.end {
            Some(i) => (SectionSite::Vertex(vertices[i]), 1),
            None => (SectionSite::Edge(co.edge), 2),
        };
        let delta = if h.rising != co.reversed {
            weight
        } else {
            -weight
        };
        sweep.events.push(Event {
            face: self.face,
            site,
            delta,
            parameter: h.x,
            uncertainty: h.uncertainty,
            along: None,
        });
    }

    fn spline(&self, sweep: &mut Sweep, co: Coedge, vertices: [VertexId; 2], hit: axis::Spline) {
        match hit {
            axis::Spline::Miss => (),
            axis::Spline::Point(h) => self.hit(sweep, co, vertices, h),
            axis::Spline::Ends(ends) => {
                for h in ends {
                    self.hit(sweep, co, vertices, h);
                }
            }
        }
    }

    fn events(
        &self,
        sweep: &mut Sweep,
        co: Coedge,
        vertices: [VertexId; 2],
        trim: &TrimCurve,
    ) -> Option<()> {
        let face = self.face;
        let mut emit = |h: axis::Hit| {
            if let Some(i) = h.end {
                let [x, y] = self.chart.point(trim.evaluate(i as f64)?);
                if !x.is_finite()
                    || !y.is_finite()
                    || y.abs() > self.roundoff
                    || (x - h.x).abs() > h.uncertainty
                {
                    return None;
                }
            }
            self.hit(sweep, co, vertices, h);
            Some(())
        };
        match *trim {
            TrimCurve::Line { start, end } => {
                let points = [start, end].map(|p| self.chart.point(p));
                match axis::segment(points, 0., self.guard)? {
                    Segment::Miss => Some(()),
                    Segment::Point(h) => emit(h),
                    Segment::Along => {
                        for ([parameter, h], id) in points.into_iter().zip(vertices) {
                            if h.abs() > self.roundoff {
                                return None;
                            }
                            sweep.events.push(Event {
                                face,
                                parameter,
                                site: SectionSite::Vertex(id),
                                delta: 0,
                                along: Some(co.edge),
                                uncertainty: self.guard,
                            });
                        }
                        Some(())
                    }
                }
            }
            TrimCurve::Nurbs { ref curve, range } => {
                let hit = axis::spline(
                    curve,
                    range,
                    |p| Some(self.chart.point(p)),
                    self.guard,
                    self.roundoff,
                )?;
                self.spline(sweep, co, vertices, hit);
                Some(())
            }
            TrimCurve::Harmonic {
                origin,
                linear: [0., 0.],
                cosine,
                sine,
                range,
            } => axis::conic(
                self.chart.point(origin),
                self.chart.vector(cosine),
                self.chart.vector(sine),
                range,
                0.,
                self.guard,
                emit,
            ),
            _ => None,
        }
    }
}
