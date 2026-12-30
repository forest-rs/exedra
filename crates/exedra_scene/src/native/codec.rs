// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{ArchiveError, ArchiveLimits, NativeArchive};
use alloc::vec::Vec;
use exedra_analytic::{
    body::{
        Body, BodyParts, BoundaryLoop, Coedge, Edge, EdgeId, Face, FaceId, LoopId, LoopTrims,
        Sense, TrimCurve, ValidationPolicy, VertexId,
    },
    geometry::{
        Curve, CurveSpan, GeometryError, NurbsCurve, NurbsSurface, ParameterDomain, ParameterRange,
        Surface,
    },
};
use exedra_compile::NativeSource;
use exedra_constructive::{ir::Placement3, profile::SegTag};

struct Encoder {
    words: Vec<u32>,
    scalars: Vec<f64>,
}
impl Encoder {
    fn count(&mut self, count: usize) -> Result<(), ArchiveError> {
        self.words
            .push(u32::try_from(count).map_err(|_| ArchiveError::Budget("u32 table length"))?);
        Ok(())
    }
    fn frame(&mut self, frame: Placement3) {
        self.scalars.extend(frame.rows.into_iter().flatten());
    }
    /// A NURBS curve: its order, knot and control counts, and whether it
    /// has weights, then its knots, controls and weights.
    fn nurbs<const N: usize>(&mut self, curve: &NurbsCurve<N>) -> Result<(), ArchiveError> {
        self.words.push(curve.order());
        self.count(curve.knots().len())?;
        self.count(curve.points().len())?;
        self.words.push(u32::from(curve.weights().is_some()));
        self.scalars.extend(curve.knots());
        self.scalars.extend(curve.points().iter().flatten());
        self.scalars.extend(curve.weights().unwrap_or(&[]));
        Ok(())
    }
    fn curve(&mut self, curve: &Curve) -> Result<(), ArchiveError> {
        match curve {
            Curve::Line(v) => {
                self.words.push(0);
                self.scalars.extend(v.origin());
                self.scalars.extend(v.direction());
            }
            Curve::Circle(v) => {
                self.words.push(1);
                self.frame(v.frame());
                self.scalars.push(v.radius());
            }
            Curve::Ellipse(v) => {
                self.words.push(2);
                self.frame(v.frame());
                self.scalars.extend([v.semi_major(), v.semi_minor()]);
            }
            Curve::Nurbs(v) => {
                self.words.push(3);
                self.nurbs(v.curve())?;
            }
        }
        Ok(())
    }
    fn surface(&mut self, surface: &Surface) -> Result<(), ArchiveError> {
        match surface {
            Surface::Plane(v) => {
                self.words.push(0);
                self.frame(v.frame());
            }
            Surface::Cylinder(v) => {
                self.words.push(1);
                self.frame(v.frame());
                self.scalars.push(v.radius());
            }
            Surface::Cone(v) => {
                self.words.push(2);
                self.frame(v.frame());
                self.scalars.extend([v.radius(), v.slope()]);
            }
            Surface::Sphere(v) => {
                self.words.push(3);
                self.frame(v.frame());
                self.scalars.push(v.radius());
            }
            Surface::Torus(v) => {
                self.words.push(4);
                self.frame(v.frame());
                self.scalars.extend([v.major_radius(), v.minor_radius()]);
            }
            Surface::Spline(net) => {
                self.words.push(6);
                self.words.extend(net.orders());
                for knots in net.knots() {
                    self.count(knots.len())?;
                    self.scalars.extend(knots);
                }
                self.count(net.points().len())?;
                self.words.push(u32::from(net.weights().is_some()));
                self.scalars.extend(net.points().iter().flatten());
                self.scalars.extend(net.weights().unwrap_or_default());
            }
            Surface::Ruled(v) => {
                self.words.push(5);
                for span in v.curves() {
                    self.curve(span.curve())?;
                    self.words.push(u32::from(span.reversed()));
                    self.scalars.extend(span.range().bounds());
                }
            }
        }
        Ok(())
    }
}
pub(super) fn capture(
    source: &NativeSource,
    limits: &ArchiveLimits,
) -> Result<NativeArchive, ArchiveError> {
    use exedra_compile::NativeGeometryRef;
    match source.geometry() {
        NativeGeometryRef::Extrusion(v) => capture_body(v.body(), source, limits),
        NativeGeometryRef::Revolution(v) => capture_body(v.body(), source, limits),
        NativeGeometryRef::Sweep(v) => capture_body(v.body(), source, limits),
        NativeGeometryRef::Loft(v) => capture_body(v.body(), source, limits),
        NativeGeometryRef::BoredPlate(v) => capture_body(v.body(), source, limits),
        NativeGeometryRef::Body { body, .. } => capture_body(body, source, limits),
    }
}
/// The words and scalars a NURBS curve takes after its kind.
fn nurbs_size<const N: usize>(curve: &NurbsCurve<N>) -> (usize, usize) {
    let scalars = curve.knots().len()
        + curve.points().len().saturating_mul(N)
        + curve.weights().map_or(0, <[f64]>::len);
    (4, scalars)
}
/// The words and scalars a curve takes, its kind included.
fn curve_size(curve: &Curve) -> (usize, usize) {
    match curve {
        Curve::Line(_) => (1, 6),
        Curve::Circle(_) => (1, 13),
        Curve::Ellipse(_) => (1, 14),
        Curve::Nurbs(v) => {
            let (words, scalars) = nurbs_size(v.curve());
            (1 + words, scalars)
        }
    }
}
fn surface_size(surface: &Surface) -> (usize, usize) {
    match surface {
        Surface::Plane(_) => (1, 12),
        Surface::Cylinder(_) | Surface::Sphere(_) => (1, 13),
        Surface::Cone(_) | Surface::Torus(_) => (1, 14),
        Surface::Spline(net) => {
            let [u, v] = net.knots();
            (
                7,
                u.len().saturating_add(v.len()).saturating_add(
                    net.points()
                        .len()
                        .saturating_mul(3 + usize::from(net.weights().is_some())),
                ),
            )
        }
        Surface::Ruled(v) => v.curves().iter().fold((1, 0), |(words, scalars), span| {
            let (w, s) = curve_size(span.curve());
            (
                words.saturating_add(w + 1),
                scalars.saturating_add(s.saturating_add(2)),
            )
        }),
    }
}
fn preflight<F, E>(
    body: &Body<F, E>,
    source: &NativeSource,
    limits: &ArchiveLimits,
) -> Result<(usize, usize), ArchiveError> {
    // Count borrowed records before cloning geometry or allocating output buffers.
    let mut words = 5_usize;
    let mut boundary_checks = 0;
    let mut scalars = 12_usize.saturating_add(body.vertices().len().saturating_mul(3));
    let mut items = body
        .vertices()
        .len()
        .saturating_add(body.edges().len())
        .saturating_add(body.loops().len())
        .saturating_add(body.faces().len())
        .saturating_add(body.trims().len());
    for edge in body.edges() {
        words = words.saturating_add(3);
        if let Some((curve, _)) = edge.regular() {
            let (curve_words, curve_scalars) = curve_size(curve);
            words = words.saturating_add(curve_words);
            scalars = scalars.saturating_add(curve_scalars.saturating_add(2));
        }
    }
    for ring in body.loops() {
        words = words
            .saturating_add(1)
            .saturating_add(ring.coedges.len().saturating_mul(2));
        items = items.saturating_add(ring.coedges.len());
    }
    for (index, face) in body.faces().iter().enumerate() {
        for loop_id in &face.loops {
            charge_boundary_checks(
                &mut boundary_checks,
                body.loops()[loop_id.index()].coedges.len(),
                limits,
            )?;
        }
        let tags = source
            .face_tags(FaceId(
                u32::try_from(index).map_err(|_| ArchiveError::Budget("u32 face identity"))?,
            ))
            .expect("iterated native face")
            .count();
        let (surface_words, surface_scalars) = surface_size(&face.surface);
        words = words
            .saturating_add(surface_words + 3)
            .saturating_add(face.loops.len())
            .saturating_add(tags);
        scalars = scalars.saturating_add(surface_scalars + 4);
        items = items.saturating_add(face.loops.len()).saturating_add(tags);
    }
    for trims in body.trims() {
        words = words.saturating_add(2).saturating_add(trims.curves.len());
        items = items.saturating_add(trims.curves.len());
        for (i, curve) in trims.curves.iter().enumerate() {
            let (extra_words, curve_scalars) = match curve {
                TrimCurve::ProjectedRim { .. } | TrimCurve::ProjectedSpline { .. } => {
                    let use_ = body.loops()[trims.loop_id.index()].coedges[i];
                    let (source, _) = body.edges()[use_.edge.index()]
                        .regular()
                        .expect("validated projected rim");
                    charge_projection(&mut boundary_checks, source, limits)?;
                    let (turns, anchored) = match curve {
                        TrimCurve::ProjectedRim { rim, .. } => (1, rim.chart_vertices().is_some()),
                        TrimCurve::ProjectedSpline { projection, .. } => {
                            (2, projection.chart_vertices().is_some())
                        }
                        _ => unreachable!(),
                    };
                    (turns, if anchored { 7 } else { 1 })
                }
                TrimCurve::Line { .. } => (0, 4),
                TrimCurve::Harmonic { .. } => (0, 10),
                TrimCurve::Nurbs { curve, .. } => {
                    let (w, s) = nurbs_size(curve);
                    (w, s.saturating_add(2))
                }
            };
            words = words.saturating_add(extra_words);
            scalars = scalars.saturating_add(curve_scalars);
        }
    }
    if words > limits.topology_words {
        return Err(ArchiveError::Budget("topology words"));
    }
    if scalars > limits.geometry_values {
        return Err(ArchiveError::Budget("geometry values"));
    }
    if items > limits.decoded_items {
        return Err(ArchiveError::Budget("decoded items"));
    }
    Ok((words, scalars))
}
// A short archive can reference one costly spline from many trims.
// Admit each use before reconstructing its proof and retained source.
fn charge_projection(
    checks: &mut usize,
    curve: &Curve,
    limits: &ArchiveLimits,
) -> Result<(), ArchiveError> {
    if let Curve::Nurbs(n) = curve {
        let c = n.curve();
        let work = c
            .points()
            .len()
            .saturating_mul((c.order() as usize).saturating_pow(2));
        charge_boundary_checks(checks, work, limits)?;
    }
    Ok(())
}
fn charge_boundary_checks(
    checks: &mut usize,
    coedges: usize,
    limits: &ArchiveLimits,
) -> Result<(), ArchiveError> {
    *checks = checks
        .checked_add(coedges)
        .filter(|&total| total <= limits.max_boundary_checks)
        .ok_or(ArchiveError::Budget("boundary checks"))?;
    Ok(())
}
fn capture_body<F, E>(
    body: &Body<F, E>,
    source: &NativeSource,
    limits: &ArchiveLimits,
) -> Result<NativeArchive, ArchiveError> {
    let (words, scalars) = preflight(body, source, limits)?;
    let mut out = Encoder {
        words: Vec::with_capacity(words),
        scalars: Vec::with_capacity(scalars),
    };
    out.frame(source.frame());
    out.count(body.vertices().len())?;
    for &point in body.vertices() {
        out.scalars.extend(point);
    }
    out.count(body.edges().len())?;
    for edge in body.edges() {
        out.words.extend([edge.start.0, edge.end.0]);
        if let Some((curve, range)) = edge.regular() {
            out.words.push(1);
            out.curve(curve)?;
            out.scalars.extend(range.bounds());
        } else {
            out.words.push(0);
        }
    }
    out.count(body.loops().len())?;
    for ring in body.loops() {
        out.count(ring.coedges.len())?;
        for c in &ring.coedges {
            out.words.extend([c.edge.0, u32::from(c.reversed)]);
        }
    }
    out.count(body.faces().len())?;
    for (index, face) in body.faces().iter().enumerate() {
        out.surface(&face.surface)?;
        out.scalars.extend(face.domain.u.bounds());
        out.scalars.extend(face.domain.v.bounds());
        out.words.push(u32::from(face.sense == Sense::Reverse));
        out.count(face.loops.len())?;
        out.words.extend(face.loops.iter().map(|id| id.0));
        let face_id = FaceId(u32::try_from(index).expect("body face IDs fit u32"));
        out.count(
            source
                .face_tags(face_id)
                .expect("iterated native face")
                .count(),
        )?;
        out.words.extend(
            source
                .face_tags(face_id)
                .expect("iterated native face")
                .map(|tag| tag.0),
        );
    }
    let mut version = 1;
    out.count(body.trims().len())?;
    for trims in body.trims() {
        out.words.push(trims.loop_id.0);
        out.count(trims.curves.len())?;
        for curve in &trims.curves {
            match curve {
                TrimCurve::Line { start, end } => {
                    out.words.push(0);
                    out.scalars.extend(*start);
                    out.scalars.extend(*end);
                }
                TrimCurve::Harmonic {
                    origin,
                    linear,
                    cosine,
                    sine,
                    range,
                } => {
                    out.words.push(1);
                    for values in [*origin, *linear, *cosine, *sine, range.bounds()] {
                        out.scalars.extend(values);
                    }
                }
                TrimCurve::ProjectedRim { rim, turns } => {
                    if let Some([a, b]) = rim.chart_vertices() {
                        version = version.max(4);
                        out.words.extend([5, turns.cast_unsigned()]);
                        out.scalars.extend(a);
                        out.scalars.extend(b);
                    } else {
                        version = version.max(2);
                        out.words.extend([3, turns.cast_unsigned()]);
                    }
                    out.scalars.push(rim.target());
                }
                TrimCurve::ProjectedSpline { projection, turns } => {
                    if let Some([a, b]) = projection.chart_vertices() {
                        version = 5;
                        out.words.push(6);
                        out.scalars.extend(a);
                        out.scalars.extend(b);
                    } else {
                        version = version.max(3);
                        out.words.push(4);
                    }
                    out.words.extend(turns.map(i32::cast_unsigned));
                    out.scalars.push(projection.target());
                }
                TrimCurve::Nurbs { curve, range } => {
                    out.words.push(2);
                    out.nurbs(curve)?;
                    out.scalars.extend(range.bounds());
                }
            }
        }
    }
    debug_assert_eq!(
        out.words.len(),
        words,
        "preflight integer count must match encoder output"
    );
    debug_assert_eq!(
        out.scalars.len(),
        scalars,
        "preflight scalar count must match encoder output"
    );
    let archive = NativeArchive {
        version,
        topology: out.words,
        geometry: out.scalars,
    };
    check_limits(&archive, limits)?;
    Ok(archive)
}
fn check_limits(archive: &NativeArchive, limits: &ArchiveLimits) -> Result<(), ArchiveError> {
    if !matches!(archive.version, 1..=super::LATEST_VERSION) {
        return Err(ArchiveError::Version(archive.version));
    }
    if archive.topology.len() > limits.topology_words {
        return Err(ArchiveError::Budget("topology words"));
    }
    if archive.geometry.len() > limits.geometry_values {
        return Err(ArchiveError::Budget("geometry values"));
    }
    Ok(())
}
struct Decoder<'a> {
    words: &'a [u32],
    scalars: &'a [f64],
    word: usize,
    scalar: usize,
    items: usize,
    limit: usize,
    record: &'static str,
    index: usize,
}
impl Decoder<'_> {
    fn geometry(&self, error: GeometryError) -> ArchiveError {
        ArchiveError::Geometry {
            record: self.record,
            index: self.index,
            word: self.word,
            scalar: self.scalar,
            error,
        }
    }
    fn error(&self, record: &'static str) -> ArchiveError {
        ArchiveError::Encoding {
            record,
            table: self.record,
            index: self.index,
            word: self.word,
            scalar: self.scalar,
        }
    }
    fn word(&mut self, record: &'static str) -> Result<u32, ArchiveError> {
        let value = *self
            .words
            .get(self.word)
            .ok_or_else(|| self.error(record))?;
        self.word += 1;
        Ok(value)
    }
    fn boolean(&mut self, record: &'static str) -> Result<bool, ArchiveError> {
        match self.word(record)? {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(self.error(record)),
        }
    }
    fn count(
        &mut self,
        record: &'static str,
        words: usize,
        scalars: usize,
    ) -> Result<usize, ArchiveError> {
        let count = self.word(record)? as usize;
        self.items = self
            .items
            .checked_add(count)
            .ok_or(ArchiveError::Budget("decoded items"))?;
        if self.items > self.limit {
            return Err(ArchiveError::Budget("decoded items"));
        }
        if count
            .checked_mul(words)
            .is_none_or(|n| n > self.words.len().saturating_sub(self.word))
            || count
                .checked_mul(scalars)
                .is_none_or(|n| n > self.scalars.len().saturating_sub(self.scalar))
        {
            return Err(self.error(record));
        }
        Ok(count)
    }
    fn values<const N: usize>(&mut self, record: &'static str) -> Result<[f64; N], ArchiveError> {
        let end = self
            .scalar
            .checked_add(N)
            .ok_or_else(|| self.error(record))?;
        let values = self
            .scalars
            .get(self.scalar..end)
            .ok_or_else(|| self.error(record))?;
        let array = values.try_into().expect("slice has N elements");
        self.scalar = end;
        Ok(array)
    }
    fn frame(&mut self) -> Result<Placement3, ArchiveError> {
        Ok(Placement3 {
            rows: [
                self.values("frame")?,
                self.values("frame")?,
                self.values("frame")?,
            ],
        })
    }
    fn range(&mut self) -> Result<ParameterRange, ArchiveError> {
        let [min, max] = self.values("parameter range")?;
        ParameterRange::new(min, max).map_err(|error| self.geometry(error))
    }
    /// A NURBS curve, as [`Encoder::nurbs`] writes it.
    fn nurbs<const N: usize>(&mut self) -> Result<NurbsCurve<N>, ArchiveError> {
        let order = self.word("nurbs order")?;
        let knots = self.count("nurbs knot count", 0, 1)?;
        let points = self.count("nurbs control count", 0, N)?;
        let weighted = self.boolean("nurbs weights")?;
        let knots = (0..knots)
            .map(|_| self.values::<1>("nurbs knot").map(|[k]| k))
            .collect::<Result<Vec<_>, _>>()?;
        let points = (0..points)
            .map(|_| self.values::<N>("nurbs control"))
            .collect::<Result<Vec<_>, _>>()?;
        let weights = if weighted {
            Some(
                (0..points.len())
                    .map(|_| self.values::<1>("nurbs weight").map(|[w]| w))
                    .collect::<Result<Vec<_>, _>>()?,
            )
        } else {
            None
        };
        NurbsCurve::new(order, knots, points, weights)
            .map_err(|error| self.geometry(GeometryError::Nurbs(error)))
    }
    fn curve(&mut self) -> Result<Curve, ArchiveError> {
        match self.word("curve kind")? {
            0 => Curve::line(self.values("line origin")?, self.values("line direction")?)
                .map_err(|error| self.geometry(error)),
            1 => {
                let frame = self.frame()?;
                let [radius] = self.values("circle radius")?;
                Curve::circle(frame, radius).map_err(|error| self.geometry(error))
            }
            2 => {
                let frame = self.frame()?;
                let [major, minor] = self.values("ellipse radii")?;
                Curve::ellipse(frame, major, minor).map_err(|error| self.geometry(error))
            }
            3 => {
                let curve = self.nurbs()?;
                Curve::nurbs(curve).map_err(|error| self.geometry(error))
            }
            _ => Err(self.error("curve kind")),
        }
    }
    fn surface(&mut self) -> Result<Surface, ArchiveError> {
        let kind = self.word("surface kind")?;
        if kind == 6 {
            let orders = [self.word("spline U order")?, self.word("spline V order")?];
            let u = self.count("spline U knot count", 0, 1)?;
            let v = self.count("spline V knot count", 0, 1)?;
            let points = self.count("spline control count", 0, 3)?;
            let weighted = self.boolean("spline weights")?;
            let mut knots = |n| {
                (0..n)
                    .map(|_| self.values::<1>("spline knot").map(|[k]| k))
                    .collect::<Result<Vec<_>, _>>()
            };
            let knots = [knots(u)?, knots(v)?];
            let controls = (0..points)
                .map(|_| self.values("spline control"))
                .collect::<Result<Vec<_>, _>>()?;
            let weights = weighted
                .then(|| {
                    (0..points)
                        .map(|_| self.values::<1>("spline weight").map(|[w]| w))
                        .collect::<Result<Vec<_>, _>>()
                })
                .transpose()?;
            return NurbsSurface::new(orders, knots, controls, weights)
                .map(Surface::spline)
                .map_err(|_| self.error("spline surface"));
        }
        if kind == 5 {
            let mut span = || {
                let curve = self.curve()?;
                let reversed = self.boolean("ruled traversal")?;
                let range = self.range()?;
                CurveSpan::new(curve, range, reversed).map_err(|error| self.geometry(error))
            };
            return Surface::ruled(span()?, span()?).map_err(|error| self.geometry(error));
        }
        if kind > 4 {
            return Err(self.error("surface kind"));
        }
        let frame = self.frame()?;
        match kind {
            0 => Surface::plane(frame),
            1 => {
                let [radius] = self.values("cylinder radius")?;
                Surface::cylinder(frame, radius)
            }
            2 => {
                let [radius, slope] = self.values("cone radius/slope")?;
                Surface::cone(frame, radius, slope)
            }
            3 => {
                let [radius] = self.values("sphere radius")?;
                Surface::sphere(frame, radius)
            }
            4 => {
                let [major, minor] = self.values("torus radii")?;
                Surface::torus(frame, major, minor)
            }
            _ => unreachable!("surface kind checked"),
        }
        .map_err(|error| self.geometry(error))
    }
}
pub(super) fn restore(
    archive: &NativeArchive,
    policy: &ValidationPolicy,
    limits: &ArchiveLimits,
) -> Result<NativeSource, ArchiveError> {
    restore_streams(
        archive.version,
        &archive.topology,
        &archive.geometry,
        policy,
        limits,
    )
}
pub(super) fn restore_streams(
    version: u32,
    words: &[u32],
    scalars: &[f64],
    policy: &ValidationPolicy,
    limits: &ArchiveLimits,
) -> Result<NativeSource, ArchiveError> {
    if !matches!(version, 1..=super::LATEST_VERSION) {
        return Err(ArchiveError::Version(version));
    }
    if words.len() > limits.topology_words {
        return Err(ArchiveError::Budget("topology words"));
    }
    if scalars.len() > limits.geometry_values {
        return Err(ArchiveError::Budget("geometry values"));
    }
    let mut input = Decoder {
        words,
        scalars,
        word: 0,
        scalar: 0,
        items: 0,
        limit: limits.decoded_items,
        record: "occurrence",
        index: 0,
    };
    let frame = input.frame()?;
    let column = |i| frame.rows.map(|r| r[i]);
    Placement3::try_from_orthonormal_axes(
        column(0),
        column(1),
        column(2),
        column(3),
        exedra_analytic::geometry::FRAME_TOLERANCE,
    )
    .map_err(ArchiveError::Placement)?;
    input.record = "vertex";
    let vertices = (0..input.count("vertex count", 0, 3)?)
        .map(|index| {
            input.index = index;
            input.values("vertex")
        })
        .collect::<Result<Vec<_>, _>>()?;
    let mut edges = Vec::new();
    input.record = "edge";
    input.index = 0;
    for index in 0..input.count("edge count", 3, 0)? {
        input.record = "edge";
        input.index = index;
        let start = VertexId(input.word("edge start")?);
        let end = VertexId(input.word("edge end")?);
        for vertex in [start, end] {
            if vertex.index() >= vertices.len() {
                return Err(ArchiveError::Boundary(
                    exedra_analytic::body::BodyError::MissingVertex {
                        edge: EdgeId(u32::try_from(index).expect("encoded count fits u32")),
                        vertex,
                    },
                ));
            }
        }
        edges.push(if input.boolean("edge geometry")? {
            let curve = input.curve()?;
            let range = input.range()?;
            Edge::new(curve, range, start, end, ())
        } else {
            if start != end {
                return Err(input.error("collapsed edge endpoints"));
            }
            Edge::collapsed(start, ())
        });
    }
    let mut loops = Vec::new();
    input.record = "loop";
    for index in 0..input.count("loop count", 1, 0)? {
        input.index = index;
        let mut coedges = Vec::new();
        for occurrence in 0..input.count("coedge count", 2, 0)? {
            let edge = EdgeId(input.word("coedge edge")?);
            if edge.index() >= edges.len() {
                return Err(ArchiveError::Boundary(
                    exedra_analytic::body::BodyError::MissingEdge {
                        loop_id: LoopId(u32::try_from(index).expect("encoded count fits u32")),
                        coedge: occurrence,
                        edge,
                    },
                ));
            }
            coedges.push(Coedge {
                edge,
                reversed: input.boolean("coedge traversal")?,
            });
        }
        loops.push(BoundaryLoop { coedges });
    }
    let mut faces = Vec::new();
    let mut owners = (version >= 2).then(|| alloc::vec![None; loops.len()]);
    let mut boundary_checks = 0;
    input.record = "face";
    input.index = 0;
    for index in 0..input.count("face count", 4, 16)? {
        input.record = "face";
        input.index = index;
        let surface = input.surface()?;
        let domain = ParameterDomain {
            u: input.range()?,
            v: input.range()?,
        };
        let sense = if input.boolean("face sense")? {
            Sense::Reverse
        } else {
            Sense::Forward
        };
        let face_loops = (0..input.count("face loop count", 1, 0)?)
            .map(|_| {
                let loop_id = LoopId(input.word("face loop")?);
                if loop_id.index() >= loops.len() {
                    return Err(ArchiveError::Boundary(
                        exedra_analytic::body::BodyError::MissingLoop {
                            face: FaceId(u32::try_from(index).expect("encoded count fits u32")),
                            loop_id,
                        },
                    ));
                }
                if let Some(table) = &mut owners {
                    table[loop_id.index()] = Some(index);
                }
                charge_boundary_checks(
                    &mut boundary_checks,
                    loops[loop_id.index()].coedges.len(),
                    limits,
                )?;
                Ok(loop_id)
            })
            .collect::<Result<Vec<_>, _>>()?;
        let role = (0..input.count("face tag count", 1, 0)?)
            .map(|_| input.word("face tag").map(SegTag))
            .collect::<Result<Vec<_>, _>>()?;
        faces.push(Face {
            surface,
            domain,
            sense,
            loops: face_loops,
            role,
        });
    }
    let mut trims = Vec::new();
    input.record = "trim";
    input.index = 0;
    for index in 0..input.count("trim record count", 2, 0)? {
        input.record = "trim";
        input.index = index;
        let loop_id = LoopId(input.word("trim loop")?);
        if loop_id.index() >= loops.len() {
            return Err(ArchiveError::Boundary(
                exedra_analytic::body::BodyError::TrimStructure {
                    loop_id,
                    reason: "missing loop",
                },
            ));
        }
        let mut curves = Vec::new();
        let minimum_values = if version == 1 { 4 } else { 1 };
        for i in 0..input.count("trim curve count", 1, minimum_values)? {
            curves.push(match input.word("trim curve kind")? {
                0 => TrimCurve::Line {
                    start: input.values("trim start")?,
                    end: input.values("trim end")?,
                },
                1 => TrimCurve::Harmonic {
                    origin: input.values("trim origin")?,
                    linear: input.values("trim linear")?,
                    cosine: input.values("trim cosine")?,
                    sine: input.values("trim sine")?,
                    range: input.range()?,
                },
                2 => TrimCurve::Nurbs {
                    curve: input.nurbs()?,
                    range: input.range()?,
                },
                kind @ 3..=6 if version >= kind - 1 => {
                    let u = input.word("rim turns")?.cast_signed();
                    let v = if matches!(kind, 4 | 6) {
                        Some(input.word("meridian turns")?.cast_signed())
                    } else {
                        None
                    };
                    let anchors = if kind >= 5 {
                        Some([input.values("rim start")?, input.values("rim end")?])
                    } else {
                        None
                    };
                    let [target] = input.values("rim target")?;
                    let owner = owners
                        .as_ref()
                        .and_then(|table| table[loop_id.index()])
                        .ok_or_else(|| input.error("projected rim face"))?;
                    let (curve, range) = loops[loop_id.index()]
                        .coedges
                        .get(i)
                        .and_then(|co| edges[co.edge.index()].regular())
                        .ok_or_else(|| input.error("projected rim edge"))?;
                    charge_projection(&mut boundary_checks, curve, limits)?;
                    let surface = &faces[owner].surface;
                    let mut trim = match (v, anchors) {
                        (Some(_), Some(vertices)) => TrimCurve::from_projected_nurbs_with_vertices(
                            surface, curve, range, vertices, target,
                        ),
                        (None, Some(vertices)) => TrimCurve::from_revolved_nurbs_with_vertices(
                            surface, curve, range, vertices, target,
                        ),
                        (Some(_), None) => {
                            TrimCurve::from_projected_nurbs(surface, curve, range, target)
                        }
                        (None, None) => {
                            TrimCurve::from_revolved_nurbs(surface, curve, range, target)
                        }
                    }
                    .ok_or_else(|| input.error("projected rim correspondence"))?;
                    match (&mut trim, v) {
                        (TrimCurve::ProjectedSpline { turns, .. }, Some(v)) => *turns = [u, v],
                        (TrimCurve::ProjectedRim { turns, .. }, None) => *turns = u,
                        _ => return Err(input.error("projection kind")),
                    }
                    trim
                }
                _ => return Err(input.error("trim curve kind")),
            });
        }
        trims.push(LoopTrims { loop_id, curves });
    }
    if input.word != input.words.len() || input.scalar != input.scalars.len() {
        return Err(input.error("surplus data"));
    }
    let body = Body::try_from_parts(
        BodyParts {
            vertices,
            edges,
            loops,
            faces,
            trims,
        },
        policy,
    )
    .map_err(ArchiveError::Boundary)?;
    NativeSource::from_body(body, frame).map_err(ArchiveError::Placement)
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec;
    fn decoder<'a>(words: &'a [u32], scalars: &'a [f64]) -> Decoder<'a> {
        Decoder {
            words,
            scalars,
            word: 0,
            scalar: 0,
            items: 0,
            limit: 1000,
            record: "test",
            index: 0,
        }
    }
    #[test]
    fn every_curve_and_surface_preserves_exact_scalar_bits() {
        let frame = Placement3::rotate_y_then_translate(0.37, -0.0, 3.25, -7.123456789012345);
        let curves = vec![
            Curve::line([-0.0, 1.0, 2.0], [0.3, 0.7, -0.0]).unwrap(),
            Curve::circle(frame, 1.23456789012345).unwrap(),
            Curve::ellipse(frame, 3.12345678901234, 1.23456789012345).unwrap(),
            Curve::nurbs(
                NurbsCurve::new(
                    3,
                    vec![-0.0, -0.0, -0.0, 0.123456789012345, 1.0, 1.0, 1.0],
                    vec![
                        [-0.0, 1.0, 2.0],
                        [0.3, 0.7, -0.0],
                        [1.2345678901234, -2.0, 0.5],
                        [3.0, 1.0, 0.25],
                    ],
                    Some(vec![1.0, core::f64::consts::FRAC_1_SQRT_2, 2.5, 1.0]),
                )
                .unwrap(),
            )
            .unwrap(),
            Curve::nurbs(
                NurbsCurve::new(
                    2,
                    vec![0.0, 0.0, 1.0, 1.0],
                    vec![[0.0; 3], [1.0, 2.0, 3.0]],
                    None,
                )
                .unwrap(),
            )
            .unwrap(),
        ];
        let a = CurveSpan::new(
            Curve::line([-0.0, 0.0, 0.0], [2.0, 0.0, 0.0]).unwrap(),
            ParameterRange::new(-0.2, 0.8).unwrap(),
            false,
        )
        .unwrap();
        let b = CurveSpan::new(
            Curve::line([-0.0, 0.0, 3.0], [2.0, 0.0, 0.0]).unwrap(),
            ParameterRange::new(-0.2, 0.8).unwrap(),
            false,
        )
        .unwrap();
        let surfaces = vec![
            Surface::plane(frame).unwrap(),
            Surface::cylinder(frame, 1.23456789012345).unwrap(),
            Surface::cone(frame, 2.34567890123456, -0.34567890123456).unwrap(),
            Surface::sphere(frame, 3.45678901234567).unwrap(),
            Surface::torus(frame, 8.34567890123456, 1.23456789012345).unwrap(),
            Surface::ruled(a, b).unwrap(),
            Surface::spline(
                NurbsSurface::new(
                    [2, 2],
                    [vec![0., 0., 1., 1.], vec![1., 1., 5., 5.]],
                    vec![[0.; 3], [0., 1., 0.], [1., 0., 0.], [1., 1., 1.]],
                    Some(vec![1., 2., 1., 1.]),
                )
                .unwrap(),
            ),
        ];
        let mut original = Encoder {
            words: vec![],
            scalars: vec![],
        };
        for c in &curves {
            original.curve(c).unwrap();
        }
        for s in &surfaces {
            let before = (original.words.len(), original.scalars.len());
            original.surface(s).unwrap();
            assert_eq!(
                surface_size(s),
                (
                    original.words.len() - before.0,
                    original.scalars.len() - before.1
                )
            );
        }
        let mut input = decoder(&original.words, &original.scalars);
        let mut again = Encoder {
            words: vec![],
            scalars: vec![],
        };
        for expected in curves {
            let actual = input.curve().unwrap();
            assert_eq!(actual, expected);
            again.curve(&actual).unwrap();
        }
        for expected in surfaces {
            let actual = input.surface().unwrap();
            assert_eq!(actual, expected);
            again.surface(&actual).unwrap();
        }
        assert_eq!(again.words, original.words);
        assert_eq!(
            again
                .scalars
                .iter()
                .map(|v| v.to_bits())
                .collect::<Vec<_>>(),
            original
                .scalars
                .iter()
                .map(|v| v.to_bits())
                .collect::<Vec<_>>()
        );
    }
    #[test]
    fn malformed_geometry_reports_owning_record_index_and_cursors() {
        let mut input = decoder(&[0], &[0.0; 6]);
        input.record = "edge";
        input.index = 23;
        assert!(matches!(
            input.curve(),
            Err(ArchiveError::Geometry {
                record: "edge",
                index: 23,
                word: 1,
                scalar: 6,
                error: GeometryError::ZeroDirection
            })
        ));
        let mut input = decoder(&[99], &[]);
        input.record = "face";
        input.index = 4;
        assert!(matches!(
            input.surface(),
            Err(ArchiveError::Encoding {
                table: "face",
                index: 4,
                record: "surface kind",
                word: 1,
                scalar: 0
            })
        ));
    }
    #[test]
    fn counts_require_record_specific_remaining_storage_before_work() {
        let mut input = decoder(&[100, 0, 0, 0, 0, 0, 0, 0, 0, 0], &[0.0; 12]);
        assert!(matches!(
            input.count("vertex count", 0, 3),
            Err(ArchiveError::Encoding {
                record: "vertex count",
                word: 1,
                scalar: 0,
                ..
            })
        ));
        let mut input = decoder(&[u32::MAX], &[]);
        input.limit = usize::MAX;
        assert!(matches!(
            input.count("coedge count", 2, 0),
            Err(ArchiveError::Encoding { .. })
        ));
    }
}
