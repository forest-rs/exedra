// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use crate::{
    LengthUnit, SCHEMA, StepCorrespondence, StepDocument, StepEdgeEntity, StepEntityId, StepError,
    StepOptions, StepReport, preflight::Prepared,
};
use alloc::{string::String, vec, vec::Vec};
use core::fmt::{self, Write};
use exedra_analytic::{
    body::{Body, FaceId, Sense},
    geometry::{Curve, CurveSpan, NurbsCurve, Surface},
};
use exedra_math::{Placement3, norm};

// Empirical reader reconstruction mitigation, not a validity/accuracy certificate
// for a reader. The fixed cap bounds serialization work for every input scale.
const ELLIPSE_BASE_FRAGMENTS: u32 = 8;
const ELLIPSE_MAX_FRAGMENTS: u32 = 128;
const ELLIPSE_REFERENCE_MM: f64 = 2.0;

struct Buffer {
    text: String,
    next: u64,
    entities: u32,
    bytes: usize,
    required: usize,
}
impl Write for Buffer {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let required = self.text.len().saturating_add(s.len());
        if required > self.bytes {
            self.required = required;
            return Err(fmt::Error);
        }
        self.text.push_str(s);
        Ok(())
    }
}
impl Buffer {
    fn append(&mut self, args: fmt::Arguments<'_>) -> Result<(), StepError> {
        self.write_fmt(args).map_err(|_| StepError::Budget {
            resource: "bytes",
            required: self.required,
            maximum: self.bytes,
        })
    }
    fn entity(&mut self, args: fmt::Arguments<'_>) -> Result<StepEntityId, StepError> {
        if self.next > u64::from(self.entities) {
            return Err(StepError::Budget {
                resource: "entities",
                required: usize::try_from(self.next).unwrap_or(usize::MAX),
                maximum: self.entities as usize,
            });
        }
        let id = StepEntityId(u32::try_from(self.next).expect("entity budget"));
        self.next += 1;
        self.append(format_args!("{}={};\n", Id(id), args))?;
        Ok(id)
    }
    /// A NURBS curve: `B_SPLINE_CURVE_WITH_KNOTS`, or for a rational one the
    /// complex instance of its partial entities, listed alphabetically. A
    /// placement moves the controls; the weights are unchanged. Whether it
    /// is closed is stated where [known](closed); whether it crosses itself
    /// is not established, so it is unknown.
    fn nurbs(
        &mut self,
        curve: &NurbsCurve,
        placement: Placement3,
    ) -> Result<StepEntityId, StepError> {
        let points = curve
            .points()
            .iter()
            .map(|&p| self.point(placement.transform_point(p)))
            .collect::<Result<Vec<_>, _>>()?;
        let (knots, multiplicities) = distinct(curve.knots());
        let degree = curve.order() - 1;
        let closed = logical(closed(curve));
        match curve.weights() {
            None => self.entity(format_args!(
                "B_SPLINE_CURVE_WITH_KNOTS('',{},{},.UNSPECIFIED.,{},.U.,{},{},.UNSPECIFIED.)",
                degree,
                Refs(&points),
                closed,
                Integers(&multiplicities),
                Reals(&knots)
            )),
            Some(weights) => self.entity(format_args!(
                "(BOUNDED_CURVE() B_SPLINE_CURVE({},{},.UNSPECIFIED.,{},.U.) B_SPLINE_CURVE_WITH_KNOTS({},{},.UNSPECIFIED.) CURVE() GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_CURVE({}) REPRESENTATION_ITEM(''))",
                degree,
                Refs(&points),
                closed,
                Integers(&multiplicities),
                Reals(&knots),
                Reals(weights)
            )),
        }
    }
    /// A ruled patch's [rows](exedra_analytic::geometry::Ruled::nurbs_rows)
    /// as a B-spline surface along U from the first row, linear in V:
    /// `B_SPLINE_SURFACE_WITH_KNOTS`, or for rational rows the complex
    /// instance with `RATIONAL_B_SPLINE_SURFACE`. It is closed in U where
    /// both rows are [closed], its first ruling its last, and not
    /// where either row is open; in V only where the rows, of one order, knot
    /// vector and weights, have the same controls. Whether it crosses itself
    /// is not established.
    fn ruled(
        &mut self,
        rows: &[NurbsCurve; 2],
        placement: Placement3,
    ) -> Result<StepEntityId, StepError> {
        let mut net = Vec::with_capacity(rows[0].points().len());
        for (&a, &b) in rows[0].points().iter().zip(rows[1].points()) {
            net.push([
                self.point(placement.transform_point(a))?,
                self.point(placement.transform_point(b))?,
            ]);
        }
        let (knots, multiplicities) = distinct(rows[0].knots());
        let degree = rows[0].order() - 1;
        let u_closed = logical(match (closed(&rows[0]), closed(&rows[1])) {
            (Some(true), Some(true)) => Some(true),
            (Some(false), _) | (_, Some(false)) => Some(false),
            _ => None,
        });
        let v_closed = boolean(rows[0].points() == rows[1].points());
        match (rows[0].weights(), rows[1].weights()) {
            (Some(a), Some(b)) => {
                let weights: Vec<[f64; 2]> = a.iter().zip(b).map(|(&a, &b)| [a, b]).collect();
                self.entity(format_args!(
                    "(BOUNDED_SURFACE() B_SPLINE_SURFACE({},1,{},.UNSPECIFIED.,{},{},.U.) B_SPLINE_SURFACE_WITH_KNOTS({},(2,2),{},(0.,1.),.UNSPECIFIED.) GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_SURFACE({}) REPRESENTATION_ITEM('') SURFACE())",
                    degree,
                    Net(&net),
                    u_closed,
                    v_closed,
                    Integers(&multiplicities),
                    Reals(&knots),
                    Grid(&weights)
                ))
            }
            _ => self.entity(format_args!(
                "B_SPLINE_SURFACE_WITH_KNOTS('',{},1,{},.UNSPECIFIED.,{},{},.U.,{},(2,2),{},(0.,1.),.UNSPECIFIED.)",
                degree,
                Net(&net),
                u_closed,
                v_closed,
                Integers(&multiplicities),
                Reals(&knots)
            )),
        }
    }
    fn point(&mut self, p: [f64; 3]) -> Result<StepEntityId, StepError> {
        self.entity(format_args!(
            "CARTESIAN_POINT('',({},{},{}))",
            Real(p[0]),
            Real(p[1]),
            Real(p[2])
        ))
    }
    fn direction(&mut self, p: [f64; 3]) -> Result<StepEntityId, StepError> {
        self.entity(format_args!(
            "DIRECTION('',({},{},{}))",
            Real(p[0]),
            Real(p[1]),
            Real(p[2])
        ))
    }
    fn oriented_edge(
        &mut self,
        curve: StepEntityId,
        forward: bool,
    ) -> Result<StepEntityId, StepError> {
        self.entity(format_args!(
            "ORIENTED_EDGE('',*,*,{},{})",
            Id(curve),
            boolean(forward)
        ))
    }
    fn frame(&mut self, frame: Placement3) -> Result<StepEntityId, StepError> {
        let origin = self.point(frame.rows.map(|r| r[3]))?;
        let axis = self.direction(frame.rows.map(|r| r[2]))?;
        let reference = self.direction(frame.rows.map(|r| r[0]))?;
        self.entity(format_args!(
            "AXIS2_PLACEMENT_3D('',{},{},{})",
            Id(origin),
            Id(axis),
            Id(reference)
        ))
    }
}
struct Id(StepEntityId);
impl fmt::Display for Id {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "#{}", self.0.0)
    }
}
struct Refs<'a>(&'a [StepEntityId]);
impl fmt::Display for Refs<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("(")?;
        for (i, &id) in self.0.iter().enumerate() {
            if i != 0 {
                f.write_str(",")?;
            }
            write!(f, "{}", Id(id))?;
        }
        f.write_str(")")
    }
}
/// A knot vector as STEP writes it: its distinct knots and how often
/// each repeats.
fn distinct(knots: &[f64]) -> (Vec<f64>, Vec<usize>) {
    let mut values: Vec<f64> = Vec::new();
    let mut multiplicities: Vec<usize> = Vec::new();
    for &u in knots {
        if values.last() == Some(&u) {
            *multiplicities.last_mut().expect("a knot") += 1;
        } else {
            values.push(u);
            multiplicities.push(1);
        }
    }
    (values, multiplicities)
}
/// A STEP list of control point pairs, one per U, across V.
struct Net<'a>(&'a [[StepEntityId; 2]]);
impl fmt::Display for Net<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("(")?;
        for (i, pair) in self.0.iter().enumerate() {
            if i != 0 {
                f.write_str(",")?;
            }
            write!(f, "{}", Refs(pair))?;
        }
        f.write_str(")")
    }
}
/// A STEP list of weight pairs, one per U, across V.
struct Grid<'a>(&'a [[f64; 2]]);
impl fmt::Display for Grid<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("(")?;
        for (i, pair) in self.0.iter().enumerate() {
            if i != 0 {
                f.write_str(",")?;
            }
            write!(f, "{}", Reals(pair))?;
        }
        f.write_str(")")
    }
}
/// A parenthesized STEP list of reals.
struct Reals<'a>(&'a [f64]);
impl fmt::Display for Reals<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("(")?;
        for (i, &value) in self.0.iter().enumerate() {
            if i != 0 {
                f.write_str(",")?;
            }
            write!(f, "{}", Real(value))?;
        }
        f.write_str(")")
    }
}
/// A parenthesized STEP list of integers.
struct Integers<'a>(&'a [usize]);
impl fmt::Display for Integers<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("(")?;
        for (i, &value) in self.0.iter().enumerate() {
            if i != 0 {
                f.write_str(",")?;
            }
            write!(f, "{value}")?;
        }
        f.write_str(")")
    }
}
struct Real(f64);
impl fmt::Display for Real {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // Always a STEP REAL, including a decimal point and uppercase exponent.
        // Eighteen significant decimal digits round-trip finite binary64 values.
        write!(f, "{:.17E}", self.0)
    }
}
struct Quoted<'a>(&'a str);
impl fmt::Display for Quoted<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("'")?;
        for c in self.0.chars() {
            match c {
                '\'' => f.write_str("''")?,
                '\\' => f.write_str("\\\\")?,
                ' '..='~' => write!(f, "{c}")?,
                _ if u32::from(c) <= 0xffff => write!(f, "\\X2\\{:04X}\\X0\\", u32::from(c))?,
                _ => write!(f, "\\X4\\{:08X}\\X0\\", u32::from(c))?,
            }
        }
        f.write_str("'")
    }
}
fn boolean(b: bool) -> &'static str {
    if b { ".T." } else { ".F." }
}
/// A STEP LOGICAL: true, false or, for `None`, unknown.
fn logical(b: Option<bool>) -> &'static str {
    b.map_or(".U.", boolean)
}
/// Whether a NURBS curve ends where it starts, where that is known: a
/// curve clamped at both ends starts at its first control and ends at its
/// last, so it is closed when the two are equal and open when they are
/// farther apart than rounding. `None` between, as for a full turn of
/// arcs whose last control rounds off its first, or for a curve not clamped.
fn closed(curve: &NurbsCurve) -> Option<bool> {
    let order = curve.order() as usize;
    let knots = curve.knots();
    let clamped = |end: &[f64]| end.iter().all(|&u| u == end[0]);
    if !(clamped(&knots[..order]) && clamped(&knots[knots.len() - order..])) {
        return None;
    }
    let (&first, &last) = (curve.points().first()?, curve.points().last()?);
    if first == last {
        return Some(true);
    }
    let scale = first
        .iter()
        .chain(&last)
        .map(|v| v.abs())
        .fold(0.0, f64::max);
    (norm(exedra_math::sub(first, last)) > 64.0 * f64::EPSILON * scale).then_some(false)
}

pub(super) fn export<F, E>(
    body: &Body<F, E>,
    placement: Placement3,
    options: &StepOptions<'_>,
    mut prepared: Prepared,
) -> Result<StepDocument, StepError> {
    let estimate =
        (body.vertices().len() + body.edges().len() + body.faces().len()).saturating_mul(256);
    let mut out = Buffer {
        text: String::with_capacity(estimate.min(options.max_bytes)),
        next: 1,
        entities: options.max_entities,
        bytes: options.max_bytes,
        required: 0,
    };
    out.append(format_args!("ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('Exedra retained analytic boundary'),'2;1');\nFILE_NAME({},{},(''),(''),'Exedra','Exedra','');\nFILE_SCHEMA(('{}'));\nENDSEC;\nDATA;\n",Quoted(options.name),Quoted(options.timestamp),SCHEMA))?;
    let mut map = StepCorrespondence {
        vertices: vec![None; body.vertices().len()],
        edges: vec![None; body.edges().len()],
        loops: vec![None; body.loops().len()],
        faces: vec![None; body.faces().len()],
        reversed_faces: Vec::new(),
        solids: Vec::with_capacity(prepared.counts.solids as usize),
    };
    for (i, (&active, &p)) in prepared.vertices.iter().zip(body.vertices()).enumerate() {
        if !active {
            continue;
        }
        let point = out.point(placement.transform_point(p))?;
        map.vertices[i] = Some(out.entity(format_args!("VERTEX_POINT('',{})", Id(point)))?);
    }
    // A conic edge bounding a ruled patch written as a B-spline surface is
    // written as the same rational arcs as the surface's row: the same
    // points, described as the surface describes them, so a reader finds
    // the edge on the surface without projecting one onto the other.
    let mut arcs: Vec<Option<NurbsCurve>> = vec![None; body.edges().len()];
    for face in body.faces() {
        if !matches!(&face.surface, Surface::Ruled(ruled) if ruled.nurbs_rows().is_some()) {
            continue;
        }
        for &loop_id in &face.loops {
            for coedge in &body.loops()[loop_id.index()].coedges {
                let index = coedge.edge.index();
                if let Some((curve @ (Curve::Circle(_) | Curve::Ellipse(_)), range)) =
                    body.edges()[index].regular()
                    && arcs[index].is_none()
                {
                    arcs[index] = CurveSpan::new(curve.clone(), range, false)
                        .ok()
                        .and_then(|span| span.nurbs());
                }
            }
        }
    }
    for (i, (&active, edge)) in prepared.edges.iter().zip(body.edges()).enumerate() {
        if !active {
            continue;
        }
        let Some((geometry, range)) = edge.regular() else {
            map.edges[i] = Some(StepEdgeEntity::CollapsedVertex(
                map.vertices[edge.start.index()].expect("used"),
            ));
            continue;
        };
        let curve = match geometry {
            _ if arcs[i].is_some() => out.nurbs(arcs[i].as_ref().expect("checked"), placement)?,
            Curve::Line(line) => {
                let origin = out.point(placement.transform_point(line.origin()))?;
                let direction = placement.transform_vector(line.direction());
                let magnitude = norm(direction);
                if !magnitude.is_finite() || magnitude == 0.0 {
                    return Err(StepError::Numeric);
                }
                let direction = out.direction(direction)?;
                let vector = out.entity(format_args!(
                    "VECTOR('',{},{})",
                    Id(direction),
                    Real(magnitude)
                ))?;
                out.entity(format_args!("LINE('',{},{})", Id(origin), Id(vector)))?
            }
            Curve::Circle(circle) => {
                let frame = out.frame(placement * circle.frame())?;
                out.entity(format_args!(
                    "CIRCLE('',{},{})",
                    Id(frame),
                    Real(circle.radius())
                ))?
            }
            Curve::Ellipse(ellipse) => {
                let frame = out.frame(placement * ellipse.frame())?;
                if ellipse.semi_major() == ellipse.semi_minor() {
                    // Exact identity, not tolerance-based snapping: an equal-axis
                    // native ellipse is the same circle with the same parameters.
                    out.entity(format_args!(
                        "CIRCLE('',{},{})",
                        Id(frame),
                        Real(ellipse.semi_major())
                    ))?
                } else {
                    out.entity(format_args!(
                        "ELLIPSE('',{},{},{})",
                        Id(frame),
                        Real(ellipse.semi_major()),
                        Real(ellipse.semi_minor())
                    ))?
                }
            }
            // Only the edge's piece of its curve, clamped there: a reader
            // finds the edge between its vertices along the written curve,
            // which past the range may pass through them again.
            Curve::Nurbs(nurbs) => {
                let piece = nurbs
                    .curve()
                    .segment(range.bounds())
                    .ok_or(StepError::Numeric)?;
                out.nurbs(&piece, placement)?
            }
        };
        // Some readers reconstruct a closed ellipse's surface parameter curve
        // outside the declared tolerance when its seam is rephased. Short exact
        // elliptic arcs bound that reconstruction work without changing any
        // supporting geometry or duplicating an edge between its two faces.
        let count = match geometry {
            Curve::Ellipse(ellipse)
                if ellipse.semi_major() != ellipse.semi_minor() && arcs[i].is_none() =>
            {
                // OCCT reconstructs trims with a fixed physical confusion floor
                // in millimetres, even for metre-valued STEP coordinates. Scale
                // this empirically verified reconstruction guard with physical
                // axial excursion and aspect ratio; it is not an interval certificate
                // for a reader.
                // Fourth-power growth matches the observed cubic interpolation
                // sensitivity while powers of two retain a simple bounded policy.
                let axial_excursion =
                    exedra_math::Real::sqrt(ellipse.semi_major() - ellipse.semi_minor())
                        * exedra_math::Real::sqrt(ellipse.semi_major() + ellipse.semi_minor());
                let axial_excursion_mm = axial_excursion * options.units.metres_per_unit() * 1000.0;
                let aspect_ratio = ellipse.semi_major() / ellipse.semi_minor();
                let trim_scale_mm = axial_excursion_mm * aspect_ratio;
                if !trim_scale_mm.is_finite() {
                    return Err(StepError::Numeric);
                }
                let mut full = ELLIPSE_BASE_FRAGMENTS;
                while full < ELLIPSE_MAX_FRAGMENTS {
                    let ratio = f64::from(full) / f64::from(ELLIPSE_BASE_FRAGMENTS);
                    if trim_scale_mm <= ELLIPSE_REFERENCE_MM * ratio * ratio * ratio * ratio {
                        break;
                    }
                    full *= 2;
                }
                let step = core::f64::consts::TAU / f64::from(full);
                (1..=full)
                    .find(|n| range.span() <= f64::from(*n) * step * (1.0 + 64.0 * f64::EPSILON))
                    .unwrap_or(full)
            }
            _ => 1,
        };
        let mut vertices = [StepEntityId(0); ELLIPSE_MAX_FRAGMENTS as usize + 1];
        vertices[0] = map.vertices[edge.start.index()].expect("used");
        for fragment in 1..count {
            let fraction = f64::from(fragment) / f64::from(count);
            let p = geometry
                .evaluate(range.at(fraction).ok_or(StepError::Numeric)?)
                .ok_or(StepError::Numeric)?
                .point;
            let p = placement.transform_point(p);
            if !p.into_iter().all(f64::is_finite) {
                return Err(StepError::Numeric);
            }
            let point = out.point(p)?;
            vertices[fragment as usize] =
                out.entity(format_args!("VERTEX_POINT('',{})", Id(point)))?;
        }
        vertices[count as usize] = map.vertices[edge.end.index()].expect("used");
        let mut first = None;
        for pair in vertices[..=count as usize].windows(2) {
            let id = out.entity(format_args!(
                "EDGE_CURVE('',{},{},{},.T.)",
                Id(pair[0]),
                Id(pair[1]),
                Id(curve)
            ))?;
            first.get_or_insert(id);
        }
        let first = first.expect("positive fragment count");
        map.edges[i] = Some(if count == 1 {
            StepEdgeEntity::Curve(first)
        } else {
            StepEdgeEntity::CurveChain { first, count }
        });
        prepared.counts.vertices = prepared
            .counts
            .vertices
            .checked_add(count - 1)
            .ok_or(StepError::Numeric)?;
        prepared.counts.edges = prepared
            .counts
            .edges
            .checked_add(count - 1)
            .ok_or(StepError::Numeric)?;
    }
    let mut refs = Vec::new();
    for (i, (&active, ring)) in prepared.loops.iter().zip(body.loops()).enumerate() {
        if !active {
            continue;
        }
        refs.clear();
        refs.reserve(ring.coedges.len());
        for c in &ring.coedges {
            let entity = map.edges[c.edge.index()].expect("used");
            let curves = entity.curve_entities();
            if c.reversed {
                for curve in curves.rev() {
                    refs.push(out.oriented_edge(curve, false)?);
                }
            } else {
                for curve in curves {
                    refs.push(out.oriented_edge(curve, true)?);
                }
            }
            if let StepEdgeEntity::CurveChain { count, .. } = entity {
                prepared.counts.coedges = prepared
                    .counts
                    .coedges
                    .checked_add(count - 1)
                    .ok_or(StepError::Numeric)?;
            }
        }
        map.loops[i] = Some(if refs.is_empty() {
            let edge = &body.edges()[ring.coedges[0].edge.index()];
            out.entity(format_args!(
                "VERTEX_LOOP('',{})",
                Id(map.vertices[edge.start.index()].expect("used"))
            ))?
        } else {
            out.entity(format_args!("EDGE_LOOP('',{})", Refs(&refs)))?
        });
    }
    for (i, face) in body.faces().iter().enumerate() {
        let reverse = prepared.reversed_faces.get(i).copied().unwrap_or(false);
        if reverse {
            map.reversed_faces
                .push(FaceId(u32::try_from(i).expect("input budget")));
        }
        let native_frame = face.surface.frame();
        // Canonical positive cone angle also works with readers that clamp a
        // negative STEP angle. Flipping Y and Z maps (u,v) to (-u,-v): two
        // parameter reversals preserve the outward normal and native face sense.
        let surface_frame = if matches!(&face.surface, Surface::Cone(c) if c.slope() < 0.0) {
            Placement3::from_axes(
                native_frame.rows.map(|r| r[0]),
                native_frame.rows.map(|r| -r[1]),
                native_frame.rows.map(|r| -r[2]),
                native_frame.rows.map(|r| r[3]),
            )
        } else {
            native_frame
        };
        let frame = out.frame(placement * surface_frame)?;
        let surface = match &face.surface {
            Surface::Plane(_) => out.entity(format_args!("PLANE('',{})", Id(frame)))?,
            Surface::Cylinder(c) => out.entity(format_args!(
                "CYLINDRICAL_SURFACE('',{},{})",
                Id(frame),
                Real(c.radius())
            ))?,
            Surface::Cone(c) if c.slope() == 0.0 => out.entity(format_args!(
                "CYLINDRICAL_SURFACE('',{},{})",
                Id(frame),
                Real(c.radius())
            ))?,
            Surface::Cone(c) => out.entity(format_args!(
                "CONICAL_SURFACE('',{},{},{})",
                Id(frame),
                Real(c.radius()),
                Real(c.semi_angle().abs())
            ))?,
            Surface::Sphere(s) => out.entity(format_args!(
                "SPHERICAL_SURFACE('',{},{})",
                Id(frame),
                Real(s.radius())
            ))?,
            Surface::Torus(t) => out.entity(format_args!(
                "TOROIDAL_SURFACE('',{},{},{})",
                Id(frame),
                Real(t.major_radius()),
                Real(t.minor_radius())
            ))?,
            Surface::Spline(_) => unreachable!("preflight rejects spline nets"),
            Surface::Ruled(ruled) => out.ruled(
                &ruled
                    .nurbs_rows()
                    .expect("preflight checked the ruled patch"),
                placement,
            )?,
        };
        refs.clear();
        refs.reserve(face.loops.len());
        for (j, &loop_id) in face.loops.iter().enumerate() {
            let kind = if j == 0
                && !matches!(face.surface, Surface::Sphere(_))
                && body.loops()[loop_id.index()]
                    .coedges
                    .iter()
                    .any(|c| !body.edges()[c.edge.index()].is_collapsed())
            {
                "FACE_OUTER_BOUND"
            } else {
                "FACE_BOUND"
            };
            refs.push(out.entity(format_args!(
                "{}('',{},{})",
                kind,
                Id(map.loops[loop_id.index()].expect("used")),
                boolean(!reverse)
            ))?);
        }
        map.faces[i] = Some(out.entity(format_args!(
            "ADVANCED_FACE('',{},{},{})",
            Refs(&refs),
            Id(surface),
            boolean((face.sense == Sense::Forward) != reverse)
        ))?);
    }
    if let Some(material) = &prepared.material {
        let mut shells = Vec::with_capacity(material.boundary.shells.len());
        for shell in &material.boundary.shells {
            refs.clear();
            refs.extend(
                shell
                    .faces
                    .iter()
                    .map(|face| map.faces[face.index()].expect("used")),
            );
            let mut entity = out.entity(format_args!("CLOSED_SHELL('',{})", Refs(&refs)))?;
            // All faces in a void shell were reversed together. Restore
            // material-outward sense with the required FALSE wrapper.
            if prepared.reversed_faces[shell.faces[0].index()] {
                entity = out.entity(format_args!(
                    "ORIENTED_CLOSED_SHELL('',*,{},.F.)",
                    Id(entity)
                ))?;
            }
            shells.push(entity);
        }
        for region in &material.regions {
            let outer = Id(shells[region.outer_shell]);
            let solid = if region.void_shells.is_empty() {
                out.entity(format_args!(
                    "MANIFOLD_SOLID_BREP({},{})",
                    Quoted(options.name),
                    outer
                ))?
            } else {
                refs.clear();
                refs.extend(region.void_shells.iter().map(|&i| shells[i]));
                out.entity(format_args!(
                    "BREP_WITH_VOIDS({},{},{})",
                    Quoted(options.name),
                    outer,
                    Refs(&refs)
                ))?
            };
            map.solids.push(solid);
        }
    } else {
        refs.clear();
        refs.extend(map.faces.iter().map(|&id| id.expect("all faces used")));
        let shell = out.entity(format_args!("CLOSED_SHELL('',{})", Refs(&refs)))?;
        map.solids.push(out.entity(format_args!(
            "MANIFOLD_SOLID_BREP({},{})",
            Quoted(options.name),
            Id(shell)
        ))?);
    }
    let prefix = match options.units {
        LengthUnit::Millimetre => ".MILLI.",
        LengthUnit::Metre => "$",
    };
    let length = out.entity(format_args!(
        "(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT({},.METRE.))",
        prefix
    ))?;
    let angle = out.entity(format_args!(
        "(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))"
    ))?;
    let solid_angle = out.entity(format_args!(
        "(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT())"
    ))?;
    let uncertainty=out.entity(format_args!("UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE({}),{},'distance_accuracy_value','native support and export allowance')",Real(options.tolerance),Id(length)))?;
    let context=out.entity(format_args!("(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT(({})) GLOBAL_UNIT_ASSIGNED_CONTEXT(({},{},{})) REPRESENTATION_CONTEXT('','3D'))",Id(uncertainty),Id(length),Id(angle),Id(solid_angle)))?;
    let representation = out.entity(format_args!(
        "ADVANCED_BREP_SHAPE_REPRESENTATION({},{},{})",
        Quoted(options.name),
        Refs(&map.solids),
        Id(context)
    ))?;
    let application = out.entity(format_args!("APPLICATION_CONTEXT('automotive design')"))?;
    out.entity(format_args!(
        "APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,{})",
        Id(application)
    ))?;
    let product_context = out.entity(format_args!(
        "PRODUCT_CONTEXT('',{},'mechanical')",
        Id(application)
    ))?;
    let product = out.entity(format_args!(
        "PRODUCT({},{},'',({}))",
        Quoted(options.name),
        Quoted(options.name),
        Id(product_context)
    ))?;
    let formation = out.entity(format_args!(
        "PRODUCT_DEFINITION_FORMATION('','',{})",
        Id(product)
    ))?;
    let definition_context = out.entity(format_args!(
        "PRODUCT_DEFINITION_CONTEXT('part definition',{},'design')",
        Id(application)
    ))?;
    let definition = out.entity(format_args!(
        "PRODUCT_DEFINITION('design','',{},{})",
        Id(formation),
        Id(definition_context)
    ))?;
    let shape = out.entity(format_args!(
        "PRODUCT_DEFINITION_SHAPE('','',{})",
        Id(definition)
    ))?;
    out.entity(format_args!(
        "SHAPE_DEFINITION_REPRESENTATION({},{})",
        Id(shape),
        Id(representation)
    ))?;
    out.append(format_args!("ENDSEC;\nEND-ISO-10303-21;\n"))?;
    prepared.counts.entities = u32::try_from(out.next - 1).expect("entity budget");
    let report = StepReport {
        schema: SCHEMA,
        units: options.units,
        declared_uncertainty: options.tolerance,
        max_native_support_gap: prepared.gap,
        frame_roundoff_bound: prepared.allowance,
        parameter_roundoff_bound: prepared.parameter_allowance,
        max_deviation: prepared.max_deviation,
        counts: prepared.counts,
        correspondence: map,
        material_validation: prepared.material,
    };
    Ok(StepDocument {
        text: out.text,
        report,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::format;
    #[test]
    fn maximum_entity_id_is_emitted_without_counter_overflow() {
        let mut buffer = Buffer {
            text: String::new(),
            next: u64::from(u32::MAX),
            entities: u32::MAX,
            bytes: 256,
            required: 0,
        };
        assert_eq!(
            buffer.entity(format_args!("DUMMY()")).unwrap(),
            StepEntityId(u32::MAX)
        );
        assert!(matches!(
            buffer.entity(format_args!("DUMMY()")),
            Err(StepError::Budget {
                resource: "entities",
                ..
            })
        ));
    }
    #[test]
    fn splines_state_closure_where_known_and_leave_self_crossing_unknown() {
        let mut buffer = Buffer {
            text: String::new(),
            next: 1,
            entities: 1000,
            bytes: 1 << 20,
            required: 0,
        };
        let entity = |buffer: &Buffer, id: StepEntityId| {
            let prefix = format!("{}=", Id(id));
            let line = buffer.text.lines().find(|l| l.starts_with(&prefix));
            String::from(line.expect("written"))
        };
        let open = NurbsCurve::line([0.0; 3], [1.0, 0.0, 0.0]).unwrap();
        // A closed cubic teardrop, clamped at its ends.
        let teardrop = NurbsCurve::new(
            4,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0],
            vec![
                [0.0; 3],
                [-3.0, 2.0, 0.0],
                [0.0, 5.0, 0.0],
                [3.0, 2.0, 0.0],
                [0.0; 3],
            ],
            None,
        )
        .unwrap();
        // The same curve unclamped at its start: it does not begin at its
        // first control, so closure is not read from the controls.
        let unclamped = NurbsCurve::new(
            4,
            vec![-1.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0],
            teardrop.points().to_vec(),
            None,
        )
        .unwrap();
        // A full turn of rational arcs, whose last control rounds off its
        // first.
        let turn = |z: f64| {
            NurbsCurve::arc(
                [0.0, 0.0, z],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, core::f64::consts::TAU],
            )
            .unwrap()
        };
        for (curve, flags) in [
            (&open, ".UNSPECIFIED.,.F.,.U.,"),
            (&teardrop, ".UNSPECIFIED.,.T.,.U.,"),
            (&unclamped, ".UNSPECIFIED.,.U.,.U.,"),
            (&turn(0.0), ".UNSPECIFIED.,.U.,.U.)"),
        ] {
            let id = buffer.nurbs(curve, Placement3::IDENTITY).unwrap();
            let line = entity(&buffer, id);
            assert!(line.contains(flags), "{line}");
        }
        // A wall around a closed curve is closed in U; one along a line is
        // not; neither is closed in V.
        let lift = |c: &NurbsCurve, z: f64| {
            let points = c.points().iter().map(|p| [p[0], p[1], p[2] + z]).collect();
            NurbsCurve::new(c.order(), c.knots().to_vec(), points, None).unwrap()
        };
        for (rows, flags) in [
            (
                [teardrop.clone(), lift(&teardrop, 1.0)],
                ".UNSPECIFIED.,.T.,.F.,.U.,",
            ),
            (
                [open.clone(), lift(&open, 1.0)],
                ".UNSPECIFIED.,.F.,.F.,.U.,",
            ),
            ([turn(0.0), turn(1.0)], ".UNSPECIFIED.,.U.,.F.,.U.)"),
        ] {
            let id = buffer.ruled(&rows, Placement3::IDENTITY).unwrap();
            let line = entity(&buffer, id);
            assert!(line.contains(flags), "{line}");
        }
    }
    #[test]
    fn step_reals_round_trip_binary64_and_always_have_real_lexical_form() {
        for value in [
            0.0,
            -0.0,
            0.1,
            1.0,
            -1e-100,
            f64::MAX,
            f64::MIN_POSITIVE,
            f64::from_bits(1),
        ] {
            let s = format!("{}", Real(value));
            assert!(s.contains('.') && s.contains('E'));
            assert_eq!(s.parse::<f64>().unwrap().to_bits(), value.to_bits());
        }
    }
    #[test]
    fn step_strings_escape_quotes_reverse_solidus_and_unicode_without_raw_control_text() {
        let s = format!("{}", Quoted("Panel's \\ é Σ 😀\n"));
        assert_eq!(
            s,
            "'Panel''s \\\\ \\X2\\00E9\\X0\\ \\X2\\03A3\\X0\\ \\X4\\0001F600\\X0\\\\X2\\000A\\X0\\'"
        );
        assert!(s.is_ascii());
    }
}
