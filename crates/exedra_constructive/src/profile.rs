// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Kurbo-backed 2D profiles, closed by construction.
//!
//! A [`Loop2`] is an endpoint-chained cyclic segment list: segment `i` runs
//! from segment `i - 1`'s endpoint to its own (indices modulo the segment
//! count), so a loop is closed *structurally* — no open state exists, and
//! closure is never a tolerance question. Arcs are bulge-parameterized
//! (`bulge = tan(sweep / 4)`): both endpoints are stored exactly, and the
//! center is derived, which keeps loop closure bit-exact where a
//! center-parameterized arc could not.
//!
//! A [`Profile2`] is one outer loop (counter-clockwise) plus hole loops
//! (clockwise). Construction validates structure, finiteness, winding,
//! cheap containment, and that distinct holes do not overlap or touch;
//! deeper geometric validation (self-intersection) happens at
//! discretization, where the triangulator reports violations as typed
//! errors.
//!
//! All curve mathematics routes through [`kurbo`]: conversion to
//! [`kurbo::BezPath`] powers areas, bounding boxes, and interop; a bulge
//! arc's circle is `exedra_curves`' [`Arc::from_bulge`]. Note that
//! arcs render into a `BezPath` as cubic approximations — exact for lines
//! and cubics, documented-approximate for arcs — which is fine for winding
//! signs and bounds, while the deterministic evaluation path discretizes
//! arcs directly (never through kurbo's trig).

use alloc::vec::Vec;

use exedra_curves::profile::Arc;
use kurbo::{BezPath, PathEl, Point, Shape};

mod cursor;
pub use cursor::LoopCursor;
mod mirror;
pub use mirror::MirrorLine;
mod placement;
pub use placement::CutoutPatternError;

/// Shared opaque segment tag, carried through profiles, source maps and
/// analytic face roles without conversion or interpretation.
pub use exedra_curves::profile::SegTag;

/// Geometry of one segment; the start point is the previous segment's
/// endpoint, the end point lives in [`Seg2::to`].
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum SegKind {
    /// Straight chord to the endpoint.
    Line,
    /// Circular arc to the endpoint.
    ///
    /// `bulge = tan(sweep / 4)`, DXF-style: positive bulge sweeps
    /// counter-clockwise (deviating to the *right* of the chord
    /// direction), negative sweeps clockwise (deviating left). Zero is
    /// invalid — use [`SegKind::Line`]. Magnitude 1 corresponds to a half
    /// circle; full circles need at least two arcs.
    Arc {
        /// Tangent of a quarter of the sweep angle.
        bulge: f64,
    },
    /// Circular arc to the endpoint about an authored center.
    ///
    /// The center is kept exactly, so arcs that share one stay on one
    /// circle and an arc about a revolution's axis stays on it; the radius
    /// and sweep follow from the ends, whose distances from the center may
    /// differ only by the rounding of their coordinates.
    ArcCenter {
        /// The circle's center.
        center: Point,
        /// Whether the arc travels clockwise about it.
        clockwise: bool,
    },
    /// Cubic Bézier to the endpoint with two control points.
    Cubic {
        /// First control point.
        c1: Point,
        /// Second control point.
        c2: Point,
    },
    /// A policy-defined segment: the specification underdetermines this
    /// curve, so the frontend chose a realization under a named policy.
    ///
    /// `policy` is an opaque recipe-interned policy reference (for example
    /// `"spec.front-transition@1"`); `realized` is the concrete
    /// geometry chosen under it (never itself policy-defined). Evaluation
    /// discretizes the realization and reports the node as
    /// policy-defined rather than exact — the spec-ambiguity mechanism.
    PolicyTo {
        /// Recipe-interned policy reference.
        policy: crate::ir::PolicyId,
        /// The concrete realization (line, arc, or cubic).
        realized: alloc::boxed::Box<Self>,
    },
}

/// One segment of a loop: geometry, endpoint, and optional provenance tag.
#[derive(Clone, Debug, PartialEq)]
pub struct Seg2 {
    /// Endpoint of this segment (start of the next).
    pub to: Point,
    /// Segment geometry.
    pub kind: SegKind,
    /// Optional frontend-assigned provenance tag.
    pub tag: Option<SegTag>,
}

impl Seg2 {
    /// A line segment to `to`.
    #[must_use]
    pub fn line(to: impl Into<Point>) -> Self {
        Self {
            to: to.into(),
            kind: SegKind::Line,
            tag: None,
        }
    }

    /// An arc segment to `to` with the given bulge.
    #[must_use]
    pub fn arc(to: impl Into<Point>, bulge: f64) -> Self {
        Self {
            to: to.into(),
            kind: SegKind::Arc { bulge },
            tag: None,
        }
    }

    /// An arc segment to `to` about `center`, travelling clockwise or
    /// counter-clockwise.
    #[must_use]
    pub fn arc_centered(to: impl Into<Point>, center: impl Into<Point>, clockwise: bool) -> Self {
        Self {
            to: to.into(),
            kind: SegKind::ArcCenter {
                center: center.into(),
                clockwise,
            },
            tag: None,
        }
    }

    /// A cubic segment to `to` with control points `c1`, `c2`.
    #[must_use]
    pub fn cubic(to: impl Into<Point>, c1: impl Into<Point>, c2: impl Into<Point>) -> Self {
        Self {
            to: to.into(),
            kind: SegKind::Cubic {
                c1: c1.into(),
                c2: c2.into(),
            },
            tag: None,
        }
    }

    /// A policy-defined segment to `to`, realized as `realized`.
    #[must_use]
    pub fn policy(to: impl Into<Point>, policy: crate::ir::PolicyId, realized: SegKind) -> Self {
        Self {
            to: to.into(),
            kind: SegKind::PolicyTo {
                policy,
                realized: alloc::boxed::Box::new(realized),
            },
            tag: None,
        }
    }

    /// Attaches a provenance tag.
    #[must_use]
    pub fn tagged(mut self, tag: SegTag) -> Self {
        self.tag = Some(tag);
        self
    }
}

/// A closed loop: an endpoint-chained cyclic segment list.
///
/// Segment `i` starts at segment `i - 1`'s endpoint (cyclically), so the
/// loop is closed by construction. Loops are validated at creation; see
/// [`Loop2::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct Loop2 {
    segs: Vec<Seg2>,
}

impl Loop2 {
    /// Creates a validated loop from its segments.
    ///
    /// Requirements: at least two segments; every coordinate finite (with
    /// `-0.0` normalized to `0.0`); consecutive endpoints distinct (no
    /// zero-length chords); arc bulges finite and nonzero, with a circle
    /// whose radius and center `f64` holds; arc centers finite, with ends
    /// as far from them as rounding allows.
    ///
    /// # Errors
    ///
    /// Returns the first violated requirement.
    pub fn new(mut segs: Vec<Seg2>) -> Result<Self, ProfileError> {
        if segs.len() < 2 {
            return Err(ProfileError::TooFewSegments { count: segs.len() });
        }
        if segs.len() > u32::MAX as usize {
            return Err(ProfileError::TooManySegments);
        }
        for (index, seg) in segs.iter_mut().enumerate() {
            normalize_point(&mut seg.to);
            if !seg.to.is_finite() {
                return Err(ProfileError::NonFinite { seg: index });
            }
            match &mut seg.kind {
                SegKind::Line => {}
                SegKind::Arc { bulge } => {
                    if !bulge.is_finite() || *bulge == 0.0 {
                        return Err(ProfileError::InvalidBulge { seg: index });
                    }
                }
                SegKind::ArcCenter { center, .. } => normalize_point(center),
                SegKind::Cubic { c1, c2 } => {
                    normalize_point(c1);
                    normalize_point(c2);
                    if !c1.is_finite() || !c2.is_finite() {
                        return Err(ProfileError::NonFinite { seg: index });
                    }
                }
                SegKind::PolicyTo {
                    policy: _,
                    realized,
                } => match realized.as_mut() {
                    SegKind::Line => {}
                    SegKind::Arc { bulge } => {
                        if !bulge.is_finite() || *bulge == 0.0 {
                            return Err(ProfileError::InvalidBulge { seg: index });
                        }
                    }
                    SegKind::ArcCenter { center, .. } => normalize_point(center),
                    SegKind::Cubic { c1, c2 } => {
                        normalize_point(c1);
                        normalize_point(c2);
                        if !c1.is_finite() || !c2.is_finite() {
                            return Err(ProfileError::NonFinite { seg: index });
                        }
                    }
                    SegKind::PolicyTo { .. } => {
                        return Err(ProfileError::NestedPolicy { seg: index });
                    }
                },
            }
        }
        for index in 0..segs.len() {
            let start = segs[(index + segs.len() - 1) % segs.len()].to;
            if start == segs[index].to {
                return Err(ProfileError::ZeroLengthChord { seg: index });
            }
            // Every arc's circle must resolve in `f64`: one whose radius or
            // center overflows has no geometry to render, offset or bound.
            let mut kind = &segs[index].kind;
            while let SegKind::PolicyTo { realized, .. } = kind {
                kind = realized;
            }
            match kind {
                SegKind::Arc { bulge } if bulge_arc(start, segs[index].to, *bulge).is_none() => {
                    return Err(ProfileError::InvalidBulge { seg: index });
                }
                SegKind::ArcCenter { .. } if kind_arc(start, segs[index].to, kind).is_none() => {
                    return Err(ProfileError::InvalidArcCenter { seg: index });
                }
                _ => {}
            }
        }
        Ok(Self { segs })
    }

    /// The segments in order.
    #[must_use]
    pub fn segs(&self) -> &[Seg2] {
        &self.segs
    }

    /// Iterates `(start, segment)` pairs; each segment's start is the
    /// previous segment's endpoint.
    pub fn iter_with_starts(&self) -> impl Iterator<Item = (Point, &Seg2)> + '_ {
        let n = self.segs.len();
        (0..n).map(move |i| (self.segs[(i + n - 1) % n].to, &self.segs[i]))
    }

    /// Selects the source segment that becomes segment zero, without changing
    /// geometry, winding, or segment tags. The seam is that segment's start
    /// (the previous segment's endpoint). Loft correspondence then follows
    /// the resulting ordered segment boundaries as authored landmarks.
    ///
    /// Returns `None` when `segment` is out of range. No geometric matching
    /// or automatic reversal is performed.
    #[must_use]
    pub fn with_seam(&self, segment: usize) -> Option<Self> {
        if segment >= self.segs.len() {
            return None;
        }
        let mut segs = self.segs.clone();
        segs.rotate_left(segment);
        Some(Self { segs })
    }

    /// This loop with every segment tagged `tag`, replacing earlier tags such
    /// as the index tags builders assign. Geometry is unchanged.
    #[must_use]
    pub fn tagged(mut self, tag: SegTag) -> Self {
        for seg in &mut self.segs {
            seg.tag = Some(tag);
        }
        self
    }

    /// This loop with reversed orientation.
    ///
    /// Segment order reverses, arc bulges negate, cubic control points
    /// swap; tags travel with their segments. Reversal is the *only*
    /// orientation change — the loop is never re-rooted, so tag-to-geometry
    /// association is preserved exactly.
    #[must_use]
    pub fn reversed(&self) -> Self {
        let n = self.segs.len();
        let segs = (0..n)
            .map(|i| {
                // Reversed segment i covers the same geometry as forward
                // segment n-1-i, traversed backwards: it ends at that
                // segment's start point.
                let src = &self.segs[n - 1 - i];
                let to = self.segs[(n - i + n - 2) % n].to;
                let kind = reverse_kind(&src.kind);
                Seg2 {
                    to,
                    kind,
                    tag: src.tag,
                }
            })
            .collect();
        Self { segs }
    }

    /// Renders the loop as a closed [`BezPath`].
    ///
    /// Lines and cubics convert exactly; arcs are approximated by cubics
    /// via [`kurbo::Arc`]. Suitable for areas, bounding boxes, and
    /// interop — not for the deterministic discretization path.
    #[must_use]
    pub fn to_bez_path(&self) -> BezPath {
        let n = self.segs.len();
        let start = self.segs[n - 1].to;
        let mut path = BezPath::new();
        path.move_to(start);
        for (from, seg) in self.iter_with_starts() {
            append_kind(&mut path, from, seg.to, &seg.kind);
        }
        path.close_path();
        path
    }

    /// Builds a loop from a single closed `BezPath` subpath.
    ///
    /// Lines and cubics convert exactly; quadratics are elevated to cubics.
    /// The path must contain exactly one subpath, explicitly closed.
    ///
    /// # Errors
    ///
    /// Returns [`ProfileError::UnsupportedPath`] for multi-subpath or
    /// unclosed inputs, and loop-validation errors for degenerate geometry.
    pub fn try_from_bez_path(path: &BezPath) -> Result<Self, ProfileError> {
        let mut segs: Vec<Seg2> = Vec::new();
        let mut start: Option<Point> = None;
        let mut current: Option<Point> = None;
        let mut closed = false;
        for el in path.elements() {
            if closed {
                return Err(ProfileError::UnsupportedPath);
            }
            match *el {
                PathEl::MoveTo(p) => {
                    if start.is_some() {
                        return Err(ProfileError::UnsupportedPath);
                    }
                    start = Some(p);
                    current = Some(p);
                }
                PathEl::LineTo(p) => {
                    current = Some(p);
                    segs.push(Seg2::line(p));
                }
                PathEl::QuadTo(c, p) => {
                    let from = current.ok_or(ProfileError::UnsupportedPath)?;
                    // Degree elevation: exact cubic equivalent.
                    let c1 = from + (c - from) * (2.0 / 3.0);
                    let c2 = p + (c - p) * (2.0 / 3.0);
                    current = Some(p);
                    segs.push(Seg2::cubic(p, c1, c2));
                }
                PathEl::CurveTo(c1, c2, p) => {
                    current = Some(p);
                    segs.push(Seg2::cubic(p, c1, c2));
                }
                PathEl::ClosePath => {
                    let (Some(s), Some(c)) = (start, current) else {
                        return Err(ProfileError::UnsupportedPath);
                    };
                    if c != s {
                        segs.push(Seg2::line(s));
                    }
                    closed = true;
                }
            }
        }
        if !closed {
            return Err(ProfileError::UnsupportedPath);
        }
        Self::new(segs)
    }

    /// This loop moved by `offset`, with segment kinds and tags unchanged.
    ///
    /// # Errors
    ///
    /// Returns the [`Loop2::new`] error for a coordinate that is no longer
    /// finite or consecutive endpoints that round together.
    pub fn translated(&self, offset: impl Into<kurbo::Vec2>) -> Result<Self, ProfileError> {
        let offset = offset.into();
        let segs = self
            .segs
            .iter()
            .map(|seg| Seg2 {
                to: seg.to + offset,
                kind: translate_kind(&seg.kind, offset),
                tag: seg.tag,
            })
            .collect();
        Self::new(segs)
    }

    /// Signed area of the loop (positive = counter-clockwise), computed via
    /// the [`BezPath`] rendering — approximate for arcs, exact for lines
    /// and cubics; the sign is reliable for valid loops.
    #[must_use]
    pub fn signed_area(&self) -> f64 {
        self.to_bez_path().area()
    }
}

fn append_kind(path: &mut BezPath, from: Point, to: Point, kind: &SegKind) {
    match kind {
        SegKind::Line => path.line_to(to),
        SegKind::Cubic { c1, c2 } => path.curve_to(*c1, *c2, to),
        SegKind::Arc { bulge } => append_bulge_arc(path, from, to, *bulge),
        SegKind::ArcCenter { .. } => match kind_arc(from, to, kind) {
            Some(arc) => append_arc(path, &arc),
            None => {
                debug_assert!(false, "validated loops resolve every arc");
                path.line_to(to);
            }
        },
        SegKind::PolicyTo {
            policy: _,
            realized,
        } => append_kind(path, from, to, realized),
    }
}

fn translate_kind(kind: &SegKind, offset: kurbo::Vec2) -> SegKind {
    match kind {
        SegKind::Line => SegKind::Line,
        SegKind::Arc { bulge } => SegKind::Arc { bulge: *bulge },
        SegKind::ArcCenter { center, clockwise } => SegKind::ArcCenter {
            center: *center + offset,
            clockwise: *clockwise,
        },
        SegKind::Cubic { c1, c2 } => SegKind::Cubic {
            c1: *c1 + offset,
            c2: *c2 + offset,
        },
        SegKind::PolicyTo { policy, realized } => SegKind::PolicyTo {
            policy: *policy,
            realized: alloc::boxed::Box::new(translate_kind(realized, offset)),
        },
    }
}

fn reverse_kind(kind: &SegKind) -> SegKind {
    match kind {
        SegKind::Line => SegKind::Line,
        SegKind::Arc { bulge } => SegKind::Arc { bulge: -bulge },
        SegKind::ArcCenter { center, clockwise } => SegKind::ArcCenter {
            center: *center,
            clockwise: !clockwise,
        },
        SegKind::Cubic { c1, c2 } => SegKind::Cubic { c1: *c2, c2: *c1 },
        SegKind::PolicyTo { policy, realized } => SegKind::PolicyTo {
            policy: *policy,
            realized: alloc::boxed::Box::new(reverse_kind(realized)),
        },
    }
}

/// Appends the bulge arc `from -> to` to `path` as kurbo cubics.
///
/// The circle comes from [`bulge_arc`]; the cubic rendering goes through
/// [`kurbo::Arc`] and is approximate (interop only — the deterministic
/// discretization path never uses it). [`Loop2::new`] refuses an arc whose
/// circle does not resolve, so every arc here has one.
fn append_bulge_arc(path: &mut BezPath, from: Point, to: Point, bulge: f64) {
    let Some(resolved) = bulge_arc(from, to, bulge) else {
        debug_assert!(false, "validated loops resolve every arc");
        path.line_to(to);
        return;
    };
    append_arc(path, &resolved);
}

/// Appends the resolved arc `resolved` as kurbo cubics.
fn append_arc(path: &mut BezPath, resolved: &Arc) {
    let radius = resolved.radius;
    let arc = kurbo::Arc {
        center: Point::new(resolved.center[0], resolved.center[1]),
        radii: kurbo::Vec2::new(radius, radius),
        start_angle: resolved.start_angle,
        sweep_angle: resolved.sweep,
        x_rotation: 0.0,
    };
    // Radius-relative tolerance: this rendering only feeds areas, bounds,
    // and interop, and a relative bound keeps the subdivision count small
    // and scale-independent — a hostile 1e300-radius arc must not explode
    // validation into astronomically many cubics.
    let tolerance = (radius * 1e-9).max(1e-12);
    arc.to_cubic_beziers(tolerance, |c1, c2, p| {
        path.curve_to(c1, c2, p);
    });
}

/// The circle the bulge arc `from -> to` lies on, its start angle and sweep,
/// as `exedra_curves` resolves them with libm alone; `None` where its radius
/// or center overflows `f64`, as for a bulge too slight for its chord.
pub(crate) fn bulge_arc(from: Point, to: Point, bulge: f64) -> Option<Arc> {
    Arc::from_bulge([from.x, from.y], [to.x, to.y], bulge)
}

/// The circle an arc of either form from `from` to `to` lies on, its start
/// angle and sweep, as `exedra_curves` resolves them; `None` for a kind
/// that is no arc, or an arc whose circle does not resolve.
pub(crate) fn kind_arc(from: Point, to: Point, kind: &SegKind) -> Option<Arc> {
    use exedra_curves::profile::Curve;
    let curve = match *kind {
        SegKind::Arc { bulge } => Curve::Arc { bulge },
        SegKind::ArcCenter { center, clockwise } => Curve::ArcCenter {
            center: [center.x, center.y],
            clockwise,
        },
        _ => return None,
    };
    Arc::resolve([from.x, from.y], [to.x, to.y], &curve)
        .ok()
        .flatten()
}

impl SegKind {
    /// This kind with a center-defined arc from `from` to `to` replaced by
    /// the bulge arc through the same ends, for geometry that samples or
    /// offsets arcs rather than keeping them exactly. Validation resolves
    /// every arc, so the replacement exists.
    #[must_use]
    pub(crate) fn bulged(&self, from: Point, to: Point) -> Self {
        match self {
            Self::ArcCenter { .. } => Self::Arc {
                bulge: libm::tan(
                    kind_arc(from, to, self)
                        .expect("validated loops resolve every arc")
                        .sweep
                        * 0.25,
                ),
            },
            Self::PolicyTo { policy, realized } => Self::PolicyTo {
                policy: *policy,
                realized: alloc::boxed::Box::new(realized.bulged(from, to)),
            },
            kind => kind.clone(),
        }
    }
}

/// A profile: one counter-clockwise outer loop plus clockwise hole loops.
#[derive(Clone, Debug, PartialEq)]
pub struct Profile2 {
    outer: Loop2,
    holes: Vec<Loop2>,
}

impl Profile2 {
    /// Creates a validated profile.
    ///
    /// The outer loop must wind counter-clockwise and each hole clockwise
    /// (checked by signed area; use [`Loop2::reversed`] to fix winding
    /// deliberately — orientation is never changed implicitly). Each hole's
    /// bounding box must lie within the outer loop's bounding box (a cheap
    /// necessary condition; exact containment is verified at
    /// discretization). Distinct holes must not overlap, contain one
    /// another, or touch. Curved boundaries are compared through kurbo's
    /// cubic path representation, flattened to a relative `1e-9` tolerance.
    ///
    /// # Errors
    ///
    /// Returns the first violated requirement.
    pub fn new(outer: Loop2, holes: Vec<Loop2>) -> Result<Self, ProfileError> {
        Self::new_with_hole_check(outer, holes, |a, b| Ok(loops_conflict(a, b)))
    }

    // The offset caller supplies a budgeted separation check. Structural,
    // winding and bounding-box checks remain owned here and cannot be skipped.
    pub(crate) fn new_with_hole_check(
        outer: Loop2,
        holes: Vec<Loop2>,
        mut conflict: impl FnMut(&Loop2, &Loop2) -> Result<bool, ProfileError>,
    ) -> Result<Self, ProfileError> {
        if outer.signed_area() <= 0.0 {
            return Err(ProfileError::WrongWinding { hole: None });
        }
        let outer_bbox = outer.to_bez_path().bounding_box();
        for (index, hole) in holes.iter().enumerate() {
            if hole.signed_area() >= 0.0 {
                return Err(ProfileError::WrongWinding { hole: Some(index) });
            }
            let hole_bbox = hole.to_bez_path().bounding_box();
            if !outer_bbox.union(hole_bbox).same_as(outer_bbox) {
                return Err(ProfileError::HoleOutsideOuter { hole: index });
            }
        }
        for first in 0..holes.len() {
            for second in first + 1..holes.len() {
                if conflict(&holes[first], &holes[second])? {
                    return Err(ProfileError::OverlappingHoles { first, second });
                }
            }
        }
        Ok(Self { outer, holes })
    }

    /// A profile with no holes.
    ///
    /// # Errors
    ///
    /// Same requirements as [`Profile2::new`].
    pub fn simple(outer: Loop2) -> Result<Self, ProfileError> {
        Self::new(outer, Vec::new())
    }

    /// This profile with each simple filled profile in `cutouts` added as a
    /// hole, after the existing holes and in order.
    ///
    /// Each cutout must be a valid simple profile: its counter-clockwise outer
    /// loop is reversed, so tags and segment geometry carry over and only the
    /// orientation changes. The result is validated by [`Profile2::new`];
    /// hole errors index the combined list.
    ///
    /// ```
    /// use exedra_constructive::builders::{circle, rect_centered};
    ///
    /// let hole = circle(5.0)?.translated((20.0, 0.0))?;
    /// let plate = rect_centered(80.0, 40.0)?.with_cutouts([hole])?;
    /// assert_eq!(plate.holes().len(), 1);
    /// assert!(plate.holes()[0].signed_area() < 0.0);
    /// # Ok::<(), exedra_constructive::profile::ProfileError>(())
    /// ```
    ///
    /// # Errors
    ///
    /// Returns [`ProfileError::CutoutHasHoles`] for a cutout with holes, then
    /// any [`Profile2::new`] error.
    pub fn with_cutouts(
        self,
        cutouts: impl IntoIterator<Item = Self>,
    ) -> Result<Self, ProfileError> {
        let Self { outer, mut holes } = self;
        for (cutout, profile) in cutouts.into_iter().enumerate() {
            if !profile.holes.is_empty() {
                return Err(ProfileError::CutoutHasHoles { cutout });
            }
            holes.push(profile.outer.reversed());
        }
        Self::new(outer, holes)
    }

    /// This profile with every segment of every loop tagged `tag`, replacing
    /// earlier tags such as the index tags builders assign. Geometry is
    /// unchanged, so the profile stays valid.
    ///
    /// Tag a whole feature once, then place copies of it:
    ///
    /// ```
    /// use exedra_constructive::builders::{circle, rect_centered};
    /// use exedra_constructive::profile::SegTag;
    ///
    /// const BORE: SegTag = SegTag(7);
    /// let bore = circle(2.0)?.tagged(BORE);
    /// let plate = rect_centered(40.0, 20.0)?
    ///     .with_cutouts([bore.translated((-10.0, 0.0))?, bore.translated((10.0, 0.0))?])?;
    /// assert!(plate.holes().iter().flat_map(|hole| hole.segs()).all(|seg| seg.tag == Some(BORE)));
    /// # Ok::<(), exedra_constructive::profile::ProfileError>(())
    /// ```
    #[must_use]
    pub fn tagged(self, tag: SegTag) -> Self {
        Self {
            outer: self.outer.tagged(tag),
            holes: self
                .holes
                .into_iter()
                .map(|hole| hole.tagged(tag))
                .collect(),
        }
    }

    /// This profile moved by `offset`, with every loop's tags unchanged.
    ///
    /// # Errors
    ///
    /// Returns the [`Loop2::translated`] or [`Profile2::new`] error when
    /// rounding invalidates the moved loops.
    pub fn translated(&self, offset: impl Into<kurbo::Vec2>) -> Result<Self, ProfileError> {
        let offset = offset.into();
        let holes = self
            .holes
            .iter()
            .map(|hole| hole.translated(offset))
            .collect::<Result<_, _>>()?;
        Self::new(self.outer.translated(offset)?, holes)
    }

    /// This profile as a shared [`exedra_curves::profile::Profile`], which
    /// the geometry heads build exactly.
    ///
    /// Endpoints, bulges and tags carry over unchanged, cubic segments
    /// become polynomial Bezier segments with the same controls, and
    /// `policy` validates the arrangement. Policy-defined segments are
    /// refused, because their policy is local to a recipe.
    ///
    /// ```
    /// use exedra_constructive::builders::{circle, rect_centered};
    /// use exedra_curves::profile::ProfilePolicy;
    ///
    /// let plate = rect_centered(80.0, 40.0)?.with_cutouts([circle(5.0)?])?;
    /// let shared = plate.to_profile(&ProfilePolicy::new(1e-6))?;
    /// assert_eq!(shared.holes().len(), 1);
    /// # Ok::<(), Box<dyn core::error::Error>>(())
    /// ```
    ///
    /// # Errors
    ///
    /// Returns [`ToProfileError::PolicyDefined`] for the first
    /// policy-defined segment, then any loop or arrangement error.
    pub fn to_profile(
        &self,
        policy: &exedra_curves::profile::ProfilePolicy,
    ) -> Result<exedra_curves::profile::Profile, ToProfileError> {
        let (outer, holes) = self.to_loops()?;
        exedra_curves::profile::Profile::new(outer, holes, policy).map_err(ToProfileError::Profile)
    }

    /// The shared outer loop and holes [`Self::to_profile`] validates,
    /// not yet validated as a profile.
    pub(crate) fn to_loops(
        &self,
    ) -> Result<
        (
            exedra_curves::profile::Loop,
            Vec<exedra_curves::profile::Loop>,
        ),
        ToProfileError,
    > {
        use exedra_curves::profile::{Bezier, Segment};
        let convert = |loop_: &Loop2, hole: Option<usize>| {
            let segments = loop_
                .segs()
                .iter()
                .enumerate()
                .map(|(seg, s)| {
                    let to = [s.to.x, s.to.y];
                    let segment = match s.kind.clone() {
                        SegKind::Line => Segment::line(to),
                        SegKind::Arc { bulge } => Segment::arc(to, bulge),
                        SegKind::ArcCenter { center, clockwise } => {
                            Segment::arc_centered(to, [center.x, center.y], clockwise)
                        }
                        SegKind::Cubic { c1, c2 } => Segment::bezier(
                            to,
                            Bezier::new(alloc::vec![[c1.x, c1.y], [c2.x, c2.y]], None),
                        ),
                        SegKind::PolicyTo { .. } => {
                            return Err(ToProfileError::PolicyDefined { hole, seg });
                        }
                    };
                    Ok(match s.tag {
                        Some(tag) => segment.tagged(tag),
                        None => segment,
                    })
                })
                .collect::<Result<Vec<_>, _>>()?;
            exedra_curves::profile::Loop::new(segments).map_err(ToProfileError::Loop)
        };
        let outer = convert(&self.outer, None)?;
        let holes = self
            .holes
            .iter()
            .enumerate()
            .map(|(hole, loop_)| convert(loop_, Some(hole)))
            .collect::<Result<Vec<_>, _>>()?;
        Ok((outer, holes))
    }

    /// The constructive form of a shared profile, as built by its shared
    /// operations, such as corner treatments.
    ///
    /// Lines, arcs of either form and tags carry over unchanged; polynomial
    /// Bezier segments become cubics, a quadratic raised exactly. A rational
    /// segment, or a polynomial one beyond cubic, has no constructive form.
    ///
    /// ```
    /// use exedra_constructive::{builders::rect_centered, profile::Profile2};
    /// use exedra_curves::profile::ProfilePolicy;
    ///
    /// let shared = rect_centered(4.0, 2.0)?.to_profile(&ProfilePolicy::new(1e-9))?;
    /// assert_eq!(Profile2::from_profile(&shared)?, rect_centered(4.0, 2.0)?);
    /// # Ok::<(), Box<dyn core::error::Error>>(())
    /// ```
    ///
    /// # Errors
    ///
    /// Returns [`FromProfileError::Curve`] for the first segment without a
    /// constructive form, then any loop or profile validation error.
    pub fn from_profile(
        profile: &exedra_curves::profile::Profile,
    ) -> Result<Self, FromProfileError> {
        use exedra_curves::profile::Curve;
        let convert = |shared: &exedra_curves::profile::Loop, hole: Option<usize>| {
            let segments = shared.segments();
            let segs = segments
                .iter()
                .enumerate()
                .map(|(seg, segment)| {
                    let to = Point::new(segment.to[0], segment.to[1]);
                    let from = segments[(seg + segments.len() - 1) % segments.len()].to;
                    let point = |p: [f64; 2]| Point::new(p[0], p[1]);
                    let converted = match &segment.curve {
                        Curve::Line => Seg2::line(to),
                        Curve::Arc { bulge } => Seg2::arc(to, *bulge),
                        Curve::ArcCenter { center, clockwise } => {
                            Seg2::arc_centered(to, point(*center), *clockwise)
                        }
                        Curve::Bezier(bezier) => {
                            let polynomial = bezier
                                .weights()
                                .is_none_or(|weights| weights.iter().all(|w| *w == weights[0]));
                            match (polynomial, bezier.interior()) {
                                (true, []) => Seg2::line(to),
                                (true, [c]) => {
                                    // Degree elevation: the exact cubic.
                                    let (from, c) = (point(from), point(*c));
                                    let c1 = from + (c - from) * (2.0 / 3.0);
                                    let c2 = to + (c - to) * (2.0 / 3.0);
                                    Seg2::cubic(to, c1, c2)
                                }
                                (true, [c1, c2]) => Seg2::cubic(to, point(*c1), point(*c2)),
                                _ => return Err(FromProfileError::Curve { hole, seg }),
                            }
                        }
                    };
                    Ok(Seg2 {
                        tag: segment.tag,
                        ..converted
                    })
                })
                .collect::<Result<Vec<_>, _>>()?;
            Loop2::new(segs).map_err(FromProfileError::Profile)
        };
        let outer = convert(profile.outer(), None)?;
        let holes = profile
            .holes()
            .iter()
            .enumerate()
            .map(|(hole, shared)| convert(shared, Some(hole)))
            .collect::<Result<Vec<_>, _>>()?;
        Self::new(outer, holes).map_err(FromProfileError::Profile)
    }

    /// The outer loop.
    #[must_use]
    pub fn outer(&self) -> &Loop2 {
        &self.outer
    }

    /// The hole loops.
    #[must_use]
    pub fn holes(&self) -> &[Loop2] {
        &self.holes
    }
}

impl exedra_curves::profile::IntoProfile for &Profile2 {
    type Error = ToProfileError;

    fn into_profile(
        self,
        policy: &exedra_curves::profile::ProfilePolicy,
    ) -> Result<exedra_curves::profile::Profile, Self::Error> {
        self.to_profile(policy)
    }
}

impl exedra_curves::profile::IntoProfile for Profile2 {
    type Error = ToProfileError;

    fn into_profile(
        self,
        policy: &exedra_curves::profile::ProfilePolicy,
    ) -> Result<exedra_curves::profile::Profile, Self::Error> {
        self.to_profile(policy)
    }
}

/// Why a [`Profile2`] has no shared [`exedra_curves::profile::Profile`] form.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum ToProfileError {
    /// A policy-defined segment, whose policy is local to its recipe.
    PolicyDefined {
        /// Hole index, or `None` for the outer loop.
        hole: Option<usize>,
        /// Offending segment.
        seg: usize,
    },
    /// A loop failed the shared loop checks.
    Loop(exedra_curves::profile::LoopError),
    /// The loops failed the shared arrangement checks.
    Profile(exedra_curves::profile::ProfileError),
}

impl core::fmt::Display for ToProfileError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::PolicyDefined { hole, seg } => {
                write!(f, "{}: segment {seg} is policy-defined", Loc(*hole))
            }
            Self::Loop(error) => error.fmt(f),
            Self::Profile(error) => error.fmt(f),
        }
    }
}

impl core::error::Error for ToProfileError {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::PolicyDefined { .. } => None,
            Self::Loop(error) => Some(error),
            Self::Profile(error) => Some(error),
        }
    }
}

/// Why a shared profile has no [`Profile2`] form.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum FromProfileError {
    /// A rational Bezier segment, or a polynomial one beyond cubic.
    Curve {
        /// Hole index, or `None` for the outer loop.
        hole: Option<usize>,
        /// Offending segment.
        seg: usize,
    },
    /// The converted loops failed constructive validation.
    Profile(ProfileError),
}

impl core::fmt::Display for FromProfileError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Curve { hole, seg } => write!(
                f,
                "{}: segment {seg} is rational or beyond cubic",
                Loc(*hole)
            ),
            Self::Profile(error) => error.fmt(f),
        }
    }
}

impl core::error::Error for FromProfileError {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::Curve { .. } => None,
            Self::Profile(error) => Some(error),
        }
    }
}

/// Extension for comparing kurbo rects exactly.
trait RectExt {
    fn same_as(&self, other: Self) -> bool;
}

impl RectExt for kurbo::Rect {
    fn same_as(&self, other: Self) -> bool {
        self.x0 == other.x0 && self.y0 == other.y0 && self.x1 == other.x1 && self.y1 == other.y1
    }
}

fn loops_conflict(first: &Loop2, second: &Loop2) -> bool {
    let first_path = first.to_bez_path();
    let second_path = second.to_bez_path();
    let first_bounds = first_path.bounding_box();
    let second_bounds = second_path.bounding_box();
    if first_bounds.x1 < second_bounds.x0
        || second_bounds.x1 < first_bounds.x0
        || first_bounds.y1 < second_bounds.y0
        || second_bounds.y1 < first_bounds.y0
    {
        return false;
    }

    let bounds = first_bounds.union(second_bounds);
    let scale = bounds.width().abs().max(bounds.height().abs());
    let tolerance = (scale * 1e-9).max(f64::MIN_POSITIVE);
    let first_points = flattened_ring(&first_path, tolerance);
    let second_points = flattened_ring(&second_path, tolerance);
    if rings_intersect(&first_points, &second_points) {
        return true;
    }

    second_path.contains(first_points[0]) || first_path.contains(second_points[0])
}

/// Flattens a closed path into its ring of vertices.
///
/// Curved boundaries are compared through kurbo's cubic path
/// representation, flattened to the caller's absolute `tolerance` (callers
/// derive it from a bounding-box scale so the vertex count stays
/// scale-independent). Repeated vertices are dropped — kurbo emits them on
/// dense subdivisions, and a zero-length edge makes its two neighbors look
/// like a contact — and so is the duplicate closing vertex, so the ring is
/// cyclic and non-degenerate: edge `i` runs from `ring[i]` to
/// `ring[(i + 1) % len]`.
pub(crate) fn flattened_ring(path: &BezPath, tolerance: f64) -> Vec<Point> {
    let mut points: Vec<Point> = Vec::new();
    kurbo::flatten(path.iter(), tolerance, |element| match element {
        PathEl::MoveTo(point) | PathEl::LineTo(point) => {
            if points.last() != Some(&point) {
                points.push(point);
            }
        }
        PathEl::ClosePath => {}
        PathEl::QuadTo(..) | PathEl::CurveTo(..) => {
            unreachable!("kurbo::flatten emits only lines")
        }
    });
    if points.len() > 1 && points.first() == points.last() {
        points.pop();
    }
    points
}

/// Whether any edge of `first` crosses or touches any edge of `second`.
pub(crate) fn rings_intersect(first: &[Point], second: &[Point]) -> bool {
    let first: Vec<_> = first.iter().map(|p| [p.x, p.y]).collect();
    let second: Vec<_> = second.iter().map(|p| [p.x, p.y]).collect();
    exedra_mesh_ops::polygon::rings_intersect(&first, &second)
}

/// Whether non-adjacent edges of a finite, nondegenerate ring cross or touch.
pub(crate) fn ring_self_intersects(ring: &[Point]) -> bool {
    let points: Vec<_> = ring.iter().map(|p| [p.x, p.y]).collect();
    exedra_mesh_ops::polygon::ring_self_intersects(&points)
}

/// Shortest distance from `point` to the closed polyline `ring`.
pub(crate) fn distance_to_ring(point: Point, ring: &[Point]) -> f64 {
    let n = ring.len();
    let mut best = f64::INFINITY;
    for index in 0..n {
        let distance = point_segment_distance(point, ring[index], ring[(index + 1) % n]);
        if distance < best {
            best = distance;
        }
    }
    best
}

fn point_segment_distance(point: Point, start: Point, end: Point) -> f64 {
    let seg = end - start;
    let len2 = seg.x * seg.x + seg.y * seg.y;
    let rel = point - start;
    let t = if len2 > 0.0 {
        ((rel.x * seg.x + rel.y * seg.y) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let dx = rel.x - t * seg.x;
    let dy = rel.y - t * seg.y;
    libm::sqrt(dx * dx + dy * dy)
}

fn normalize_point(p: &mut Point) {
    if p.x == 0.0 {
        p.x = 0.0;
    }
    if p.y == 0.0 {
        p.y = 0.0;
    }
}

/// Requirement violated by a named builder dimension.
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum DimensionConstraint {
    /// The value must be finite and strictly positive.
    PositiveFinite,
    /// The value must be finite and strictly greater than this bound.
    GreaterThan {
        /// Exclusive lower bound in the parameter's units.
        minimum: f64,
    },
    /// The value must be finite and at least this bound.
    AtLeast {
        /// Inclusive lower bound in the parameter's units.
        minimum: f64,
    },
    /// The value must be finite and strictly less than this bound.
    LessThan {
        /// Exclusive upper bound in the parameter's units.
        maximum: f64,
    },
}

/// Typed profile-construction failure.
#[derive(Copy, Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum ProfileError {
    /// A loop needs at least two segments.
    TooFewSegments {
        /// Number of segments provided.
        count: usize,
    },
    /// Segment count exceeds the `u32` budget.
    TooManySegments,
    /// A coordinate or control point is NaN or infinite.
    NonFinite {
        /// Index of the offending segment.
        seg: usize,
    },
    /// An arc bulge is zero, NaN, or infinite, or so slight or so near a
    /// full turn for its chord that its circle overflows `f64`.
    InvalidBulge {
        /// Index of the offending segment.
        seg: usize,
    },
    /// An arc's center is not finite, or its ends lie at distances from it
    /// that differ by more than their rounding.
    InvalidArcCenter {
        /// Index of the offending segment.
        seg: usize,
    },
    /// Consecutive segment endpoints coincide.
    ZeroLengthChord {
        /// Index of the zero-length segment.
        seg: usize,
    },
    /// A loop winds the wrong way: outer must be counter-clockwise, holes
    /// clockwise. Fix deliberately with [`Loop2::reversed`].
    WrongWinding {
        /// Hole index, or `None` for the outer loop.
        hole: Option<usize>,
    },
    /// A hole's bounding box escapes the outer loop's bounding box.
    HoleOutsideOuter {
        /// Index of the offending hole.
        hole: usize,
    },
    /// Two hole interiors overlap, one contains the other, or their
    /// boundaries touch.
    OverlappingHoles {
        /// Index of the first conflicting hole.
        first: usize,
        /// Index of the second conflicting hole.
        second: usize,
    },
    /// A `BezPath` conversion input was not a single closed subpath of
    /// supported elements.
    UnsupportedPath,
    /// A builder dimension is zero, negative, non-finite, or inconsistent
    /// (for example a corner radius that does not fit).
    InvalidDimension {
        /// Stable name of the offending parameter, such as `radius` or `length`.
        parameter: &'static str,
        /// The supplied value.
        value: f64,
        /// The requirement that value failed.
        constraint: DimensionConstraint,
    },
    /// A policy-defined segment's realization is itself policy-defined.
    NestedPolicy {
        /// Index of the offending segment.
        seg: usize,
    },
    /// Invalid absolute offset accuracy controls or clearance slack.
    InvalidOffsetPolicy,
    /// A whole-operation offset work budget was exhausted before the next charge.
    OffsetBudgetExceeded {
        /// Exhausted resource.
        budget: crate::offset::OffsetBudget,
        /// Caller-specified maximum.
        maximum: u64,
    },
    /// Bounded offset checking could not sample a curve at the requested accuracy.
    OffsetCheckSampling(crate::discretize::DiscretizeError),
    /// An offset distance was NaN or infinite.
    OffsetDistanceNotFinite,
    /// Offsetting an arc segment would drive its radius to zero or below,
    /// so no concentric arc exists (for example an inward offset of a
    /// rounded corner by at least its corner radius).
    OffsetArcCollapsed {
        /// Hole index, or `None` for the outer loop.
        hole: Option<usize>,
        /// Index of the offending source segment.
        seg: usize,
    },
    /// A [`crate::offset::CornerPolicy::Miter`] corner would need a miter
    /// longer than the policy's limit. Offsets never silently bevel: pick
    /// [`crate::offset::CornerPolicy::Round`] or raise the limit.
    OffsetMiterLimitExceeded {
        /// Hole index, or `None` for the outer loop.
        hole: Option<usize>,
        /// Index of the source segment before the offending corner.
        seg: usize,
    },
    /// Numerical corner trimming could not isolate a transverse intersection.
    /// Tangency, coincidence, fitted-piece endpoint intersections, or inadequate
    /// floating-point resolution are refused instead of guessed.
    OffsetTrimUnresolved {
        /// Hole index, or `None` for the outer loop.
        hole: Option<usize>,
        /// Source segment before the corner.
        seg: usize,
    },
    /// Adjacent offset runs have more than one isolated intersection. Choosing
    /// between them would require unsupported topology cleanup.
    OffsetTrimAmbiguous {
        /// Hole index, or `None` for the outer loop.
        hole: Option<usize>,
        /// Source segment before the corner.
        seg: usize,
    },
    /// The offset loop is not constructible or lost its orientation: the
    /// loop was consumed by the offset.
    OffsetLoopDegenerate {
        /// Hole index, or `None` for the outer loop.
        hole: Option<usize>,
    },
    /// The offset loop crosses or touches itself. Self-intersection is
    /// reported, never healed.
    OffsetSelfIntersects {
        /// Hole index, or `None` for the outer loop.
        hole: Option<usize>,
    },
    /// The offset loop comes closer to its source loop than the offset
    /// distance, so material collapsed — for example a hole eaten by an
    /// outward offset larger than half its width.
    OffsetUndercut {
        /// Hole index, or `None` for the outer loop.
        hole: Option<usize>,
    },
    /// After offsetting, a hole crosses, touches, or escapes the outer
    /// loop.
    OffsetLoopContact {
        /// Index of the offending hole.
        hole: usize,
    },
    /// A [`LoopCursor`] arc has no circle: its points coincide or are
    /// collinear, its current point is its center, or its sweep is zero,
    /// non-finite or a full turn.
    DegenerateArc {
        /// Index the arc segment would have had.
        seg: usize,
    },
    /// [`LoopCursor::tagged`] was called before any segment was drawn.
    NoSegmentToTag,
    /// A cutout passed to [`Profile2::with_cutouts`] has holes of its own.
    CutoutHasHoles {
        /// Index of the offending cutout.
        cutout: usize,
    },
    /// A mirror line's coordinate is non-finite.
    InvalidMirrorLine {
        /// Requested mirror line.
        line: MirrorLine,
    },
    /// An open outline's start/end does not lie exactly on its mirror line.
    MirrorEndpointOffAxis {
        /// Zero for the start; one for the current endpoint.
        endpoint: usize,
        /// Endpoint that would need moving to close the seam.
        point: [f64; 2],
        /// Requested mirror line.
        line: MirrorLine,
    },
    /// A closed outline cannot be joined to its reflection as one simple loop.
    MirrorEndpointsCoincide,
}

impl core::fmt::Display for ProfileError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::TooFewSegments { count } => {
                write!(f, "loop needs at least two segments, got {count}")
            }
            Self::TooManySegments => write!(f, "segment count exceeds u32 budget"),
            Self::NonFinite { seg } => write!(f, "segment {seg} has a non-finite coordinate"),
            Self::InvalidBulge { seg } => {
                write!(
                    f,
                    "segment {seg} has a zero or non-finite bulge, or one whose circle overflows"
                )
            }
            Self::InvalidArcCenter { seg } => {
                write!(
                    f,
                    "segment {seg} has a non-finite center, or ends at different distances from it"
                )
            }
            Self::ZeroLengthChord { seg } => write!(f, "segment {seg} has zero length"),
            Self::WrongWinding { hole: None } => {
                write!(f, "outer loop must wind counter-clockwise")
            }
            Self::WrongWinding { hole: Some(i) } => write!(f, "hole {i} must wind clockwise"),
            Self::HoleOutsideOuter { hole } => {
                write!(f, "hole {hole} bounding box escapes the outer loop")
            }
            Self::OverlappingHoles { first, second } => {
                write!(f, "holes {first} and {second} overlap or touch")
            }
            Self::UnsupportedPath => {
                write!(
                    f,
                    "path is not a single closed subpath of supported elements"
                )
            }
            Self::InvalidDimension {
                parameter,
                value,
                constraint,
            } => {
                write!(f, "{parameter} must be finite and ")?;
                match constraint {
                    DimensionConstraint::PositiveFinite => write!(f, "positive"),
                    DimensionConstraint::GreaterThan { minimum } => {
                        write!(f, "greater than {minimum}")
                    }
                    DimensionConstraint::AtLeast { minimum } => write!(f, "at least {minimum}"),
                    DimensionConstraint::LessThan { maximum } => write!(f, "less than {maximum}"),
                }?;
                write!(f, ", got {value}")
            }
            Self::NestedPolicy { seg } => {
                write!(f, "segment {seg}: policy realizations must be concrete")
            }
            Self::InvalidOffsetPolicy => write!(f, "invalid offset accuracy policy"),
            Self::OffsetBudgetExceeded { budget, maximum } => {
                write!(f, "offset {budget:?} budget of {maximum} exhausted")
            }
            Self::OffsetCheckSampling(error) => write!(f, "offset check sampling failed: {error}"),
            Self::OffsetDistanceNotFinite => write!(f, "offset distance is not finite"),
            Self::OffsetArcCollapsed { hole, seg } => {
                write!(
                    f,
                    "{}: arc {seg} offsets to a non-positive radius",
                    Loc(*hole)
                )
            }
            Self::OffsetMiterLimitExceeded { hole, seg } => {
                write!(
                    f,
                    "{}: corner after segment {seg} exceeds the miter limit",
                    Loc(*hole)
                )
            }
            Self::OffsetTrimUnresolved { hole, seg } => {
                write!(
                    f,
                    "{}: corner after segment {seg} has an unresolved numerical trim",
                    Loc(*hole)
                )
            }
            Self::OffsetTrimAmbiguous { hole, seg } => {
                write!(
                    f,
                    "{}: corner after segment {seg} has competing trim intersections",
                    Loc(*hole)
                )
            }
            Self::OffsetLoopDegenerate { hole } => {
                write!(f, "{}: consumed by the offset", Loc(*hole))
            }
            Self::OffsetSelfIntersects { hole } => {
                write!(f, "{}: self-intersects after the offset", Loc(*hole))
            }
            Self::OffsetUndercut { hole } => {
                write!(
                    f,
                    "{}: offset result undercuts the offset distance",
                    Loc(*hole)
                )
            }
            Self::OffsetLoopContact { hole } => {
                write!(
                    f,
                    "hole {hole} touches or escapes the outer loop after the offset"
                )
            }
            Self::DegenerateArc { seg } => write!(f, "segment {seg}: arc has no circle"),
            Self::NoSegmentToTag => write!(f, "no segment to tag before the first one"),
            Self::CutoutHasHoles { cutout } => write!(f, "cutout {cutout} has holes"),
            Self::InvalidMirrorLine { line } => {
                write!(f, "mirror line {line:?} must have a finite coordinate")
            }
            Self::MirrorEndpointOffAxis {
                endpoint,
                point,
                line,
            } => write!(
                f,
                "outline endpoint {endpoint} at {point:?} must lie on {line:?}"
            ),
            Self::MirrorEndpointsCoincide => {
                write!(f, "mirror closure requires distinct open endpoints")
            }
        }
    }
}

impl core::error::Error for ProfileError {}

/// Renders a loop reference (`None` = outer) for error messages.
struct Loc(Option<usize>);

impl core::fmt::Display for Loc {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self.0 {
            None => write!(f, "outer loop"),
            Some(index) => write!(f, "hole {index}"),
        }
    }
}

/// Deterministic canonical byte encoding.
///
/// The encoding — explicit tags, `f64::to_bits` little-endian, `u32`
/// little-endian lengths — is the compatibility contract for content
/// hashing. `-0.0` never appears (normalized at validation), NaN never
/// appears (rejected at validation), so equal values encode to equal bytes.
pub trait CanonBytes {
    /// Appends this value's canonical bytes to `out`.
    fn canon_bytes(&self, out: &mut Vec<u8>);
}

fn put_f64(out: &mut Vec<u8>, v: f64) {
    out.extend_from_slice(&v.to_bits().to_le_bytes());
}

fn put_u32(out: &mut Vec<u8>, v: u32) {
    out.extend_from_slice(&v.to_le_bytes());
}

impl CanonBytes for Point {
    fn canon_bytes(&self, out: &mut Vec<u8>) {
        put_f64(out, self.x);
        put_f64(out, self.y);
    }
}

impl CanonBytes for Seg2 {
    fn canon_bytes(&self, out: &mut Vec<u8>) {
        match &self.kind {
            SegKind::Line => out.push(0),
            SegKind::Arc { bulge } => {
                out.push(1);
                put_f64(out, *bulge);
            }
            SegKind::ArcCenter { center, clockwise } => {
                out.push(4);
                center.canon_bytes(out);
                out.push(u8::from(*clockwise));
            }
            SegKind::Cubic { c1, c2 } => {
                out.push(2);
                c1.canon_bytes(out);
                c2.canon_bytes(out);
            }
            SegKind::PolicyTo { policy, realized } => {
                out.push(3);
                put_u32(out, policy.0);
                let inner = Self {
                    to: self.to,
                    kind: (**realized).clone(),
                    tag: None,
                };
                inner.canon_bytes(out);
            }
        }
        self.to.canon_bytes(out);
        match self.tag {
            None => out.push(0),
            Some(SegTag(t)) => {
                out.push(1);
                put_u32(out, t);
            }
        }
    }
}

impl CanonBytes for Loop2 {
    fn canon_bytes(&self, out: &mut Vec<u8>) {
        put_u32(out, crate::len_u32(self.segs.len()));
        for seg in &self.segs {
            seg.canon_bytes(out);
        }
    }
}

impl CanonBytes for Profile2 {
    fn canon_bytes(&self, out: &mut Vec<u8>) {
        self.outer.canon_bytes(out);
        put_u32(out, crate::len_u32(self.holes.len()));
        for hole in &self.holes {
            hole.canon_bytes(out);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec;

    fn unit_square() -> Loop2 {
        Loop2::new(vec![
            Seg2::line((1.0, 0.0)),
            Seg2::line((1.0, 1.0)),
            Seg2::line((0.0, 1.0)),
            Seg2::line((0.0, 0.0)),
        ])
        .expect("valid square")
    }

    #[test]
    fn cutouts_reverse_filled_profiles_and_keep_their_tags() {
        let outer = crate::builders::rect_from_corner(10.0, 10.0).unwrap();
        let cutout = Profile2::simple(unit_square().translated((2.0, 2.0)).unwrap()).unwrap();
        let tagged = crate::builders::circle(1.0)
            .unwrap()
            .translated((7.0, 7.0))
            .unwrap();
        let plate = outer
            .clone()
            .with_cutouts([cutout.clone(), tagged.clone()])
            .unwrap();
        assert_eq!(plate.outer(), outer.outer());
        assert_eq!(
            plate.holes(),
            [cutout.outer().reversed(), tagged.outer().reversed()]
        );
        let tags: Vec<_> = plate.holes()[1].segs().iter().map(|seg| seg.tag).collect();
        assert_eq!(tags, [Some(SegTag(1)), Some(SegTag(0))]);

        // Profiles are counter-clockwise by construction, so only the
        // orientation of a filled cutout is ever reversed.
        let square = Profile2::simple(unit_square().translated((5.0, 5.0)).unwrap()).unwrap();
        let ring = crate::builders::ring(2.0, 1.0)
            .unwrap()
            .translated((5.0, 5.0))
            .unwrap();
        assert_eq!(
            outer.clone().with_cutouts([square, ring]),
            Err(ProfileError::CutoutHasHoles { cutout: 1 })
        );
        let overlapping = [cutout.clone(), cutout];
        assert_eq!(
            outer.with_cutouts(overlapping),
            Err(ProfileError::OverlappingHoles {
                first: 0,
                second: 1
            })
        );
    }

    #[test]
    fn shared_form_keeps_geometry_and_tags_and_refuses_policy_segments() {
        let plate = crate::builders::rounded_rect_centered(8.0, 4.0, 1.0)
            .unwrap()
            .with_cutouts([crate::builders::circle(0.5).unwrap()])
            .unwrap();
        let policy = exedra_curves::profile::ProfilePolicy::new(1e-9);
        let shared = plate.to_profile(&policy).unwrap();
        let source = plate.holes()[0].segs();
        let converted = shared.holes()[0].segments();
        assert_eq!(converted.len(), source.len());
        for (a, b) in source.iter().zip(converted) {
            assert_eq!([a.to.x, a.to.y], b.to);
            assert_eq!(a.tag, b.tag);
        }
        // Exact: 8 x 4 less four corners plus a unit circle, less the hole.
        let exact = 32.0 - 4.0 + core::f64::consts::PI * (1.0 - 0.25);
        assert!((shared.area() - exact).abs() < 1e-12);

        let cubic = Profile2::simple(
            Loop2::new(vec![
                Seg2::line((2.0, 0.0)),
                Seg2::cubic((0.0, 0.0), (1.5, 1.0), (0.5, 1.0)),
            ])
            .unwrap(),
        )
        .unwrap();
        let shared = cubic.to_profile(&policy).unwrap();
        let exedra_curves::profile::Curve::Bezier(bezier) = &shared.outer().segments()[1].curve
        else {
            panic!("cubics become Bezier segments");
        };
        assert_eq!(bezier.interior(), [[1.5, 1.0], [0.5, 1.0]]);
        assert_eq!(bezier.weights(), None);
        // Under y = 3t(1 - t), the integral of -y dx is 63/60.
        assert!((shared.area() - 1.05).abs() < 1e-12);

        let policy_curve = Profile2::simple(
            Loop2::new(vec![
                Seg2::line((2.0, 0.0)),
                Seg2::policy(
                    (0.0, 0.0),
                    crate::ir::PolicyId(0),
                    SegKind::Arc { bulge: 0.5 },
                ),
            ])
            .unwrap(),
        )
        .unwrap();
        assert_eq!(
            policy_curve.to_profile(&policy),
            Err(ToProfileError::PolicyDefined { hole: None, seg: 1 })
        );
    }

    #[test]
    fn tagging_a_profile_replaces_every_segment_tag_and_keeps_geometry() {
        let ring = crate::builders::ring(2.0, 1.0).unwrap();
        let tagged = ring.clone().tagged(SegTag(9));
        let loops = |p: &Profile2| {
            core::iter::once(p.outer().clone())
                .chain(p.holes().iter().cloned())
                .collect::<Vec<_>>()
        };
        for (before, after) in loops(&ring).iter().zip(loops(&tagged)) {
            assert_eq!(before.segs().len(), after.segs().len());
            for (a, b) in before.segs().iter().zip(after.segs()) {
                assert_eq!((a.to, &a.kind), (b.to, &b.kind));
                assert_eq!(b.tag, Some(SegTag(9)));
            }
        }
    }

    #[test]
    fn translation_moves_every_control_point_and_keeps_kinds() {
        let policy = crate::ir::PolicyId(3);
        let curved = Loop2::new(vec![
            Seg2::cubic((1.0, 0.0), (0.25, -0.5), (0.75, -0.5)).tagged(SegTag(4)),
            Seg2::policy((0.0, 0.0), policy, SegKind::Arc { bulge: 0.5 }),
        ])
        .unwrap();
        let moved = curved.translated((10.0, -1.0)).unwrap();
        assert_eq!(
            moved.segs(),
            [
                Seg2::cubic((11.0, -1.0), (10.25, -1.5), (10.75, -1.5)).tagged(SegTag(4)),
                Seg2::policy((10.0, -1.0), policy, SegKind::Arc { bulge: 0.5 }),
            ]
        );
        assert_eq!(
            unit_square().translated((f64::MAX, 0.0)),
            Err(ProfileError::ZeroLengthChord { seg: 0 })
        );
    }

    #[test]
    fn loops_close_by_construction() {
        let square = unit_square();
        let (first_start, _) = square.iter_with_starts().next().expect("nonempty");
        assert_eq!(first_start, Point::new(0.0, 0.0));
        assert_eq!(square.segs().len(), 4);
    }

    #[test]
    fn validation_rejects_degenerate_loops() {
        assert_eq!(
            Loop2::new(vec![Seg2::line((1.0, 0.0))]),
            Err(ProfileError::TooFewSegments { count: 1 })
        );
        assert_eq!(
            Loop2::new(vec![
                Seg2::line((1.0, 0.0)),
                Seg2::line((1.0, 0.0)),
                Seg2::line((0.0, 0.0)),
            ]),
            Err(ProfileError::ZeroLengthChord { seg: 1 })
        );
        assert_eq!(
            Loop2::new(vec![
                Seg2::line((f64::NAN, 0.0)),
                Seg2::line((1.0, 1.0)),
                Seg2::line((0.0, 0.0)),
            ]),
            Err(ProfileError::NonFinite { seg: 0 })
        );
        assert_eq!(
            Loop2::new(vec![
                Seg2::arc((1.0, 0.0), 0.0),
                Seg2::line((0.0, 0.0)),
                Seg2::line((0.0, 1.0)),
            ]),
            Err(ProfileError::InvalidBulge { seg: 0 })
        );
    }

    #[test]
    fn signed_area_and_winding() {
        let square = unit_square();
        assert!((square.signed_area() - 1.0).abs() < 1e-12);
        assert!(square.reversed().signed_area() < 0.0);

        assert!(Profile2::simple(square.clone()).is_ok());
        assert_eq!(
            Profile2::simple(square.reversed()),
            Err(ProfileError::WrongWinding { hole: None })
        );
    }

    #[test]
    fn profile_hole_winding_and_bounds() {
        let outer = unit_square();
        let hole_ccw = Loop2::new(vec![
            Seg2::line((0.6, 0.4)),
            Seg2::line((0.6, 0.6)),
            Seg2::line((0.4, 0.6)),
            Seg2::line((0.4, 0.4)),
        ])
        .expect("valid hole");
        assert_eq!(
            Profile2::new(outer.clone(), vec![hole_ccw.clone()]),
            Err(ProfileError::WrongWinding { hole: Some(0) })
        );
        let hole_cw = hole_ccw.reversed();
        assert!(Profile2::new(outer.clone(), vec![hole_cw]).is_ok());

        let escaping = Loop2::new(vec![
            Seg2::line((3.0, 0.4)),
            Seg2::line((3.0, 0.6)),
            Seg2::line((2.4, 0.6)),
            Seg2::line((2.4, 0.4)),
        ])
        .expect("valid loop")
        .reversed();
        assert_eq!(
            Profile2::new(outer, vec![escaping]),
            Err(ProfileError::HoleOutsideOuter { hole: 0 })
        );
    }

    #[test]
    fn profile_rejects_overlapping_contained_and_touching_holes() {
        fn hole(x0: f64, y0: f64, x1: f64, y1: f64) -> Loop2 {
            Loop2::new(vec![
                Seg2::line((x0, y0)),
                Seg2::line((x0, y1)),
                Seg2::line((x1, y1)),
                Seg2::line((x1, y0)),
            ])
            .expect("valid clockwise rectangle")
        }

        let outer = Loop2::new(vec![
            Seg2::line((0.0, 0.0)),
            Seg2::line((10.0, 0.0)),
            Seg2::line((10.0, 10.0)),
            Seg2::line((0.0, 10.0)),
        ])
        .expect("valid outer loop");
        let cases = [
            (hole(1.0, 1.0, 4.0, 4.0), hole(3.0, 3.0, 6.0, 6.0)),
            (hole(1.0, 1.0, 5.0, 5.0), hole(2.0, 2.0, 3.0, 3.0)),
            (hole(1.0, 1.0, 3.0, 3.0), hole(3.0, 1.0, 5.0, 3.0)),
        ];
        for (first, second) in cases {
            assert_eq!(
                Profile2::new(outer.clone(), vec![first, second]),
                Err(ProfileError::OverlappingHoles {
                    first: 0,
                    second: 1,
                })
            );
        }

        assert!(
            Profile2::new(
                outer,
                vec![hole(1.0, 1.0, 3.0, 3.0), hole(4.0, 1.0, 6.0, 3.0)]
            )
            .is_ok()
        );
    }

    #[test]
    fn profile_rejects_overlapping_curved_holes() {
        fn circular_hole(center_x: f64, radius: f64) -> Loop2 {
            Loop2::new(vec![
                Seg2::arc((center_x + radius, 0.0), 1.0),
                Seg2::arc((center_x - radius, 0.0), 1.0),
            ])
            .expect("valid circle")
            .reversed()
        }

        let outer = Loop2::new(vec![
            Seg2::line((-5.0, -5.0)),
            Seg2::line((5.0, -5.0)),
            Seg2::line((5.0, 5.0)),
            Seg2::line((-5.0, 5.0)),
        ])
        .expect("valid outer loop");
        assert_eq!(
            Profile2::new(
                outer,
                vec![circular_hole(-0.75, 1.0), circular_hole(0.75, 1.0)]
            ),
            Err(ProfileError::OverlappingHoles {
                first: 0,
                second: 1,
            })
        );
    }

    #[test]
    fn reversal_preserves_geometry_and_tags() {
        let tagged = Loop2::new(vec![
            Seg2::line((2.0, 0.0)).tagged(SegTag(10)),
            Seg2::arc((2.0, 2.0), 0.5).tagged(SegTag(11)),
            Seg2::line((0.0, 2.0)).tagged(SegTag(12)),
            Seg2::line((0.0, 0.0)).tagged(SegTag(13)),
        ])
        .expect("valid loop");
        let reversed = tagged.reversed();
        let double = reversed.reversed();
        assert_eq!(tagged, double, "double reversal is identity");
        // The arc keeps its tag and negates its bulge.
        let arc = reversed
            .segs()
            .iter()
            .find(|s| matches!(s.kind, SegKind::Arc { .. }))
            .expect("arc survives");
        assert_eq!(arc.tag, Some(SegTag(11)));
        assert!(matches!(arc.kind, SegKind::Arc { bulge } if bulge == -0.5));
        // Area negates.
        assert!((tagged.signed_area() + reversed.signed_area()).abs() < 1e-9);
    }

    #[test]
    fn arc_loop_area_is_plausible() {
        // Two half-circle arcs (bulge = 1) over a unit-diameter chord make
        // a full circle of radius 0.5: area = pi / 4.
        let circle = Loop2::new(vec![Seg2::arc((1.0, 0.0), 1.0), Seg2::arc((0.0, 0.0), 1.0)])
            .expect("valid two-arc circle");
        let area = circle.signed_area();
        assert!(
            (area - core::f64::consts::FRAC_PI_4).abs() < 1e-6,
            "two-arc circle area {area} should be ~pi/4"
        );
    }

    #[test]
    fn bez_path_round_trip_for_polyline_loops() {
        let square = unit_square();
        let path = square.to_bez_path();
        let back = Loop2::try_from_bez_path(&path).expect("round trip");
        // The path rendering starts from the last endpoint, so segments
        // come back in the same order with the same endpoints.
        assert_eq!(
            back.segs().iter().map(|s| s.to).collect::<Vec<_>>(),
            square.segs().iter().map(|s| s.to).collect::<Vec<_>>()
        );
    }

    #[test]
    fn canon_bytes_are_stable() {
        let mut bytes = Vec::new();
        unit_square().canon_bytes(&mut bytes);
        let mut again = Vec::new();
        unit_square().canon_bytes(&mut again);
        assert_eq!(bytes, again);
        // -0.0 normalizes at validation, so it hashes like +0.0.
        let negzero = Loop2::new(vec![
            Seg2::line((1.0, 0.0)),
            Seg2::line((1.0, 1.0)),
            Seg2::line((-0.0, 1.0)),
            Seg2::line((-0.0, -0.0)),
        ])
        .expect("valid loop");
        let mut nz = Vec::new();
        negzero.canon_bytes(&mut nz);
        assert_eq!(bytes, nz, "-0.0 must canonicalize to +0.0");
    }

    #[test]
    fn golden_canon_bytes_prefix() {
        // Compatibility pin for the encoding: tag byte 0 (line), endpoint
        // (1.0, 0.0) as little-endian f64 bits, no tag.
        let mut bytes = Vec::new();
        unit_square().canon_bytes(&mut bytes);
        assert_eq!(bytes[..4], [4, 0, 0, 0], "segment count u32 LE");
        assert_eq!(bytes[4], 0, "line discriminant");
        assert_eq!(
            bytes[5..13],
            1.0_f64.to_bits().to_le_bytes(),
            "x coordinate bits"
        );
    }

    #[test]
    fn arcs_whose_circles_overflow_are_refused_and_tiny_ones_kept() {
        // Nearly a full turn, and nearly flat, each too large to hold.
        for (to, bulge) in [((8.0, 0.0), -1e308), ((1.0, 0.0), 1e-310)] {
            let refused = Loop2::new(vec![
                Seg2::arc(to, bulge),
                Seg2::line((0.0, 1.0)),
                Seg2::line((0.0, 0.0)),
            ]);
            assert_eq!(
                refused.err(),
                Some(ProfileError::InvalidBulge { seg: 0 }),
                "{bulge}"
            );
        }
        // A half turn on a chord of 1e-200 resolves, with its radius.
        let tiny = 1e-200;
        let half = Loop2::new(vec![Seg2::arc((tiny, 0.0), 1.0), Seg2::line((0.0, 0.0))]).unwrap();
        let (start, seg) = half.iter_with_starts().next().unwrap();
        let SegKind::Arc { bulge } = seg.kind else {
            panic!("an arc");
        };
        let arc = bulge_arc(start, seg.to, bulge).unwrap();
        assert!(
            (arc.radius / (0.5 * tiny) - 1.0).abs() < 1e-15,
            "{}",
            arc.radius
        );
    }

    #[test]
    fn center_arcs_keep_their_centers() {
        let disk = |center: (f64, f64), far: f64| {
            Loop2::new(vec![
                Seg2::arc_centered((center.0 - 1.0, center.1), center, false),
                Seg2::arc_centered((center.0 + far, center.1), center, false),
            ])
        };
        let unit = disk((0.0, 0.0), 1.0).unwrap();
        assert!((unit.signed_area() - core::f64::consts::PI).abs() < 1e-6);
        // Moving and reversing carry the center exactly.
        let moved = unit.translated((2.0, 3.0)).unwrap();
        let center_of = |kind: &SegKind| match *kind {
            SegKind::ArcCenter { center, clockwise } => (center, clockwise),
            _ => panic!("a center arc"),
        };
        assert_eq!(
            center_of(&moved.segs()[0].kind),
            (Point::new(2.0, 3.0), false)
        );
        assert!(center_of(&unit.reversed().segs()[0].kind).1);
        // The shared profile keeps the center too.
        let shared = Profile2::simple(unit)
            .unwrap()
            .to_profile(&exedra_curves::profile::ProfilePolicy::new(1e-9))
            .unwrap();
        assert!(shared.outer().segments().iter().all(|segment| matches!(
            segment.curve,
            exedra_curves::profile::Curve::ArcCenter {
                center: [0.0, 0.0],
                clockwise: false
            }
        )));
        // Ends further from the center than rounding allows are refused.
        assert_eq!(
            disk((0.0, 0.0), 1.1).err(),
            Some(ProfileError::InvalidArcCenter { seg: 0 })
        );
        assert_eq!(
            disk((f64::NAN, 0.0), 1.0).err(),
            Some(ProfileError::NonFinite { seg: 0 })
        );
    }

    #[test]
    fn shared_profiles_return_with_their_corners_treated() {
        use exedra_curves::profile::{Bezier, CornerTreatment, Curve, ProfilePolicy, Segment};
        let policy = ProfilePolicy::new(1e-9);
        let plate = crate::builders::rect_centered(4.0, 2.0).unwrap();
        let shared = plate.to_profile(&policy).unwrap();
        let corners: Vec<_> = shared.corners().map(|corner| corner.segment).collect();
        let rounded = shared
            .with_corners(
                corners,
                CornerTreatment::fillet(0.5).tagged(SegTag(9)),
                &policy,
            )
            .unwrap()
            .profile;
        let back = Profile2::from_profile(&rounded).unwrap();
        // Four sides and four quarter turns, tagged.
        let arcs = back
            .outer()
            .segs()
            .iter()
            .filter(|seg| matches!(seg.kind, SegKind::ArcCenter { .. } | SegKind::Arc { .. }))
            .inspect(|seg| assert_eq!(seg.tag, Some(SegTag(9))))
            .count();
        assert_eq!(arcs, 4);
        let area = 8.0 - (4.0 - core::f64::consts::PI) * 0.25;
        assert!((crate::builders::profile_area(&back) - area).abs() < 1e-6);
        // A weighted Bezier has no constructive form.
        let lens = exedra_curves::profile::Profile::new(
            exedra_curves::profile::Loop::new(alloc::vec![
                Segment::line([2.0, 0.0]),
                Segment::bezier(
                    [0.0, 0.0],
                    Bezier::new(alloc::vec![[1.0, 1.0]], Some(alloc::vec![1.0, 2.0, 1.0])),
                ),
            ])
            .unwrap(),
            alloc::vec![],
            &policy,
        )
        .unwrap();
        assert_eq!(
            Profile2::from_profile(&lens),
            Err(FromProfileError::Curve { hole: None, seg: 1 })
        );
        assert!(matches!(lens.outer().segments()[1].curve, Curve::Bezier(_)));
    }
}
