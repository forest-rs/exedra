# `exedra_curves`

Deterministic curve geometry for the Exedra workspace and its consumers.

The same spline basis also evaluates tensor-product surfaces.
`NurbsSurface::new` takes two orders, two expanded knot vectors, and
one flat control net with V varying fastest. `evaluate` returns a point.
`evaluation` also returns the first and second partials, even at singular
points where the partials cannot define a normal. Both reject parameters
outside the knot domain. At interior knots they take the right limit.
`iso_u(u)` holds U fixed and returns a curve in V, and `iso_v(v)` does
the converse. The curve keeps the varying axis’s original knot vector.
At a collapsed boundary it may evaluate to a single point throughout.
At a clamped endpoint the section copies the original points and weights
exactly. Interior sections generally incur rounding.

`NurbsSurface::revolution(&profile, origin, axis)` adds a full turn around
a directed axis. V keeps the original rational profile. U follows a
rational circle with knots at quarter turns. Existing callers need no
changes. When migrating from an angle-based evaluation, convert the angle
within each quarter to a rational parameter before evaluating the net.

Use `surface.restrict([[u0, u1], [v0, v1]])` to keep a rectangle in the
original parameter space. It clamps the resulting net at all four ends
by knot insertion in homogeneous coordinates. Cuts at jumps retain the
one-sided limit from inside the rectangle. The caller supplies the
rectangle and remains responsible for checking any trimming curves.

Use `curve.with_seam(t)` to start a clamped, continuous closed curve
inside its original domain. It preserves traversal up to floating-point
rounding. The old seam moves to zero and the new domain straddles zero.
The endpoints must have identical positions and weights. The operation
refuses a change that would coalesce distinct knots. Existing APIs and
parameter domains are unchanged unless you request this edit.

To compare an independent edge with a clamped boundary, prepare both
curves with `enclosure::PreparedNurbsEnclosure::prepare`. Select each
source range and direction, then call `traversal_gap_upper` with
`[[0., 1.]; 2]` and one scratch buffer per curve. This bounds the gap along
the entire pair of traversals, even across different knot partitions.
The comparison pairs the two starts, the two ends and equal fractions
in between. The intervals can differ. For example, `[[0., 1.], [0.2, 0.4]]`
checks the entire edge against one fifth of the boundary.
A bound above tolerance leaves the match undecided. Retry on smaller
fraction intervals to tighten the bound without preparing new curves.
Agreement alone cannot establish that a loop bounds a valid face.

For a spatial edge following a straight path through a spline chart,
`surface_segment_gap_upper` covers the whole path. If a failed check will
trigger subdivision, `surface_segment_gap_within` can stop as soon as one
span exceeds the requested bound. Only `Some` gives a bound for the whole
path. On `None`, check both children before accepting the path.

For a proposed tessellation use `surface.triangle_pair_gap_upper` on a
rectangle in the knot domain. Pass the four actual vertex positions
around its perimeter, starting at minimum U and V and moving along U.
They can come from shared edge samples or a lower precision mesh.
The result bounds position error over the whole rectangle for either
diagonal. Allocate scratch for the product of the orders. The proof visits
intervening knots without requiring extra mesh vertices. Refine cells
whose bounds are too large. Check face orientation and connectivity separately.

For an individual triangle, including one joining unequal boundary samples
to an interior row, pass three knot coordinates and three spatial vertices
to `surface.triangle_gap_upper`. It includes displacement of each supplied
vertex and uses the same scratch. When a shared diagonal spans both
triangles' parameter boxes, `surface.quadrilateral_gap_upper` gives the
same maximum in one pass over the knots. Existing calls are unchanged.

For conservative position bounds use `surface.enclose(rect, scratch, admit)`.
It visits all touched nonempty knot spans using outward arithmetic on the
original net. Allocate `enclosure::EnclosureScratch` for the higher order
once and reuse it. A rejected work request returns an error without a
partial answer. Subdividing a rectangle can tighten a broad enclosure.

**Migration.** Existing `surface.enclose` callers need no changes. For
many neighboring rectangles, create an `enclosure::SurfaceEnclosureCache`
with `Default::default()` and call `cache.enclose(&surface, rect, scratch, admit)`.
The cache borrows the surfaces and reuses V reductions across U subdivisions.
Its storage is bounded and every hit incurs the original work charge.

Use `surface.regularity(scratch, admit)` to check the full knot rectangle
for independent tangents, including one-sided limits at creases.
`SurfaceRegularity::Regular` identifies any exactly collapsed clamped sides
so a caller can compare them with expected poles. An `Unresolved` rectangle
localizes a possible singularity or fold. It can also mean the bounds were
too loose. A regular net may still overlap itself. Trimming, joining seams
and checking a shell require separate evidence.

For a spline on an elliptic cylinder, `elliptic_cylinder_gap_upper` on
a prepared enclosure bounds radial disagreement over the full traversal.
Use the major and minor semiaxes in that order. Check angular travel and
height separately when comparing with a bounded planar arc.

**Migration.** Surface evaluation and enclosure queries are additive. Curve APIs and their
parameter clamping rules are unchanged.

Current scope:

- `CubicBasis`: Bezier, uniform B-spline, Catmull-Rom and Hermite as
  explicit basis matrices (the `RenderMan` table that OpenUSD's
  `UsdGeomBasisCurves` documents), evaluated, with first and second
  derivatives, for controls of any dimension, so positions, widths and
  colors follow a span alike;
- spans as four control indices chosen by the caller, `stations` at an
  explicit count per span, and `sample`, `sample_derivative` and
  `sample_linear` at those stations;
- `Nurbs`: rational B-splines of any order in any dimension (space curves by
  default, plane curves for profiles and trims), validated once into a
  `ValidNurbs`, evaluated with derivatives by de Boor's algorithm over
  homogeneous controls, sampled per nonempty knot span of a parameter range
  with the jumps at full-multiplicity knots sampled on both sides and marked
  as breaks, and prepared as per-span Bezier controls (`PreparedNurbs`) for
  repeated evaluation; `Nurbs` borrows a caller's buffers, and `NurbsCurve`
  owns its own, for curves kept as values;
- `rotation_minimizing_frames` and `rotation_minimizing_frames_along`: the
  double-reflection transport `path::double_reflection` that
  the constructive sweeps use too, along estimated or supplied tangents,
  with repeated points, cusps and a closed loop's signed seam twist
  reported;
- `tube` and `ribbon`: triangles at a stated side count with a finite,
  nonnegative radius or width per station, outward-wound, a tube's normals
  following its taper, as plain `f64` buffers and a `SweepReport`;
- arc length by stated Gauss-Legendre quadrature, with the parameter at a
  length, and sampling refined to a chord or angle tolerance under a hard
  cap, each interval's chord and tangent bounds proven with rounding
  allowed for and reported (`PreparedNurbs::adaptive_intervals`);
- `ChordBound`: the fewest uniform steps keeping every chord of a NURBS
  range or a cubic span within a tolerance. Existing calls keep their
  conservative bound across corners. Use `between_corners()` only if
  the sampling schedule hits every possible tangent jump exactly;
- `intersect`: certified crossings of planar Bezier pieces, polynomial or
  rational, and of a piece with a circle, each proven unique within a
  stated bound or refused, under a caller's step budget;
- `enclosure`: outward-rounded hulls of planar rational Bezier pieces,
  halved with their shared ends kept, for proving pieces apart, and boxes
  about a NURBS source's points over parameter intervals, for distance and
  support bounds. `PreparedNurbsEnclosure::radial_gap_upper` bounds a
  bounded 3D spline's distance to a cylinder or cone over every active
  knot span using the same scratch storage and work callback. Existing
  calls need no changes. Use `refined_radial_gap_upper` to bisect spans
  whose first bound exceeds a caller-supplied target. Always compare the
  returned bound with the required tolerance. For a separate check of
  how a spline winds around an axis, call `angular_traversal`. A proven
  direction survives crossings of the angle cut. Only a turn count of
  `Some(0)` certifies that the sweep is shorter than one revolution.
  An ambiguous crossing of a diameter can resolve on a later span.
  For an ordered traversal, `axial_slope_bounds` encloses the rise per
  radian over all subarcs, including those crossing a knot or angle cut.
  Use `ProjectionEnclosure::bounds` for the signed coordinate interval
  along an axis. Existing calls need no changes;
- `path`: the owned `Path3` and borrowed `CurvePathView` sweep paths of
  lines, arcs and cubics that Exedra's geometry heads share, with their
  closure and join intent;
- `profile`: exact 2D profiles of lines, circular arcs and rational Bezier
  segments, below;
- `realize`: a `RealizationPlan` built once from an owned
  `CurveDescription` (a cubic chain or a `NurbsCurve`, widths and ribbon
  normals as constant, varying or per-control attributes, closure), keeping
  three layers that change for different reasons: topology (Bezier
  extraction matrices, pieces between breaks, stations), controls (Bezier
  controls, bounds, creases and gaps, station points, analytic tangents,
  rotation-minimizing frames) and attributes. Moving controls redoes only
  the spans they shape and reframes from the first changed station; new
  widths touch nothing else; each update returns a `PlanWork` count of
  what it redid, bit for bit what a fresh plan would hold. A plan realizes
  CPU tubes and ribbons through the sweeps above, or a `GpuCurve` of plain
  `f32`/`u32` arrays (homogeneous Bezier controls, width and normal
  coefficients, station frames) whose layout and tessellation steps are
  documented, reporting which element ranges changed so a renderer uploads
  only those;
- an `_into` form of every allocating function, filling a caller's buffers
  with a reusable `Workspace` for scratch, so a retained caller allocates
  nothing in steady state.

The crate is format-free: which controls form which span (stepping,
wrapping, end conditions), how a format lays out per-control data, and how
finely to sample are the caller's. The crate documentation states its
contracts: explicit counts, reported (not repaired) degeneracy, finite
nonnegative sweep sizes, discontinuous NURBS sampled on both sides of each
break, and which results are bitwise deterministic across platforms.

```rust
use exedra_curves::{Nurbs, CubicBasis, sample, stations};

// One Bezier span sampled at its ends and middle.
let controls = [[0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 1.0, 0.0], [1.0, 0.0, 0.0]];
let points = sample(CubicBasis::Bezier, &controls, &[[0, 1, 2, 3]], &stations(1, 2, false)).unwrap();
assert_eq!(points[1], [0.5, 0.75, 0.0]);

// The exact quarter circle.
let quarter = Nurbs {
    order: 3,
    knots: &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
    points: &[[1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]],
    weights: Some(&[1.0, core::f64::consts::FRAC_1_SQRT_2, 1.0]),
};
assert_eq!(quarter.validate().unwrap().sample(None, 8).unwrap().points.len(), 9);
```

`no_std` + `alloc`; depends on `exedra_math`, and on `libm`, through which
profile trigonometry always routes. Features `std` (default) and `libm`
select `exedra_math`'s backend.

## Profiles

A `Profile` is a counter-clockwise outer `Loop` with clockwise holes, in `f64`
model units. Segments are lines, circular arcs or rational Bezier curves
between exact endpoints, with optional caller tags. Arcs carry either a bulge
or an authoritative center and direction; a Bezier segment carries the
controls between its ends and its weights, up to order 16, and a multi-span
spline enters as one segment per span. `Profile::new` validates the
arrangement against an explicit `ProfilePolicy`: winding, segments that
cross, touch, overlap or come closer than `min_separation` (never finer than
the rounding at their coordinates), and holes outside the outer loop or
nested in one another. Profiles with Bezier segments are proved by
outward-rounded enclosures subdivided under the policy's budget.
If separation fails on a pair of polynomial segments, a final bounded
root isolation can establish an interior crossing. Callers can now see
`ProfileError::Contact` for these pairs where they previously received
`ProfileError::Unresolved`. A failed root search never accepts a profile.
The first violation names its
loops and segments. Nothing is moved, merged or healed. Areas and lengths are
exact for lines and arcs, and Gauss-Legendre quadratures for Bezier segments.
Regions do not yet combine Bezier segments, and refuse them.

`SegTag` is the shared feature label used by constructive profiles and analytic
face roles. A tag passed to a constructive cutout stays the same typed value
after `to_profile` and extrusion; queries can match `tag: Some(VENT)` directly.
Tags do not replace the owning geometry's scoped face and edge ids.

```rust
use exedra_curves::profile::{Loop, Profile, ProfilePolicy, Segment};

let outer = Loop::new(vec![
    Segment::line([4.0, 0.0]),
    Segment::line([4.0, 2.0]),
    Segment::line([0.0, 2.0]),
    Segment::line([0.0, 0.0]),
])?;
let hole = Loop::new(vec![
    Segment::arc([1.5, 1.0], -1.0),
    Segment::arc([2.5, 1.0], -1.0),
])?;
let profile = Profile::new(outer, vec![hole], &ProfilePolicy::new(1e-9))?;
assert!((profile.area() - (8.0 - core::f64::consts::PI / 4.0)).abs() < 1e-12);
# Ok::<(), Box<dyn core::error::Error>>(())
```

An arc can retain a construction center instead of deriving one from a bulge:

```rust
use exedra_curves::profile::{Loop, Profile, ProfilePolicy, Segment};

let quarter_disk = Profile::new(
    Loop::new(vec![
        Segment::line([0.0, 0.0]),
        Segment::line([10.0, 0.0]),
        Segment::arc_centered([0.0, 10.0], [0.0, 0.0], false),
    ])?,
    vec![],
    &ProfilePolicy::new(1e-9),
)?;
assert!((quarter_disk.area() - 25.0 * core::f64::consts::PI).abs() < 1e-12);
# Ok::<(), Box<dyn core::error::Error>>(())
```

The start of each segment is the preceding endpoint, cyclically. `clockwise`
selects travel direction, including major arcs; a full circle needs two arcs.
`Arc::resolve` derives radius and sweep and returns typed radius-disagreement
or numeric evidence. Its allowance covers local subtraction and norm roundoff,
independent of the profile separation and distance from the origin. Centers and
endpoints are never fitted. Reversal changes travel direction; translation moves
both endpoints and centers. Region splits retain center intent and correspondence.

`IntoProfile` is the checked input seam for geometry heads. Authoring crates
implement it without the shared profile or native head depending on them.
Conversion preserves endpoints and tags and refuses unsupported curves. Owned
shared profiles retain their loop storage; every input honors the supplied
validation policy.

The module owns deterministic circular sampling: `circular_edge_count`
returns the smallest edge count that keeps every chord within a tolerance of
its arc, under explicit `CircularEdgeConstraints` for minimum topology,
maximum work and an optional count multiple. A work budget never coarsens the result; it is a
typed error instead. Trig always routes through `libm`.

```rust
use exedra_curves::profile::{CircularEdgeConstraints, circular_edge_count};

let constraints = CircularEdgeConstraints::new(8, 4096).with_edge_multiple(4);
let edges = circular_edge_count(25.0, core::f64::consts::TAU, 0.01, constraints)?;
assert_eq!(edges % 4, 0);
# Ok::<(), exedra_curves::profile::CircularSamplingError>(())
```

### Filled-region composition

`Profile::combine` computes union, intersection or left-minus-right difference
under an explicit `RegionPolicy`. It retains line and circular-arc boundaries;
empty and disconnected results are normal. `into_single` explicitly requires
one connected profile. Each output is validated against the requested profile
policy, including holes and separation. `Profile::validate` can check an existing
profile under a stronger policy without cloning its loops.

Intersections split segments. `RegionResult::segments` records both input
segment references and oriented parameter intervals, including both sources
of a retained coincident run. Segment tags survive; if a coincident run carries
two distinct tags, the left tag takes precedence and both sources remain in
correspondence. Branching point contacts and numerically ambiguous boundaries
are typed refusals. The report exposes pair tests, classification tests,
intersection events, fragment counts and f64 intersection residuals. Those
residuals are distinct from later mesh approximation error.

The operation uses flat cut-event storage and fixed-capacity contact candidates.
Conservative cached bounds reject separated pieces before their analytic
predicates; output rings move into validated profiles without duplicate segment
arrays. Returned geometry and correspondence still own their allocations.

### Corners

`Profile::corners` classifies each boundary vertex as convex, concave or smooth
relative to the filled material, including on holes. Select references from
that immutable profile and pass them to `with_corners` with
`CornerTreatment::fillet(radius)` or `CornerTreatment::chamfer(distance)`.
Treatments accept a feature tag for generated transitions; retained segments
keep their existing tags. `CornerResult::segments` distinguishes trimmed source
intervals from newly generated corner transitions.

Treatments currently require two adjacent straight segments. Other arcs stay
analytic and unchanged; selected line/arc or arc/arc corners are explicitly
refused. Dimensions, references, neighbouring trim overlap and the final profile
arrangement are checked under the caller's policy. An error identifies the
offending corner or limiting edge and its requested/available lengths.

[Changelog](https://github.com/forest-rs/exedra/blob/main/crates/exedra_curves/CHANGELOG.md)

## Minimum supported Rust version (MSRV)

This crate requires Rust 1.89 or later.

## License

Licensed under either of Apache License, Version 2.0 or MIT license at your
option.
