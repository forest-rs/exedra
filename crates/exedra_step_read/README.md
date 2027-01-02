# `exedra_step_read`

Inspect a STEP Part 21 exchange file in memory. This independent reader uses
Rust 1.91, `no_std` and `alloc`. Existing callers of the [writer](../exedra_step/)
need no changes.

```rust
use exedra_step_read::{Document, Limits};

let source = "ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('inventory'),'2;1');
FILE_NAME('frame','',(''),(''),'','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#42=VERTEX_POINT('',#9);
#9=CARTESIAN_POINT('',(1.,2.,3.));
ENDSEC;
END-ISO-10303-21;";
let file = Document::parse(source, &Limits::default())?;
let vertex = file.entity(42).unwrap().components().next().unwrap();
let point_id = vertex.children().nth(1).unwrap().reference().unwrap();
let point = file.entity(point_id).unwrap().components().next().unwrap();
assert_eq!(point.name(), Some("CARTESIAN_POINT"));
assert_eq!(point.children().nth(1).unwrap().text(), "(1.,2.,3.)");
assert_eq!(file.unresolved().count(), 0);
# Ok::<(), exedra_step_read::ReadError>(())
```

## Coverage

The supported subset accepts UTF-8 input with the exchange markers, the
standard description, name and schema header records in order, one unnamed
DATA section, uppercase names and simple or complex entity instances. Strings
retain the original STEP escaping. Numeric values remain source text. The
reader preserves unknown components and does not enforce schema-specific
types, field counts or geometric validity. Binary literals, additional
sections, external references and encoded character conversion are outside
this first subset.

File numbers fit in `u64`. Definitions iterate in file order. Missing
references remain available with their owner and exact byte range. Numeric
duplicates, including differently padded numbers, fail with both locations.
The caller controls file access, the lifetime of the input and whether a
missing reference prevents subsequent work. An empty list and a missing
parameter remain distinguishable.

## Resource use

The default limits are 64 MiB of input, 64 KiB per statement including
leading trivia, 128 levels of parentheses, one million entity definitions
and eight million DATA values. Values include named components and lists.
The input must fit in 32-bit byte offsets. Apply the file limit before
loading untrusted data. These are input and index limits, not a hard heap
or CPU budget for the parser.

The index stores child ranges and contiguous IDs. Nested lists and shared
references do not require recursive ownership. Each statement is matched
separately. Arbeto generates the DATA record parser at build time from
`src/part21.arbeto`. Short records are consumed directly by the grammar
within a byte window small enough to guarantee the nesting limit. For
longer records the reader checks the actual depth before parsing. The
reader reuses its parser and reduction buffers across records.
The interpreter handles the envelope and recovers precise
error spans on a record mismatch. Both use the same grammar.
The reader searches ordered records directly. For records out of order
it sorts a compact table of 32-bit record indices, preserving file order
and full 64-bit entity numbers. Entity lookup is logarithmic. The
missing-reference iterator scans indexed values and performs one lookup
per reference.

## Direct assembly relationships

Use `Document::assembly_uses()` to inspect explicit
`NEXT_ASSEMBLY_USAGE_OCCURRENCE` records in source order. A successful
item identifies the relationship and both `PRODUCT_DEFINITION` records.
Two uses with equal names or endpoints still have separate source IDs.
The iterator checks the name and endpoints of simple records only. A bad
link reports the offending field and byte range and leaves the next link
available.

These links describe a graph. Repeating a parent can place a single child
link many times. Direct iteration does not follow descendants, resolve transforms,
diagnose cycles or validate the referenced product contents.

## Product paths

`Document::product_graph()` checks the explicit relationships as a directed
graph. It requires every direct usage to resolve and checks for cycles even in
components without roots. Inspect `assembly_uses()` for partial results when
the graph fails. Other relationship families are outside this projection.

`roots()` includes isolated simple product definitions. `occurrence_count()`
counts every root and every repeated descendant once per path, without
expanding paths. An overflow returns `None`. `occurrences(limit)` rejects
overflow or an excessive total before emitting any results. Otherwise it
walks in preorder, with roots and siblings in file order. Each parent index
points to an earlier occurrence. Indexing a different traversal or document
with it is invalid.

A graph keeps one entry per definition and use. Counting and traversing use
explicit stacks. Traversal takes scratch space proportional to nesting depth.
Product paths describe structure independently of coordinate frames.

## Rigid placements

`ProductGraph::placements(limit)` returns the same preorder with the source
shape representation, its length scale and a rigid matrix per occurrence.
Convert raw local coordinates to metres once with `metres_per_unit`, then
apply `world.transform_point`. Each root has an identity placement in its
own space. A file containing several independent roots does not establish
an alignment between them.

This pass accepts one `SHAPE_REPRESENTATION` or
`ADVANCED_BREP_SHAPE_REPRESENTATION` per simple product definition and one
explicit context-dependent transformation per usage. Each representation
must declare a single length unit. The reader accepts metres, millimetres
and up to 16 nested conversion factors ending in either unit. For example,
an inch can be defined as 25.4 millimetres. The numeric definition determines
the scale regardless of the unit name. Each conversion requires length
dimensions and a finite positive length measure.

Both frames
of an `ITEM_DEFINED_TRANSFORMATION` must be explicit `AXIS2_PLACEMENT_3D`
items of the corresponding child and parent representations, in that order.
The child frame is inverted before applying the parent frame. Both origins
use their respective representation units.

The reader normalizes Z and projects the reference direction onto the
perpendicular plane. It rejects zero, non-finite or numerically unstable
directions, including normalized pairs whose cross product has length at
most 1e-12. Missing axes, alternate representation choices, other unit
systems and reversed relationship layouts require separate support.

Placement failure leaves the structural traversal available. A successful
placement resolves frames only. It does not construct or validate a solid.

## Declared length uncertainty

`Entity::length_uncertainty()` is an optional query on either shape
representation above. It returns the declared magnitude in metres together
with the source context, measure and unit entities. The measure may use a
different length unit from the coordinates. Both use the same conversion rules.

`Ok(None)` means the representation context declares no length uncertainty.
An invalid declaration or several competing lengths return a `DataError`.
Existing callers need no changes. Geometry checks continue to use the
caller's gap policy regardless of the file's declaration.

## Linked geometry

**Migration.** Direct solid items in a plain `SHAPE_REPRESENTATION` now use
the same context and membership checks as those in an advanced B-rep.
Callers filtering by representation type can use `Entity::shape_items`
on both kinds. A frame alone does not imply an attached solid.

Some writers keep attachment frames on `SHAPE_REPRESENTATION` and put
the solids in a separate advanced B-rep. Build `let links = doc.shape_links()?;`
once. For each placed part, use
`let geometry = links.geometry(part.representation)?;` for item enumeration
and solid import. Keep the original representation for the placement.
This also works for direct representations without changing existing callers.

Only a single untransformed link between an axis-only representation and
an advanced B-rep in the same context is supported. Multiple different
targets remain ambiguous. Neither an ambiguous choice nor a bad link
prevents inspecting the product graph separately.

## Surface colors

Use `Document::surface_colors()` once per file. For each placed part, iterate
`geometry.shape_items()?` and look up the color of a solid with
`colors.get(item.number(), part.occurrence.usage.map(|u| u.number()))`.
A direct usage override wins over a default on the same item. Reusing a
subassembly repeats its child usage styles. Face styles are separately
addressable by face number. The caller decides how to combine them.

The supported chain is a single two-sided surface fill with a draughting
color name or RGB triple. An overriding styled item must reference the same
target as its base style and identify a direct usage through a shape
representation. Identical assignments retain all their sources through
`assignments()`. Conflicting colors, missing context and unsupported fills
fail this pass independently of placement. Colors are display data. No
physical material, color space or inheritance through ancestors is inferred.

## Native convex solids

The optional `analytic` feature adds `representation.convex_solid(item_id, &policy)`
for a direct `MANIFOLD_SOLID_BREP` in an advanced B-rep representation.
Cache each result by representation and solid number. Every occurrence can
reuse its body with the corresponding `world` transform. Body coordinates,
chart lengths and policy tolerances are in metres. Volume is in cubic metres.
No second unit conversion is needed.

This first subset requires one convex closed shell. Each plane must have
one polygonal loop on straight edges. The reader uses vertex and edge
identities, preserves face and edge numbers in the native roles, and keeps
vertex numbers in native order. It combines bound orientation and edge use
direction independently of the supporting plane sense. It parameterizes
lines by length along the directed edge. Direct 3D lines use projected
trims. For a surface curve the two explicit planar parameter lines are
checked against the shared edge in each face's chart.

The caller supplies an `exedra_analytic::validation::BoundaryValidationPolicy`.
The reader checks the coedge budget before allocating each loop. Native
validation checks support gaps, continuous trims, incidence, winding and
convexity. An error identifies the source item or a more specific offending
entity. Refusal can mean an unsupported representation or exhausted work
budget. No geometry is healed, and file uncertainty never silently relaxes
the caller's limits.

## Curved boundaries

With `analytic`, use `representation.boundary(item_id, &policy)` for a
single closed shell that can include cylinders, cones, spherical caps,
ring tori, [full spline patches](#b-spline-surfaces) and holes on planes or cylindrical walls. Check
`report.all_trims_checked()` before relying on face arrangements. For each
unsupported entry in `report.face_trims`, the face at the same index carries
the STEP number in its role. A rounded outer outline can have full elliptic holes when the whole-curve
bounds prove separation. Mixed inner loops can still have unknown arrangements. Even a fully checked set of
faces leaves global self-intersection and outward orientation unproved.

**Migration.** Existing `boundary` callers still get the first error.
For diagnostics, `representation.inspect_boundary(item_id, &policy)`
retains locally admitted geometry even when the shell is open. Check
`status()` for the STEP single-shell result. Iterate `violations()` for
source entity numbers paired with native errors, and pair
`body.faces()` with `report.face_trims` to locate unsupported arrangements.
A reader or budget error stops inspection of that solid. It does not
establish that the source geometry is invalid. See the
[analytic validation scope](../exedra_analytic/docs/adr-0001-analytic-head-scope.md).

When an open chart prevents admission, use
`representation.visit_trim_gaps(item_id, &policy, visit)` to inspect all
open joins on reconstructed trim loops. Each callback identifies the source
face and edge roles, the zero-based loop and incoming coedge, the chart
endpoints and their separation in metres when evaluable. Discard partial
results on error. This optional second reconstruction leaves the original
refusal intact. Existing callers need no changes.

Direct circles and ellipses use increasing angular intervals along the edge
sense, including major arcs. Only a repeated vertex identity denotes a full
turn. Split circular arcs now share a basis derived from the directed normal.
Use the edge's stored interval when evaluating it. Its start can be negative
so arcs with opposite axes share angles by exact negation. On a plane,
concentric arcs with the same directed basis can use the midpoint of the
smallest and largest radii for their inferred trims. Every arc must meet
the model gap over its entire interval. The original 3D radii, edge uses
and angle intervals remain distinct.

For inferred planar loops mixing arcs, lines and clamped splines, the
reader can place shared corners on a common binary grid when the residual
is at arithmetic precision. It preserves interior spline controls, weights
and knots. The whole candidate must meet the model gap on every edge.
This leaves authored parameter curves and the 3D geometry unchanged.

Ellipses retain the authored major axis. On an oblique cylindrical section
the height varies sinusoidally with angle. A single polynomial Bézier span
can represent the corresponding cylinder chart. When its angular controls
are strictly monotone over less than a turn, the reader can restrict it to
the two edge vertices. It preserves the original controls and knots and
checks the lifted curve over the entire selected interval. Cylinder charts
use radians around the axis and metres along it.

**Migration.** An overlong chart can now produce a proper subinterval.
Use the trim range for evaluation, even on a single span. Chart closure
and the model gap still apply independently.
Conical walls require a positive reference radius and a semi-angle strictly
between zero and π/2 in SI radians. Direct circles and straight generators
map to angle and axial height. Explicit cone pcurves remain unsupported because
their second parameter can measure slant distance.
A periodic wall can use one seam edge twice at distinct chart positions.

For an oblique circle on a sphere or an ellipse on a cone, the reader can
infer a piecewise linear trim with up to 4096 segments. The edge stays
analytic. The reader first reserves three quarters of the gap allowance
for other errors and can retry with the full source allowance. The
[kernel checks each span](../exedra_analytic/docs/adr-0001-analytic-head-scope.md#oblique-sections-in-angular-charts)
and counts the retained segments toward the arrangement budget.

For a run of circular arcs on a cone or cylinder, or oblique elliptical
sections on a cylinder, adjacent inferred trims can share a corner by
translation in the unwrapped chart. Each translation must pass the
full edge correspondence check. Authored trims are left alone.

Where a projected spline meets a circular arc on a cone or cylinder,
the inferred chart segment can follow the projected endpoints. This
can introduce a small height change in the chart. The full segment
must still agree with the original circle within the model gap. The
reader preserves both source edges and the unwrapped angular branch.
If the other end meets a straight generator, the parallel can instead
take the spline height at both ends. The inferred circle and generator
must both pass full correspondence before their shared corner moves.
This preserves a level return for the [rim check](../exedra_analytic/README.md#projected-spline-rims).

An inferred cylinder line can meet either kind of projected spline.
Where two angularly ordered splines on a cylinder or cone disagree at
a shared junction, the reader can project a clamped chart copy through
the common vertex. The [rim projection](../exedra_analytic/README.md#projected-spline-rims)
charges the displacement and the radial error together. Reprojection
consumes the same spline work budget. When only one clamped spline
is angularly ordered, its chart copy can instead follow the endpoint
of the other projection. Authored parameter curves and
the original 3D edges are unchanged.

A cylinder or truncated cone can also supply two independent bounds, each
a single closed circle. When their vertices share a generator, the reader
adds that generator once and traverses it in both directions. This costs
two additional coedges. The bounds can occur in either order. The reader
checks both windings, any explicit parameter curves and the full rim
correspondence. When both rim charts are inferred, the starts may lie on
different generators. The reader splits the upper circle at the lower
generator and partitions the trim on each incident face. Each affected
loop costs one more coedge. The original vertices stay in place. A second
independent cut on the same edge is unsupported.

A pointed cone can instead supply one full circle and an optional
`VERTEX_LOOP`. An explicit vertex must agree with the cone apex within
the gap allowance. When the loop is absent, the reader computes the apex
from the support. The tip consumes one collapsed coedge in addition
to the two seam uses. It has one physical vertex and no curve.

On a sphere, one complete parallel bounds a cap. The rim traversal and
face sense select the pole, so either side of the same circle can be kept.
An optional vertex loop must agree with that pole. Two parallels on the
same sphere can bound a zone with the same rim splitting rules. The reader
uses a great-circle arc as the seam and checks the full trim correspondence.
For inferred trims the first circle supplies the polar axis and longitude
origin, even when the file uses a transverse axis. The sphere keeps its
center and radius. A spherical sector can also have
two authored linear spline meridians meeting at a pole and a straight
chart line on a parallel. The two distinct pole longitudes become the
ends of one collapsed edge.

When an explicit meridian goes from a full circular rim to a pole and
back, the reader retains the meridian and restores only the collapsed
side. This costs one extra coedge on the cap. Both seam uses must agree
with the original spatial edge over their entire spans.

A pair of pole-to-pole meridians bounds a spherical lune. Traversal and
face sense select which angular interval to keep, including intervals
larger than half a turn. Two opposite uses of the same meridian instead
bound a complete sphere. The reader retains both uses and inserts one
collapsed coedge at each pole. All spatial edges retain their source IDs.

A sphere bounded solely by a `VERTEX_LOOP` uses that vertex as its south
pole. The reader generates the opposite pole and a shared meridian. The
two collapsed edges and both seam uses consume four coedges in total.
The original vertex must agree with the sphere within the gap allowance.

**Migration.** Explicit edges and vertices retain their STEP numbers.
For a split rim, group both arc records by their shared `EDGE_CURVE`
number. The generated seam endpoint also uses that number in
`vertex_sources`. Previously these offset rims could fail import.
A generated seam, collapsed edge or implicit pole carries the number of
the owning `ADVANCED_FACE`. Use `Boundary::inferred_seams()` to identify
generated seams and `Edge::is_collapsed()` to identify a pole.

A cylindrical wall with holes needs an explicit multi-edge
`FACE_OUTER_BOUND`. Each hole must fit strictly inside the outer angular
interval on a unique copy. The reader moves its entire chart by whole
turns and retains the source curves, orientation and loop IDs. Two
single-circle bounds still describe a band. Inspect the [kernel's
arrangement checks](../exedra_analytic/README.md)
before using the face. A reconstructed chart can still have unresolved
seam contacts, separation or nesting.

Planar faces with holes require one explicit outer bound, except when all
loops consist of straight segments and circular or elliptic arcs and
winding identifies exactly one outer loop. The signed area includes each
arc sector. The native checks for intersections and nesting still apply.
The reader preserves separate edges, including complementary half turns.
When a loop has no authored pcurves, a line meeting a circle uses the arc
endpoint in the plane. On a cylinder or cone, the generator supplies the
angle and the circle supplies the height. This handles separately rounded
STEP coordinates. The 3D edges and vertices stay unchanged. The caller’s
gap limit applies to the full derived trims, and chart closure remains strict.

A surface curve may pair a planar circle with a horizontal line on a cylinder.
Explicit cylinder charts require SI radians. The reader checks both axial
lines of a seam curve against the shared edge. Their angles must differ by
one turn within 1e-12 radians to allow decimal serialization, and each
line must independently meet the caller's model-space gap limit. The native
chart uses adjacent periodic copies derived from loop traversal.

For callers matching `SolidError` exhaustively, handle the new
`SolidError::Boundary { source, error }` case for local validation failures.
The stricter `convex_solid` still requires a convex planar certificate.


### Toroidal faces

A ring torus requires finite radii with `major > minor > 0`. The reader
accepts a single loop of parallels, meridians and direct 3D splines.
Spline projections can reverse in either angle. Both direction ranges
must fit in continuous charts narrower than one turn. At a projected
join the reader can adjust a circle's chart endpoint only after checking
the entire arc against the requested model-space tolerance. Both chart coordinates are periodic in radians. The reader
unwraps each along loop traversal. A full torus can repeat two different
seam edges in the same face, once per direction. The repeated uses share
the original edge and vertices.

A single `VERTEX_LOOP` on a ring torus can also identify the whole
surface. Its vertex anchors the parallel and meridian cuts. The reader
keeps that vertex and checks its support gap. Both inferred seam edges
carry the source face number and use four coedges in total. Their two
uses have distinct parameter lines on opposite sides of the chart.

When two clamped splines meet opposite uses of the same meridian,
inferred projections can take their shared endpoint from that circle.
The reader checks both projections before replacing either. Each
changed projection pays for endpoint movement and the residual over
the full spline. The [kernel](../exedra_analytic/README.md#projected-spline-rims)
still requires a single turn, ordered rims and clearance between them
to certify a periodic band. Saving a body with these adjusted projections
requires a [version 5 reader](../exedra_scene/README.md#projected-rim-compatibility).

Explicit parameter lines require a radian context. Each line must run in
the direction of the 3D circle. The reader checks both copies of a seam
against the entire edge and requires a separation of one turn within
1e-12 radians. It derives the joined chart from the 3D circles so rounded
decimal periods do not accumulate. Native validation checks the resulting
trims again. This leaves the source curves unchanged. Horn and spindle
tori, oblique sections and general surface intersections remain unsupported.

## B-spline surfaces

With `analytic`, call `entity.spline_surface()?` on a
`B_SPLINE_SURFACE_WITH_KNOTS` to inspect its untrimmed geometry. Both
simple polynomial records and complex records with optional rational
weights retain the original coordinates and knot domains. The outer rows
run along U. Each row runs along V. A weight grid must match the control
grid exactly. The reader checks row lengths before reserving the flat net.

Use `surface.evaluate([u, v])` for a position and `surface.evaluation([u, v])`
for the position and derivatives through order two. A pole may have
dependent partials. Descriptive closure flags do not certify a shared seam.

A `SURFACE_OF_REVOLUTION` with an explicit axis and a B-spline profile
can also supply a full spline strip. The reader builds four rational
quarter turns around the directed axis. V keeps the profile's parameters.
U agrees with radians at quarter turns and varies nonlinearly between
them. Only direct spatial edges are supported. The same seam edge may
occur twice in opposite directions, alternating with the two closed
rims. Both copies and both complete rim curves must pass correspondence.
Callers that inspect a face can use `spline_face` for this form. The
`spline_surface` query still reads explicit control nets only.

On an `ADVANCED_FACE`, call `entity.spline_face(&policy)` to check a
rectangle or strip. Set `policy.max_gap` in **source length units**.
A loop of four or more edges can follow the clamped knot rectangle
or use two opposite rails joined by transverse cuts. Each side can
follow several consecutive source edges.

For a strip, the support retains its full domain. Each junction must lie
on the natural boundary. The cuts can include lines and B-splines and
must progress across the chart in disjoint bands. See the
[native boundary contract](../exedra_analytic/README.md) for limits.
The reader follows edge references even when a corner is absent, so a
malformed edge can now be reported before a layout failure.

When the supporting surface extends beyond the loop, the reader tries
to recover a smaller rectangle. It projects the nearest loop vertex
from each support corner. Both ends must indicate an inward cut before
a side moves. If a proposed cut leaves a knot fragment at floating-point
resolution, the reader tries the neighboring knot to avoid losing the
tangent to rounding. The rectangle must improve the worst corner gap
and pass the same whole-edge checks as the full support. This bounded
search can miss a valid rectangle on a folded or highly extended surface.

**Migration.** `face.surface` now describes the checked patch. Its knot
coordinates retain their source values, but its domain, controls and
weights can differ from the original. To read the full net, call
`spline_surface()` on the supporting surface entity.

A three-edge loop can omit one side if all its controls coincide exactly
and its neighbors share a vertex there. The neighbors may cut across the
patch to a partial opposite rail. The pole occupies a side in the report
without adding an edge or a vertex to the source tables. See the
[native strip checks](../exedra_analytic/docs/adr-0001-analytic-head-scope.md#transverse-cuts-on-spline-patches).
For two closed rims the opposite seam curves must agree. For one closed
rim the remaining side must also collapse to a pole. The reader checks
direct 3D B-splines, lines and sub-turn circular or elliptical arcs.
This four-side inspection excludes explicit parameter curves and interior loops.

`face.boundary.sides` lists the four sides starting at V minimum, then
U maximum, V maximum and U minimum. For an edge use `co`, look up
`face.edges[co.edge.index()].role` for the source edge number and
`face.vertex_sources` for source vertex numbers. When migrating from
the single-edge preview, also handle `SplineSide::Split(spans)`. Each
`span.coedge` uses the same edge table. The two `span.parameters` give
the varying knot coordinate at the start and end of the oriented use.
A partial rail may have a single span. Handle `SplineSide::Graph(traces)`
by following each `trace.coedge` and its directed fraction-to-UV samples.
The boundary report distinguishes `TrimProof::SplineStrip` from a full
rectangle.

To inspect the interior independently, call
`face.surface.regularity(&mut scratch, admit)` with an
`exedra_curves::enclosure::EnclosureScratch` sized for the larger order.
The result identifies exactly collapsed sides or a region where local
regularity could not be established. Tolerance-based boundary agreement
alone does not establish that a side is an exact pole.

For a closed shell, call `representation.boundary(item_id, &policy)`
with the gap in **metres**. This scales the controls and shared edges
once, preserving knot units, weights and source IDs. It checks both the
spline boundary and local regularity and requires exact pole collapse.
A regular patch can also have projected interior cuts and holes. For
multiple bounds with a multi-edge exterior, supply a `FACE_OUTER_BOUND`.
The reader orders it before the holes and retains the full support.
The [kernel](../exedra_analytic/README.md) checks the projected paths
and reports `TrimProof::Polygon` for a checked arrangement.
`BoundaryValidationPolicy::max_source_work` applies independently to
initial body construction and subsequent boundary checks. For existing
explicit policy literals add `max_source_work: 1_000_000` to retain the
default. A cumulative limit produces `SolidError::Geometry` with the
STEP face ID and `BodyError::SourceBudget`. The standalone four-side
query uses `max_pair_tests` as before.
The reader charges the control count times the sum of squared orders
against the same spline decoding budget as the edges.

**Migration.** A successful import can now include `Surface::Spline`.
Its implicit boundaries have no `LoopTrims` entries. Use loop IDs for
lookup and inspect `report.face_trims` for each face, including neighboring
planar caps. A `TrimProof::SplineRectangle` applies only to that patch.
`Body::realize` now accepts spline rectangles and strips bounded by explicit edges,
including split sides. Imported faces retain source entity numbers in
`body.faces()[id.index()].role` for each native face ID in `mesh_faces`.
Check mesh accuracy and trim validation separately. Realization still refuses
implicit spline seams and collapsed sides. Mass properties still refuse
spline faces.

## B-spline curves

With the `analytic` feature, call `entity.spline_curve::<3>()` on a
`B_SPLINE_CURVE_WITH_KNOTS` to read its control points in **source units**.
Use `::<2>()` for parameter-space curves. The returned native curve owns its
data and exposes `domain()`, `knots()`, `points()`, `weights()` and
`view().evaluate(t)`. Keep the entity number for correspondence. A standalone
curve has no representation context or edge orientation. This additive
operation requires no changes to existing callers.

Simple and complex records retain their knot values and multiplicities.
A rational component requires one positive weight per point. The reader
bounds knot expansion by the control count plus the order and applies
the native numeric limits. Descriptive flags do not certify closure,
simplicity, periodicity or any particular conic form. Reading a curve by
itself leaves surface and edge checks to the caller.

**Migration for closed edges.** A direct closed B-spline edge can start
at a vertex inside the source knot domain. If the original start misses
the vertex, the reader looks for a single run of candidate spans with
strictly ordered controls along a common coordinate. It uses a bounded
closest-point search and [moves the seam](../exedra_curves/README.md)
only on a clamped curve with identical endpoint controls and weights.
The edge retains its source ID and traversal. Use the reconstructed edge
interval for evaluation. Zero denotes the old seam after a move.
The standalone curve and edges with authored parameter curves keep their
original seam. The search charges the control count plus 64 splits,
multiplied by order squared, against the reader's spline budget.

For a planar circle or ellipse the chart can encode a full turn as equal-angle
rational quadratic spans. The reader checks the span joins, every control
and relative weight, and the traversal direction against the projected
edge within the remaining correspondence budget. It uses the edge's
angular interval for the resulting trim. This
preserves the selected arc without assuming rational parameters are angles.

For a planar face, `boundary` can retain a whole spline as a shared 3D
edge. The edge and projected controls are in metres. For an edge opposite
to the authored curve, the reader reverses the controls and weights and
uses the parameter `-t` on the reflected knot domain. Coedge traversal
remains independent. An explicit planar spline pcurve on a spline edge must
have matching knots, weights and domain. The body compares the entire curves.

A planar straight edge can also carry a two-control, degree-one spline
pcurve with constant weights. The projected endpoints select a subinterval
of the finite chart segment in the authored direction. The ordinary
correspondence and closure checks still apply to the selected line.

When all the trims of a planar loop are inferred, lines take their
corners from adjacent conics and splines. Two independently rounded
conics can share a corner by translating one projected arc if its
opposite end meets a line. Within an arc chain, a rotation and uniform
scale about the far endpoint can close a gap smaller than the chord.
If an all-arc loop still has arithmetic-scale discrepancies between
independently centered conics, the reader can express each projected arc
about its mid-angle and solve for both shared corners on a common binary
grid. This may change the projected basis and angular interval by small
amounts. It keeps the original projections from the first pass unless
every corner evaluates identically on both incident arcs and every
adjusted arc passes the whole-curve correspondence bound. A shared
corner alone does not establish a simple outline.
Projected splines initially use shared vertex coordinates at clamped
ends. If an inferred conic cannot reach such an endpoint within the
gap, the reader can instead move the projected endpoint control to
the conic. This consumes spline work and preserves interior controls,
weights and knots.
All of these operations leave the spatial edges unchanged.
The complete adjusted trims must still meet the caller's geometry
tolerance and pass the independent closure check. Explicit parameter
curves never receive this adjustment.

On cylinders and cones, a direct 3D spline can run along a generator.
The reader chooses the unwrapped angle separately for each occurrence,
projects the control heights and checks the full curve at the caller's
geometry tolerance. Shared seams keep their original traversal speed and
two distinct parameter copies.

A direct spline that travels around the support can also use a projected
rim when its angle is provably monotone over the full source interval.
If that proof fails, a local cylinder or cone projection can still
preserve a reversal or tangency when the XY bounds exclude the axis.
This alone gives no assurance that the loop is simple.
A spline can return to its starting ray at another height if both
parameter halves admit unambiguous sweeps shorter than a revolution.
The [projection contract](../exedra_analytic/README.md#projected-spline-rims)
preserves the original edge and checks the face domain separately.
The reader selects a continuous chart copy before joining neighboring
trims. Check `report.face_trims` separately for the arrangement result.
Cylindrical bands can include such rims when their full height bounds
establish separation. Cylinders also accept explicit spline pcurves
with the same knots, weights and parameter interval as the spatial spline.
Only the axial coordinate is scaled to metres. Unbounded axial and circumferential
lines can meet at their chart intersection. A clamped spline with strictly
ordered controls along one coordinate can also select part of a generator
or a circular rim. Drift in the other coordinate counts against the gap. Explicit spline pcurves
on cones remain unsupported. Callers matching native trims must handle the new
`TrimCurve::ProjectedRim` variant.

The reader budgets spline work separately against `max_pair_tests`, charging
control count times order squared for each 3D curve and each retained trim.
The endpoint vertices must fit the full curve. Interior endpoint inversion
and arbitrary spline edges on other curved surfaces remain unsupported. Inspect
`face_trims` for arrangement coverage even if correspondence succeeds.
