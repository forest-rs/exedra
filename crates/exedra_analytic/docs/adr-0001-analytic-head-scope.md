# ADR-0001: Analytic Head Scope

- Status: Accepted
- Date: 2026-03-16, revised 2026-11-29
- Owners: Exedra analytic maintainers

## Context

The workspace uses a multi-domain geometry architecture: each head retains its
own representation and converts to `exedra_mesh` only at an explicit seam. The
analytic head began as a planar topology spike (planar faces, line coedges,
rectangular openings, no curved edges, no Booleans) so that the second
canonical domain could earn its existence without dragging in full CAD scope.

It has since grown into the retained exact representation behind native
compilation (`exedra_compile`), the native scene archive (`exedra_scene`) and
STEP export (`exedra_step`). This record states the scope that growth is held
to.

## Decision

`exedra_analytic` retains exact boundary bodies and offers specialized,
certified operations on them. It is not a general B-rep kernel.

- **Geometry.** Checked f64 curves (line, circle, ellipse, NURBS) and
  surfaces (plane, cylinder, regular cone, sphere, ring torus, and ruled
  patches between two bounded curve spans), with explicit apex and pole
  handling.
- **Topology.** `Body` owns vertices, bounded edges, oriented coedges, loops
  and faces independently of construction history, with optional per-coedge
  parameter trims. Validation checks incidence, support agreement, trims and
  boundary topology; it does not certify global self-intersection.
- **Constructors.** Specialized builders rather than general modeling:
  extrusions of line, arc and rational Bezier profiles (Bezier walls are exact
  ruled surfaces) with pockets, axial finishes and through bores; line/arc
  revolutions, sweeps and ruled lofts; and the planar `AnalyticShell`.
- **Bounded Booleans and edits.** Exact arrangement Booleans of axis-aligned
  rectilinear solids, plane clips of strictly convex planar solids,
  through-cylinder and stepped-bore machining, and ruled-face splits. Each
  operation states its admissible inputs and refuses everything else with a
  typed error. For rectilinear faces report the first failed predicate
  with its operand, local identities and conflicting coordinates when
  applicable. Changing body-validation tolerance cannot relax exact
  arrangement membership. No implicit healing is performed.
- **Realization.** Explicit, deterministic conversion into `exedra_mesh::Mesh`
  with source correspondence and error reports. Meshes are never converted
  back into analytic state.

Not in scope: freeform NURBS surfaces, general surface-surface intersection,
general solid Booleans, 3D blends and fillets, shelling or offset solids, and
STEP import. These remain long-horizon direction, to be admitted only as
certified, bounded capabilities in the same style.

An extrusion owns the correspondence between its profile corners and
full-length seams. The segment ending at the corner identifies the seam
on the outer loop or a hole. Selection checks the current profile indices
and leaves treatment eligibility to the finish operation. A rebuilt
extrusion has its own segment and edge indices.

Boundary inspection shares admission, topology and arrangement checks with
fail-fast validation. It collects independent violations in traversal order.
A proof outside the kernel's current scope is unverified. Work refusal stops
the inspection. Neither a closed shell nor local face proofs alone certify
material orientation or global non-intersection. Format adapters own source
identity and any stronger requirements on shell count.

For rectilinear boundaries the kernel can establish shell ownership across
one bounded arrangement. A closed shell alone cannot distinguish a separate
solid from a cavity. Every patch of a shell must separate the same material
component and empty region. Each component has one shell facing the exterior
and each bounded empty region has one enclosing shell. This rules out islands
inside cavities. The single-solid contract additionally requires exactly one
component. Both paths preserve native face IDs for exchange.

The native face index belongs with support bounds. Its leaves also enclose
the incident curves and vertices so modelling gaps cannot hide a shared
feature. A bounded search streams distinct candidate IDs, including adjacent
faces. The index owns no topology or tessellation. Classification of trimmed
intersections and interpretation of adjacency remain with the caller.

The first pair classifier works on strictly convex native polygons. It
distinguishes common topological identities from coincident positions.
Exact signs determine whether two plane sections share interior length,
without constructing a rounded intersection point. Model-gap admission
cannot turn a warped face into a planar polygon. This query is additive
and leaves local validation unchanged.

Keep bounded curved contacts separate from exact vertex predicates.
A support intersection alone says nothing about which portion survives
trimming. Compare transverse plane sections to the two full-period cylinder
rim functions in native coordinates, preserving exact constant heights at
domain limits. Require edge identity for shared rims and full trim clearance
before using point containment. An inconclusive test leaves the pair
unresolved. Local validation and mesh realization remain independent.

Require exact parallelism before reducing two full cylinder bands to a
transverse distance and axial intervals. A near-parallel axis can drift
across a long wall. Outer intervals can rule out contact, while only a
common inner interval guarantees that both rulings survive oblique trims.

Use the same bounds for rectangular cylinder sectors only where the
conclusion survives restriction to an angular subinterval. Disjoint
supports remain disjoint and a complete plane cut restricts to an arc.
An intersection between parallel cylinders can disappear entirely.
Shared arcs still require local arrangement proofs on both faces.

For parallel cylinders, a certified chart bounds every trimmed subset,
even when a split seam prevents extracting a two-rim band. Project either
angular interval against the other axis. Include the endpoints and retain
each radial extremum unless its direction is strictly outside the arc.
This test can only establish separation. Keep the stronger band requirements
for crossings and shared rims.

A convex disk enclosing a certified outer loop contains its planar face,
regardless of the holes. Reuse the angular distance bound to exclude a
cylinder whose transverse projection misses that disk. This one-sided
test also applies to spline outlines without requiring a general curve
intersection routine. Leave positive contact decisions to the section
and trim checks.

## Consequences

Positive:
- exact geometry survives to compilation, queries and STEP export instead of
  being approximated by the first mesh;
- every supported operation has a stated domain and a typed refusal outside it,
  so callers can tell an unsupported case from a failed one;
- `exedra_mesh` remains the polygon head.

Tradeoffs:
- coverage grows one certified family at a time, so many CAD workflows are
  still impossible;
- conservative certificates may refuse valid inputs;
- realized faces map one-to-many onto mesh faces, so analytic-face provenance
  is carried as correspondence rather than identity.

## Angular correspondence across a complete turn

A spline can return to the same radial direction at a different height.
If a single angular reference is ambiguous, certify the two halves of
the active parameter range against the same source and work budget.
Both must advance in the same direction by strictly less than one turn,
with room for endpoint arithmetic. Accumulate their integer period shifts
and use the corresponding half's center to unwrap each evaluation.
This preserves the spatial edge, knot vector and traversal speed. Keep
the independent face-domain and arrangement checks in force.

## Bounded sections

A supporting intersection supplies a common spatial and chart parameter.
The query layer orders boundary events from both trimmed faces before
constructing spans. Native feature IDs distinguish a shared boundary from
coincident geometry. Validation consumes the complete span set, so finding
one shared edge cannot conceal another intersection. Ambiguous order,
missing local evidence and unsupported curves remain inconclusive. The
planar query borrows its result from reusable scratch and never splits or
heals the body.

When both spline endpoints meet the section line, a single control
hull would include the chord. Bound the two ends separately. For a
clamped spline of degree at least two, the far endpoint basis function
on each half of the domain is bounded by half the sum of all interior
basis functions. Include the rational weight ratio and reject overlapping
endpoint intervals. The winding sweep receives two opposite events.

Planar arrangement failures keep the distinction between a proved crossing
and inconclusive separation. The underlying curve profile validator can
isolate an interior root on the original polynomial pair after an inconclusive
hull comparison. Only positive crossing evidence changes the diagnostic.

A completed planar sweep establishes isolated vertex contact only when
every common span is a point with the same native vertex on both faces.
Keep a single site distinct from several. A point against the other
face's interior or coincident coordinates with distinct identities
cannot establish either result.

When several vertices are shared and the sweep is inconclusive, one
planar face can confine the entire section. From any common point, a ray
in the face transverse to the section reaches the outer boundary at the
same along-line coordinate. Bound that coordinate on all portions of
the outline in the chosen half-plane. Every such interval must project
within the model gap of a common vertex, including the displacement
between that vertex and the section line. This produces no spans.

Spherical and toroidal patches can extend beyond the convex hull of
their outlines. Restrict their clearance test to the complete parameter
rectangle. At a fixed meridian angle the projection is affine in the
projected radial direction. Bound that direction over azimuth and
evaluate both endpoints over the full meridian interval, including
interior extrema. This keeps the major and minor radius terms correlated.

A spline patch can also extend beyond every boundary curve. Use the
convex hull of the complete control net, including interior controls.
Positive rational weights keep all points inside this hull, even after
trimming. Directions derived from corner chords are proposals only.
Use the same nets for the signed displacement bounds at shared vertices
and straight edges. Only the identity of a shared feature comes from
the spline outline. Charge for both nets and any boundary scans before
inspecting either face.

For bounded ruled faces, a convex bound on every lifted boundary curve
extends to every interior point via segments of the rulings. For a
single shared vertex, take displacements from it with opposite signs
on the two faces. Seek a direction n and a common positive k for which
`n·d >= k (|d| - gap)` holds for every signed displacement d. At an
intersection the projections cancel, bounding the distance by the gap.
A spherical cap search proposes n. Only outward bounds on all controls
and correspondence errors establish the inequality. Charge for the
boundary uses and spline controls even if a cheaper test succeeds.

The same inequality applies to distance from a bounded segment because
that distance is convex. Keep one common anchor for the signed projections.
A direction perpendicular to the line is a search heuristic. The final
check uses the original three-dimensional offsets and measures to points
on the finite segment, so rounding the search or projection cannot admit
an overrun.

For unrelated faces, test the differences of opposite outline points.
The minimum projection of those differences is the minimum on one
outline minus the maximum on the other. This avoids a quadratic search
over pairs of controls. Require the full clearance margin in addition
to the error on both boundaries.

When two planes share a native segment, validation can sometimes bound
the complete contact without ordering the section events. Project both
faces along the intersection direction. Either face may limit either end.
Account for the segment's residual against both planes and the angle
between them before spending any remaining gap on endpoint overrun.
A trim can project past the end away from the other plane. Restrict the
bound to the section by adding a multiple of signed height above the
other plane. Choose one multiplier per control hull that satisfies all
its controls. This leaves every point on the section unchanged. The
extremes of a bounded planar face along that line occur on its outline.
Use this only after an inconclusive sweep. A completed sweep retains
precedence, and only the sweep can supply construction spans.

For a plane against a sphere, a shared parallel must cover the full
longitude range of the bounded face. The chord joining that parallel
to any other point at equal longitude is parallel to the meridian
tangent at their mean latitude. Enclose its projection on the plane
normal over both angular ranges. If zero is possible the test cannot
exclude a second intersection. For a cone ending at its apex, the
generator argument still holds by continuity. The test at fixed
height continues to require a positive radius at both ends.

For planes against circular walls a common edge is a candidate for the
whole section only when it covers a wall coordinate over the possible
intersection. Bound the reachable heights by the plane's axial extent
and, for cones, the radial reach of each slice. At fixed azimuth
all displacements follow generators. At fixed height all displacements
follow circle chords. A positive lower bound on the normal projection of
those directions converts edge disagreement to a distance bound over the
entire chart. The reciprocal normal component for unit directions bounds
both the oblique projection of the wall error onto the plane and the
travel needed to bring the native edge to that plane. This also excludes
a second distant intersection branch.
Preparation retains only successful matches by native face pair.

A trace need only span the angles that can meet the plane. Project both
limiting arcs of each uncovered sector onto the plane normal. Strict
separation on the same side beyond the combined edge and trim errors
excludes the whole sector by affinity in height. Charge any angular
allowance at either end as travel at maximum radius, including rounding,
before accepting the generator bound.
This also works for a spline ending at a tangent to a limiting circle
where projection along horizontal chords is ill-conditioned.

A slanted wall can extend well beyond its rim away from the cut. For
one closed chart spanning less than a turn, bound the possible angles
on the wall outline at every height the plane can reach. Include the
rim endpoints and the combined discrepancy in the height strip. A
strict bound on axial rise per radian limits angular travel from either
end of a flank. If the pitch interval contains zero, retain the entire
angular range of that flank in case it returns to the cut.

To bound angular coverage of a circular rim, project the outer planar
loop onto the signed radial planes through both ends. Include interior
extrema of elliptic trims. Convert the possible overrun into chord
travel at the trace radius. If an uncovered interval reaches the opposite
ray, divide the complementary arc at its midpoint. Both endpoint bounds
are then required, including the end across the seam. Each half stays
short of a half turn for a nonzero trace.

For separation, a candidate wall normal must separate
the entire bounded wall from the entire outer loop with clearance.

For a cone meeting a cylinder, a cone chord admits a plane through the
two points whose local normal has axial component equal to the negative
cone slope and radial component of length at most one. Bound oblique
projection along the cylinder generator over all such normals. This
requires a strictly positive lower bound on the normal component and
a common trace spanning the cylinder in angle.

Closed transverse sections use the same span and site representation as
line sections. Order transverse events cyclically, check uncertainty
across the seam, establish membership in one clear interval and require
each face to return to its initial state. An interval wrapping through
zero stays intact. Coincident boundary evidence is checked separately
from transverse roots.

Use cone azimuth for plane sections of a regular cone. Clearing the
generator equation gives a common harmonic divisor for both plane
coordinates and cone height. The radius numerator is constant. Its sign
relative to the divisor selects the regular nappe. Keep the divisor
through clipping so finite arcs cannot join through a point at infinity.
A plane through the apex requires separate generator analysis.

### Continuous projection and angular order

A spline may be tangent to a generator or change direction in either
torus angle. Keep its correspondence proof separate from a monotone
rim. The curve kernel bounds the ring torus residual in homogeneous
coordinates and provides two direction boxes per span. The analytic
kernel joins overlapping angular intervals at shared knots. A single
branch must cover the complete range on each axis, so evaluation is
independent of previous queries. A projected edge alone cannot establish
a simple loop. Body validation still charges its own source budget.

The native archive records turn counts and requested tolerance. Rebuild
the projection from the edge and support on restore and check it against
the caller's policy. Never accept a persisted gap as evidence.

For a partial torus chart, an optional derivative bound proves strict
meridian order and limits azimuth change per meridian radian. All adjacent
control differences must satisfy the same signed inequality over a span,
and successive spans must agree in direction. Use the resulting two
endpoint cones only to enclose the graph for hull separation. Crossing
a branch cut does not change the differential. Reject a repeated chart,
a reversal or an unresolved neighbor before inferring winding.

On a cylinder or cone, scale azimuth by the base radius and orient both
coordinates toward the far endpoint. A derivative cone in the sum and
difference of these coordinates allows tangency to either chart axis.
For a single full period, also require opposite copies of the same
axial edge with matching height intervals. The only other contacts with
the cut may be the four incident line ends. Reject extra touches before
using the simple chart to infer winding on the periodic surface.

On a cylindrical wall with holes, the exterior supplies the cut. Near
a full turn, require opposite occurrences of one seam and strict angular
clearance from both copies for every inner loop before checking the
unrolled arrangement. Chart containment alone cannot prove this.

A planar spline profile can use each nonempty span of a full clamped,
continuous spline. Count the spans before allocating controls. Borrow
existing Bézier chains and use homogeneous extraction for smoother knots.
The two evaluations of a shared control must agree. Keep clamped endpoints
from the source so dividing by a rational weight cannot open a join.

For planar faces check the whole deformation of each composite arc loop
to its chord polygon against the other loops. Charge arc subdivisions for
holes too. A chord can cut through a hole that clears the entire arc.
Allow finer chords only after reserving another complete face check from
the remaining pair budget. Keep the initial reservation for every other
face and repeat the winding and clearance proofs on the new hulls.
In a two-edge loop, subdivide each arc at least once before
checking its hull. Otherwise the two hulls have both endpoints in
common and their chord polygon has no winding. Each positive-weight spline span with controls strictly ordered along
its chord stays a graph over that chord. Use its full control hull during
the deformation and charge its work alongside any elliptic pieces. The tighter quadratic bounds
apply only to lines and elliptic pieces. Only then reuse straight-loop
nesting and containment.

For nested quadratic pieces use the actual middle weights to bound
height divided by squared distance along the common tangent direction.
A separating parabola can permit only one order of straightening at
a join. The flatter arc may have the shorter chord and cutting across
it first can cross the tighter bend. Track precedence around the loop
and reject a cycle. Nonincident pieces remain disjoint throughout, so
only consecutive pairs constrain the order.

### Openings on a cylindrical band

Identify corresponding vertical cuts by opposite uses of the same edge
one turn apart. Two cuts may end on the same opening. Lift its pieces
into one sector and prove that neither cut enters it. The remaining
holes must lie strictly between the horizontal rims in disjoint sectors
clear of the cuts and the opening. Every opening runs clockwise after
normalizing the face orientation. Gluing the cut copies leaves one
cylindrical band with disjoint holes.

For a hole spanning less than half a turn, compare the rays of the two
height graphs on each pair of Bézier spans. At equal height the sign of
the transverse determinant gives angular order. Add a multiple of the
height difference to find a strict separator over all pairs of controls
apart from the shared tips. Positive rational basis functions carry that
inequality to the entire pair of curves. Charge control pairs against the
remaining arrangement budget before extraction. A failed separator leaves
the check unresolved.

### Transverse cuts on spline patches

An omitted rail must be constant over its full clamped control polygon.
Coincident endpoints alone do not suffice. Its one source vertex represents
two different chart corners. Use the corner incident to each transverse
cut, then prove the complete edge correspondence and separation as usual.
This does not introduce a synthetic edge or a second spatial vertex.

Keep the clamped support intact when two opposite natural rails end at
different knot coordinates. A strip carries its correspondence in the
boundary proof. Each transverse edge has a piecewise linear UV path in
oriented edge fraction. At each source junction the adjacent paths use
the same chart point. Strict progress across the chart and separated
ordinate ranges suffice for a simple loop in either parameter direction.

Projection supplies candidates only. The curve kernel bounds each
candidate segment against the original surface by restricting both
Bernstein bases to the same parameter. Subdivision and projection share
the face proof budget. Ambiguous junctions, overlapping ranges and
inconclusive bounds fail admission. Body admission still checks local
regularity over the full support. The strip certificate excludes claims
about global injectivity, holes and arbitrary trim arrangements.

Use the same interior lattice for rectangles and strips. Interpolate
between the sampled transverse graphs and keep the native boundary
chains fixed. This decouples the number of interior rows from the
density of the rail samples. Include the largest graph slope in the
spacing estimate, check chart orientation and verify each cell against
the original net. A folded transition is an explicit refusal.

For triangles sharing a diagonal that spans both parameter boxes,
bound the surface against one bilinear interpolant. The twist term
is common and the largest vertex residual over the four corners is
the maximum of the two separate residuals. This saves one traversal
without changing the bound. Keep distinct boxes for all other pairs.

### Shared vertices on projected rims

Independently rounded clamped edges can project to distinct chart
endpoints at the same vertex. Preserve strict chart closure and the
source curves. A projected rim can instead use shared endpoint controls
in its own copy. Positive rational basis functions sum to one, so the
maximum control displacement bounds the pointwise change over the
entire curve. Charge that displacement against the correspondence gap
and recheck the projection, including angular order, on the new copy.
Bind the proof to the original controls and include the replacement
endpoints in native fingerprints and archive replay.

General angular projections use the same source binding. A seam can
supply one endpoint to both neighboring chart curves even when their
spatial splines disagree there. Preserve both angular turns and recheck
the complete projected curves before testing a periodic band. The model
gap cannot establish that two sides of a chart are periodic copies.

### Rising strips on periodic supports

A wide angular domain alone cannot distinguish a helical strip from
repeated coverage. Bound axial rise per radian on monotone spline rims.
Relative to the endpoint chord, the slope residual bounds departure
from either end, yielding a convex enclosure. Test the range of
`V - pitch * U` over all boundary enclosures against one turn of rise.
This linear coordinate also bounds the interior and shifts by a fixed
amount on each periodic copy. Validation and meshing share this test.
It establishes clearance between copies only. Winding and separation
within the unrolled chart remain independent checks.

An oblique cylinder section has affine angle and harmonic height.
Bound the height difference from its chord by the second derivative
bound times `t (1-t) / 2` in normalized edge fraction. The two endpoint
triangles covering this range also contain the deformation to the
chord at fixed angle. Use them for hull separation without requiring
the adjoining sides to follow generators exactly.

### Periodic bands with projected rims

A padded angular enclosure can cross a seam even when a monotone
rim ends exactly there. Use angular order to locate the actual
extrema. Opposite uses of one edge a turn apart must join two ordered
chains with disjoint ordinate ranges. Keep the second angular range
on a torus below a full turn. Apply the same arithmetic allowance
as chart closure, independent of the accepted model-space gap.

### Planar trim refinement

In a mixed outline a spline can double back almost along an incident
line. Require the exact chart join and test the active end controls
against the line using exact orientation. Positive weights preserve
the open half-plane. Check the extracted controls too, since knot
insertion and subdivision round their coordinates.

For adjacent conics the parabolic separator needs a strict sign on
each tangent projection at the common endpoint. When those heights
fall below chart clearance, require the source derivatives and the
stored controls to agree above their respective arithmetic errors.
Keep full margins on the rest of the proof. An uncertain departure
or a second crossing near the corner cannot be healed by validation.

After proving the joins, overlapping bounds within a ring warrant the
same bounded refinement as overlapping bounds between rings. Rebuild
the face at one resolution and charge its full pair bound before each
retry. Keep the original curves and the existing chart separation.
Only a single ring may also retry an inconclusive join. For a face
with holes, avoid spending the combined pair budget on a local join.

### Mixed planar loops around an ellipse

A full ellipse and a mixed spline boundary can have provably disjoint
radial ranges about a common interior point. Require strict angular
order and a single turn for the mixed boundary. Each active window of
positive rational controls must lie in an open half-plane about the
witness. Knot insertion preserves order there, and projection of the
controls onto the half-plane normal bounds the entire span away from
the witness. Count crossings on the ordered control polygon. Elliptic
arcs require a witness inside their ellipse and a sub-half-turn sweep.
A radial line can prompt a second witness, with every test repeated.
This proof neither fits circles to splines nor alters the stored knots.

### Extra contacts at one side of a cut

For a simple unrolled loop, identifying the two sides of a period can
introduce contacts only across those borders. If one border contains
exactly one seam and its endpoints, it suffices to match that seam on
the other border. The same-side hull checks already separate additional
contacts from this copy. Require monotone angular travel for spline
pieces reaching a border. If both sides have extra contacts this test
is inconclusive.

### Rejecting an over-budget boundary schedule

Keep the two legs of native agreement separate. Add vertex-to-curve
error to curve-to-support error, including trim correspondence in the
latter. Use the sum for chords and for surface interpolation from ideal
chart points. A spline enclosure already compares each triangle with the
patch using actual shared samples and authoritative vertices. Take that
bound independently before adding placement and ruling displacement.

After sampling the boundary, the chord bound plus the two validated gaps
and measured boundary displacement is a lower bound on the final reported
deviation. If these terms push acceptable chords over the target, try
the tighter chord budget before allocating face buffers. Keep the
measured agreement when gaps and boundary displacement leave half the
target for chords. An arbitrary tighter source limit can reject an
otherwise feasible mesh. If a tighter spline proof is needed, plan its
allowance together with the chords, keeping the endpoint term fixed.
Always remeasure the final deviation. Preserve the original validation
allowance for the fallback.
Release the initial boundary plan and reuse the caller's region values.
Only return early if the tighter output meets the target. On failure
or a miss, reconstruct the original schedule and apply the ordinary
comparison and fallback rules. Fixed schedules cannot request another
plan. Count mesh attempts separately from preliminary boundary work.

### Cylindrical spline correspondence

With matching spline bases and positive weights the chart angle and height
are convex combinations with the same coefficients as the 3D edge.
Height lifts affinely. Expand the radial map around the weighted mean
angle. The linear terms sum to zero and the second derivative is bounded
by the radius times the frame stretch. The remaining distance is bounded
by half that derivative bound times the angular variance, at most a
quarter of the squared control span. Add it to the largest lifted control
residual. Never wrap angles independently, which could erase a full turn.

### Spherical meridians

Classify spherical sections by the orientation and position of the circle
plane. A meridian must lie in a plane through the polar axis. A loose
model-space gap can admit a constant longitude along an oblique section
even when that longitude fails to join the neighboring chart endpoints.

A meridian that ends at a pole has a well-defined longitude in its
interior. Use the middle of the angular interval to recover that longitude
and the sign of latitude travel. Require a single latitude interval
between the poles and check the resulting trim against the entire edge.
Two opposite collapsed rims can bound a sphere. When constructing a seam
without an existing circle to set the phase, use the frame's X axis.

For a spherical lune the two meridians are distinct edges. Match each
against its own chart side and synchronize their sample counts through
the same groups as adjacent grids and strips. Keep the rectangular
interpolation bound and pole fans. The radial cover requires a complete
turn and a single repeated seam.

### Oblique sections in angular charts

A circle on a sphere or an ellipse on a cone can have a non-affine
parameter curve. Keep the original spatial edge and its fraction.
When an exact chart is unavailable, a clamped linear spline can follow
the same fraction between the projected shared endpoints. For each knot
span the kernel checks the distance between the spatial conic and the
lifted parameter segment. The residual between evaluation sites is
bounded by the second derivatives of both paths. A fit that exceeds its
work or distance allowance is unavailable.

Arrangement checks use the complete linear chain in traversal order
and charge its spans to the pair budget. A certificate applies to the
stored chart within the stated correspondence contract. It does not
establish separation between distant faces or justify changing source
topology. Refinement can change interior diagonals of a spherical chart
while keeping shared boundary samples fixed.

### Interior spline boundaries

Keep the four-side inspection API for rectangles and strips. When a
regular patch has a different layout or an edge between corners departs
from the corresponding rail, body admission can recover loops
of directed paths in the original knot domain. A projection is a proposal.
The kernel bounds every interval against the source edge. For conics this
includes the cubic Hermite interpolation remainder and the error of
constructing its Bézier controls. A dyadic partition retains the edge
fraction. The same reference supports radial checks on cylinders.
The full paths share the same source work limits as a strip. A shell can
exhaust the work allowance even when each patch is inexpensive. Keep the
cumulative limit explicit per geometry admission, independent of retained
controls, pair tests and tolerances. A body never grants later callers the
work allowance of its creator. Report the first denied source charge
at its face and, for individual edge proofs, its edge. Otherwise an
incomplete support check can look like an infinite distance or an
unexplained spline limit. Preserve independent geometric failures when
a point enclosure already proves the edge cannot meet the tolerance.

On a singly closed patch, require identical clamped control rows and
weights. Either copy can seed a shared vertex. Check all loops against
one cut, including holes. At least one copy must be clear by the chart
separation threshold so that planar checks cannot miss a contact through
the seam. This excludes trims which require crossing the cut.

Use the existing polygon arrangement checker for those paths, charging
all segments before pair checks. Realization samples the paths at the
common edge fractions and bounds its own triangles over the original net.
Neither the paths nor a retessellation change the stored surface or edges.
The checks concern the recovered chart and give no global injectivity
guarantee.

### Full revolutions and explicit spline seams

Use the tensor product of a rational circle and the generating profile
for a full revolution. This preserves the profile parameter and the
spatial locus. The angular parameter changes within each quarter turn,
so importers must translate or refuse authored angular trims. Both copies
of the profile retain the same controls and weights.

For a rectangular strip, allow opposite uses of the same open edge
between distinct closed rims. Match both uses against their complete
sides and check the sides against each other. Keep the shared edge ID
and sample chain. A full conic rim needs a strict angular traversal,
exact endpoint closure and exactly one turn in the requested direction.
These checks also apply to native spline surfaces.

### Explicit planar trim adjustment

Keep all import, inspection and validation paths strict. An explicit
`Body::adjust_planar_returns` call can propose a separate candidate for
selected outer loops. Preserve spatial edges and their parameters, reject
endpoint drift, bound each changed trim against its entire 3D edge, and
inspect the whole candidate again. The combined old and new edge bounds
also bound spatial movement at equal parameters. A proposal does not
establish a valid arrangement or settle global contacts.

This API is additive and requires no migration. Callers own face selection,
source correspondence and acceptance of the new inspection.

### Contact at nearly tangent generators

Transverse projection loses its distance bound at tangency. For a
shared generator, enclose both the entire possible cut and the generator
in one circular cap. Include the full supported height range, both roots
and any uncovered end travel. Only report the existing shared edge if
the diameter and correspondence error fit the model gap. A tangent
direction or a single coincident point cannot establish that result.

For two cylinders use the same cap test after projecting both radial
frames onto one cross section. Bound the projected radii with the full
Gram matrices and allow the axis points to vary independently across both
finite height intervals. This covers internal and external tangency
without treating a small angle as exact parallelism. Require one shared
straight edge with sufficient height coverage on at least one chart.

A shared circular rim can bound the contact even when a planar outline
extends beyond the rim sector. For each excluded half-plane, a point on
the wall would have a point on the outer loop at least as far from the
axis at the same signed margin. Use convex bounds on complete line and
elliptic arc spans to show the overhang is strictly inside the cylinder.
Keep ambiguous spans unresolved when the fixed refinement budget runs out.

### Inspect chart joins before body admission

Use `LoopTrims::join` in traversal order for both validation and diagnostics.
`TrimJoin::is_closed` compares unwrapped chart coordinates, including the
closing join of each loop. A jump by one period can have zero length in
model space and still break the chart. The lifted endpoint distance helps
locate problems with curve ranges. It neither bounds the intervening curves
nor licenses a repair. Readers can inspect joins on reconstructed parts
without exposing unchecked bodies. Existing validation callers need no changes.

A clamped polynomial span on a cylinder may extend before or after its
conic edge. Evaluate residuals over the selected parameter interval and
scale the derivative bounds by its fraction of the original span, once
per derivative. The original controls still bound the whole restricted
span. This permits readers to propose a range by inverting a monotone
azimuth without accepting endpoint agreement as a proof of correspondence.

For a cylinder or cone sharing a level circular rim with a spline,
project the complete spline control net into the dual wall frame.
Intersect the possible heights and bound angular overrun at both rim
ends. Charge travel along the generator and the chord back to the rim
against the gap left after wall correspondence. Run this test during
pair classification so each net scan is covered by the pair budget.

Retain whole natural spline side identities and the admitted boundary error
only for section queries. A contact point is a convex combination of the
point on the natural side at the same running parameter and the remaining
control hull. This follows by grouping the positive rational tensor weights
and cancelling the common transverse basis factor. When the other controls
project strictly past the neighboring chart, the signed projection bounds
their total weight. Multiply by the net diameter and add the boundary error
before identifying the shared edge. A fitted plane through side controls
only proposes a direction. Both complete nets participate in the bound.

For a trimmed strip, the point at the same running parameter may lie
past a retained endpoint. Bound that overrun from the outward slopes
of both piecewise linear cuts. Clamping bounds transverse parameter
travel by the off-side weight times the domain width and weight ratio.
A derivative bound converts the overrun into distance along the side.
Prepare the resulting distance allowance once per rail. Refuse the
proof when a clipped end lacks a certified transverse graph.

A face loop can split a spline side into several native edges. Store its
first edge and span count in loop order. Check both loops cyclically
in opposite directions and require exactly the vertices of that open
chain. Report coverage by the union separately from coverage by one
edge. Choosing a representative edge would give a caller the wrong
range when extracting the common section.

For a plane cutting a ring torus at a fixed longitude or latitude,
use the chord direction on each circular section. At a tangent parallel
the transverse bound fails. Express the plane in meridian coordinates
over the entire azimuth interval and bound the diameter of the circular
cap containing both the cut and the trace. This also covers spheres with
zero major radius. Use the torus minor radius for travel along a meridian.

For cylinder contact with a sphere or torus, project the full finite
cylinder into the dual radial coordinates of the round chart. Keep the
two circular components correlated when bounding the radius. Charge
the center offset over all heights. Use the radial strip to bound the
meridian chord or the entire tangent cap. For a torus meridian, intersect
both projections normal to its plane and exclude the opposite ray before
converting the remaining width into a chord distance.

Materialize round sweep wall trims on demand. The sweep knows the
profile direction, path kind and canonical coedge order, so no inverse
projection is needed. Explicit correspondence has its own storage cost
and numerical bound. Validate it with a caller-supplied policy while
keeping the original construction tolerance and geometry unchanged.

Keep bounded face subdivision in the native section query. Callers can opt
in when a whole-chart or outline test leaves an inconclusive pair. Prepare
once per body so the search can retain certified spline trim segments at
admission and reuse enclosure scratch across pairs. Reserve the same work
for a cached pair in either order. The cheaper query keeps its old budget.

Cache the reusable parts of a bound. A split in U can leave the V
reductions unchanged, so the query borrows the nets in a bounded
`exedra_curves::enclosure::SurfaceEnclosureCache`. A split in cylinder
height can reuse the arc projections for that face. Both require exact
key matches. The search still visits the same parameter rectangles and
charges the same work whether those entries are present or absent.

A search starts with both full parameter domains. Restrict a rectangle
only by bounds on the actual trim, then enclose its complete surface
image. Every split must cover both children. For unrelated faces require
clearance on every pair of boxes. For incident faces any remaining
overlap must fit inside the model gap of a shared feature. For a straight
edge the neighborhood of the finite segment is convex, so it suffices
to cover all eight corners of the overlap. For a curved edge or isolated
vertices require one enclosed source point to cover the entire box.
Point samples alone cannot rule out an intersection between samples. Failure to finish
the cover leaves the pair unresolved. This evidence neither constructs an
intersection curve nor certifies global solid validity.
