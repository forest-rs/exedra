# `exedra_analytic`

Bounded analytic geometry head for Exedra. It retains exact boundary geometry
until an explicit conversion into `exedra_mesh::Mesh`, and offers specialized
constructors and certified, bounded Boolean and machining operations on it. It
is not a general B-rep kernel; the scope is recorded in
[ADR-0001](docs/adr-0001-analytic-head-scope.md).

`geometry` provides checked f64 lines, circles, ellipses and NURBS curves, and
planes, cylinders, regular cones, spheres, ring tori, ruled and spline patches, with
first and second derivatives in their native parameter units.
Use `Circle::parameter` and `Ellipse::parameter` to locate projected points.
`TrimCurve::from_conic` constructs a candidate planar or cylindrical chart
for a bounded interval. Use `TrimCurve::from_planar_nurbs_with_vertices`
to project a whole spline edge with shared corners at its clamped ends.
For oblique circles on spheres and ellipses on cones,
`TrimCurve::from_projected_conic` fits a piecewise linear parameter curve
under explicit segment and model-space gap limits. It retains the original
edge fraction across the angular cut. Body validation checks correspondence
independently over every span.
These additions require no changes to existing callers.

For a clamped spline surface, `validation::validate_spline_boundary`
checks correspondence to a parameter rectangle or strip before building
a body. Supply a loop or closed rims in face order. A complete strip
may alternate closed rims with opposite uses of one seam. Both copies
must follow the same edge and agree throughout. A full circular or
elliptic rim requires exact closure and one proven turn in the requested
direction. Existing callers can keep supplying separate rim loops. A three-edge
loop is supported when the fourth side collapses exactly to a point
within tolerance of the shared vertex. The report lists the edge uses,
implicit seams and collapsed sides in chart order. A split rectangle must have one vertex at each corner within
tolerance. Intermediate vertices divide the side into consecutive
intervals in the original knot domain. Each interval and its source edge
must agree along their entire length. A failed search leaves the match
unresolved and never changes the source geometry.

A strip follows parts of two opposite natural sides. Lines, conics and spline
edges can cross the interior between them. Each junction must be on a
natural side. The cuts must advance strictly across the chart and their
ranges along the rails must be disjoint. A rail with exactly coincident
controls may collapse to a pole. The two cuts use distinct chart corners
at that single spatial vertex. Each path still has to agree with its edge
all the way to the pole. The search can miss valid cuts.
A successful check covers the full edge and every surface knot crossing.
It leaves the original knot domain intact.

**Migration for strips.** Handle `SplineSide::Graph(traces)` in face order.
Each trace has a source `coedge` and samples pairing oriented fractions
with knot coordinates. Interpolate linearly between samples. A partial
rail uses `SplineSide::Split` even for one span. Handle
`TrimProof::SplineStrip` (`splineStrip` in the authoring bridge) separately
from a full rectangle.

**Migration from the single-edge preview.** Handle `SplineSide::Split` by
iterating its spans in face order. Each span has a `coedge` and directed
`parameters`. Borrow the sides when reusing a report, since a split side
owns its spans and the report no longer implements `Copy`.

It checks endpoint identities and whole sides, including circular and
elliptical arcs whose angles vary nonlinearly. Use `NurbsSurface::regularity`
separately to check for local folds. Neither check excludes global overlap.
To retain the net, use `Surface::spline(net)` with the full knot domain
and the original loop IDs. Leave out explicit trim records for these loops.
`Body::try_from_parts` checks both correspondence and local regularity.
It requires exact collapse at any implicit pole. Implicit seams and poles
add no edges to the body. Body validation shares a source budget across
faces (65,536 controls and, by default, one million work units including
edge proofs). For larger shells, use `Body::try_from_parts_with_source_work`
and set `max_source_work` on subsequent boundary checks and realization.
The allowance applies separately to each geometry check, including each
realization attempt. It never changes the geometric tolerance.

**Migration.** Explicit `BoundaryValidationPolicy` and `RealizationPolicy`
literals can add `max_source_work: 1_000_000` or use `..Default::default()`
to keep the previous limit. Exhaustive matches on `BodyError` must
handle `SourceBudget { face, edge, resource, required, maximum }`.
This identifies the first denied charge. A larger allowance may still
be needed to finish the check. A budget refusal says nothing about
the size of a geometric gap.

The control hull supplies a conservative bound. Evaluation returns no
normal at a singular point. General inverse queries, STEP writing and analytic
mass properties remain unsupported for these faces.

For a regular patch without collapsed sides, body admission can also
project an outer loop of three or more edges and holes into the full
knot domain. A trim can join two natural corners while crossing the
patch interior. Supply the exterior first. Shared vertices have one chart
location per loop. On a patch closed in one direction, identical
opposite control rows and weights allow either copy of the seam. All
loops together must stay clear of at least one copy by more than the
requested chart separation. Each edge follows a piecewise linear path whose lift
is bounded against its original traversal. The search can miss valid
projections. `Body::validate_boundary` checks every segment for winding,
simplicity, separation and nesting under the pair budget. Look for
`TrimProof::Polygon` on success. The four-side inspection function stays
specific to rectangles and strips.

`Body::realize` triangulates these projected loops with holes, refines
interior edges and checks the lifted triangles against the original net.
It also accepts a spline rectangle or strip with four explicit sides,
including sides split across several edges. Both faces use the same vertex
IDs along a shared edge. Opposite sides may have different sample counts.
Both layouts connect an interior grid to those chains in parameter
order. On a strip the grid follows the sampled transverse cuts. Before
placing interior rows, the mesher refines the chart coordinates of
intermediate samples against the shared 3D edge. The edge stays fixed
and the samples must remain in order within the span. Cut slopes
contribute to the spacing estimate. Every transition triangle
must preserve chart orientation. If lifting a spline triangle to the
surface reverses its orientation, up to four conforming refinement passes
can split interior edges. The final triangles must face outward and pass
the same enclosure checks. Sample counts and diagonals can change at a
fixed tolerance. The original edge schedule remains shared across faces. A nonlinear
edge parameterization can require a one-dimensional search along its side.
A failed monotonicity check refuses the chart. Implicit spline seams and
poles still return `UnsupportedSurfaceTrim`.

Sampled second derivatives guide grid spacing. The error report uses
outward bounds over the original control net, including shared vertex
offsets and knot crossings. Adjacent triangles with identical parameter
boxes can share this computation even on skew grids. The proofs share a limit of
100 million enclosure work units per realization attempt. As with other
faces, check `report.within_tolerance()` separately from mesh closure.
Local error bounds do not establish absence of global self-intersections.

**Migration.** Exhaustive matches must handle `Surface::Spline`,
`BodyError::SplineBoundary` and `TrimProof::SplineRectangle`. The authoring
bridge reports `spline` and `splineRectangle`. Native scene archives use
surface tag 6 for nets. Existing tags are unchanged. Older readers reject
the new tag.

Rotational angles are radians; axial height and plane coordinates are model
lengths. A cone uses `radius + slope * height` and excludes its apex and the
nonpositive-radius nappe.
Both torus parameters are radians; its major radius must exceed its positive
minor radius. Horns and spindles are excluded. Sphere coordinate poles and cone
apices use explicit collapsed boundaries; they have no fictitious 3D edge curve.
`CurveSpan` supplies normalized traversal of a bounded span of any supported curve.
`Surface::ruled` interpolates two spans exactly over a unit square and certifies
local regularity using conservative interval bounds. It supplies all first and
second partials; `query::RuledProjection` supplies certified closest points on
one rectangular ruled patch. Other supporting
geometry is untrimmed within its regular region. Surface parameters, boundary trims and mesh
texture coordinates are separate concepts.

`body::Body<F, E>` owns f64 vertices, bounded edges, oriented coedges, boundary
loops and faces. Generic metadata holds caller identity or provenance without
being required for evaluation. Local topology IDs are indexes within one body.
A closed circle can have one endpoint vertex; a periodic face can use its seam
edge twice. `Body::try_from_parts` checks references, loop closure and conservative
curve/vertex/support agreement against an explicit gap tolerance. It does not
heal geometry or certify trim nesting, global self-intersection, shell containment
or regular-solid validity. `is_closed` checks oriented edge incidence.

**Migration.** The additive `geometry::NurbsSurface` re-export makes an
untrimmed control net available for evaluation without constructing a
body. Existing `Surface` variants keep their validation and trim contracts.

Use `BodyParts::push_circular_band` to join two complete circular rims.
It adds one straight generator on a cylinder or cone, or a great-circle
meridian on a sphere. The circles keep their vertices and edge roles.
The caller supplies a role for the new seam. Either rim may come first.
The operation checks winding and requires both starting vertices to share
the seam within the gap allowance.

For a cone tip or spherical cap, use a collapsed edge at the pole in
place of one circle. Its trim runs from smaller to larger angles before
applying the coedge reversal. Two opposite poles now also define a complete
sphere. Without a circular rim the seam follows longitude zero. Existing
explicitly seamed bodies need no changes.

**Compatibility.** Bodies with spline edges on cylinders or cones that
previously returned `BodyError::SurfaceGap` can now pass support validation
without changing any calls. Each active knot span must satisfy a conservative
radial bound on the regular, positive-radius support. If the first finite
bound exceeds `ValidationPolicy::max_gap`, validation checks both halves
of that span once within the same work budget. The reported gap includes
the tighter proof. The caller's threshold stays fixed. Unresolved bounds and
exhausted source budgets still refuse the body. Callers requiring UV
correspondence must continue to supply explicit trims. A successful radial
check cannot establish parameter speed, seam selection or loop arrangement.

`BodyParts::trims` stores optional `LoopTrims` records, with a parameter curve
for each coedge occurrence in a uniquely owned loop. A seam's two occurrences
can have different chart coordinates while retaining the same shared edge.
Each `TrimCurve` maps a normalized canonical edge fraction to face parameters;
coedge reversal affects traversal only. Affine and affine-plus-harmonic curves
represent straight chart boundaries, planar ellipses and oblique cylinder-section
trims. Complete analytic coefficient bounds establish supported 3D/UV agreement,
including arithmetic at the original operand scale. Unsupported compositions are
refused rather than certified from a few samples. Validation reports count
explicitly checked trim occurrences separately from legacy support-only loops.
Domain bounds and chart closure are checked independently of model-space gaps.
`Body::map_roles` consumes and remaps metadata while moving all retained geometry,
topology and trim tables unchanged.

`Body::validate_boundary` independently checks used-loop ownership, opposite edge
pairing and connected vertex links. A pinched vertex shared by otherwise closed
shells is rejected; periodic seam endpoints and collapsed poles are handled
without inventing extra physical edges. Its report identifies connected shells,
their Euler characteristics, and the arrangement status of every face. Straight
chart polygons use profile crossing/separation/nesting checks. Planar full
ellipses and annuli use whole-curve separation and containment bounds. A full
ellipse can be a single turn, two exactly complementary half turns, or a
cycle of contiguous intervals on a common basis with exactly one wrap.
Nearby endpoints alone do not qualify.

For diagnostics, `Body::inspect_boundary` runs the same checks and collects
independent failures. For example, removing one face of a cube leaves four
unpaired edges. The inspection identifies all four, with their forward and
reverse use counts. It can still check the five remaining face arrangements.
An invalid loop table or an exhausted work budget stops inspection before
dependent checks can run.

**Migration.** Existing validation calls retain their fail-fast behavior.
When opting into inspection, check `BoundaryInspection::status()` even on
`Ok`. A verified boundary can still have distant faces that intersect or
an inward-facing shell. Use `validate_convex_solid` for the stronger convex
planar certificate.

**Migration.** Exhaustive matches on `TrimProof` should handle
`PolarNesting` (`polarNesting` in the authoring bridge). A planar
face with one hole may use a complete ellipse on either boundary and
an angularly ordered loop of full clamped splines, lines and elliptic
arcs on the other. The proof checks one turn, opposite winding and
clearance over the entire curves. It can handle simple interior knots.
A failed radial bound alone gives no evidence of an intersection.

**Migration.** Handle `TrimProof::PlanarBezier` (`planarBezier` in the
authoring bridge) for planar profiles of lines and full clamped splines.
A continuous spline may now have smooth interior knots. The validator
borrows existing Bézier spans or extracts them in homogeneous coordinates,
retaining original edge endpoints and requiring exact joins, including
on holes. Each nonempty span counts toward the pair budget, so smooth
splines may need a higher limit than before. The validator can still return an unresolved arrangement
if subdivision cannot prove the requested separation. No circle fitting
or sampling enters this proof.

**Migration.** Exhaustive matches on `TrimProof` should handle
`PeriodicBand` (`periodicBand` in the authoring bridge). The two rims
must travel in opposite angular directions, with disjoint height or
meridian ranges. Each cut segment must use the same seam twice, a turn apart.
A cylinder with circular rims can also have projected spline holes,
including one split across the cut. Each must fit in its own angular
sector and have two sides strictly ordered by height. Angles can
reverse. `PeriodicBand` no longer implies a single loop or a single
seam edge. Use the face's loops and coedges for that information.
A conservative angular box can extend beyond the seam when monotonicity
places the actual extreme at the endpoint. A torus must also stay
strictly within one meridian period.

Exhaustive matches should also handle `SeparatedHulls` (`separatedHulls` in the authoring bridge). This checks
a single loop of lines and monotone pieces. On a plane it supports full
clamped NURBS with strictly ordered controls along one chart axis,
including Bézier spans. A single planar loop can now report
`SeparatedHulls` before trying `PlanarBezier`. On a cylinder or cone an
ordered rim can qualify when its spatial controls bound the graph
strictly between the endpoint heights. An oblique cylinder section
can qualify when a bound on its height relative to the endpoint
chord separates it from the rest of the loop. This includes partial
turns with slanted ends in the chart. A local spline projection can
also qualify when its tangent advances along a diagonal of the unrolled
chart, even at tangencies to a generator or parallel. A closed band
requires opposite copies of the same seam. A loop may return to the
cut on one side if those contacts clear the seam and the other side
contains only the seam and its endpoints.
An open rising strip can span multiple turns when its entire chart
stays strictly clear of its periodic copies.
On a partial ring torus the proof uses strict meridian travel with
bounded azimuth change. No trim is refitted.

Each piece stays inside its convex enclosure while straightening to its
chord. Nonadjacent enclosures must clear one another and adjacent ones
may share only the exact common endpoint. The chord polygon then gives
the winding. Overlapping bounds defer to the remaining arrangement checks.

`TrimProof::PlanarEllipses` also covers outlines and holes of two or more
segments combining elliptic arcs with other arcs, lines or clamped
splines. In a two-edge loop each arc is split at least once so the
chord polygon has three or more corners.
Each spline must cover its full domain and be continuous. The limit of
`exedra_curves::intersect::MAX_ORDER` controls applies per Bézier span.
Within each span the controls must advance strictly along its own chord
with chart clearance. Its whole control hull bounds the deformation to
that chord. Count the spline spans and arc pieces together against the
pair budget. Each curved loop must stay clear of the others
throughout that deformation.
In a full elliptic outline, all control hulls of a curved hole
must fit inside the ellipse with clearance. A cycle of concentric arcs still
requires the full ellipse proof above. For validation
only, start with at most four positive-weight rational quadratics per arc,
each spanning at most a quarter turn. When a chord could interfere with
another part of the same loop or with a different loop, bisect the
arcs and spline spans up to three more times. Repeat the separation
and winding checks for the whole face, including any holes. Each retry
reserves the square of the combined piece count, with a minimum of
four pieces per loop. Lines stay whole. An insufficient remaining
pair budget leaves separation unresolved. Source edges and sample intervals
remain unchanged. For nonadjacent arcs, bound the projection on each
candidate axis by the endpoints and the extremum of the ordinary quadratic.
Increasing the middle weight to one moves the curve away from its chord
toward the middle control. This encloses the whole deformation and accounts
for extrema away from the midpoint. At a shared end,
a line through the corner usually separates the two control triangles.
For nested bends with overlapping triangles, a parabola through the corner
can separate the arcs while one straightens first. Its chord must then
clear the other arc's entire triangle except at the join. Either piece
can go first, provided the required order is consistent around the loop.
For a shallow return, check the departure signs using both the source
derivatives and the rounded controls. A second intersection arbitrarily
close to the corner still prevents certification.
A line and a clamped spline can turn back alongside each other.
Exact orientation tests on the end span’s controls can prove that the
open span stays on one side of the line, even at a very small angle.
These tests preserve the supplied chart. Independently parameterized arcs must have
exactly equal evaluated corners. The model tolerance cannot bridge a gap
or resolve a tangential reversal. Two arcs on the same basis can share a corner
across the angle cut when their directed parameters wrap by exactly one turn.
Under these checks each arc can straighten continuously to its chord without
changing winding.
Each polygonal hole edge or filled elliptic hole must clear the region
swept by every arc as it straightens. The chord polygon can then establish
containment. Hole winding, mutual separation and nesting are checked independently.
The proof never fits circles to the vertices. An inconclusive bound leaves
the outline unchecked.

Cylindrical walls can have multiple
edges per rim. Each piece contributes a whole-period bound on its departure
from the first piece. The separation check includes both rims' deviations.
An inconclusive bound leaves separation unverified. The policy uses native
chart units and explicit work limits.

`Body::validate_convex_solid` additionally establishes the bounded single-shell
planar convex subset: convex polygon faces, sphere topology, distinct geometric
vertex identities, all vertices behind every outward support plane, a strictly
interior witness and positive signed volume. The report retains the model-gap
allowance, halfspace disagreement and work counts. Curved faces, cavities and
multiple material components are outside this certificate. Complete trim checks
alone never establish global face non-intersection or shell/material containment.

Rectilinear Booleans check the source coordinates exactly after ordinary
body validation. A small accepted support gap can therefore prevent a face
from entering the arrangement. `RectilinearError::UnsupportedFace` reports
the input operand, face and first `rectilinear::FaceRefusal`. For example,
`VertexOffPlane { vertex, axis, expected, actual }` identifies the vertex,
the fixed axis (0 for X, 1 for Y, 2 for Z), and both coordinates in body
units. Increasing the validation gap does not make these coordinates equal.

**Migration** — Match `UnsupportedFace { operand, face, reason }` to act on
the cause, or add `..` to existing two-field patterns. Constructors must
provide a reason. Match the non-exhaustive reason enum with a fallback.

`rectilinear::validate_material` establishes a separate bounded whole-material
certificate for axis-aligned plane/line boundaries. It checks every exact
coordinate-plane cell with all three ray windings, matches every authored face
patch to one outward material transition, and checks geometric boundary links
and disjoint shell ownership. It identifies one connected material region, its
outer shell and distinct closed voids without constructing a Boolean or mesh.
Duplicate/internal cancelling patches, touching or nested void shells and
material islands refuse explicitly. Native trim, cell, face-scan and flat scratch
budgets are independent; the report includes volume/area enclosures, arithmetic
allowance and link/scratch bytes. Other support families remain outside this
certificate, and unresolved local trim evidence cannot become a global claim.

Use `rectilinear::validate_material_regions` for one or more disjoint solids
under the same global budgets. Each region owns one exterior shell and its
own cavity shells. Area and volume cover all regions together.

**Migration** — After `validate_material`, read `report.regions[0].outer_shell`
and `report.regions[0].void_shells` in place of the former top-level fields.
For plural validation, iterate `report.regions` in first occupied cell order.
Exhaustive error matches must account for `MaterialValidationError::ShellCount`.

`split::split_ruled_face_at_u(&body, face, u, new_ruling_role, &policy)`
inserts one shared native ruling and splits both generating rims in their planar
neighbors. It returns a new body plus explicit source-to-child face/edge ranges,
new vertex IDs and local boundary evidence. Each child retains the original
`Surface::Ruled` value and partitions its original U domain; repeated splits use
that same source coordinate system. Replaced face/rim slots are reused explicitly,
so source selections must be resolved in the result's installation scope.
Untouched IDs and metadata remain stable. Source-proof control/work limits are
separate from topology limits; controls count cumulative preparation admissions,
not unique geometry or peak scratch. The report separates metadata eligibility,
preparation bounds and actual enclosure callback work. The complete immutable
result still clones input-sized geometry and caller metadata. These source
counters cover partial ruled domains and spline edges on cones, cylinders and ring tori.
Other support, endpoint and trim checks retain their own scope and input-size cost.
Zero source work does not mean zero general geometry evaluation.

The first subset requires four distinct boundary edges, full V `[0,1]`, retained
nonclosed line/NURBS generating rims and planar rim neighbors. Unsupported trims,
closed rims, insufficient endpoint separation and work budgets refuse before any
partial result escapes. The caller supplies an already embedded, outward-oriented
solid: local boundary validation does not establish global non-intersection or
material containment. This is native subdivision, not surface intersection or a
Boolean. Ruled realization accepts the resulting bounded U rectangles while
retaining original support parameters, shared edge samples and smooth seam normals.

The extrusion, revolution, sweep and loft constructors and planar shell builder
own this shared model and expose it through `body()`. A cloned body can outlive
its construction record. Legacy constructors may omit explicit trim records;
that means support-only validation, never an inferred UV correspondence.

`TrimCurve::from_conic` now also proposes charts for ring-torus parallels
and meridians and for spherical meridians ending at or before a pole.
Callers that previously treated `None` as a surface filter
should match the surface explicitly. Use `TrimCurve::correspondence_bound`
to check a candidate against the full regular edge before choosing between
seam copies. The method is additive and returns a distance in model units.
A finite bound alone leaves domain containment and closure to body validation.

**Migration.** For an oblique spherical circle or a vertical section offset
from the polar axis, `from_conic` can now return `None`. Use
`TrimCurve::from_projected_conic` with the shared endpoints in that case.

A full-turn harmonic trim with zero linear coefficient now
returns the same chart point at fractions zero and one. Callers comparing
raw endpoint bits may see the sine residual disappear on closed ellipses.
Partial turns and trims with linear travel retain their previous evaluation.

`Body::realize` keeps bounded specialized paths for planar trims, cylindrical/conical
strips, toroidal and spherical rectangles, bounded ruled rectangles and
supported pole patches. A spherical lune can now use two distinct
pole-to-pole meridians. A sector of a cap can also use distinct meridians
from one pole to a partial parallel. The two boundary chains share a sample count
with their neighboring faces and keep their own edge identities.
Only full spheres can use the reduced radial sampling schedule.
Monotone collinear line-edge chains on strip boundaries retain every native
split vertex without refining the whole strip; only adjacent panels change.
For a toroidal or pole-free spherical rectangle with split rims or unequal
side counts, a regular interior grid joins each boundary chain in parameter
order. The same per-triangle error and orientation checks apply to the
transition strips.
Other elementary curved faces with complete explicit trims use chart polygon
triangulation and conforming interior-edge refinement. Uniform second-partial
bounds certify the surface interpolation error. On a cone, ring torus or
sphere away from its poles, a closed rectangle in parameter space can have
multiple edges along each side. The straight trims must join exactly and
advance monotonically between corners.
Each horizontal slice then spans the same angular interval. Weighting angles
by the vertex radii preserves that interval. The geometric error is bounded by
`(r_max * Δu² + r_profile * Δv²) / 8`, where the deltas are a triangle's
parameter spans. The profile radius is zero for a cone, the minor radius
for a ring torus and the sphere radius for a spherical band. This permits
long triangles along cone generators and independent sampling in both
angular directions on a torus or sphere. The per-triangle checks still apply.
Sample and triangle counts can change at a fixed tolerance.
Shared boundary chains remain fixed, including periodic seam copies and
hole boundaries. Generic chart triangles
retain exact supporting-surface corner normals through the mesh's ordinary normal
override layer; extraction selects them with `NormalsSource::CustomOrDerived`.
The work report counts evaluated normal corners and peak temporary normal-table
capacity bytes. Unresolved multi-period charts,
unsupported pole patches and exhausted sampling/storage budgets are typed
refusals. Recognized patches keep their optimized path even when explicit trim
records are present.

Native edges are sampled once into flat shared chains. Paired strip edges and
opposite grid boundaries synchronize their counts. Planar arrangements and local
triangle orientation are checked after f32 emission; global solid validity
remains the caller's responsibility. The report combines curve/surface error,
emitted precision, native geometric gaps and paired-ruling residuals.
`realize_with_regions` maps metadata to mesh regions once per native face while
retaining individual native correspondence.

Toroidal grids synchronize both pairs of opposite boundary chains. Refinement
uses both principal curvatures and a mixed term, rather than accepting the
boundary chord tolerance as a surface guarantee. Interior samples retain native
face parameters; authoritative boundary vertices and seam edges remain shared.
Whole-curve coefficient comparisons check boundary alignment independently of
caller gap slack. Surface error, alignment, parameter arithmetic and emitted
precision contribute to the realization report. Sampling and storage refusals
precede allocation of the output grid; two reusable rows drive triangle emission.

`revolve::Revolution` revolves a checked line/arc profile whose XY coordinates are
radius and height. Every radius must be strictly positive. Rotation is about
local +Y: a positive angle moves +X toward -Z, matching constructive revolution.
Sweeps in `(0, TAU]` produce closed native boundaries: full turns share a seam;
partial turns include planar end caps. Profile holes, segment tags, rigid
placement, exact volume and surface area are retained. Arcs generate regular
toroidal walls; their whole swept radius is checked, including interior extrema.
Arcs requiring a nonregular torus are named refusals. Supported axis-contact
profiles retain spherical poles and conical apices as explicit collapsed
boundaries. `Revolution::from_profile` accepts authored profiles with separate
conversion and construction errors.

`Revolution::realize_with_uvs` supplies each triangle's construction coordinates
to a caller mapper. Walls use `(angle, distance along the profile loop)`; caps
use `(radius, height)`. A full turn shares geometry vertices while retaining
distinct texture coordinates on either side of the seam. The existing constructive
`SurfaceChart::Revolve` maps these coordinates through
`map_revolve_wall_triangle` and `map_cap_triangle`; no geometry crate owns texture
scale or material policy. Mapping errors name the native face, and non-finite
UVs are refused before any UV mutation.

`sweep::Sweep` transports a checked line/arc section along a smooth open path
of lines and circular arcs. It accepts the same borrowed curve path authored by
constructive `PathCursor3`; shared mathematical descriptors live in
`exedra_curves::path`, without coupling either geometry head to the other.
Section boundaries and rails are shared native edges. Planar, cylindrical and
conical/toroidal walls retain path-span and profile-segment identity, feature tags,
exact enclosed volume and surface area, independently of sampling density.
The section datum and initial direction are explicit. Sharp corners, closed
paths, cubic spans, nonregular toroidal walls and local bend-axis contact are
typed refusals. Distant self-intersection remains the caller's responsibility.

**Migration.** For section checks on a swept pipe, call
`sweep.with_round_wall_trims(&policy)?` before preparing `SectionContacts`
on its body. This opt-in step validates four parameter curves per wall
swept from a profile arc. It preserves native IDs, including on reversed
hole boundaries. Ordinary construction keeps its original cost and
tolerance. Caps and straight profile segments can still lack trim evidence.

`Sweep::realize_with_uvs` supplies `(profile_distance, centerline_distance)` on
walls and source profile coordinates on caps. Distances are measured on the
authored curves. The constructive `SurfaceChart::Sweep` applies texture scale
through `map_sweep_wall_triangle` and `map_cap_triangle`. The geometry seam is
shared while corner UVs remain distinct. Uncharted realization has no UV scratch.

`loft::Loft::from_profiles` accepts corresponding placed line/arc sections via
`IntoProfile`. Each segment can meet a line or an arc; source tags at both ends
remain inspectable. Walls retain exact ruled surfaces, section curves and vertex
rails are shared native edges, and caps retain their source sketch planes.
Profile validation and native table budgets are explicit in `loft::LoftPolicy`.
Different profile structures can be prepared by the authoring head before this
operation. The geometry head does no implicit correspondence or cubic smoothing.

Sections must advance through both neighboring local +Z planes, and every wall
must pass a sufficient regularity check. Failures retain section, band and source
segment context. These checks do not certify global intersections or intermediate
hole containment. Native ruled lofts expose surface evaluation and provenance;
exact loft volume and surface-area queries are not currently provided.

The independent body can be remeshed repeatedly under new tolerances. Ruled grids
bound source-curve chord and mixed triangulation error, share opposite edge
counts, and refine long rulings after the source-curve error is controlled.
The final count is resolved inside a doubling bracket to avoid excess rows.
Per-face source-curve samples are cached across rows; emission uses two reusable
row buffers rather than allocating per vertex or cell.

`Loft::realize_with_uvs` accepts an explicit reference section and an increasing
rest-distance list. It delivers `(exact_reference_profile_distance, station_distance)`
on walls and source `(x,y)` on caps. `SurfaceChart::Loft::map_loft_wall_triangle`
applies the authoring head's texture transform. Caps, profile seams, mapping
refusals and occurrence placement follow the same contracts as other native heads.

`extrusion::Extrusion` extrudes an `exedra_curves::profile::Profile` of lines and
circular arcs along local +Z under a checked rigid frame. The result is a closed
solid with planar caps, planar and cylindrical walls, and shared edges used
once in each direction by oriented coedges. Faces, edges and vertices record
the profile segment, end and tag they come from.

`Extrusion::with_pocket` cuts a `Pocket`, a clockwise outline that stops at a
depth, from either end: a recess, or a blind bore when the outline is round.
`Pocket::from_region` takes the region to remove as a counter-clockwise
outline, like a filled shape. Each pocket adds walls and a planar floor and
becomes a hole of its cap.
Pockets on one end must be valid holes of the profile; pockets on opposite
ends may overlap only where material remains between them.
Depth refusals carry the requested depth, host length, remaining material and
required separation. Opposite-pocket refusals name the other pocket and the
actual web thickness, so callers can diagnose and revise a dimension directly.

`Pocket::tagged` labels a whole pocket. `faces_tagged` selects its floor and
walls, and `edges_tagged` selects its rims and seams, independently of pocket
insertion order. Repeated labels select all matching features. `face_tag` and
`edge_tag` resolve the same labels from the native IDs in mesh correspondence;
material callbacks can group whole features without guessing table indexes.
An unlabelled pocket keeps its individual wall-segment tags. These caller
labels are separate from each solid's local topology IDs.

`profile_axial_edges` selects full-length profile seams, and
`profile_axial_edges_tagged(label)` selects seams between pieces sharing a feature
label. `with_axial_corners` applies shared `CornerTreatment` geometry directly
to those native edge IDs. Chamfers retain planar transition walls; tangent
fillets retain cylinders. The result includes every new profile segment's source
interval or generating corner, plus each transition wall's original edge ID.
Generated walls can receive one explicit feature tag for material selection.

**Migration.** If you already have a profile corner, replace the scan of
`profile_axial_edges()` for its seam role with
`solid.profile_axial_edge(corner.segment)?`. The lookup takes constant time.
Use `solid.profile().corner_at(point, tolerance)?` for a position in the
profile plane. Reselect on the returned solid after editing because an
index can refer to a different corner. Existing selectors still work.

This bounded operation handles line-line corners on outer and hole loops.
Cap rims, pocket seams, smooth seams and arc junctions are typed refusals.
It returns an independent extrusion and preserves occurrence placement, length
and pocket identities. Pockets are revalidated against each complete end once,
with original pocket indices attached to arrangement diagnostics; depth and
opposite-floor web checks share the ordinary pocket-construction logic. Native
tables are built once after validation. No mesh rounding or Boolean is involved.

`Extrusion::tessellate` realizes it under an explicit `TessellationPolicy`:
- Each segment's sample count is chosen once and shared by both caps and its
  wall, so the mesh is closed by construction rather than welding.
- Caps and floors are triangulated in the emitted `f32` coordinates, so boundaries that
  cross, touch or collapse after narrowing are refused or, for arcs, refined
  within budget.
- The result carries mesh-to-native face and vertex correspondence, each
  native edge's vertex chain, and a report of the deviation measured on the
  emitted coordinates against the requested tolerance.

```rust
use exedra_analytic::extrusion::{Extrusion, TessellationPolicy};
use exedra_math::Placement3;
use exedra_curves::profile::{Loop, Profile, ProfilePolicy, Segment};

let disk = Loop::new(vec![Segment::arc([-1.0, 0.0], 1.0), Segment::arc([1.0, 0.0], 1.0)])?;
let profile = Profile::new(disk, vec![], &ProfilePolicy::new(1e-9))?;
let solid = Extrusion::new(profile, Placement3::IDENTITY, 2.0)?;
let realized = solid.tessellate(&TessellationPolicy::default())?;
assert!(realized.mesh.boundary_loops()?.is_empty());
assert!(realized.report.within_tolerance());
# Ok::<(), Box<dyn core::error::Error>>(())
```

Native queries do not depend on any realization. `evaluate` gives points and
outward normals on caps and walls. Exact measures are `edge_length`,
`face_area`, `surface_area`, `volume` and `local_bounds`. `attachment_frame`
gives a placed right-handed frame on a planar face, with +Z outward;
cylindrical walls have none.

`Workplane` is a checked rigid sketch plane. Select `cap(End::End)` or a unique
`floor_tagged(label)`, ask the solid for its `workplane`, then translate or
offset the plane and `extrude` a local profile. This creates an independent
solid with explicit placement; it does not perform a Boolean on the host.
Missing or ambiguous floor labels and curved or unknown faces are distinct
typed refusals. `Pocket::from_profile` accepts a whole filled profile and
explicitly refuses holes that would require islands.

The planar shell also uses native f64 geometry: `AnalyticShellBuilder` for planar
faces with line-segment coedges and explicit opening loops, `AnalyticShell`
for face-level region and opening edits, and `TessellatedShell` for the mesh
plus its analytic-face provenance and emitted vertex displacement.
Its builder shares edges by vertex identity and validates on `build()`.

This crate provides bounded retained-body operations, including planar/cylinder
sections, native through-cylinder machining, convex planar halfspace clipping and
rectilinear solid Booleans. It is not a general CAD Boolean or healing kernel;
arbitrary surface intersections, general edge fillets and reverse conversion
from meshes are not provided.

The default `std` feature selects native floating-point support. For `no_std`,
disable defaults and enable `libm`. Realization trig always uses `libm`.

[Changelog](https://github.com/forest-rs/exedra/blob/main/crates/exedra_analytic/CHANGELOG.md)

## Minimum supported Rust version (MSRV)

This crate requires Rust 1.89 or later.

## License

Licensed under either of Apache License 2.0 or MIT license at your option. See
the workspace root for license files.

## Authored profile inputs

`Extrusion::from_profile(input, frame, length, &policy)` and
`Workplane::extrude_profile(input, length, &policy)` accept any checked
`exedra_curves::profile::IntoProfile` input, including constructive `Profile2` values or
references, without an explicit conversion helper. Profile
conversion errors remain typed inside `ProfileExtrusionError::Profile`; native
construction errors use its `Extrusion` variant. Cubics become Bezier segments
and so ruled walls, never flattened. `Extrusion::new` still accepts an already checked shared profile
without repeating validation. The analytic crate does not depend on a profile
authoring frontend.

`Curve::conservative_bounds(range)`, `Surface::conservative_bounds(domain)` and
`Body::conservative_bounds()` enclose native supporting geometry without
meshing. Circular/torus supports use full angular enclosures, and ruled patches
use the convex hull of source-curve enclosures; trims can make these bounds
loose. `Body::conservative_bounds_in(placement)` applies stored affine rows with
outward-rounded products and sums, including large-coordinate cancellation.
The query returns a typed numeric limit instead of non-finite bounds. These
support enclosures are independent of display quality and are not tight extrema
or a solid-interior test.

For repeated face-pair searches, build `bounds::FaceIndex` once per body
revision. The index includes the full native support rectangles, incident
3D curves and authoritative vertices. Its bounds can therefore extend beyond
the support-only body bounds. Short circular and elliptic arcs and regular
cylindrical and conical sectors use their angular ranges. Intervals spanning
a full turn or extending outside ±32 radians retain the full orbit, as do
cones at an apex. `visit_pairs` traverses the hierarchy without
allocating a pair table. A gap of zero retains touching boxes. A positive
gap in body units also retains boxes within that distance on each axis.
Adjacent faces stay in the search because they may meet away from their
shared edge. Test candidate geometry separately before drawing conclusions
about contact. Discard incomplete results on a work limit. Existing support
queries need no migration.

`validation::PolygonContacts` classifies candidate pairs on the same body
using exact orientation signs on native vertices. It admits one strictly
convex straight loop per plane face. Vertices must be exactly coplanar.
The geometric gap used to admit a body never moves these points. This
checks the polygons defined by those vertices. Curve and trim agreement,
orientation, curved boundaries and shell containment remain separate checks.
An unsupported face or an exhausted corner budget leaves the pair unresolved.
Existing validation calls keep their scope.

Use `validation::SectionContacts::prepare` for curved candidates. Preparation
checks the local boundary and retains the supported regions. For transverse
plane cuts, `SectionContacts::cylindrical_section` returns the ellipse
and the arcs inside both faces. Full cylinder bands and rectangular
sectors support cuts through polygon outlines, holes, rims and sector
sides. Complete elliptic trim rings must clear the section. A connected
arc crossing the angular seam continues beyond one turn. Use its
parameter modulo a turn with the ellipse-to-cylinder angle map. Endpoint
sites use the original face order. A complete turn has no endpoint sites.
Grazing cuts, vertex hits, coincident rims and ambiguous order can return
`Ok(None)`. The contact classifier separately checks native rim identity.
The query uses the model gap and chart separation. It can supplement the
exact polygon checks without changing existing callers.

**Migration.** Existing callers can keep `SectionContacts::prepare` with
the same work limits. Choose `SectionContacts::prepare_refined` for a
deeper check of inconclusive pairs with certified trims. For example,
a spline control hull may reach through a neighboring face while the
actual patch bends clear of it. The search bounds both face interiors
over successively smaller rectangles, including any overlap between
edge samples. It never welds, moves or tessellates the input.

Budget an additional 1,024 tests per subdivision search, or 8,705 for
a shared edge. Straight segments can cover a whole overlap by convexity.
Curved edges require an enclosed source point for each overlap. An incomplete
cover returns `Unresolved`. Insufficient query budget returns `WorkLimit`
and leaves the initial pair charge in effect.

**Migration.** `SectionContacts::classify` can now establish `SharedRim`
for a spherical parallel spanning the face in longitude, or for a cone
whose opposite end is the apex. On a sphere every chord along a meridian
from the rim must cross the plane transversely with enough clearance
to bound the displacement within the model gap.

**Migration.** Add a `SectionContact::SharedChain` arm to exhaustive
matches. This result covers the union of the edges common to both
face loops, in opposite traversal order. Use all of them when extracting
the contact. A caller requiring one native edge can decline this case.

A spline rim may cover only the retained interval of a natural side.
Use the reported native edge's own range. The proof charges travel past
either end of that interval against the same model gap.

A plane can share an entire section with a cone or cylinder. Preparation
looks for a common edge spanning the wall in angle or height. The height
test can restrict the wall to the range reachable by the planar face.
For a partial circular rim, radial planes through the arc ends can bound
the angles reachable by the planar outline. The test includes extrema
inside curved trims and charges any uncovered chord to the model gap.
On a full turn it can use the nearer arc end across the chart seam.
For a partial trace, including a spline, the wall's finite height can
also exclude the sectors beyond the trace ends. A cut tangent to a
limiting circle may still cross every generator it meets transversely.
The same budget covers any remaining height difference. The test bounds
the displacement from every possible intersection to that edge using
generator directions or horizontal chords. The bound must include edge
and trim disagreement. When an axial plane meets a cylinder in two lines,
the bounded plane can rule out the opposite line even on a major sector.
A tangent or a possible second branch can prevent
a result. A projected spline rim can qualify even when its height varies.

For a cylinder and cone, a shared rim must cover the cylinder's entire
angular range. The change in cone radius along a cylinder generator must
strictly exceed its sideways travel in the cone frame. This excludes a
second intersection even for slightly tilted axes. Both native trims
contribute to the error bound. A generator parallel to a side of the
cone can leave the pair unresolved.

### Plane sections of cones

`geometry::intersection::plane_cone` gives the supporting conic in cone
azimuth. Its point and parameter queries work on the regular nappe.
They return `None` across the asymptote or on the opposite nappe. A plane
through the apex can contain whole generators and is refused.

Use `SectionContacts::conical_section` to clip the support to a polygonal
plane with optional holes and a rectangular cone band or sector. The query
reports disjoint arcs in cone azimuth. An arc can continue past one turn
across a shared seam. Its endpoint sites follow the input face order.
An empty slice means a completed miss. Grazing roots, uncertain event
order or unsupported trims return `Ok(None)`.

**Migration.** Budget one unit plus one per planar edge when classifying
a certified plane against a certified cone or cylinder. This includes
irregular wall trims that could previously cost just one unit. A supporting
plane of the wall can separate it from a trimmed outline even when the
rectangular parameter bounds overlap. Some formerly unresolved pairs can
now report a crossing, shared rim or separation.

### Contacts confined to a shared vertex or segment

A plane, cylinder or cone consists of straight rulings. A point in a
bounded face lies on a segment of a ruling between boundary points.
This lets the classifier use the actual trimmed outlines even when the
supporting rectangles overlap along a whole line.

When there is one common native vertex, the query looks for a direction
in which the two outlines depart from it on opposite sides. It checks
the complete edge enclosures, including conic arcs, spline controls and
the trim-to-edge errors. Only a bound confining all common points to the
model gap around the vertex gives `SharedVertex`. A second intersection
outside that ball prevents the result. The search is bounded and may be
inconclusive. It supplies no construction geometry.

For one straight edge and just its two common endpoints, the same test
can use distance to the finite segment. A search perpendicular to the
edge suggests a direction. The final check includes endpoint overrun
and any residual along that direction. Two shared vertices without a
paired edge cannot establish `SharedEdge`.

**Migration.** For `classify` on two certified planes or circular walls,
including mixed pairs, budget one unit for the pair, one per planar
boundary use, one per wall boundary use beyond the first four on each
wall, and one per spline control on either boundary. Count projected
rim source controls too. The dedicated clipping queries retain their
previous charges.

### Intersecting two planar faces

Use `geometry::intersection::plane_plane` for the supporting line alone.
One signed distance locates a point on that line and in both native charts.
For bounded geometry, `SectionContacts::planar_section` returns borrowed,
ordered spans with both endpoint sites. It can retain several disjoint
intervals, a boundary run or an isolated vertex contact. For example, a
line through a plate with a round through-hole has two spans. The inner
ends identify the hole boundary. Reversing the input changes the line
direction and face order.

The sweep orders straight, elliptic and supported spline boundary hits
in both charts. For a monotone crossing the signed heights of the
positive-weight spline controls establish uniqueness. Bounding the
control hull across the line gives an interval containing the crossing.
Its midpoint is a representative. Check the reported uncertainty before
using it as a construction point. A clamped spline can meet the line
at both ends when all interior controls lie strictly on one side.
Each end keeps its own vertex identity and uncertainty. Only
the same native vertex can group two uses at one parameter. An ambiguous
order or a grazing ellipse returns `Ok(None)`. A completed section with
no spans means a miss. Scratch is reused between calls. The geometry is
floating-point evidence at the requested gap. A gap below the arithmetic
allowance can prevent a result.

For validation, `SectionContacts::classify` can still report `SharedEdge`
when the sweep is inconclusive. The planes must share one straight edge.
The query bounds the edge's distance from both planes and uses their
trimmed extents to limit possible contact beyond either end. The combined
bound must fit within the model gap. This does not supply endpoints for
construction or change the result of `planar_section`.

**Migration.** Exhaustive matches on `SectionContact` must handle
`SharedVertex(VertexId)` for isolated contact at a common native vertex.
Also handle `MultipleSharedVertices` when contact is confined to several
shared vertex neighborhoods. A completed planar sweep must have only
isolated points with matching vertex IDs on both faces. Inspect
`planar_section` for the individual sites when the sweep succeeds.
If the sweep is inconclusive, a separate bound on one planar outline
can still certify the contact without producing construction points.
Handle `SharedEdge(EdgeId)` for a single common straight edge, including
a wall generator. `SharedRim` also covers curved sections of conical walls.
Partial transverse cuts can now give `Crossing` or `Separated` where
the previous whole-ellipse test gave `Unresolved`. Planar pair queries now charge
one unit per boundary use and spline control in addition to the pair cost.

### Further separation tests

An enclosing disk can also prove that a bounded planar face misses a
cylinder. The disk covers the outer trim, including every positive-weight
spline control and the entire ellipse supporting each arc. The query
compares its radius with the shortest transverse distance to the cylinder
over the retained angular interval. This works even when the plane cuts
the cylinder at rim height. Disk overlap alone never establishes contact.

If the two faces share no vertex, the outline search can also bound
clearance between their convex enclosures. A direction with enough
clearance at every control separates the complete trimmed faces. Each
trial needs one scan of each outline. The query never builds all pairs
of controls. A failed search leaves the contact unresolved.

For certified planes, cylinders, cones, spheres and tori, the query can
prove clearance by projecting both parameter rectangles onto directions
from their frames and surface normals. A cone generator is straight, so the
two limiting arcs bound every intermediate height. Each arc includes its
endpoints and any interior projection extrema. Outward rounding and a gap
allowance cover arithmetic, edge and vertex uncertainty. Overlapping ranges
leave the pair unresolved unless a separate section test succeeds.

**Migration.** A certified spline surface can now give `Separated`,
`SharedVertex` or `SharedEdge` where earlier checks returned `Unresolved`.
For two certified faces, add one unit per spline surface control to the
pair cost. Unless either face is a sphere or torus, also budget one per
spline face boundary use and the usual outline cost for the other face.
Boundary uses identify shared features. The geometric bounds use the
complete positive-weight nets, including interior controls. A patch
can also clear a surrounding cylinder if the whole expanded net lies
strictly inside the wall. Controls outside the cylinder cannot establish
clearance by the same argument because a chord may cross the wall.

A sphere or torus can give `Separated` where earlier
checks returned `Unresolved`. With no spline surface the cost stays at one unit per pair.
The query projects the complete surface patch, including interior extrema
in both azimuth and the meridian. An outline alone cannot enclose a
spherical cap or toroidal bend.

**Migration.** A plane sharing a parallel with a sphere or torus can
also return `SharedRim` at tangency. The test bounds both possible
branches across every azimuth. Moving a plane by less than the model
gap can still put the two intersections too far from the rim. A plane
sharing a torus meridian must exclude the opposite branch.

A cylinder can also share a parallel with a torus or sphere. The
test bounds radial displacement from the entire cylinder, including
axis tilt and offset. A straight run meeting a toroidal bend can
share a meridian when the bounded charts constrain contact to the
forward half of its plane and within the model gap of the curve.

For parallel cylinders the same query tests the transverse profiles and
projects both walls onto a common axis. Different radii can separate nested
walls even when their boxes overlap. A crossing needs both a strict radial
intersection and an axial interval inside both bands at every angle.
An overlapping pair of outer height ranges alone is insufficient. The
new cases refine previously unresolved results without changing the API.

For separation, either certified cylinder chart can exclude the entire
other cylinder, including when the chart has cutouts or split edges.
Distance to the other axis reaches its extremes at the angular endpoints
or along the line of centers. Excluding one of those directions can prove
clearance even when the untrimmed cylinders intersect. Overlapping ranges
give no evidence of a crossing.

To establish a plane crossing or shared rim, a partial cylinder needs a
certified rectangular chart with exactly closing sides and one edge per
side. A shared rim may be an arc. Its planar face
can have a mixed line and arc outline because the common edge already
establishes membership. A plane crossing still requires the complete
support ellipse to clear all planar rings.

`geometry::Curve::Ellipse` retains a rigid frame, ordered positive finite
semiaxes and a radian parameter. `geometry::intersection::plane_cylinder`
constructs a complete nonparallel section with explicit ellipse-angle/cylinder-
azimuth phase and orientation, an axial harmonic trim function and whole-curve
support-gap evidence. Near-parallel, non-finite and unmet-gap cases are typed
refusals. These are geometric surface coordinates; texture charts remain separate.
Ellipse edge length is currently unavailable; it is never replaced by a sampled
perimeter. Realization samples exact edges with an affine-circle chord bound.
The section calculation retains accepted near-rigid input bases: it solves the
plane equation in native cylinder parameters and diagonalizes the resulting
world-space harmonics. Parameter-map error uses complete forward coefficients.
Angular maps are bounded to one turn around zero so large floating-point phase
addition cannot silently erase correspondence. Axial harmonic enclosures round
outward and include arithmetic headroom.

`Extrusion::with_through_bore` returns an independent `bore::BoredPlate` for
a plain local rectangular plate and one fully contained nonparallel cylinder.
Inputs are plate-local; placement and the original extrusion stay available.
Native caps acquire ellipse loops, the cylindrical wall retains a repeated
shared seam, and inherited/generated roles identify provenance. Complete rim
clearance proves containment in this convex slab. Existing openings, sidewall
contact, near-parallel axes and unmet numeric agreement are explicit refusals.

`Body::cylindrical_band` derives native angle/height trim functions from complete
curve coefficients and paired coedges, including local rim/seam endpoint
agreement. This view is consumed by shared-edge realization; no extra pcurve
state or texture UVs become authoritative. Native area/volume are independent
of display policy; all curve, pairing, native-gap and f32-displacement evidence
contributes to realization accuracy. Retaining `BoredPlate::source` also retains
the original extrusion and its boundary storage, separately from the result.


For geometry far from its native origin, obtain `frame = body.mesh_frame()?`
once per definition. Pass `frame.body_to_mesh()` to `body.realize`, then
place each mesh with `occurrence * frame.mesh_to_body()` in f64. This
optional step centers the f32 vertex buffer without modifying source geometry.
Existing calls keep their supplied frame. The error report covers the emitted
mesh in its local coordinates. Large physical extents and later rounding of
instance transforms can still limit accuracy.

**Migration.** `ValidationReport` and `RealizationReport` now expose
`max_endpoint_gap` and `max_support_gap`. Code constructing either report
must supply both fields. Destructuring can use `..` to ignore them.
`ValidationReport::max_gap` and `RealizationReport::geometry_gap` still
give the larger value. The support term includes explicit trim correspondence.

The deviation bound adds the two measured gaps to chord and surface
interpolation estimates. A spline triangle enclosure compares the patch
directly with the original f64 triangle, including its shared boundary
vertices. Take the larger of that direct bound and the adjusted estimates,
then add vertex and ruling displacement. Use `max_deviation` for the result.

If measured chords, native gaps and boundary vertex displacement together
exceed the target, even perfect surface interpolation cannot meet it.
Planning can try a tighter curve schedule before emitting faces. When the
gaps and boundary displacement leave less than half the target for chords,
a spline body can also tighten its correspondence proof at this stage.
If the new schedule fails or misses, the original schedule and original
validation allowance still supply the fallback.

**Migration.** Boundary rounding alone can now trigger replanning.
A successful selection during boundary planning reports one
mesh attempt and no `curve_refinement`. Use `within_tolerance()` to test
accuracy. Completed-output counters exclude discarded boundary plans.

A completed display result that misses its target can make one bounded
retry when curve error is at least as large as surface error. Displacement
must fit within a quarter of the target. Keep the validation allowance
when measured gaps and displacement leave half the target for chords.
Otherwise a body with spline faces can retry with tighter correspondence
bounds. Reserve half the target for chords and subtract displacement and
the measured endpoint gap. The remaining allowance can tighten the support
proof. Endpoint error is fixed, so skip a retry that would reject the
endpoints. Never exceed the input gap limit.
A real gap above the new allowance prevents that retry from succeeding.

The retry normally halves the curve budget. When that would
exceed a circular edge's segment limit, it can use a chord tolerance between
the error at the limit and the remaining budget. The reported error is
measured again on the emitted mesh. The requested target and grid policy
are unchanged. Native face region mappings run once.
Refusal or non-improvement preserves the original honest result. Reports expose
the attempted budget, typed outcome, attempt count and completed-output work;
partial planning work in a refused attempt is excluded from those counters.
Ordinary target-achieving results take their original path. Each attempt obeys
the policy limits; a retry can retain two bounded outputs concurrently.

`machining::subtract_through_cylinder` accepts two complete planar exits, including
nonparallel faces, while proving separation from all untouched faces and trims.
Each exit retains its exact elliptic section. Rephased edge intervals and explicit
harmonic pcurves share one cylinder seam even when the ellipses have different
principal axes. A whole-period harmonic width bound keeps the two rims apart.
Realization pairs the rims by complete radial coefficients and retains efficient
straight cylinder rulings instead of refining the entire chart. Native removed
volume and surface-area change integrate the two distinct planar sections.

For an ordered hole pattern, `machining::subtract_through_cylinders` copies
the boundary once and reports each cut in order. Tools use the body's
local coordinates. Keep the original extrusion frame to place the result.
See the [placed machining example](../../examples/step_exchange/src/bin/native_machining_exchange.rs)
for a rotated plate drilled along its local Z axis and exported to STEP.

`machining::BoreTool` describes a complete blind, stepped or counterbored passage
from one entry datum. Its direction points into material; `BoreStep::end` is a
cumulative `BoreDepth::ToDepth` or a final `BoreDepth::Through`. Radii decrease and
finite depths increase. `subtract_bore_with_roles` performs one native boundary
transaction, sharing circular shoulder rings between successive cylinder walls.
Blind bores end in a retained planar disk. The report exposes every wall,
annular shoulder, floor and opening alongside preserved source IDs and analytic
removed volume/area change. Failed entry, clearance or numeric checks preserve
the source body. The current conservative planner requires the outer cylinder's
complete corridor to fit between two planar source exits, even for finite cuts;
intersecting existing passages remain outside this operation.

`machining::subtract_parallel_passages` subtracts the union of up to 32 parallel
through cylinders, including overlapping passages. Their common planar exits
must be perpendicular to the tool axes. A complete circle arrangement splits
exposed rim arcs and cylinder faces at shared intersection lines; overlapping
tools leave no internal wall. The report names each wall's original tool,
connected openings, pair work, native gap and union volume/area changes. Fully
contained tools contribute no duplicate cavity. Tangencies, unresolved multiple
junctions and a tool union surrounding an uncut material island are refused.
This bounded intersection/split/classify operation retains ordinary circle and
line edges; it does not approximate general skew cylinder intersections.

Planar line/circle loops can be queried through a checked shared profile view.
Complete source-to-profile curve coefficients bound conversion disagreement;
clearance checks subtract that gap and the profile query's arithmetic allowance
before trusting winding. This allows later disjoint machining on caps containing
joined passage arcs, while preserving the native circles and shared vertices.

## Mass properties

Use `body.mass_properties(&policy)?` with a `BoundaryValidationPolicy` to
measure a single outward-oriented solid in local coordinates. The result
contains volume, total surface area and the centroid for uniform density.
Multiply volume by density in matching units to estimate mass. A rigidly
placed copy has the same volume and area. Apply its placement to the
centroid. For an assembly, weight each placed centroid by that part's mass.

The calculation validates the boundary and integrates the retained charts
directly. Mesh resolution has no effect. Planar faces can use line segments,
circular arcs and elliptic arcs. Cylinder and cone faces need explicit chart
segments along circular rims and straight generators. Spherical caps and
zones need full-turn parallels and constant-longitude meridians. An unsupported trim,
a missing curved-face chart or a second shell gives a structured error.
Callers remain responsible for excluding global self-intersections. The
result inherits the model's allowed gaps and f64 rounding.

**Migration.** This query is additive. Existing construction-specific
volume and area methods remain available, including for shapes outside
the retained-body query's supported subset.

## Native solid point queries

`query::SolidQuery::prepare(&body, &policy)` prepares immutable line/conic trims
and cylinder patches once, together with inverse-frame coefficients and bounded
edge metrics. This moves immutable arithmetic out of repeated traversals;
`query_point([x, y, z])` then returns material, void or boundary, a native face/edge
witness for boundary results, and actual work counts. Queries allocate no scratch
buffers; preparation reports its complete retained vector capacity and retains
the local boundary-validation report for inspection.

The supported subset is planar line/circle/ellipse trims and cylindrical faces
with explicit polygon charts or complete harmonic graph bands. This includes
joined parallel passages, oblique through bores and stepped blind bores on planar
stock. A missing cylindrical chart is an explicit refusal; a face's rectangular
parameter domain is not treated as its trim. Numeric uncertainty, work exhaustion,
ray degeneracy and inconsistent signed winding are distinct typed refusals.
Boundary tolerance covers the actual trimmed boundary, including rims and vertices.

The caller must supply an embedded outward-oriented regular solid, with correctly
oriented cavity shells. Local support/incidence/trim checks do not establish that
premise, and a successful point query is not a global validity certificate.
No mesh, construction history, role metadata, scene or tessellation is involved.
See `examples/geometry_queries` for retained valve-block probes and section exports.

## Bezier profile extrusion

Profiles may hold rational Bezier segments (`Segment::bezier`), which
`Extrusion::new` builds exactly: each segment's two cap edges are the one-span
rational NURBS curve with its controls and weights, and its wall is the ruled
surface between them, parametrized by the curve parameter and the fraction of
the way up. Caps, seams, tags and roles are as for lines and arcs, and pocket
outlines take Bezier segments the same way. The profile's own validation,
an outward-rounded enclosure proof (`Profile::new`), establishes simplicity,
winding and hole containment; no segment is flattened or healed.

Measures follow the profile's contracts: areas of polynomial segments are
exact, while the areas of rational segments and the lengths of all Bezier
segments are documented estimates. `Extrusion::tessellate` samples each Bezier
segment at the fewest uniform parameter steps whose certified chord bound meets
the tolerance, refines it on cap contacts like an arc, and reports that bound
as deviation evidence. `Extrusion::realize_with_uvs` supplies cap and floor XY
and wall `(u, z)`, where `u` runs along the segment by length, angle or curve
parameter (not arc length) and `z` is the height. The body follows the existing
realization, archive and STEP paths, and installs through
`NativeSource::from(solid)` like any extrusion. See the executable
[`spline_profile`](../../examples/analytic_extrusion/examples/spline_profile.rs)
for a weighted crown, rectangular hole, construction UVs, STEP export and
remeshing through the compiler.


### Spline trims

`TrimCurve::from_planar_nurbs` exposes the projection used for native
edits. Existing callers need no migration. Planar polygon checks now also
recognize whole clamped splines with strictly ordered, exactly collinear
controls. This can upgrade a previously unsupported arrangement to a
polygon certificate. The body retains the original parameterization and
weights. Near-collinearity, possible backtracking and general curved
splines do not qualify for this proof.

For a cylinder or cone generator, use `TrimCurve::from_generator_nurbs` with
the unwrapped angle of each occurrence. A seam has two chart copies one
turn apart. Each copy preserves the edge's knots, weights and axial speed.
Check the candidate with `TrimCurve::correspondence_bound` or
`Body::try_from_parts`. Existing callers need no changes. This check covers
constant angles only for cones. On cylinders, an authored spline with the
same knots, weights and interval can also vary in angle.
`correspondence_bound` can now return a finite estimate for those trims.
Compare it to the requested tolerance. It includes a bending term that
grows quadratically with the unwrapped control span.

For a conic edge on a cylinder a single clamped polynomial Bezier chart
can also produce a finite bound. Control differences bound its first and
second derivatives. Between residual samples the interpolation allowance
includes both the conic acceleration and the lifted chart acceleration. The same ordered-control proof applies to generator trims for
polygon validation and rectangular chart sampling.

### Continuous spline projections

Use `TrimCurve::from_projected_nurbs` for a spline on a ring torus or
a local cylinder or cone patch. Projecting the original edge preserves
its fraction even when an angle reverses. For each torus span the kernel
encloses both directions and bounds displacement to the surface. Each
angle needs a continuous chart narrower than a full turn. For a cylinder
or cone the local XY bounds must exclude the axis. Use the ordered rim
operation below for longer sweeps.

**Migration.** Handle `TrimCurve::ProjectedSpline { projection, turns }`
in exhaustive matches. Unlike `ProjectedRim`, this curve carries no
angular order guarantee. Shift the two integer turns independently on
a torus. Leave the second at zero on cylinders and cones. Always check
the face trim report before relying on a simple loop.

### Projected spline rims

Use `TrimCurve::from_revolved_nurbs` for a NURBS edge moving around a
cylinder or cone at a strictly ordered angle. It retains the spatial
spline and active interval. Each query projects the source point onto
the frame axes, keeping axial height and choosing a continuous angle.
A short sweep uses one reference angle. When a rim returns to its
starting ray, the kernel checks each half of the parameter interval
separately and selects the reference by parameter. This keeps the two
ends of a helical turn distinct without inserting a vertex.
Queries may arrive in any order. The surface gap, angular direction and
speed bounds apply to the entire active interval. A successful projection
alone says nothing about crossings with another boundary.

At an exactly level return, a strictly positive or strictly negative
bound on every secant slope can establish that the rim meets the line
only at their shared endpoint. This can resolve a formerly inconclusive
winding check. Even a slightly tilted line needs an independent proof.

When neighboring clamped splines disagree at a shared vertex,
`TrimCurve::from_revolved_nurbs_with_vertices` can align the projection.
It replaces just the two endpoint controls in a private chart copy.
The largest displacement counts against the requested model gap.
The adjusted projection must independently pass the same angular,
radial and speed checks. The original edge remains authoritative.

**Migration for projection replay.** A general projection on a torus,
cylinder or cone can now use the same endpoint control adjustment.
When `projection.chart_vertices()` returns endpoints, use
`TrimCurve::from_projected_nurbs_with_vertices` with those controls and
`projection.target()`. Restore both signed turns. Without endpoints,
keep using `TrimCurve::from_projected_nurbs`.

If `rim.chart_vertices()` returns
endpoints, supply them to the shared-vertex constructor in canonical
order and use `rim.target()` as the total tolerance. Otherwise the
ordinary constructor is unchanged.

Migration for exhaustive matches on `TrimCurve` requires handling the new
`ProjectedRim { rim, turns }` variant. Shift `turns` by whole revolutions to
choose the seam copy for this use. The original source, interval and support
must agree when the body is validated. Keep using `from_generator_nurbs`
for edges running along a fixed angle.

**Migration.** A successful projection can now span a full revolution
or more when each half travels strictly less than one turn. Check the
unwrapped bounds if a consumer requires a shorter sweep. Face validation and
meshing can now admit a rising strip beyond one turn on a cylinder or
cone. The proof encloses the whole loop in a strip narrower than the
axial rise of one turn. Ordinary loop simplicity checks still apply.
Unresolved winding, possible reversals and passage through the axis
remain unsupported.

`TrimProof::CylindricalGraphs` also covers full cylinder bands with two
axial seams and piecewise rims containing projected splines. Each rim
must traverse the whole turn in order. Every piece contributes its full
height enclosure to the separation check. Overlapping bounds can yield
`SeparationUnresolved` even for valid faces. This is an extension of the
existing proof kind. Callers matching it must allow non-harmonic rims.

**Migration.** Exhaustive matches on `TrimProof` must also handle
`RimSegment` (`rimSegment` in the authoring bridge). This proves the
winding and separation of a projected rim and its straight chart chord
on a cylinder or cone. The rim must travel monotonically through less
than a turn and stay strictly on one side of the chord between its ends.
A harmonic height over an affine angle can also bound a segment.
After subtracting the chord, its derivative must have strictly opposite
signs at the two ends. For a projected spline, a sloping chord requires
a single whole rational quadratic. A horizontal
chord can close a chain of whole rational Bézier spans. Adjacent spans
must meet exactly off the chord. Tangency is allowed at the two outer
ends. The chord's 3D edge can be circular.

A cylinder between separated angular graphs can use the same angular
sampling margin as a rectangle. Independent edges can also use the
smooth-span chord bound when the uniform schedule contains every possible
spline corner exactly. Coupled schedules and optional quality refinement
retain the general bound. Existing calls need no changes. Counts can
decrease, so use `RealizedBody::edge_chains` for source correspondence
instead of retaining sample indices across realizations.

### Nearly tangent planar returns

Use `Body::adjust_planar_returns` with explicit face IDs and an
`ArcAdjustment` to try opening a return between adjacent arcs or an arc
and a line. The result keeps the original topology and roles. Each edit
identifies the face, loop, coedge and edge, and bounds spatial movement
and whole-edge disagreement in model units. Check the candidate's
`report.status()` independently of the original inspection. Even
`Verified` still requires separate global intersection and orientation
checks. Reading and inspecting a body never applies these edits.
