# Exedra Compile

Content-addressed geometry compilation and retained queries, independently of
assembly or scene composition. Supply borrowed `PartInput` records containing
caller-owned diagnostic keys and recipes, baked meshes or installed native models. The service owns no
hierarchy, occurrence placements, appearance binding or persistent scene identity.

`PartCompiler::compile_parts` produces triangle buffers and complete recipe
reports. `compile_snapshot` additionally retains topology and source maps for
sections, semantic surface inspection, attachments and clearance queries.
`GeometrySnapshot` contains geometry only; callers retain placement separately.

Inputs use snapshot-local `PartId` handles. `CompiledParts::validate_for` checks
counts and captured source identity without evaluating or rescanning geometry. Content and policy hashes
retain their existing encodings; moving ownership does not invalidate compiled
content identities. Diagnostic keys are excluded from sharing.

Cloned geometry snapshots share their tables in constant time. Fresh snapshots
create fresh selection scopes even when geometry is reused. Snapshot bodies,
workplanes and inspected surface evidence survive compiler eviction and remain
`Send + Sync`. Re-resolve authored attachment intent after geometry edits.

`GeometrySnapshot::part` retains one input without retaining unrelated input
buffers. Body handles and per-part views share the parent snapshot's query scope.

The compiler defaults to explicit caller-controlled retention. Use
`with_capacity` for an entry budget, `clear_cache` to release entries, or
`mark_part_changed` to evict content from the last successful input ordering.
A single pending set replaces channel-based invalidation. Cache eviction never
invalidates held snapshots. Counters distinguish compilation, hits, evictions,
triangle extraction and attribute/tangent fallbacks; reports on cache hits retain
the original evaluation measurements. Render-only entries retain no topology;
upgrading one to a query snapshot evaluates once.

For mesh inspections that must match compiled triangles, use
`CompilePolicy::extraction_params()`. Compilation uses robust polygon
triangulation; the kernel's default is a fan. The returned settings also expose
normal selection, UV fallback, carried attributes and tangents. Stored-UV quality
surveys do not synthesize missing-coordinate fallbacks.

`CompilePolicy::max_render_vertices` optionally caps delivered vertices **per
compiled body**, after normal, UV, attribute and tangent splits. Native
`max_vertices` separately limits working topology; it cannot bound split render
buffers. `CompileError::RenderVertices` identifies the input key, body, stage,
maximum and proven required-count lower bound. Refusal stops at the first excess
unique vertex; it does not compute the full uncapped count or cache a partial
part. The limit joins the policy key. `None` retains uncapped extraction.
This is not an aggregate assembly or total-memory bound: triangulation,
normal/tangent derivation, deduplication scratch and indices use other storage.

Existing Assembly compilation is an adapter over this service. Standalone
callers can use these records and snapshots directly without creating an
`Assembly`. The crate is `no_std` with `alloc` and requires
pointer-width atomics; the `std` feature forwards host support to dependencies.

## Retained native models

Install an immutable analytic construction with `NativeSource::from(extrusion)`
and `PreparedSource::new(PartSource::Native(native.clone()))`. Extrusions,
revolutions, sweeps and ruled lofts retain their original typed geometry and source
roles. Canonical source identity is captured once at installation, independently
of display tolerance. Cloning the source shares that installation.

`CompilePolicy::native` explicitly controls native realization accuracy and work
budgets. Compile the same prepared input at coarse and fine tolerances; each
snapshot retains its mesh and `native_realization()` report/correspondence while
`SnapshotBody::native()` exposes the original immutable constructor. Native area
and volume queries avoid meshing. Unsupported measures return a typed
availability error: area and volume of ruled lofts and of bodies installed
without exact integrals (such as through `from_body`), and any
extrusion measure that a Bezier segment would make an estimate. Use the original typed extrusion for tagged floor queries and generic-body CAD export.
`NativeSource::face_tags(face)` yields distinct authored tags without allocation,
including both source-section labels on loft walls.
`NativeSource::planar_frame(face)` queries the oriented supporting plane across
construction families and explicitly refuses curved faces.
`conservative_bounds()` encloses native supporting domains after occurrence
placement, independently of display tolerance. It can include space outside
trims, partial angular faces and rotated source boxes; it is not a tight extent
or a material-classification query.

`native_render_face(triangle)` follows the actual grouped render index buffer.
It returns a source-scoped native selection, without inferring provenance from
render regions or requiring a draw group per native face. Native selections
survive tolerance changes and eviction. A freshly installed equal-content source
can share cached render buffers but rejects the earlier source's native selections.
Mesh workplanes and other mesh query selections retain their existing per-snapshot
scope. The mesh source map describes the realized mesh; native provenance comes
from the explicit native correspondence record.

`CompileCounters::native_realizations` counts real cache-miss/upgrade work.
`native_storage()` surveys distinct sources retained by cache entries separately
from display buffers. Its boundary payload byte count excludes construction
records, allocator overhead and spare capacity; it is not total heap residency.
Held sources and snapshots can outlive cache eviction and remain usable.

## Native recipes

`NativeSource::from_recipe(&recipe, &NativeLoweringPolicy::new(profile_policy))`
builds a constructive recipe's root natively, so its measures, selections and
STEP export are exact. Lowering builds:

- extrusions of profiles, with any `AxialFinish`es and `Pocket`s applied,
  revolutions, constant-section sweeps and ruled lofts, under rigid
  transforms, with segment tags carried to face tags, a finish's transition
  tag to the faces it makes and a pocket's own tag to its floor and walls;
- `OnWorkplane` attachments, placing the child on its native support's cap or
  pocket floor, named as mesh evaluation names it, in the same frame, resolved
  against the face's frame as `NativeSource::planar_frame` reports it, so that
  a child authored on that frame's origin and X stands exactly on the face and
  keeps its support's axes, wherever the support lies; selected faces are judged
  one plane in the support's own coordinates; the support is not emitted;
- `Csg` nodes where they are exact: unions, intersections and differences of
  bodies whose axes agree exactly, each possibly reversed, by their exact
  arrangement, and differences whose cutter is a circular
  extrusion reaching past the base's
  conservative bounds at both ends, by a through cut, with faces keeping their
  operands' tags and the result measured exactly;
- `Bore`s, by the exact stepped bore, and `Passages`, by the exact through cut
  of one cylinder or the joint cut of several parallel ones, measured exactly,
  their faces tagged with the node's tag, keeping the clearance the node asks
  for in place of the policy's;
- `PlaneCut`s of convex polyhedra, by the exact half-space cut, keeping the half
  asked for, with the cap tagged with the cap's tag; the cut reports no
  integrals, so the cut body's measures are unavailable.

Every relation lowering needs, an operand into another's coordinates, a
cutter's axis into the body it cuts, or a plane, bore or passage authored in a
node's coordinates into its child's body, comes from the structure that placed
them: the chain of placements from the node's coordinates down to each body,
through every transform and every support's face. Placements two chains share
are taken off both; the rest are applied exactly, in expansion arithmetic, and
taken back by their exact inverses, a turn's adjugate over its determinant,
never by its transpose. The result rounds once: correctly where every turn
taken back is a signed permutation, and otherwise within a few units in the
last place of the result itself. A plane is moved into the body as authored and
only then made unit, so a non-unit normal far from the origin cuts where it
says. Whatever two chains share cancels exactly, so a relation depends only on
what differs between them, however far from the origin the bodies lie, and no
relation is read off frames composed out to the world. Past what two chains
share, a placement next to its `rigid_inverse`, the turn transposed and the
translation turned back, either way round, is taken for the identity the pair
stands for and cancels exactly, as it does in a body's reported frame: so an
operation can be written in a placed solid's own coordinates, beneath its
placements, over a node they place, with their inverses between, and siblings
under one placement stay related through it. A relative
turn whose axes match exactly, each possibly reversed, is that signed
permutation exactly, and an arrangement takes nothing else; turns are compared
as authored, so an exact quarter turn and the `f64` one, whose cosine is not
quite zero, are different turns and are refused, unless both are composed into
one placement beforehand, where they round together. Nothing is snapped. A
chain longer than the policy's depth, as a node turned or stood on itself again
and again makes, is refused as `Depth`. A recipe built far from the origin
builds, in each body's own coordinates, exactly what it builds at it. The exact
arithmetic holds for values between about `1e-307` and `1e300`.

The lowered source takes the label of the node that produced its body, as mesh
evaluation attributes it, so a snapshot resolves it by that label either way.
`NativeSource::lower_recipe` returns the same source as a `LoweredRecipe`, with
the origin of each cap, pocket floor, bore shoulder and floor and cut cap,
followed through every later operation under the label of the node that
generated it, and each `NativeOperation` that combined or cut the bodies it is
built from, with its analytic report; an attachment's support is not emitted, so
the operations that built it are not reported. A subtree several nodes share at
one depth, as both operands of a union of a node with itself, or a solid that is
both an operand and the support of a boss attached to it, is built once, so
lowering does work polynomial in the recipe, not exponential in its depth.
Attachments select by those origins, so a cap trimmed by a
Boolean is still its node's cap; the selected faces must form one connected
patch on one plane, as mesh evaluation requires. Where a Boolean merged surfaces
of different origins into one native face, which keeps no boundary between them,
the face stands for none of them: `LoweredRecipe::merged` lists such faces.

Lowering is the caller's explicit choice. A caller that requires exact geometry
propagates `NativeLoweringError`, which names the first node that has no native
construction, asks for something native construction would not keep (a
material, chart, issue, open caps, a varying sweep section, smooth loft
interpolation, a region attachment, a merged surface or a cut cap's material),
is a transform that, composed with those above it, scales or reflects, whose
construction refuses its parameters, with that construction's own error, or
whose exact result is empty; a caller that prefers exact geometry falls back
to `PartSource::Recipe`, whose mesh evaluation covers every node. Booleans,
attachments and cuts nest at most `NativeLoweringPolicy::max_depth` deep.

## Input identity

Build inputs with `PartInput::new(key, source)`. The constructor captures
content identity once; its immutable borrow prevents source edits while the
input exists. For repeated compilation, install a source in
`PreparedSource::new(source)` and use `PartInput::prepared(key, &prepared)`.
Prepared sources keep geometry and fingerprint together, so cache hits and
validation do not scan baked attributes again. To edit, consume with
`into_source`, then install a new prepared source. Assembly uses this same
installation boundary for part registration and replacement.

Native measure results are positive and finite when available. Unsupported family queries
return `NativeMeasureError::Unavailable`; a supported calculation failing to produce a positive finite result returns `NumericLimit`, naming the family and measure.
Other queries on that immutable source remain available.

## Native construction charts

Set `CompilePolicy::native_chart` to a compatible `SurfaceChart` when compiling
native revolution, sweep or loft sources. The default uncharted path allocates
no chart coordinates or policy box. Extrusion and bored-plate chart requests
return `NativeChartError::Unavailable`; a mismatched chart operation, invalid
transform, unrepresentable metric or failed mapping retains its typed diagnosis
and the input part key. Recipes keep their node-authored charts; baked inputs
ignore this native-only setting.

`NativeSource::check_chart` provides constant-time scalar/family/reference-section
preflight. Actual metric and mapped-coordinate checks happen on a cache miss.
Loft section-index or datum-distance stations reuse the shared chart metric;
native profile/path distances come from source curves, not display chords.
All chart transforms, reference metrics and station modes join the policy key.
Native source content and selection identity do not change with the chart.

A retained snapshot's `NativeRealization::chart()` borrows the applied policy,
identical to the validated request. The policy box is shared with cached geometry;
queries do not clone it. Uncharted records carry only an empty pointer-sized field.
Authored corner UVs can split render vertices while native topology stays shared.
`SnapshotBody::native_render_face` follows the compiler's final triangle order,
including UV splitting and region regrouping. Render-only compilation retains
buffers; use `compile_snapshot` for native policy/correspondence inspection.

`NativeSource::chart_kind()` and `NativeGeometryRef::chart_kind()` report the
structural operation as a shared `SurfaceChartKind`, independently of metric
validity. `check_chart` validates the requested policy; realization establishes
actual coordinate representability. One policy applies to every native input
in that compilation call, so incompatible inputs produce a typed refusal.

Borrowed constructor views also provide `family`, `frame`, `cap` and
`planar_frame`. A transient authoring node can query its current end-cap frame
before source installation, avoiding content hashing or duplicate role scans in
the bridge. Raw face IDs remain constructor-local; durable native selections
belong to an installed `NativeSource` and its revision scope.

Construction-independent native bodies can be installed with
`NativeSource::from_body(body, frame)`. The body carries `Vec<SegTag>` per face
and unit edge metadata; its validated f64 boundary tables and local IDs remain
intact. Installation checks the rigid occurrence frame and captures content
identity independently of installation/selection scope. `NativeGeometryRef::Body`
provides the retained boundary directly. Face selections, conservative support
bounds, display realization and native STEP export use the same paths as retained
constructors. Generic bodies have no constructor caps or construction chart. Their exact
volume and area are available only when installation carried the integrals,
as recipe lowering does; otherwise they report `NativeMeasureError::Unavailable`.

`NativeSource::to_body()` and the borrowed `NativeGeometryRef::to_body()` copy
boundary tables into the tagged generic representation. They retain all local
IDs and sparse face-local trims; constructor roles become feature tags and edge
metadata becomes unit metadata. Content identity includes the full ordered trim
correspondence, including periodic chart copies, coefficients and ranges.

[Changelog](https://github.com/forest-rs/exedra/blob/main/crates/exedra_compile/CHANGELOG.md)

## Minimum supported Rust version (MSRV)

This crate requires Rust 1.89 or later.

## License

Apache-2.0 OR MIT
