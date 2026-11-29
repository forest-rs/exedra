# exedra_constructive

Constructive geometry head: an immutable, content-addressed recipe IR with
deterministic tessellation into Exedra meshes.

`NodeKind::Implicit { field, bounds, placement }` is a solid given by an
`exedra_implicit::Expr` field: shapes, profiles, sharp and smooth combinations,
placements and `Tagged` parts, as data. Evaluation meshes it by restricted
Delaunay refinement (`exedra_isosurface`) within `bounds`, or the box the
field's claims bound it by, at `EvalPolicy::implicit` resolution: `cells`
along the longest side, 32 by default, so one policy suits leaves in any units.
Creases stay sharp and are marked so; faces carry the regions of tagged parts
as face regions and `Feature::ImplicitRegion` provenance. Each leaf's meshing
report is in `GeometryReport::implicit_meshes`, cache hits included, and an
incomplete mesh adds an `eval.implicit.incomplete` warning. Text and JSON
interchange encode the field as a tree, rebuilt through the field types'
constructors.

`NodeKind::UvMap { child, mapping, options }` authors either built-in corner UV
channel on imported or constructed meshes, including complete groups.
`RecipeBuilder::map_uv` supplies default channel and angular policies. Mapping
uses the child's local evaluated coordinates before ancestor placement, so
later transforms and instances carry the texture with the mesh.

The shared kernel supports existing coordinates, planar, box, per-face,
cylindrical, spherical, toroidal and perspective projections, plus affine
transforms, pivoting, composition and bounds fitting. Options select the
source/target UV channels, per-face seam lifting and pole recovery. Projection
does not unwrap or pack islands. Perspective refuses points behind the near
depth and does not test occlusion. Missing source coordinates are typed failures.

Source correspondence, material assignments, topology and construction ancestry
survive. Counters expose mapping passes, writes, unchanged values, seam lifts,
pole repairs and normal fallbacks. Single-body results use the evaluation cache;
complete groups reuse authoring scratch between bodies. Occurrence materials
remain outside cached geometry. Imported primary/secondary coordinates and
normal overrides survive text/JSON interchange, including sparse coverage and
secondary storage defaults and propagation rules.

Migration: exhaustive node matches must handle `UvMap`; constructing it requires
`options` (use `UvMappingOptions::default()` for the primary channel and continuous
angular mapping). Text and JSON `uv_map` encode all parameters; older payloads
remain readable. `MeshDto` adds `corner_uvs`, `corner_uvs1`, `corner_normals`,
`uv1_default` and `uv1_propagation`; Rust literals must supply empty vectors and
`None` for the previous geometry-only payload. Its public `from_mesh`/`to_mesh`
helpers preserve these channels. Readers unaware of the new operation reject it.

This crate is the retained geometry domain: a *compiler target* for
pre-mesh construction. It keeps recipe evaluation native until an explicit
conversion produces a mesh.
External geometry frontends build recipes from kurbo-backed 2D profiles and
constructive bodies (declared boxes and cylinders, extrude, revolve, loft,
sweep, CSG, transforms, and instances); evaluation tessellates them into
`exedra_mesh::Mesh` values carrying a full provenance source map, semantic region
and material slots, and an honest fidelity report.

```rust
use exedra_constructive::{
    evaluate::{Fidelity, evaluate},
    ir::{NodeKind, Placement3, PrimitiveSpec, RecipeBuilder},
    tessellate::EvalPolicy,
};

let mut builder = RecipeBuilder::new();
let root = builder
    .add_node(NodeKind::Primitive {
        spec: PrimitiveSpec::Box {
            size: [1.0, 2.0, 0.5],
        },
        placement: Placement3::IDENTITY,
    })
    .expect("valid box");
let recipe = builder.finish(root).expect("valid recipe");

let result = evaluate(&recipe, &EvalPolicy::default()).expect("evaluation succeeds");
assert_eq!(result.bodies.len(), 1);
assert_eq!(result.report.fidelity_of(root), Some(Fidelity::Exact));
assert!(result.bodies[0].body.mesh.validate_deep().is_empty());
```

Start with `RecipeBuilder` and `NodeKind` to author a recipe, then call
`evaluate` with an explicit `EvalPolicy`. The result contains placed bodies and
a `GeometryReport`; callers should inspect both rather than treating emitted
geometry alone as success. Use the `serde` feature for host-side interchange.

The `ops` records state conventions the node kinds leave implicit:
`Extrude::forward`, `backward` and `symmetric` name which way a solid runs from
its profile plane, `Revolve::about(Axis::Z)` names the axis instead of the
native +Y, and `Primitive::centered_cuboid` centers a box whose native origin is
its minimum corner. `Csg::difference(stock, cutters)` and `Csg::union` name the
operands. Each lowers to the `NodeKind` it names and is validated by `add_node`.

`RecipeBuilder::add_node` takes a complete `Node`: the operation plus its
optional source, material, chart and issue bindings, assembled with
`Node::new(kind).with_source(source)` and similar methods. A failed insertion
leaves the builder unchanged. A spec compiler that emits a whole recipe at once
can instead fill `RecipeParts` and freeze it with `Recipe::try_from_parts`.
Table positions are ids and repeated names are refused; every node passes the
same checks as `add_node`, and errors name the refused table and item.

## Loft correspondence

`loft::correspond_profiles` prepares different line/arc profiles for the ordinary
loft APIs. A circle can meet a rectangle without manually splitting either into
the same segment count. The preparation subdivides exact source curves, retains
tags, and returns an original segment/parameter interval for every output piece.
Inputs remain unchanged. Add the resulting profiles to a recipe or pass them
directly to `tessellate_loft`.

Default correspondence follows each authored seam and normalized perimeter.
`CorrespondenceProfile::with_landmarks` instead pairs explicit boundary points:
use these to align a circle's quarters with rectangle corners, for example.
Loops and holes retain their authored order; this does not infer hole pairing,
repair profiles, or choose the intended corners. Input/output validation and
segment budgets are explicit. Refusals identify the original section, loop and
source pieces where available, including cuts too close to a corner.

Ruled and smooth lofts subdivide twisted walls under `EvalPolicy::loft`, sharing
rows around all loops to avoid cracks. Planar tapers retain a single band;
refinement rows add no shading creases. `loft_sampling` retains authored band
intervals, trajectory and side-surface bounds, and measured f32 displacement.
`within_surface_tolerance()` checks emitted side walls against the requested
bound for already-discretized profiles. Profile chord error is separate, and
this local evidence does not certify absence of distant self-intersections.

## Construction UV charts

Bind a chart with `Node::with_surface_chart` on an ordinary `Extrude`, `Revolve`,
`Loft` or `Sweep` node. `SurfaceChart::Extrude` maps walls by sampled profile distance and extrusion
height. `SurfaceChart::Revolve` maps them by angle times an explicit reference
radius and sampled profile distance. `SurfaceChart::Loft` uses the sampled
perimeter of an explicitly selected `reference_section`. Its `stations` place
the authored sections along `rest_length`: `LoftStations::SectionIndex`
distributes it uniformly per section (uneven section spacing then stretches the
chart), and `LoftStations::DatumDistance` in proportion to the chord length
between section datums. Changes of section deliberately stretch this authored
rest chart either way.
`SurfaceChart::Sweep` uses sampled profile and pre-placement centerline distances;
inner and outer rails intentionally stretch at bends. Caps use each cap's own
source profile plane. Each
wall/cap transform controls repeats per recipe unit, direction and texture phase.

Profile seams follow the authored loop start (`Loop2::with_seam`); a revolution's
angular seam is its local +X meridian, and closed sweeps close at authored station
zero. Placements preserve these rest coordinates,
including reflections. Profile distance uses sampled chords; the revolution's
angular scale describes the reference radius and stretches elsewhere. Source maps
expose this original metric via `chart_sampling(face)`. Compilation and GLB export
preserve corner UVs. Boolean results sample each output face from its source
operand's chart; cut walls therefore use the cutter's mapping. Map the stock
and cutters before the Boolean when those surfaces need different coordinates.
Incomplete source charts remain untextured. `RegionRange::has_uvs` reports actual
coverage. Source ancestry survives, and warm evaluation reuses the mapped result.

Charts are opt-in. Unsupported operations and invalid transforms fail explicitly;
f32 realization refuses collapsed chart edges or changed triangle winding. The
`surface_charts` binary in `material_gallery` exports a textured vault and vessels,
plus a draped loft and a spatial cubic rail, including mirrored occurrences.
Loft/sweep support preserves existing recipe fingerprints (schema 40). Callers
matching `SurfaceChart` handle the new variants; direct `ChartSampling` literals
add `station_distances`. Older readers reject the new metrics explicitly. See
[chart semantics and migration](docs/adr-0023-construction-surface-charts.md).

## Vertex displacement

`NodeKind::StretchVertices { child, steps }` moves positive-side vertices of
open or closed triangle meshes without changing topology. Each step contains a
plane and signed displacement along its normalized normal; all steps classify
the original input. This differs from `Stretch`, which cuts and inserts or
removes a band. UVs and material assignments survive; changed faces clear normal
overrides for subsequent derivation. Active operations refuse polygon faces
and collapsed triangles. See [stretch semantics](docs/adr-0005-stretch-semantics.md)
for composition, normals, refusals and cache behavior.

## Profile offsets

`Profile2::offset_with_policy` trims inside corners beside fitted cubics, including
line/cubic, arc/cubic and cubic/cubic joins. `OffsetPolicy::trim_tolerance` and
`max_trim_steps` control the intersection search. `OffsetResult::trims` reports
parameters, positional enclosures and endpoint adjustments; fitted runs retain
their tags and sampling policy. Multiple intersections, tangencies, unresolved
piece-endpoint intersections and consumed geometry fail explicitly.

Migration: add the two policy fields (or use `..Default::default()`), scale
`trim_tolerance` with other dimensional tolerances, and handle `OffsetMethod::Trimmed`,
`OffsetBudget::TrimSteps`, and `OffsetWork::trim_steps`. The former blanket
`OffsetCornerUnsupported` failure is replaced by `OffsetTrimUnresolved` and
`OffsetTrimAmbiguous`. See [numerical trim semantics](docs/adr-0021-cubic-offset-trimming.md).

## Authoring coordinates and diagnosing boundaries

Closed planar surrounds use the ordinary `NodeKind::Sweep` with
`Path3::MiteredPolyline`. Supply `closure: PathClosure::ClosedPlanar { normal }`,
unique stations without a repeated endpoint, `section_origin` in profile
coordinates, and `CapMode::None`. The existing `section_x` controls the starting
roll. The closing corner gets the same bounded miter and local checks as the
other corners, sharing vertices without seam caps. Curved sections and holes
are supported. The `closed_surround` binary in `constructive_probe` exports a GLB
example. Global self-intersection certification remains outside this contract.

`Path3::Curves` accepts the same datum and closure, plus `PathJoin::Smooth` or
`PathJoin::Miter { limit }`. An arched surround can combine straight runs, tangent
arcs and sharp base corners. Closed curves explicitly end at their exact starting
point; no fuzzy snapping closes a gap. Smooth seams share one ring without caps
or a final twist. Sampling records authored corners separately from curved spans.
Migration: existing curved paths add a zero `section_origin`, `PathClosure::Open`
and `PathJoin::Smooth`; schema 38 invalidates old fingerprints. See
[closed curved sweep semantics](docs/adr-0022-closed-curved-sweeps.md).

`NodeKind::Sweep::section` scales and twists the section along the path with a
`SectionLaw`: piecewise-linear `scale` and `twist` laws over normalized arc
length, applied about the section datum. Branches and tapered mouldings use
`SectionLaw::taper(start, end)`; `SectionLaw::IDENTITY` keeps the section
constant and every existing fingerprint unchanged. Laws are evaluated at the
path's stations and add none, so author enough stations for a twist. Closed
paths need laws that agree at both ends, and a controlled sweep refuses a band
the law collapses. Charts keep U on the unscaled profile perimeter. Text and
interchange write shaped sweeps as a distinct `shaped` operation that older
readers refuse. See [sweep section laws](docs/adr-0024-sweep-section-laws.md).

Use `SectionLaw::IDENTITY.with_turns(4)` for four complete section revolutions
around a closed path. The base twist law must still agree at both ends; the
integral turn count preserves winding while the closing station reuses the
first frame exactly. Base twist and winding are separate rotations, so a large
base twist cannot round complete turns away. Supply enough path stations to
keep each band below a quarter turn. Nonzero turns use `turned_sweep` in JSON and an explicit `turns`
clause in text. Rust callers using `SectionLaw` literals add `turns: 0`.
Shaped sweep walls use two planar triangles per section edge and path band;
their internal diagonal is smooth. This gives downstream Booleans a definite
piecewise planar surface when a cut crosses a twisted wall.

`Path3::xy_circle` authors the common closed XY rail. For tools placed along a
sweep, `sample_sweep_frames(path, section, &policy.sweep_path)` computes the
same one-dimensional guide used by sweep evaluation without building a surface.
`SweepGuide::closed_stations` selects actual sampled frames nearest equal cyclic
divisions and reports their realized `path_fraction`; `normal_placement` turns a
section axis into a tool placement without reimplementing the sweep's twist.
The `twisted_dogbone_ring` example uses these calls for its 21 cutters.

`SourceMap::sweep_sampling(face)` preserves source sampling policies and curved
path spans through Boolean cuts. These are original construction records,
not validity checks on the Boolean result. See [closed sweep semantics and
migration](docs/adr-0020-closed-planar-sweeps.md).

Hard evaluation failures own the failed node's source string. Smooth-loft
forward-motion refusals also retain both section labels, profile ids, authored
placements, and cubic control geometry with source segment/tag correspondence.
Errors remain inspectable after dropping the recipe. The witness explains the
existing sufficient check; it does not prove a surface self-intersection.

CSG refusals also expose `GeometryReport::csg_failures`. Each entry names the
failed node, the Boolean operation, the authored operand indices on each side
of that fold, and the typed kernel error. An invalid assembled surface carries
`BooleanError::OutputSurface` with the temporary face ID, issue, stored bounds,
a bounded face-corner sample, and its source operand face. These IDs are local
to one evaluation; use `source_operand` to locate the authored CSG input.
Callers matching `BooleanError` should handle the new variant, and callers
constructing `GeometryReport` literals should initialize `csg_failures`.

Retained loft sections now use `LoftSection::new(placement, profile)` in place
of tuples. Add `.with_source(builder.source_ref("vessel/shoulder"))` to name a
section independently of its reusable profile. JSON and text round trips retain
these labels. See [failure context and migration](docs/adr-0019-construction-failure-context.md).

Choose `builders::rect_from_corner` or `builders::rect_centered`, and the
corresponding `rounded_rect_*` builders. Circles and rings are centered at the
origin. Centered rectangles compose directly with concentric circular holes.

Draw other loops with `profile::LoopCursor`: start at an explicit point, add
`line_to`, `arc_to` (bulge), `arc_through` (three points), `arc_about` (center
and sweep) or `tangent_arc_to` (continuing the previous direction) segments,
or `line_by` and `tangent_arc_by` relative to the current point, tag the latest with `tagged`, then `close`. Closing adds a
straight segment unless the cursor ends exactly at its start. A step that has
no circle is reported by `close` with its segment index. `Profile2::with_cutouts`
adds simple filled profiles as holes by reversing them, so
`circle(r)?.translated(offset)?` places a round hole; tags travel with the
reversed segments. `Loop2::tagged` and `Profile2::tagged` tag every segment
at once, replacing the builders' index tags, so a feature can be tagged once
and then placed with `translated` as often as needed.
`profile::SegTag` reexports the shared profile tag: the same constant can select
the feature in analytic face roles after lowering, without a numeric conversion.

`Profile2::to_profile` lowers a profile into the shared
`exedra_curves::profile::Profile` that the analytic head builds exactly.
Endpoints, bulges and tags carry over, cubic segments become polynomial
Bezier segments with the same controls, and the shared arrangement checks
apply. Policy-defined segments are refused, because a policy is local to its
recipe.
Migration: the old `rect` and `rounded_rect` names are replaced by their
`*_from_corner` names for identical geometry; existing serialized recipes do
not change.

`Placement3::try_from_orthonormal_axes` checks a finite right-handed frame using
an explicit tolerance. It reports the offending axis or axis pair and measured
length/dot product through `ir::FrameError`; it does not normalize or repair axes.
`from_axes` remains available for general affine placements including scale and
reflection.

When failed triangulation finds an actual boundary contact,
`TessellateError::ProfileBoundaryContact` identifies both authored segments,
their optional tags, the sampled edge indices, and crossing versus touching.
A ground-reaching opening belongs in the outer boundary as a notch; it cannot
be a touching hole. Curve diagnostics describe the operation's sampled chords.
`Triangulate(TriError::TriangulationFailed { stage })` reports an unresolved
construction failure without inventing a boundary culprit or proving the input
invalid. See the [authoring contract](docs/adr-0018-authored-geometry-diagnostics.md)
and [hole-bridge contract](../exedra_triangulate/docs/adr-0001-deterministic-triangulation-scope.md#hole-bridge-endpoint-occurrences).
Migration: evaluation schema 40 invalidates cached output and schema-stamped
text after the shared hole-bridge fix. Exhaustive `TriError` matches must handle
the new variant; profile and recipe node representations are unchanged.

`workplane::face_workplane` builds an orthonormal frame on a face or connected
planar region. Callers author the origin and X direction in body coordinates;
face winding supplies +Z. Operand-qualified regions disambiguate reused Boolean
region numbers. Workplanes expose local/body transforms, placements for local
feature offsets, selected face IDs, measured planarity, and a revision check.
Resolved workplanes are snapshots. `WorkplaneAttachment` retains a semantic
surface selector, projection line, and preferred X direction, then resolves a
fresh workplane after recipe changes. No transient face ID is retained.
Nonplanar, disconnected, degenerate, or ambiguously selected patches are refused.
This additive API needs no migration. See the `face_workplane` GLB example for
holes and collars positioned on an angled panel using face-local coordinates.

`extrude::extrude_to_plane` creates a closed extrusion along a profile
placement's +Z axis, stopping at an authored plane in body coordinates. Holes,
wall regions, and source features survive; the terminating cap has the ordinary
end-cap region and `Feature::CapEnd` provenance. The operation computes its own extent
and refuses parallel, backward, crossing, or numerically unrepresentable cases.
It returns the body and the terminating section with accuracy/work measurements.
`NodeKind::ExtrudeToPlane` retains the same operation in a recipe.
`NodeKind::Pocket` retains a blind pocket: a filled region, drawn in a closed
extrusion's profile coordinates, removed from its start or end cap to a depth
below its height. Pockets chain, each taking the previous as its base. Mesh
evaluation subtracts the region's extrusion, reaching past the cap so the cut
never shares its plane; `exedra_compile` builds the same pockets natively.
`NodeKind::PlaneCut` retains one capped half-space of a child. Planes use node-local
coordinates after child transforms, before ancestor transforms.
The `extrude_to_plane` example in `constructive_probe` exports hollow supports
terminating at one inclined plane.

For evaluated bodies, `section::section_body` extracts planar regions with holes
and per-edge source features. `section::split_body` returns both capped halves
of the triangulated mesh, with an explicit plane, distance tolerance, finite
work budgets, and caller-selected cap region/material. Contacts within tolerance
are typed failures. These operations preserve surviving surface attributes and
clear source sampling evidence on derived bodies; they do not certify distant
self-intersections. See the `section` rustdoc example and the `plane_cut` binary
in `constructive_probe` for an oblique cut through a smooth loft.

`PlaneSection::to_profiles` turns each filled region into an owned `Profile2`,
placement and segment-source table, ready for extrusion, sweeping or authored
loft correspondence. Holes and disconnected regions remain distinct, and every
polyline sample is preserved. `profile_section::profiles_from_mesh_section`
accepts sections from `exedra_mesh_ops` with the same conversion. These are
copies of evaluated boundaries, without a retained dependency on the source body.

## Retained attachments and clearance

`NodeKind::OnWorkplane { support, child, attachment }` evaluates one complete
support body, resolves the authored workplane, and places the child in that
frame. The support is not emitted by the attachment node: include it in a group
or Boolean when needed. `EvalPolicy::workplane` supplies accuracy and work limits.
`GeometryReport::attachments` records resolved local frames and planarity evidence.

`SurfaceSelector::EndCap` follows original terminal-cap provenance through profile
changes, placement, and Boolean face splits. `SourceEndCap("panel/body".into())`
qualifies that role by the opaque source label on its generating recipe node;
`SourceStartCap` does the same for the start cap, and `SourceFloor` names a
pocket node's floor, `Feature::PocketFloor`, which no cap selector matches.
Name the extrusion, pocket or other surface-generating node, not a transform,
instance, or Boolean wrapper. Qualified
labels must be unique among reachable recipe nodes. Whole-recipe fingerprints
include this naming context; node fingerprints still support subtree reuse. A shared definition counts
once; disconnected occurrences still fail the connected-patch check. Missing,
disconnected, nonplanar, and ambiguous targets are refused without a fallback.
`SourceMap::surface_origin` exposes original feature and source independently of
`face_feature`, which retains immediate Boolean operand attribution. Difference
may reverse a surviving surface's winding without changing its ancestry. Other
topology-changing operations do not yet promise to retain this additional ancestry.
See [ADR 0015](docs/adr-0015-boolean-surface-provenance.md).

An attachment origin is the intersection of its selected plane and the authored
infinite line `anchor + t * projection`. Both signs of `t` are allowed. The
preferred X direction controls roll. All inputs use node-local coordinates;
ancestor transforms place the completed result. The origin may lie outside the
patch, so attaching a frame alone does not prove a feature fits.

`clearance::PlanarPatch::from_workplane` extracts and checks the selected patch's
outer boundary and holes. Reuse the patch to measure circular footprints with
`circle_clearance(center, radius)`. The result gives a signed containment margin,
nearest boundary point, source edge/features, and measured work.
`classify(minimum, tolerance)` distinguishes satisfied, violated, and within the
decision tolerance. A near-threshold result is not silently accepted.

Measurements use the evaluated polygonal boundary in orthonormal workplane
coordinates. They do not certify analytic curve error, three-dimensional bore
clearance, or wall thickness. Crossings, contact, invalid nesting, stale source
maps and exhausted work budgets are explicit errors.

Run `cargo run -p material_gallery --bin semantic_attachments` for four retained,
Boolean-drilled panels: baseline, resized, tilted, and a narrow panel with two
clearance violations. It exports canonical recipes, a measured report, and a GLB
with colored mounts and nearest-boundary witness strokes. The displayed bodies
and measurements come from one shared query snapshot.

Migration: schema 34 invalidates earlier evaluation fingerprints and canonical
text. Workplane selectors and attachments now own optional source labels and
are `Clone` rather than `Copy`; clone them when reusing owned values. Existing
operand-qualified regions keep their immediate-Boolean meaning.

## Inspecting surfaces and diagnosing attachments

`workplane::inspect_surfaces` inventories surviving cap and region selectors.
Each entry includes original source labels and roles, unknown-ancestry counts,
connected patches with snapshot-local face IDs, measured planes, and a selection
status. It does not pick an anchor, roll, or replacement target. Several selectors
can cover the same faces. This inventory covers semantic cap/region selections;
individual transient face queries remain available through `face_workplane`.

A successful entry means one geometrically valid planar patch under the recorded
inventory policy. Authored frame inputs and resolution budgets still need checking.
Absent selectors are not evidence of why a surface is missing: it may have been
removed, never authored, or lost its provenance. Nonplanar or ambiguous entries
remain inspectable, with evidence; exhausted global budgets fail the whole query.
`SurfaceInventoryPolicy` limits scanned faces, corner visits across overlapping
selectors, and output selector count. The result retains effective policy and work
statistics.

`WorkplaneAttachment::resolve` and `face_workplane` now return `WorkplaneFailure`.
Its `selection` is the requested selector, `kind` is the existing coarse category,
and `evidence` distinguishes duplicate source labels, disconnected patches, mixed
Boolean operands, measured nonplanarity, and the exact exhausted resource/limit.
Other categories carry `WorkplaneEvidence::None`. Face IDs in evidence refer to the
queried body; use assembly snapshot ownership before applying them elsewhere.
Retained `OnWorkplane` errors carry the same failure in `TessellateError::Attachment`.

Migration: evaluation schema 35; regenerate evaluation caches and schema-stamped
text. Match `failure.kind` for existing error-category handling and inspect
`failure.evidence` for recovery. Workplane corner limits now count both connectivity
and geometric analysis, visiting every selected corner twice on success. Increase
explicitly tuned limits accordingly. No recipe node or selector encoding changes.
See [ADR 0016](docs/adr-0016-surface-inspection.md).

## Materials through Booleans

Slots are opaque recipe-local IDs. CSG preserves the slot of each surviving
source face independently of its geometric `FACE_REGION`:

- **Difference:** retained minuend surfaces keep the minuend's assignment;
  exposed cutter surfaces keep the cutter's assignment, with winding reversed.
  Several cutters are unioned in operand order before subtraction.
- **Union:** exterior pieces keep their source assignments; internal surfaces
  disappear. Where equally oriented surfaces coincide, the earlier operand wins.
- **Intersection:** each retained boundary piece keeps its source assignment.
  Equally oriented coincident surfaces again use the earlier operand.
- Oppositely oriented contact surfaces disappear in union/intersection;
  difference retains the minuend's touching surface and its assignment.

CSG does not create a separate cap material: a newly exposed closing surface
comes from an operand face, including an extrusion's cap, and carries that
face's slot. Groups used as operands are unioned in child order. Nested CSG,
mirrors, transforms, instances and mesh stretch preserve face assignments;
stretch bands inherit the surface they extend. Unsupported geometry still
produces typed diagnostics and an envelope-only result.

Read `PlacedBody::material_for_face(face)` for the effective slot. The sparse
`TessellatedBody::face_materials` map stores authored face overrides;
`PlacedBody::material` is the occurrence's default for missing entries.
An unassigned surface inherits the nearest ancestor assignment, or remains
unassigned for assembly region/default binding. Ancestor defaults are resolved
after geometry caching, so changing them cannot reuse another occurrence's slot.

`RecipeBuilder::material_slot` interns equal names in first-registration order.
CSG neither renumbers that table nor merges distinct IDs; unused declarations
remain in the recipe. Only surviving faces have output assignments. Assembly
compilation emits ranges in `(region, slot)` order, unassigned first. GLB export
deduplicates resolved material keys in first-use order; callers may deliberately
bind several slots to the same key.

Migration: callers that read `PlacedBody::material` as a whole-body assignment
must resolve each face instead. Evaluation schema 16 invalidates cached
fingerprints because mixed-slot CSG now emits geometry. Exporting a bare `Mesh`
discards this constructive slot map; use assembly compilation to retain it.
`SourceMap::new` and `face_features()` use live element iteration order, not
arena slot indices. Lookup by ID handles deleted slots through a sorted live-ID
table (O(log n)); use the lookup methods rather than indexing the feature slice.

Design commitments (see the [constructive-domain scope](https://github.com/forest-rs/exedra/blob/main/crates/exedra_constructive/docs/adr-0001-constructive-domain-scope.md)):

- **f64 construction, f32 emission.** All construction and evaluation happen
  in f64 (kurbo-native); the single narrowing to `[f32; 3]` happens at mesh
  emission and is documented.
- **Determinism as a contract.** Evaluation trig always routes through
  `libm` — even in std builds, and in the mesh operations evaluation calls,
  whose `libm` features this crate enables — and arc discretization is owned
  here rather than delegated to kurbo's trig, so identical recipes produce bit-identical
  meshes on every platform. Content hashes incorporate an evaluation schema
  version so discretization-rule changes invalidate caches explicitly, never
  silently. kurbo never supplies mesh coordinates or hash input; during
  evaluation it only validates the profiles exact stretch rewrites, and a
  profile it rejects falls back to mesh stretch, so a kurbo change (or, for
  arcs, its `std` trig backend) could flip a borderline stretch between the
  two.
- **Closed by construction.** Profiles are endpoint-chained cyclic segment
  lists with bulge-parameterized arcs: both endpoints of every segment are
  stored exactly, so loop closure is structural, not tolerance-based.
- **Opaque source identity.** Frontends attach their own source references,
  policy ids, and issue ids; this crate round-trips them through source maps
  and reports without ever parsing them. No source-domain vocabulary lives
  here.
- **Structural mirrors.** `Recipe::mirrored` immutably wraps a frozen recipe
  in a constructive mirror. Existing ids and provenance remain stable, while
  assembly placements stay proper-rigid and mesh winding is repaired during
  constructive evaluation.

## Convex edge finishes

`NodeKind::EdgeFinish` applies a `RoundPolicy` to one completely evaluated
child body. Use `EdgeSelection::SharpEdges` for every authored sharp edge, or
`RegionBoundaries(vec![[a, b]])` for an explicit boundary between stable face
regions. Region pairs are sorted and deduplicated before fingerprinting.
Each pair must identify one connected boundary with one source feature per
side; missing and ambiguous targets are errors.

After a Boolean, use `OperandBoundaries` to qualify each region by the operand
that produced it. A box panel and box cutter can keep their ordinary region
numbers. For the recessed-door example, operand 0 is the panel and operand 1
is the cutter:

```rust
use exedra_constructive::edge_finish::{EdgeSelection, OperandRegion};

let rim = EdgeSelection::OperandBoundaries(
    [1, 2, 5, 6].map(|region| [
        OperandRegion { operand: 0, region: 4 }, // panel front (-Y)
        OperandRegion { operand: 1, region },   // cutter wall
    ]).to_vec(),
);
```

Operand indices follow the producing CSG node's declared `operands` list,
including operands that contributed no faces. They are local to that Boolean;
a later CSG operation assigns new operand indices. Transforms and edge finishes
retain the attribution. This does not select leaf nodes inside grouped or
nested operands. If one qualified pair names disconnected boundaries, selection
still refuses; separate cutters should be separate operands when they need
separate selection. Equal region numbers on different operands are valid.

A rail with all sharp edges filleted uses the whole-body selector:

```rust
use exedra_constructive::edge_finish::{EdgeSelection, RoundPolicy};
use exedra_constructive::ir::{NodeKind, Placement3, PrimitiveSpec, RecipeBuilder};

let mut recipe = RecipeBuilder::new();
let rail = recipe.add_node(NodeKind::Primitive {
    spec: PrimitiveSpec::Box { size: [0.09, 0.2, 2.0] },
    placement: Placement3::IDENTITY,
}).unwrap();
let mut policy = RoundPolicy::fillet(0.006);
policy.chord_tolerance = 0.00002;
let finished = recipe.add_node(NodeKind::EdgeFinish {
    child: rail,
    selection: EdgeSelection::SharpEdges,
    policy,
}).unwrap();
let recipe = recipe.finish(finished).unwrap();
```

Dimensions use the recipe's units. Finishing happens in the child's coordinate
space before outer transforms or assembly placement. A scale outside the
finish scales the finished shape; a scale inside changes the input geometry
before the radius is applied. Finished bodies are cached independently of
ancestor material defaults. All target and policy fields participate in the
recipe fingerprint.

Replacement faces retain their source feature, region and material slot. New
bands and corner patches inherit the first contributing face in ascending
input-ID order; an explicit `RoundPolicy::region` overrides only their region.
Opaque slots still resolve through the existing per-face material API. Source
features refer to the child body, while the finish node can carry its own
`with_source` identity. Generated vertices take the first incident source
feature in feature order; surviving vertices retain their previous feature.

Fillet normals follow the sampled circular/spherical surfaces; chamfers and
transverse end rims remain hard. Set assembly `CompilePolicy::normals` to
`NormalsSource::CustomOrDerived`. Surviving corners retain their exact UVs, and
trimmed faces interpolate their source charts. Bands and patches project onto
the first source face's UV chart, matching material ownership; chart boundaries
are marked as seams. Projection stretches textures toward perpendicular
tangencies and can fold beyond them; it does not provide an arc-length unwrap.
Incomplete or non-finite charts supply no new UVs; untextured inputs remain untextured.
`finish_edges` exposes the same operation for
a standalone tessellated body and returns typed failures without changing it.

The supported examples include a box rail with all convex edges filleted, a
box-like foot with a selected exposed edge chamfered, and the square rim of a
Boolean-cut door recess. A rounded 2D profile
extruded along the rail remains a different operation: its end perimeters
stay sharp. Oversized radii, boundary edges, affected non-planar faces and
unsupported junctions are refused. Convex open chain ends must meet one end
face; CSG can split that face and make the end unsupported.
Closed rims with unambiguous operand/region pairs avoid these selection and
end-face limitations. For a square rim, set `policy.max_tangent_turn` to `FRAC_PI_2`;
the default remains 0.7 radians. Consecutive edges with a shared planar flank
and equal dihedral angles receive exact miters. Fillet normals retain the
crease between adjoining cylinders, and automatic band counts also bound
chord error along the elliptical miter seam. Operand-qualified selection avoids
region collisions without changing the supported rounding geometry. General
concave corner blends and self-intersecting curved strips remain outside this scope.

Straight concave shoulders of through housings and notches can be filleted or
chamfered using the same selections. They add material into the internal corner,
with the fillet's cylinder center on the void side. Collinear chain subdivisions
and triangulated end caps perpendicular to the chain are supported; existing cap
materials and UVs are retained, and new cap triangles inherit the first incident
cap face's chart and material. Concave bends, closed rings, and mixed corner junctions remain
explicit refusals. Separate convex and concave chains can finish in one pass.
The setback must fit before the next existing end-cap boundary vertex. Nearby
geometry entering the swept triangle enclosing the added arc is conservatively
refused, even if it lies just beyond the arc itself.

Migration for concave finishing: selections and recipe encoding are unchanged,
but straight concave targets that previously refused now add material.
Evaluation schema 23 invalidates cached geometry and older text dumps.
Schema 24 additionally invalidates robust triangulations that contained
almost-collinear ears; those faces now retry with constrained Delaunay
diagonals while preserving their boundary vertices.

Migration for qualified selection: existing `SharpEdges` and `RegionBoundaries`
calls keep their selection behavior and encoding. Exhaustive matches must handle
`EdgeSelection::OperandBoundaries` and
`EdgeFinishError::AmbiguousOperandSelection`. Rust DTO callers wrap numeric
boundary lists in `EdgeBoundariesDto::Regions`; qualified lists use `Operands`.
The JSON `boundaries` field retains numeric pairs or accepts pairs of
`{"operand": 1, "region": 5}` objects. Older readers reject these objects;
they cannot silently fall back to finishing every sharp edge. Constructive
text uses the explicit `operand_boundaries` selector.

Migration: evaluation schema 22 invalidates cached output for rim finishes that
previously refused because replacement faces temporarily pinched a boundary
during insertion. Separate pocket rims can now finish together or in sequence.
It follows schema 21's planar-flank miters and schema 20's UV
transfer change, which removed the unconditional `eval.edge_finish.uv_deferred`
note. Regenerate
persisted constructive text with the current schema. Existing recipes need no
field changes. Callers that supply their own unwrap can continue overwriting
the finished faces' UVs; new faces no longer necessarily have missing UVs.
The runnable comparison is
`cargo run -p material_gallery --bin edge_finishes -- target/edge-finishes`.
Exhaustive `NodeKindDto` matches must handle its new `EdgeFinish` variant.

Polygon mounting footprints use `PlanarPatch::polygon_clearance` with an explicit
work policy. Results distinguish containment from nearest boundary distance and
carry source witnesses for crossings, exterior intervals and covered holes.
The `footprint_clearance` example queries retained snapshots and exports a GLB.

## License

Apache-2.0 OR MIT

### Planar measurements

`PlanarPatch::measure()` and `PlaneSection::measure()` report material area,
total perimeter (including holes), area centroid, local XY bounds, and edges
examined. Holes subtract area; disconnected section regions contribute together.
An empty section has zero area/perimeter and no centroid or bounds. A centroid
can lie in a hole or outside a concave region.

Queries reuse stored polygonal boundaries without allocation or retessellation.
Lengths use body units and areas use squared body units. Coordinates use the
owner's frame; retain the patch or section for that frame and source evidence.
Results describe evaluated polygons, not analytic curved-surface measurements.
See [the measurement contract](docs/adr-0017-planar-measurements.md).

## Reusable profile authoring

`Profile2::with_cutouts_at(&template, offsets)` places one reusable filled
cutout, preserving its tags and reporting an invalid translation by its iterator
position. It builds the combined profile without a temporary collection of
placed profiles. `LoopCursor::close_mirrored(MirrorLine::Vertical(x))` (or
`Horizontal(y)`) joins an open outline to its reversed reflection. Seam
endpoints must lie exactly on the line; curves, handles and tags survive.
`Profile2` implements the shared `IntoProfile` input seam, so native geometry
can accept it directly while keeping validation and unsupported-curve errors.

`path::PathCursor3` authors an ordinary `Path3::Curves` by endpoint and tangent.
For example, start at `[0, 0, 0]` heading +Y, call
`tangent_arc(40.0, PI, [0, 0, 1])`, continue with another radius/sweep or
`line_by`, then `finish(section_x)`. Centers and intermediate endpoints are
carried by the cursor. It shares analytic arc evaluation with sampling,
including exact full-turn closure. Smooth joins remain the default; sharp
corners require an explicit miter policy. This improves authoring without
changing the sweep's geometric capabilities or hiding its foldover refusals.
