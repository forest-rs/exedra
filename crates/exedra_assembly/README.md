# `exedra_assembly`

Structure head for the Exedra geometry stack: part definitions (constructive
recipes, baked meshes or immutable native constructions), instance trees with stable string-key identity,
material slot binding, content-addressed part compilation, and a flat
`RenderList` seam for drawables with placed world bounds. Compiled parts expose
once-per-part, part-local geometry accounting; render lists expose placed,
world-space accounting with instance multiplicity.

## Geometry ownership

Compilation, cache retention, extraction and geometry queries now belong to
[`exedra_compile`](../exedra_compile/). Assembly compilation is an adapter: it
supplies part records and captures placements and material bindings in the
result. Structural fingerprints remain here; geometry and policy fingerprints
retain their existing encodings.

`PartCompiler::geometry_mut` exposes the same
service for direct use. Explicit invalidation handles refer to
the last successful input list compiled through that service, including direct
calls. `EvaluationSnapshot::geometry` exposes its structure-free snapshot.

Callers needing only compilation and queries can use borrowed
`PartInput::new(key, source)` records and `exedra_compile::PartCompiler`
directly. Its `GeometrySnapshot` contains buffers, reports and retained bodies,
with no render list or placements. Keep occurrence transforms separately. The
facade's defaults select independent `compile`; enable `assembly` explicitly
for structural workflows. Neither `gltf` nor `serde` selects it. Use `assembly,gltf` or
`assembly,serde` when those optional structural adapters are needed.

Assembly remains a standalone structure/export surface with part registration,
placements and opaque material binding. It owns no evaluation or extraction
algorithm and no separate geometry cache.

`add_native_part` registers a compiler-owned `NativeSource` with explicit material
slots. Compilation retains the installed analytic model and its separate display
realization through the ordinary snapshot service. Native selections survive
display-quality changes; mesh selections keep their existing snapshot scope.
The v1 recipe/baked interchange remains unchanged: `interchange::to_dto` is
fallible and reports a native part's index, key and family instead of silently
baking or dropping it. Use a native CAD exchange adapter for that geometry.

`CompiledBody::signed_volume()` measures the existing part-local triangle buffers
without retaining topology or evaluating geometry again. The returned
`SignedVolume` records its reference point and triangle count. Apply
`measurement.transformed(&render_item.world)` to include occurrence scale and
handedness in constant time; a reflection changes the signed sum. This does not
repair winding or account for subsequent renderer rounding. Enclosed volume
requires a closed, consistently oriented boundary; a positive sum alone cannot
certify every face or component. Malformed indices and nonfinite inputs return
typed `VolumeError`s. The query is additive and shares its implementation with
`exedra_mesh_ops::measure::signed_volume`.

```rust
use exedra_assembly::{Assembly, CompilePolicy, PartCompiler, flatten};
use exedra_constructive::{
    ir::{NodeKind, Placement3, PrimitiveSpec, RecipeBuilder},
};

let mut builder = RecipeBuilder::new();
let root = builder
    .add_node(NodeKind::Primitive {
        spec: PrimitiveSpec::Box { size: [1.0; 3] },
        placement: Placement3::IDENTITY,
    })
    .expect("valid box");
let recipe = builder.finish(root).expect("valid recipe");

let mut assembly = Assembly::new();
let part = assembly.add_recipe_part("box", recipe).expect("unique part key");
assembly
    .add_instance(None, "left", part, Placement3::IDENTITY)
    .expect("unique root key");
assembly
    .add_instance(None, "right", part, Placement3::translate(2.0, 0.0, 0.0))
    .expect("unique root key");

let compiled = PartCompiler::new()
    .compile_parts(&assembly, &CompilePolicy::default())
    .expect("part compiles");
let render_list = flatten(&assembly, &compiled);
assert_eq!(compiled.part(part).unwrap().triangle_count(), 12);
assert_eq!(render_list.triangle_count(), 24);
```

## Borrowed indexed assemblies

Choose `Assembly::indexed()` to inspect a hierarchy before constructing
half-edge topology. Register each part with `add_indexed_part` and a borrowed
`exedra_mesh::IndexedPolygons` view of points, face counts and corner indices.
An `IndexedAssembly<'_, i32>` can borrow signed buffers directly. Use `u32`
for unsigned storage. Frames, stable paths, placement sets, material bindings
and subtree appends work the same way in either representation.

Call `inspect_winding` for one local result per placed part, or use
`map_placed_parts` with a partition, measurement or other operation.
`visit_placements` supplies the part handle, occurrence, optional set index
and world transform. Use the handle to join each occurrence to its local
result. An inconsistent or non-manifold source stays addressable. Source
face and corner offsets still refer to the caller's original arrays.

Existing callers of `Assembly::new()`, `Assembly` and `PartDef` need no changes.
Their default source remains the one accepted by the compiler. One indexed
tree borrows a single index representation. The regular compiler and GLB
exporter still require compilable sources.

For direct display, prepare one local triangle plan per referenced part.
A failure stays local to its part. Resolve the caller's normal and UV streams
by part, then use the plan's `to_trimesh` method once. Pair each triangle
with its source face for material assignment. Every instance can share the
same buffers and apply its own world transform and material bindings.

```rust
let plans = tree.map_placed_parts(|part| {
    part.polygons().triangulate(&exedra_mesh::PrepareParams::default())
});
```

## Source winding and mirrored placements

For inconsistent raw polygons use `exedra_mesh_ops::measure::orient_indexed_shell`
before half-edge construction. A retained shell can already have consistent
neighbors and still point inward. Check it once per used part and body on the
snapshot, before extraction splits vertices at texture or normal seams.

```rust
let snapshot = PartCompiler::new().compile_snapshot(&assembly, &CompilePolicy::default())?;
let survey = snapshot.inspect_winding(100_000);
for source in survey.bodies() {
    let part = source.body.part();
    let body = source.body.index();
    match source.faces_to_reverse() {
        Ok(faces) => println!("{part:?}/{body} has {} proposed reversals", faces.len()),
        Err(issue) => println!("{part:?}/{body} has no established outside ({issue})"),
    }
}
for placed in survey.placements() {
    println!("{} reflected {:?} in world space", placed.occurrence, placed.reflected);
}
```

The budget counts candidate triangle pairs separately for each body. Local
results assume one closed shell with planar faces. Open sheets, multiple
shells and exhausted searches stay visible as refusals. Resolve face IDs
through the retained body, never as offsets into the exported triangle list.
The survey borrows the snapshot and leaves its geometry untouched.

The world sign accounts for the whole parent chain, including individual
placements in sets. Two reflections cancel. A singular or nonfinite world
matrix has no usable sign. When exporting a hierarchy, keep its transforms
and shared geometry together. When baking a reflection into positions,
reverse winding once and transform normals with the inverse transpose.
A resolved finish belongs to a placement and can differ across shared parts.

## Clearance candidates

Use `render_list.clearance_candidates(distance, limits)` or query
`snapshot.render()` directly. For the boxes above, a threshold of one
world unit includes the pair at exactly that gap.

```rust
let limits = exedra_assembly::ClearanceLimits {
    max_placed_bodies: 100,
    max_pair_tests: 500,
    max_candidates: 50,
};
let report = render_list.clearance_candidates(1.0, limits).unwrap();
assert_eq!(report.candidates[0].distance_lower_bound, 1.0);
```

The query groups nonempty base-level world boxes by instance path or set
path and placement index. A body with draw ranges must have bounds.
The query conservatively rounds down the Euclidean distance between each
occurrence's combined box and its neighbor's box, so a diagonal just outside
the threshold may be included. The bound covers geometry enclosed by the
stored boxes, subject to rounding when capturing placements. Zero can
mean touching, penetration or simply overlap of loose boxes. Use a separate
geometry test for actual contact and include any desired tolerance in the
finite, nonnegative threshold.

Before testing pairs the query counts nearby intervals along each axis and
sweeps the cheapest axis. The report counts placed bodies (including empty
bodies and all emitted levels), nonempty occurrences and pair tests.
Exceeding any limit returns an error without a partial list. Successful
pairs borrow their paths and are ordered by path and placement index.

## Measuring placed surfaces

Build `ClearanceIndex::new(&snapshot)` for repeated measurements. Each
occurrence has one leaf in the assembly hierarchy. All placements of
a part share its immutable local body hierarchies. The index expands
compiled triangles to f64 once per used body and borrows paths and region
ranges from the same snapshot.

Use `index.query(None, threshold, limits)` to measure every nearby pair.
For a preview, save `index.world(key)`, call `index.set_world(key, pose)`
with an absolute world pose, then call `index.query(Some(key), threshold, limits)`.
Replace **all** previous results involving that key, including pairs that
have left the threshold. `query_into` reuses the output buffer and clears
it on failure. A successful move only updates the local index. Rebuild
from a new snapshot for geometry or membership edits.

Each hit links both world witnesses to a path, optional set member, part,
body, region and compiled triangle. These are gaps between tessellated
surfaces in model units. Neither a zero gap nor a positive one decides solid
containment. See the [mounting panel example](../../examples/material_gallery/src/bin/semantic_attachments.rs)
for a check against exported geometry.

## Tracking clearance warnings

Use `ClearanceGraph::new(&mut index, radius, limits)` to retain the
measured pairs. The graph borrows the index exclusively. Dropping the
graph leaves the index at the last successful pose.

Choose a radius covering every minimum plus its decision tolerance.
`graph.assess(None, minimum, tolerance)` classifies all retained pairs.
`graph.assess(Some(key), minimum, tolerance)` checks just one occurrence.
The closed tolerance band gets its own decision so callers can distinguish
borderline cases. A larger band than the graph covers returns an error.
Decisions concern measured distances between triangles in world units.

A call to `graph.set_world(key, pose, limits)` returns the incident
measurements before and after the move. Replace the old warning set for
that occurrence, including any pairs that disappeared. The hit limit
bounds the entire graph. A refused move preserves the old measurements
and pose. The [collar example](../../examples/material_gallery/src/bin/semantic_attachments.rs)
checks a warning and its retraction while keeping the export unchanged.

## Main types

- `Assembly` owns part definitions, the instance tree, stable paths, material
  bindings, and opaque instance metadata.
- `PartCompiler` evaluates each distinct part and reuses content-addressed
  results. `CompiledPart` accounting is once per part in part-local space.
- `flatten` resolves placements and bindings into a `RenderList`.
  `RenderList` accounting includes instance multiplicity in world space.
- `Assembly::add_placement_set` places one part many times under one parent
  as arrays (placements plus optional per-placement seeds and tints), for
  scatters such as forests. `flatten` emits each set as `RenderBatch`es.

## Optional export adapter

The `gltf` feature implements `exedra_io_gltf::GltfSource` for `Assembly`. Existing
`export_glb(&assembly, &compiled)` and material/options variants keep their call
shape when that feature is enabled. Assembly resolves paths, binding inheritance
and LODs into one-shot format records; the exporter depends only on independent
compiled geometry. Direct dependencies select `exedra_assembly/gltf`; facade
users select `assembly,gltf`. Recipe-only serialization selects `serde` without
Assembly; structural serialization selects `assembly,serde`.

Installed part sources use `exedra_compile::PreparedSource`; registration and
replacement capture fingerprints once. Compilation and export validation compare
retained identities without rescanning baked meshes.

## Placement scale

`flatten` computes world bounds by `BoundsPolicy`. The default,
`TransformedBox`, transforms each body's part-local box: one pass over a
compiled body's vertices per flatten, then O(1) per placed body. It is exact
under translation, axis permutation and axis-aligned scale, and never smaller
than the placed geometry under rotation or shear. `flatten_with` and
`BoundsPolicy::Exact` restore exact per-vertex bounds at O(vertices) per
placed body.

Sibling keys are indexed, so adding an instance or set is O(1) rather than
linear in its siblings, and `resolve_path` is O(depth). A placement set is one
record with one binding table; placement `i` is addressed as
`PlacementPath` `parent/key#i`, so keys may contain neither `/` nor `#`.

Consumers of `RenderList` must handle both `items` and `batches`. glTF export
writes sets as addressed placement nodes, or as `EXT_mesh_gpu_instancing`
batches (see `exedra_io_gltf` ADR-0006). Interchange carries sets as a
`placement_sets` list.
See [ADR-0003](docs/adr-0003-placement-scale.md).

## Levels of detail

`Assembly::set_part_lods(part, levels)` gives a part an ordered
level-of-detail chain, finest first, with level 0 the part itself. Each
`LodLevel` names a part, the smallest screen coverage at which it is drawn,
and a crossfade band. Instances and placement sets of the part carry the
chain; their bindings reach lower levels by slot name. `flatten` emits only
level 0 by default; `FlattenOptions::default().with_lods(LodEmission::AllLevels)`
emits every level, each tagged with a `LodTag`. See
[ADR-0004](docs/adr-0004-level-of-detail.md).

The crate accepts recipe-backed, native analytic and baked-mesh parts. It owns their
placement and identity, not their geometry algorithms or rendering.

The optional `serde` feature exposes host-side interchange. Core assembly and
compilation remain `no_std` with `alloc`.

## Spatial frames

`Assembly::add_frame(parent, key, placement)` adds a real spatial frame without
registering geometry. Frames can parent other frames or part instances, and
carry the same stable paths and metadata. A part that evaluates to empty geometry
remains a part instance; it is not converted into a frame.

`Instance::part()` returns `Option<PartId>`; it is `None` for a frame, and
material binding on a frame returns `AssemblyError::NoPart`. Use
`add_instance` for geometry-bearing occurrences. `flatten` visits
children of frames and emits only their geometry.

Assembly interchange requires every instance to supply `part`: an integer
associates geometry and explicit `null` denotes a frame. Omitting the field is
an error. Structural assembly fingerprints distinguish frames from
geometry-bearing instances; geometry and compilation policy fingerprints remain
independent of the instance tree.

## Composing assemblies

Use `destination.append(None, &source, "west", placement)` to copy the source's
instance trees into another assembly. Both append methods now take an explicit
parent as their first argument: pass `None` for the previous root-level behavior,
or `Some(frame)` to attach a composed assembly below an existing instance.
The placement applies once, at each
source root. Referenced parts retain their slot order, region mappings and
default materials; instances retain bindings, metadata and part sharing.
Unused part definitions are omitted. The returned `AppendMap` translates
source part and instance handles into destination handles.

`append_selected` takes an instance predicate. Omitting an instance prunes its
whole subtree, and only parts used by retained instances are copied. A key
collision or invalid placement leaves the destination unchanged.

When replacing caller-written copy loops, note that only **part keys and root
instance keys** receive the prefix (`west-frame`). Descendant keys retain their
source spelling, so `frame/insert` becomes `west-frame/insert`. Separate appends
do not intern part definitions; `PartCompiler` still reuses identical geometry
by content. Material keys remain opaque caller-owned strings.

## Retaining compiled geometry

Keep one `PartCompiler` across evaluated snapshots, and rebuild lightweight
assembly records with the new parent/local placements and material bindings.
`compile_parts` uses source-content and policy fingerprints, so new local part
handles do not prevent reuse. Equal content shares `Arc<CompiledPart>` and its
geometry report. Changed dimensions compile only new content; a changed policy
uses a separate cache entry.

`CompiledParts` and `PartCompiler` are `Send + Sync`. A worker can retain the
compiler and publish snapshots to other threads. `CompiledParts::clone` copies
only the handle tables; geometry and reports retain shared `Arc` ownership.
Compiler mutation still requires exclusive access. This uses `alloc::sync::Arc`
and requires pointer-width atomics, available on the supported native and
`wasm32-unknown-unknown` targets; `std` is not required for the ownership model.

`CompiledParts::part` and `CompiledParts::parts` now expose `Arc<CompiledPart>`
handles, and `CompileError::NoGeometry::report` uses `Arc<GeometryReport>`.
Replace explicit `Rc::clone`/`Rc::ptr_eq` calls with their `Arc` equivalents.
`CompiledParts::report` continues to return a borrowed `GeometryReport`.

`CompiledParts::validate_for(&assembly)` rejects mismatched part counts and
source content. It accepts pose, metadata and material edits. The snapshot's
`policy_fingerprint()` identifies its evaluation/extraction settings. Content
identity includes baked mesh attributes and is computed when a source is
registered or replaced. Compilation and validation reuse that retained identity;
validation is linear in part count without another geometry walk.
`flatten_with` and `BoundsPolicy::Exact` remain the explicit way to measure
exact placed bounds.

`mark_part_changed(id)` refers to the **last successful compilation's** local
handle assignment. It evicts that content/policy entry, including shared aliases;
it does not identify a persistent occurrence or discard all historical variants.
Freshly rebuilt assemblies do not need invalidation marks for correctness.

Use `cached_entries()` and `clear_cache()` to control cache retention without
resetting lifetime counters. Clearing releases the cache and its bookkeeping,
including pending marks. Already returned `CompiledParts` retain shared
ownership and remain usable, so their memory lasts until those snapshots drop.
Reports remain available on hits, and matching content does not turn a partial
evaluation into complete geometry.

## Shared geometry queries

Use `PartCompiler::compile_snapshot` when an operation needs both rendering and
inspection. Its `EvaluationSnapshot` shares evaluated topology and source maps
with the render extraction, captures instance placements in `render()`, and
provides the ordinary buffers/reports through `compiled()`. All geometry is
part-local; the captured render items supply occurrence world placements.

`body_by_source(part, "panel")` finds a unique producing source label without
retaining a prior body's numeric index. `BodyLookupError` distinguishes unknown
parts, missing labels, and ambiguous labels with match counts. Labels belong to
the producing node, not to an inferred search through erased Boolean history.

A `SnapshotBody` can resolve a `WorkplaneAttachment`, extract a section, or expose
its immutable geometry. A `SnapshotWorkplane` can produce a checked `PlanarPatch`
for circular-footprint clearance queries. Workplane checks include snapshot and
body identity: clones share scope, but a fresh compilation starts a new scope,
even when all geometry came from cache. Re-resolve attachment intent after edits;
do not serialize a transient workplane or face index as a persistent reference.

Snapshots and body/workplane handles survive cache eviction. `compile_parts`
still serves render-only callers without retaining topology. Upgrading a
render-only cache entry to a query snapshot requires one evaluation; subsequent
queries and snapshot cache hits do not repeat recipe evaluation. See the
[attachment and clearance contract](../exedra_constructive/docs/adr-0014-semantic-attachments.md)
and the `material_gallery` `semantic_attachments` example for the complete flow.

## Compile policy

`PartCompiler::compile_parts` and `compile::policy_fingerprint` accept a
`CompilePolicy`. Use `CompilePolicy::default()` for generated normals, or wrap
an evaluation policy with `CompilePolicy::from(evaluation)`.

To preserve imported corner normals alongside generated geometry, set
`CompilePolicy::normals` to `NormalsSource::CustomOrDerived`. Missing overrides
use derived normals, including partially authored faces. `CustomOnly` emits
zero normals for missing overrides and is intended for callers that provide
complete coverage. `Derived`, the default, ignores overrides. The policy
applies to both recipe and baked parts and participates in compilation cache
identity.

`CompilePolicy::uvs` selects the UV source the same way. `UvSource::CustomOnly`,
the default, emits zero for corners without an authored UV and leaves their
ranges without coverage. `UvSource::CustomOrBoxProjected { scale }` box-projects
every unauthored corner on its face's dominant-axis plane, multiplied by
`scale`, using the same math as the `uv.box` operator; authored UVs are never
overwritten. Meshes authored in meters get one UV unit per meter with
`scale: 1.0`. The UV source participates in `policy_fingerprint`.

Compiled baked-part fingerprints include built-in render attributes. The v1
JSON interchange represents baked positions and faces only; its structural
`assembly_fingerprint` is not a rendering cache key.

For mixed-material CSG, material slots live on `RegionRange::material_slot`.
A geometric region may have several ranges,
one for each effective slot. Ranges sort by `(region, slot)`, unassigned first,
and preserve triangle order within each pair. `flatten` resolves each range's
authored slot before considering the part's region/default mappings. Consumers
must iterate all ranges rather than treating a region ID as a unique range key.

See the [structure-head scope](https://github.com/forest-rs/exedra/blob/main/crates/exedra_assembly/docs/adr-0001-structure-head-scope.md)
and `exedra_constructive` for the geometry side of the boundary.

For mesh inspections that must match compiled triangles, use
`CompilePolicy::extraction_params()`, reexported from `exedra_compile`.
Compilation uses robust polygon triangulation; the kernel's default is a fan.
The returned settings also expose normal selection, UV fallback, carried
attributes and tangents. Stored-UV quality surveys do not synthesize
missing-coordinate fallbacks.

### UV coverage

`RegionRange::has_uvs` records whether all emitted triangle corners in the range
have a finite UV after `CompilePolicy::uvs` is applied. Under the default
`UvSource::CustomOnly` that means finite authored UVs: render buffers still use
zero for missing coordinates, and consumers can distinguish that fallback from
intentionally authored zero. Under `UvSource::CustomOrBoxProjected` unauthored
corners count when their emitted projected coordinates are finite, which
compilation checks on the emitted buffer rather than assumes: a finite position
times a finite scale can still overflow. A non-finite authored UV still
disqualifies its range, because projection fills missing values and never
repairs authored ones. For hand-built `RegionRange` values, supply `has_uvs`
from the source attribute coverage under the policy in force; do not infer it
from nonzero render coordinates. Compilation populates it automatically, independently of material
binding, and the glTF exporter relies on it to refuse textured materials
without texture coordinates.

### Surface inspection and attachment recovery

Compilation failures own the authored `part_key` alongside `PartId`. Hard
evaluation errors also retain the node's source and, for smooth-loft band
refusals, named section context and geometric evidence. `Display` includes
those labels; callers can inspect the structured fields without parsing prose
or retaining the assembly. No-geometry failures retain their full report as
before. When matching `CompileError` or `EvalError`, include the new fields or
use `..`. See [constructive failure context](../exedra_constructive/docs/adr-0019-construction-failure-context.md).

`SnapshotBody::inspect_surfaces` returns a `SnapshotSurfaceInventory`, retaining
its immutable source body. Entries expose surviving semantic selectors, original
surface roles/labels, connected patches, measured planarity, and typed refusals.
Callers choose an explicit selector and provide their own anchor and axes to
`resolve_attachment`; inventory never selects a repair automatically.

Use `inventory.check(&body)` before applying patch evidence to another handle.
A newer snapshot is stale even when its geometry came from the compiler cache;
old inventories remain usable after compiler eviction. `inventory.body()` retains
the exact source. Attachment resolution returns `WorkplaneFailure`, including
the selector, coarse `kind`, and diagnostic `evidence`.

The public consumer regression exercises an ambiguous cap, inspection of named
alternatives, explicit resolution, and clearance verification without private mesh
access. [Constructive ADR 0016](../exedra_constructive/docs/adr-0016-surface-inspection.md)
owns the query and diagnostic contract.

[Changelog](https://github.com/forest-rs/exedra/blob/main/crates/exedra_assembly/CHANGELOG.md)

## Minimum supported Rust version (MSRV)

This crate requires Rust 1.89 or later.

## License

Apache-2.0 OR MIT
