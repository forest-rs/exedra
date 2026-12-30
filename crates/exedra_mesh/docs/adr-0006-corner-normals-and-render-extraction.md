# ADR-0006: Corner Normals and Render Extraction

## Status

Accepted

## Context

Exedra already stores UVs and other shading-related data in the corner domain
 (`CornerId == HalfEdgeId`) so render extraction can split render vertices
without changing topology. Normals need the same treatment.

We need to support:

- deterministic geometry-derived shading normals
- authored corner normal overrides for explicit art direction
- render extraction that emits normals and splits render vertices on normal
  discontinuities in addition to UV discontinuities
- `no_std` builds without forcing `std`

## Decision

Exedra adopts the following normal model:

1. **Derived normals are corner-domain data computed on demand.**
   `Mesh::derive_corner_normals(&NormalParams)` computes deterministic normals
   per corner from mesh geometry and sharp-edge boundaries. Angle weights
   use the angle between the incident 3D rays. The exact turn of the stored
   corner positions in the oriented dominant projection distinguishes reflex
   corners, including on warped faces.

2. **Authored normals are explicit sparse corner overrides.**
   The built-in key `attr::CORNER_NORMAL_OVERRIDE` stores optional authored
   corner normals. They are authored data, not derived caches.

3. **Extraction chooses a normal source explicitly.**
   `NormalsSource` controls whether render extraction uses derived normals,
   authored overrides where present, or authored normals only.

4. **Render extraction splits on `(vertex, uv, normal)` discontinuities.**
   `Mesh::to_trimesh` treats normal differences the same way it treats UV
   differences: they create distinct render vertices while keeping topology
   unchanged.

5. **Core float math stays `no_std`-compatible.**
   Exedra gains a small internal math shim and requires either the `std` or
   `libm` feature so normal derivation and extraction remain available on all
   supported targets.

## Consequences

### Positive

- Shading is deterministic for identical mesh state and params.
- Hard edges and explicit authored overrides both fit the existing corner-domain
  attribute model.
- Extraction semantics are explicit instead of hidden behind viewer-side normal
  generation.
- The design leaves room for future tangent generation without changing the
  topology model.

### Negative

- Extraction is more allocation- and compute-heavy than the old placeholder
  normal path.
- Split and face-edit kernels now need to propagate authored corner normal
  overrides where appropriate.
- Core crates need `std` or `libm` enabled; a featureless build is no longer
  valid.

## Notes

- This ADR covers normals only. Tangents remain future work.
- Derived normals stay derived: Exedra does not persist them as authored mesh
  state.

## Amendment (M5, exe-e4df): incremental extraction boundary

`ExtractMode::Incremental` originally hid a `debug_assert!(false)`
(panic in debug, silent full rebuild in release). It is now defused:
a bare `to_trimesh` call under `Incremental` performs a full rebuild
counted in `ExtractStats::incremental_fallbacks`, and actual reuse
routes through `Mesh::to_trimesh_cached` with a caller-owned
`TrimeshCache` pinned to `Mesh::revision()` (the source-map pinning
precedent).

**Why reuse is whole-output, not spliced.** Extraction output ordering
is global: render vertices are appended on first encounter during the
face traversal, and the dedup key map spans faces. Patching changed
faces into a prior buffer would reuse the old encounter order, which a
fresh full rebuild of the edited mesh would not reproduce — so any
sub-linear splice is structurally incompatible with the bit-identity
contract (`incremental == full rebuild`, signature-for-signature) that
the whole determinism architecture rests on. The profitable reuse
boundaries are therefore:

1. **Whole-output reuse** when the revision and parameters are
   unchanged (this amendment): extraction is a pure function of mesh
   state, so the cached output *is* the rebuild's output.
2. **Derived-normal patching** (exe-phy0, follow-up): re-derive only
   the corners affected by moved vertices and re-run the (cheaper)
   emission loop — bit-identical because emission order never depends
   on how normals were computed.

## Amendment: extraction-time UV source policy

UVs now have the same explicit source choice normals gained in decision 3.
`ExtractParams::uvs: UvSource` selects what a face corner without an
authored `attr::CORNER_UV` emits:

- `UvSource::CustomOnly` (default): `[0.0, 0.0]`, the historical output.
  Defaults reproduce the previous bytes exactly.
- `UvSource::CustomOrBoxProjected { scale }`: the corner's destination
  vertex position projected on the face's dominant-axis plane, multiplied
  by `scale`. Authored UVs are never overwritten under either variant.

**Per-face dominant axis.** The plane is chosen once per face, not per
corner, from the normalized face area vector (see ADR-0008), with
`DEFAULT_BOX_NORMAL_EPSILON` (`1e-6`) as a tie-break between unit-normal
components in the order X, then Y, then Z. Normalizing first makes the
selection depend on orientation only: previously the epsilon was compared
against the area-scaled sum, so a valid sub-millimetre face fell back to
`+Z` and its projection collapsed to a line. Degeneracy is a separate
decision made by the normalization itself (zero area or non-finite
positions), and it falls back to `+Z`; extraction reports each such face in
`ExtractStats::uv_projection_fallback_count`. This is the same rule the
`uv.box` operator applies, and the projection math now lives in
`exedra_mesh` (`dominant_box_plane`, `project_corner_box`,
`project_box_position`) so the operator and extraction cannot drift. For a
mesh with no authored UVs, extracting under `CustomOrBoxProjected { scale }`
and extracting after `uv.box` with that scale and zero offset produce
identical render buffers; where authored UVs exist, extraction keeps them
while the operator overwrites them unless `write_missing_only` is set.
Because projected UVs enter the render-vertex key like authored ones,
adjacent faces on different planes split their shared vertices exactly as
authored seams do.

**Why extraction time.** The compiled output of the structure head is
triangle buffers only, so a consumer cannot run `uv.box` after
`compile_parts`; and writing projected UVs into authored mesh state would
make a viewing preference part of content identity. A policy keeps the
mesh authored-only while letting a renderer request full coverage.

**Consequences in the structure head.** `CompilePolicy::uvs` passes the
policy through part compilation. `policy_fingerprint` advanced its prefix
to `assembly-compile-v2` and appends a UV variant byte plus the scale
bits, so persisted fingerprints from earlier versions never collide with
current ones. `RegionRange::has_uvs` now means "every emitted corner in
the range has a finite UV after the policy is applied": unchanged under
`CustomOnly`; under `CustomOrBoxProjected` a projected corner counts when
its emitted coordinates are finite, which compilation checks on the emitted
buffer because a finite position times a finite scale can overflow, and an
authored non-finite UV still disqualifies its range.

**Out of scope.** Planar and cylindrical extraction policies, texture
transforms in glTF, and any change to how authored UVs are read.

## Amendment: carried attribute streams

Render consumers need more per-vertex data than position, UV and normal: a
second UV set, vertex colors, and caller-defined data such as wind pivots or
provenance tags. `ExtractParams::attributes` lists attribute layers to emit
as extra streams, and `TriMesh::attributes` returns them in that order,
parallel to `positions`. Each `AttributeStream` records its source layer's
domain and name, since one name in two domains names two layers;
`TriMesh::attribute(key)` looks a stream up by `AttrKey`.

- **Requests are typed and name their fallback.** `ExtractAttribute::new(key,
  missing)` takes an `AttrKey<T>` for `f32`, `[f32; 2]`, `[f32; 3]`,
  `[f32; 4]` or `u32`. Attribute layers gained `[f32; 4]` for this. The
  layer may be dense or sparse. A corner reads the layer in the key's
  domain: its own half-edge, its vertex, or its face.
- **Fallbacks are counted, never silent.** A sparse gap emits the request's
  `missing` value and counts in `ExtractStats::attribute_fallback_count`,
  once per render vertex and attribute. A layer that is absent, or
  registered under the same name with another type, is reported in
  `missing_attribute_layers`; every value of that stream is `missing`.
- **Carried values split render vertices** exactly like UVs and normals, by
  bit pattern. `attribute_split_count` reports these splits, and
  `split_count` still counts each split vertex once. Like the existing UV and
  normal counters, a per-cause counter counts a new render vertex under every
  cause whose values already vary at its vertex. Carrying an attribute can
  therefore raise `uv_split_count` at a vertex that also has UV seams. The
  fixed `(vertex, uv, normal)` key keeps its role. Render vertices that share
  it but differ in carried bits form a chain in emission order, and a corner
  reuses the chain entry whose bits match. Carried values therefore never
  change traversal or emission order. With no requests (or uniform values),
  the buffers are byte-identical to earlier versions.
- **Requests are identity.** `ExtractParams` and `exedra_assembly`'s
  `CompilePolicy` are `Clone`, no longer `Copy`. `TrimeshCache` compares the
  request list, with `AttributeValue` equality by bit pattern, and
  `CompilePolicy::attributes` joins `policy_fingerprint` (prefix
  `assembly-compile-v3`), including each request's missing value.
  `CompiledBody::extraction` keeps each body's `ExtractStats`, and
  `CompileCounters` sums the attribute fallbacks and missing layers of
  cache-miss compilations, so assembly users see them too.
- **Carried layers are content.** A baked part's fingerprint now covers every
  caller-defined layer: its domain, name, kind, and per-element values with
  presence (prefix `baked-mesh-v3`). Otherwise two meshes differing only in,
  say, vertex colors would share a compiled body. `Attributes::layer_kind`
  and `Attributes::value_words` read any layer as canonical 32-bit words for
  such fingerprints, and `attr::is_reserved` is public.
- **Registration changes output.** `Mesh::define_dense_layer` and
  `Mesh::define_sparse_layer` now advance the revision. They write no values
  and mark nothing dirty, but a carried request resolves differently once a
  layer exists, so revision-pinned caches must not reuse earlier output. Both
  refuse built-in keys with dedicated operations and invariants
  (`attr::RESERVED`, `AttrError::Reserved`).
- **Authoring goes through edit scopes.** `op::set_attribute` and
  `op::clear_attribute` write caller-defined layers. The element handle's
  type (`AttributeElement`: `VertexId`, `FaceId`, `HalfEdgeId`) must match the
  key's domain, so a mismatched ID is a `DomainMismatch` error rather than
  whichever element shares its slot. They check liveness, mark the element
  dirty in its domain, and refuse reserved keys. Half-edge keys accept
  boundary half-edges, as `op::set_corner_uv` does; extraction reads only
  face corners. `attr::CORNER_UV1` and `attr::CORNER_COLOR` (linear,
  straight-alpha RGBA) are conventional keys written through these
  operations.

**Out of scope.**

- Propagation through topology edits: ADR-0012 adds declared per-layer
  rules for the `exedra_mesh` kernels. Mesh operations that rebuild
  geometry (face edits, rounding, Booleans) do not carry caller-defined
  layers yet.
- Constructive recipes refuse imported meshes carrying caller-defined layers,
  so carried streams are end to end only for baked assembly parts. On recipe
  parts they resolve to the missing value and are counted.
- glTF export of the streams is a separate step.

## Amendment: MikkTSpace tangents

Normal-mapped assets need tangents that match the baker, and bakers
(Blender, Substance, dapple) assume MikkTSpace. `ExtractParams::tangents:
Option<TangentUv>` generates them at extraction from the primary UV set or
a carried `[f32; 2]` stream, such as `attr::CORNER_UV1`.

- **First-class field, not a stream.** `TriMesh::tangents` holds unit `xyz`
  and handedness `w` (`±1`), empty unless requested. Tangents are derived,
  like normals, and exporters map them to a fixed semantic (`TANGENT`). A
  named stream would collide with caller layer names and suggest authored
  data. The bitangent is `cross(normal, xyz) * w`, glTF's convention.
- **Algorithm.** An in-crate, dependency-free port of MikkTSpace over the
  extracted triangles:
  - corners weld by equal position, normal, and UV;
  - per-triangle UV gradients, with orientation from the signed UV area;
  - groups of edge-connected, same-orientation triangles around each
    welded vertex, seeded only by triangles with a usable UV gradient, as
    the reference does. Seeding no longer depends on face order; like the
    reference, a "group with any" triangle between neighbours of opposite
    orientation still joins whichever group reaches it first;
  - angle-weighted averaging in each corner normal's plane;
  - degenerate triangles copy from a valid corner on the same vertex.

  It runs after emission on the emitted positions, normals, and UVs, so
  tangents follow the normal and UV policies exactly as a renderer would
  see them.
- **Splitting.** Corners of one render vertex whose tangents differ split it
  (for example at mirrored UV seams). The pass re-keys vertices by
  `(render vertex, tangent bits)` in index order, which reproduces the
  prior vertex order when nothing splits. `ExtractStats::tangent_split_count`
  counts these splits, and `split_count` includes them.
- **Deviations from the reference, stated rather than hidden.**
  - Input is triangles, so an ngon's tangents follow Exedra's triangulation
    rather than the reference's quad split.
  - Float evaluation order is not promised to match `mikktspace.c` bit for
    bit; directions agree to rounding.
  - The reference gives a corner that no group reaches (a triangle without
    a usable UV gradient and no valid neighbour) its default `(1, 0, 0)`
    with `w = -1`. Here such a corner, or one whose averaged tangent
    vanishes, gets a deterministic unit tangent perpendicular to its normal,
    with `w = 1`. Those corners are counted in `tangent_fallback_count`.
  - Group growth uses an explicit worklist in the reference's visiting
    order, so high-valence vertices cannot overflow the stack.
  - A named UV stream that is absent or not `[f32; 2]` makes every tangent
    a fallback and sets `missing_tangent_uv_sets`.
- **Named UV sets must be carried.** `TangentUv::Attribute(key)` reads the
  extracted stream, so the key must also be in `ExtractParams::attributes`.
  Binding the layer behind the caller's back would make the tangent request
  silently change which streams are extracted; the soft failure is counted
  instead.
- **Assembly.** `CompilePolicy::tangents` passes the request through and
  joins `policy_fingerprint` (prefix `assembly-compile-v4`).
  `CompileCounters` sums `tangent_fallbacks` and `missing_tangent_uv_sets`
  over cache-miss compilations, beside the attribute counters.

## Generational lookup

Normal snapshots retain the generation of each sampled corner. Position reads
and position and region writes validate the full live handle. Callers that
previously used a retired vertex to inspect dense storage can read the
position layer explicitly through `Mesh::attrs`.

## Eager writes and cache reuse

Opening an edit scope invalidates the revision as a render cache key.
Until the next revision advance, extraction always rebuilds, including
after a dropped edit. Finishing restores reuse for that revision.

## Face and crease precision

Flat baking and derived shading use the same promoted signed area vector.
Weights accumulate in f64 and the final unit normal narrows to f32. Creases
split only when the dihedral exceeds the threshold, measured with atan2.
Regenerate stored render buffers when migrating to these shading semantics.

Triangle degeneracy for tangent grouping follows coincident positions, even
when their UVs differ. Tangent projection uses the unit direction of each
finite nonzero authored normal; the normal stream retains the authored value.

## Angular UV seams

Continuous cylindrical, spherical and toroidal mappings place a face that
crosses a whole-turn seam around zero before applying its UV transform.
Choosing a different first corner preserves the UV at each vertex. Keep the
original signed angle on the negative side so narrow faces retain their width
when the result is stored in f32.

Previously a crossing face could land one turn higher depending on its first
corner. Assets that depend on that tile offset can add it explicitly before
scaling their UVs, or keep their previously authored coordinates.

## Streaming authored normals

A producer that already knows its corner count can reserve the sparse
layer once and append ascending slot IDs. Reservation alone authors no
values. Ordinary checked writes still validate handles and record changes.
This avoids requiring another full list of corner handles and normals.
The sorted batch remains appropriate for atomic edits to existing values.
