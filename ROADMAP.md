# Exedra roadmap

Exedra is a geometry toolkit for constructing inspectable assets for virtual
worlds. The roadmap is deliberately smaller than the implementation history:
completed work remains in commits and ADRs; only current decisions and
unresolved outcomes belong here.

## Architecture and scope

The `exedra` crate is a leaf-only facade: it owns feature selection, curated
namespaces, and entry documentation, but no geometry state or algorithms.
`exedra_mesh` owns editable polygon topology, attributes, validation,
deterministic extraction, and mesh-mutation invariants. Mesh ops owns direct
modeling and queries. Exedra Edit owns deterministic mesh-operator planning,
execution, diagnostics, selections, and explicit feature-gated adapters.
Sibling heads own their native representations:

- `exedra_constructive`: immutable fingerprinted recipes and deterministic
  tessellation;
- `exedra_analytic`: retained exact boundaries over a bounded set of surface
  and curve families, with specialized constructors and bounded operations;
- `exedra_implicit`: implicit fields written once as formulas, with exact
  gradients, interval bounds, creases and regions; `exedra_isosurface` meshes
  them;
- `exedra_curves`: curve evaluation, frames, sweeps and the line, arc and
  rational Bezier profiles the constructive and analytic heads share.

Above the heads, `exedra_compile` compiles recipes, analytic bodies and baked
meshes into cached extraction buffers and retained queries; `exedra_assembly`
adds parts, stable instance paths and material binding; `exedra_scene` hosts
the same construction in caller-owned LayerStack stages; `exedra_gltf` and
`exedra_step` export compiled meshes and retained analytic boundaries.

The goal is inspectable geometry production: conversions, instances, regions,
source references, diagnostics, bounded fallbacks, and measured work should be
deterministic and visible.

This roadmap does not promise a universal geometry representation, a scene
graph inside the mesh kernel, CAD-grade exact arithmetic everywhere,
structural certification, or acceptance of every field or contact topology.

## Current capability

The workspace currently provides:

1. A `no_std` half-edge mesh kernel with generational IDs, explicit outside
   boundary faces, typed attributes, validation, edit scopes, change summaries,
   compaction, and deterministic render extraction.
2. Corner UVs and normals, authored sharpness and seams, deterministic polygon
   triangulation with constrained-Delaunay legalization and budgeted Steiner
   refinement on exact `orient2d`/`incircle` predicates, and render-vertex
   splitting at shading and parameter seams.
3. Mesh Booleans with exact-sign decisions and measured near-linear scaling
   on well-shaped meshes; operands checked where the cut reaches them and
   created faces certified, so chains from valid solids stay valid; edge
   contacts returned as touching shells, provenance and typed refusals; plus
   junctions, edge finishing, sections and UV authoring.
4. Exedra Edit mesh compile, preview, and apply lifecycles with stale-plan
   rejection, reports, timings, diagnostics, selections, and Boolean
   orchestration.
5. Constructive recipes for extrusion, revolution, lofting, planar and curved
   sweeps with section laws, grid surfaces, primitives, implicit leaves,
   stretch, CSG, blind pockets, edge finishes, plane cuts, UV charts,
   workplane attachments, transforms and instances, with source maps,
   regions, fidelity reports, interchange, and fingerprint-keyed caching.
6. Analytic bodies over plane, cylinder, cone, sphere, torus and ruled
   surfaces with line, circle, ellipse and NURBS edges; extrusions and pockets
   of line, arc and rational Bezier profiles (Bezier walls are exact ruled
   surfaces), revolution, sweep, loft and bored-plate constructors;
   rectilinear Booleans, convex half-space clips and cylinder machining;
   certified realization, queries, and STEP export.
7. Standalone compilation with retained queries, explicit lowering of recipes
   to exact native bodies (leaves, pockets, attached solids, Booleans of
   axis-aligned bodies and circular through-cuts) with typed lowering errors,
   assemblies with stable paths and material binding, LayerStack scenes, and
   glTF export.
8. Implicit fields combined sharply or blended, meshed by restricted Delaunay
   refinement over exact 3D tetrahedralization, with protected creases and
   corners, manifold output, region labels, and a completeness report; Fidget
   expressions plug in as fields.

These capabilities are useful but not universal. Unsupported or ambiguous
configurations must remain typed failures or explicitly counted fallbacks.

## Cross-domain convergence

1. Implementation crates depend directly on the native heads they use and
   never upward on the `exedra` facade. Applications may use the facade for a
   coherent namespace and common feature bundle without changing ownership.
2. `exedra_mesh_ops` owns direct mesh modeling and geometric queries.
   Constructive evaluation and `exedra_edit` command adapters call the same
   implementations. The edit runner is mesh-specific and optional; native heads
   expose their own operations and conversions.
3. A heterogeneous procedural network belongs in a higher-level application
   toolkit. This geometry library does not prescribe its graph, scheduler or
   editor document model.
4. Native heads keep their algorithms, identities, and provenance. CSG remains
   domain-native: recipes combine construction intent, meshes use polygonal
   operations, analytic bodies use bounded exact operations, and fields compose
   before extraction.
5. Persistent implicit identity and a general B-rep kernel are separate
   earned capabilities. The analytic head grows one certified family at a time
   and does not yet provide either.

## Active work

### 1. Boolean rounding and parallelism

On well-shaped meshes, measured Boolean time grows near-linearly with the
operands plus the cut, and on the icosphere benchmark Exedra takes 1.16-1.41x
as long as single-threaded Manifold but 8.5-11.5x as long as its parallel
build from 300,000 triangles per operand up
([measurements](benchmarks/exedra_boolean_bench/README.md#comparison-with-manifold));
Exedra's pipeline is single-threaded. A cut through a vertex of very high
valence, or across one face many times, still costs quadratically (the
benchmark's `fan_bipyramid`). Every decision is exact, yet storing constructed
points as `f32` can make a result cross itself by less than an ulp. Such
results are refused by default (`RoundingCrossingPolicy`), as the benchmark's
1.3-million-triangle difference is, and self-crossing results are the only
skips left in the random CSG oracle. Open or untriangulable results are
refused under either policy, and an accepted result is for display and export,
since a later Boolean rechecks it only where its cut reaches. Remove that
failure class with snap rounding or wider position storage, then parallelize
the pipeline without giving up determinism.

Exit: chained-Boolean oracles report no rounding refusals, and the Boolean
benchmarks show measured multithreaded speedup with bit-identical output.

### 2. Implicit meshing completeness

Restricted Delaunay meshing is complete across resolution sweeps of sharp
solids such as the drilled box, and knife edges under 40 degrees stay whole.
Still open: gyroid and other TPMS sheets can leave disk failures and report
incomplete; edges sharper than about 20 degrees may keep cut tip segments,
counted as unresolved creases; and crease spacing cascades toward the shortest
step.

Exit: TPMS sheets mesh complete, knife tips follow their creases, crease
spacing stays local, and deterministic topology and quality oracles cover each
across resolutions with measured speed.

### 3. Inspectable provenance

Unify source maps, instance paths, regions, materials, diagnostics,
fingerprints, viewer payloads, and glTF extras into one inspection story. The
first concrete consumer is deterministic end-to-end provenance inspection
(`cwb-ddf7`). Coordinate conversion remains an exporter policy, not a kernel
concern.

Exit: a consumer can identify every rendered body, instance, region, source
feature, and bounded diagnostic without reading internal state.

### 4. Measured incremental workflows

Add deeper dirty extraction, revision-pinned lineage, feature-level diffs, or
parameter deltas only for a named end-to-end consumer. Prefer one measured edit
path over a generalized framework built in anticipation; validated face
replacement (`exe-ccxf`) is the next kernel-level step.

Exit: an edit reuses unaffected work, reports that reuse, and produces output
identical to a clean rebuild.

## Long-horizon direction

The analytic head's direction is toward broader exact modeling: freeform NURBS
surfaces, general surface-surface intersection, STEP import, and 3D blends.
This is direction, not a promise; each step must arrive as a bounded,
certified capability with typed refusals, in the style of the existing head.

## Deferred, not dropped

The following remain valid future work but are not in the active dependency
chain:

- guaranteed minimum-angle triangulation;
- subdivision operators;
- recipe-level profile fillets beyond line-line corners;
- broad edit-lineage, feature-diff, and derived-normal patching facilities;
- protecting creases of features thinner than the minimum crease step;
- Bezier profile segments in analytic revolution, sweep and loft, cubics with
  a retracted handle (a control point on its endpoint), and proof budgets
  that do not make every corner of a profile with one Bezier side spend from
  one shared budget;
- exact native lowering of Booleans beyond axis-aligned bodies and circular
  through-cuts.

Deferral means the capability has a plausible owner and motivation, but no
active promise or dedicated ticket until a consumer pulls it into scope.

## Separate research and showcase track

The basilica ruin, the structural basilica laboratory, timber-joint specimens,
the `joiner` and `setout` construction layers, and future structural graph
experiments are valuable integration and inspection scenarios. They are not
dependencies of the kernel and are not published.

The current structural lab demonstrates named contacts, geometric coherence,
evidence labels, and load-path witnesses for a bounded roof-bay model. It does
not establish load capacity, stiffness, buckling resistance, deterioration
behavior, code compliance, or engineering certification. Further structural
detail should remain a separately reviewed research/showcase program.

## Completed plans

The former v0.1 critical-path, implicit-surface branch plan, multi-domain
architecture program, assembly foundation, constructive foundation, first
incremental-regeneration milestone, kernel-correctness hardening,
constructive-to-assembly completion, and triangulation-quality milestones have
been absorbed into the current implementation. Their durable decisions remain
in crate-local ADRs and commit history.
