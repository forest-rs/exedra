# Exedra

An actively validated geometry toolkit for building inspectable virtual-world
assets.

The `exedra` crate is the thin application-facing facade. Focused crates retain
the geometry state and algorithms behind it: Exedra Mesh supplies the polygon
kernel, Exedra Constructive retains construction intent, Exedra Analytic
retains exact boundary geometry for native solids and STEP export, Exedra
Implicit and Isosurface turn formulas into meshes, Exedra Compile turns any of
them into extraction buffers and queries, Exedra Assembly owns placed
structure, mesh ops supplies direct geometry operations, and Exedra Edit adds
optional command execution.
Applications can start from one curated namespace while specialist crates stay
small, independently usable, and honest about conversion boundaries.

## Using Exedra

Most applications should start with the facade:

```toml
[dependencies]
exedra = "0.1"
```

Its default features provide the mesh kernel, constructive recipes,
independent compilation and queries, and direct mesh operations. The
analytic, implicit, isosurface and primitive namespaces, assemblies, command
execution, STL exchange, glTF and STEP export, LayerStack scenes and interchange are opt-in
features. Features gate namespaces rather than every dependency: compilation
and constructive evaluation already build the analytic, implicit, isosurface
and primitive crates, so only `assembly`, `edit`, `gltf`, `step`, `stl`, `scene` and
`serde` add crates to a default build. Disable default features and select
`libm` for a `no_std` application.

What each release contains is recorded in [`CHANGELOG.md`](CHANGELOG.md).

Depend directly on a focused crate when you are implementing a lower-level
algorithm or only need that domain. The [mesh operations guide](crates/exedra_mesh_ops/README.md#texture-and-triangulate-a-face)
shows how to texture a concave face and extract render triangles.
The public family includes the facade and
the `exedra_*` geometry, support, adapter, and export crates listed below.
Workspace testkits, examples, benchmarks, apps and the construction
experiments are not published.

## Crate map

Facade and mesh crates:

- **[exedra](crates/exedra/)** - Feature-gated facade for the stable
  application-facing geometry heads. It contains no geometry implementation.
- **[exedra_mesh](crates/exedra_mesh/)** - Structural half-edge mesh kernel:
  topology, stable IDs, attributes, validation, edit sessions, dirty/change
  summaries, and deterministic triangle extraction.
- **[exedra_mesh_ops](crates/exedra_mesh_ops/)** - Direct mesh modeling and
  geometric queries: face edits, junctions, Booleans, edge finishing,
  sections, frames, clearance, transforms, UVs and normals, with source
  correspondence.
- **[exedra_meshopt](crates/exedra_meshopt/)** - Native display LODs for extracted
  triangle meshes, with feature locks and material or picking regions.
- **[exedra_edit](crates/exedra_edit/)** - Optional mesh command execution:
  compile/preview/apply, stale plans, timings, diagnostics and change reports.
  Command adapters call the same direct algorithms.
- **[exedra_primitives](crates/exedra_primitives/)** - Deterministic mesh
  primitive generators such as quads, boxes, grids, cylinders, cones, torus,
  UV spheres, and icospheres.

Construction, compilation and structure crates:

- **[exedra_constructive](crates/exedra_constructive/)** - Immutable,
  fingerprinted constructive recipes with deterministic tessellation,
  provenance, fidelity reporting, interchange, and evaluation caching.
- **[exedra_curves](crates/exedra_curves/)** - Deterministic cubic (Bezier,
  B-spline, Catmull-Rom, Hermite) and rational B-spline evaluation with
  derivatives, explicit or tolerance-driven sampling, arc length,
  rotation-minimizing frames, tube and ribbon tessellation, realization plans,
  and the exact line, arc and rational Bezier profiles the constructive and
  analytic heads share.
- **[exedra_compile](crates/exedra_compile/)** - Structure-independent
  compilation, extraction, content caching and retained geometry queries over
  explicit recipe, native analytic or baked-mesh inputs, plus explicit
  lowering of recipes to exact native bodies (`NativeSource::from_recipe`),
  with a typed `NativeLoweringError` where a node has no exact construction.
  Assembly compiles through the same service.
- **[exedra_assembly](crates/exedra_assembly/)** - Named parts and instances,
  stable paths, material-slot binding, cached compilation, and deterministic
  flattening.
- **[exedra_scene](crates/exedra_scene/)** - Optional native LayerStack
  stages: procedural schemas and host generators evaluated through
  `exedra_compile` and published as polygon meshes, plus a native boundary
  archive. Uses Layerstack 0.1 from crates.io.

Analytic geometry and exchange crates:

- **[exedra_analytic](crates/exedra_analytic/)** - Retained analytic
  boundaries over plane, cylinder, cone, sphere, torus and ruled surfaces with
  line, circle, ellipse and NURBS edges; specialized constructors (extrusions
  and pockets of line, arc and rational Bezier profiles, revolution, sweep,
  loft, bored plates); bounded Booleans (rectilinear arrangements, convex
  half-space clips, cylinder machining); certified mesh realization. Not a
  general B-rep kernel.
- **[exedra_step](crates/exedra_step/)** - Deterministic STEP (ISO 10303-21,
  AP214) export of supported closed analytic boundaries, written from retained
  geometry rather than display meshes.
- **[exedra_step_read](crates/exedra_step_read/)** - Indexed STEP Part 21
  inspection with source spans, numeric reference lookup and input limits.
- **[exedra_io](crates/exedra_io/)** - Shared output errors and fixed-buffer
  writing for exchange formats.
- **[exedra_io_gltf](crates/exedra_io_gltf/)** - Deterministic glTF export of
  compiled geometry with caller-owned hierarchy, materials, instance metadata,
  and face-region provenance.
- **[exedra_io_stl](crates/exedra_io_stl/)** - Borrowed STL inspection
  and streaming facet output.

Implicit surface crates:

- **[exedra_implicit](crates/exedra_implicit/)** - Implicit fields written
  once as formulas: values, exact gradients, interval bounds, creases and
  regions from one definition, with shapes, profiles, combinations and
  placement.
- **[exedra_isosurface](crates/exedra_isosurface/)** - Surface meshes from
  implicit fields by restricted Delaunay refinement, with sharp creases and
  corners and a report of anything left unmet. Its `tetrahedralize` module
  provides incremental 3D Delaunay and regular tetrahedralization.
- **[exedra_fidget](crates/exedra_fidget/)** - Adapter from Fidget expression
  shapes to `exedra_implicit` fields.

Shared support crates:

- **[exedra_math](crates/exedra_math/)** - Shared vectors, placements,
  planes, quaternions, keyed hashing, and exact-sign predicates (`orient2d`,
  `orient3d`, `incircle`, `insphere`).
- **[exedra_triangulate](crates/exedra_triangulate/)** - Deterministic planar
  polygon triangulation: ear clipping with holes, optional
  constrained-Delaunay legalization, and budgeted Steiner refinement.
- **[exedra_measurements](crates/exedra_measurements/)** - Exact positive
  lengths, signed offsets, angle magnitudes, and signed angular offsets.

Workspace-only construction, test, benchmark, and app crates:

- **[joiner](crates/joiner/)** and related `setout`/`joiner_timber`/`joiner_masonry` crates -
  evolving construction and joinery layers kept outside the first public
  package set.
- **[exedra_testkit](crates/exedra_testkit/)** - Deterministic fixtures,
  mesh and edit golden snapshots, and debug dumps.
- **[benchmarks/](benchmarks/)** - Executable wind-tunnel crates for Exedra
  kernel scenarios, Boolean oracles, curves, triangulation, render extraction,
  and Fidget-backed field/extraction paths.
- **[packages/exedra](packages/exedra/)** - Typed TypeScript native authoring SDK.
- **[apps/exedra_authoring_demo](apps/exedra_authoring_demo/)** - Interactive browser
  authoring, native queries, source-aware picking and per-part STEP downloads.
- **[apps/exedra_authoring_web_bridge](apps/exedra_authoring_web_bridge/)** -
  Wasm bridge behind the TypeScript SDK: native authoring, retained documents
  and display buffers.
- **[apps/exedra_scene_web_bridge](apps/exedra_scene_web_bridge/)** - Wasm
  bridge linking the LayerStack binding with Exedra scene construction and
  mesh publication.
- **[apps/exedra_edit_web_bridge](apps/exedra_edit_web_bridge/)** - Wasm bridge
  for deterministic Exedra Edit scenario execution.
- **[apps/exedra_edit_web_viewer](apps/exedra_edit_web_viewer/)** - Three.js
  viewer for the wasm scenario snapshots.
- **[examples/](examples/)** - Standalone constructive, analytic, STEP,
  scene, basilica, and structural integration scenarios kept outside the core
  crates. **[yingzao_fashi_pavilion](examples/yingzao_fashi_pavilion/)** builds
  a timber pavilion with exact setting out, fitted brackets, shared parts, and
  material variants.

## Architecture

The `exedra` facade owns dependency selection, curated namespaces, and
end-to-end entry documentation. No implementation crate depends on it, and it
does not define geometry state, algorithms, scheduling, or conversion
semantics.

Exedra Mesh owns the mesh model:

- **Stable IDs**: index + generation handles for caching and stale-reference
  rejection.
- **Typed attribute layers**: vertex, face, edge, and corner domains.
- **Corner-domain attributes**: UVs and normals for shading discontinuities
  without topological splits.
- **Explicit boundary model**: boundary half-edges use an outside face instead
  of optional hot-path fields.
- **Deterministic extraction**: polygonal meshes to GPU-ready triangle buffers.
- **Edit sessions**: eager mutation with optional ChangeSet and DirtySet output.

`exedra_mesh_ops` owns reusable modeling algorithms and geometric queries.
Constructive binds their source correspondence to authored provenance.
`exedra_edit` wraps direct operations with command plans, clone-based preview,
timings, diagnostics and change reports.

Native heads retain their own values, algorithms and conversions. Use
`exedra_mesh_ops` for direct geometry and `exedra_edit` for editor command
execution. A heterogeneous procedural network belongs in an application toolkit
above these crates.

Analytic, implicit and primitive crates stay outside the mesh kernel. They
produce or adapt geometry through explicit mesh/field boundaries rather than
introducing a scene graph into the core. Analytic bodies keep their exact
geometry after realization, so compilation queries and STEP export read the
retained boundary rather than its display mesh.

Geometry compilation follows the same rule. `exedra_compile` evaluates and
extracts explicit recipe, native analytic or baked-mesh inputs; `Assembly`'s compilation API is
an adapter over that service. The facade selects `compile` by default; enable
its `assembly` feature explicitly to retain structural workflows. Neither `gltf`
nor `serde` selects it: export takes caller-owned records, and the optional
Assembly adapters are selected with `assembly,gltf` or `assembly,serde`. The
[geometry query example](examples/geometry_queries/) constructs, compiles,
inspects and retains geometry without an `Assembly`; the
[caller-owned export example](examples/caller_owned_export/) serializes a
recipe and exports GLB from an application hierarchy. The
[component routes example](examples/component_routes/) builds one component by
hand and as complete compiler tables, and shows that both freeze to the same
recipe. The [analytic extrusion example](examples/analytic_extrusion/) reaches
one exact line and arc solid by hand and through constructive builders, then
realizes and compiles it with measured evidence. The
[STEP exchange example](examples/step_exchange/) writes retained analytic
bodies to STEP, and the [native scene example](examples/native_scene/)
authors, edits, compiles and publishes a LayerStack stage.

## Example Flow

```rust
use exedra::{Mesh, mesh::PropagatePolicy};
use exedra::mesh_ops::face_edit::{extrude_faces, ExtrudeFacesParams, ExtrudeMode};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut mesh = Mesh::from_polygons(
        &[[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [2.0, 1.0, 0.0], [0.0, 1.0, 0.0]],
        &[&[0, 1, 2, 3]],
    )?;
    let faces = mesh.faces().collect();
    let mut edit = mesh.edit();
    let (_, result) = extrude_faces(&mut edit, &ExtrudeFacesParams {
        faces, mode: ExtrudeMode::KeepSource, distance: 0.5,
    }, &PropagatePolicy::default())?;
    assert_eq!(result.cap_faces.len(), 1);
    let _: () = edit.finish();
    Ok(())
}
```

## Glossary

- **Facade** - The leaf-only `exedra` crate that selects and names public heads.
- **Mesh kernel** - The long-lived mesh/topology core in `exedra_mesh`.
- **Operator** - An Exedra Edit mesh command with compile, preview, and
  apply steps.
- **Attribute domain** - Where data lives: vertex, face, edge, or corner.
- **Field seam** - `ScalarField`, the boundary implicit-surface extractors
  ask fields through.
- **Wind tunnel** - A small executable benchmark crate outside the core crates.

## Design

The current direction and capability boundaries live in
[`ROADMAP.md`](ROADMAP.md). Durable architectural decisions live in each
owning crate's `docs/adr-*.md` files; implementation-specific design briefs
remain beside their owning crates.

A worked example demonstrating the full pipeline is in
[`docs/worked_example_basilica.md`](docs/worked_example_basilica.md).

## Validation

The intended workspace gates are:

```sh
typos
cargo fmt --all
taplo fmt
cargo clippy --workspace --all-targets --all-features -- -D warnings
cargo test --workspace --all-features
cargo doc --no-deps
```

## Status

Exedra is early and evolving, and nothing is semver-stable yet. The workspace
contains a usable facade, a deterministic mesh kernel, and focused
constructive, analytic, implicit, compilation, assembly, scene and export
layers.

What is claimed:

- The geometry heads are deterministic: identical input bits and policy
  produce identical output, and golden files pin it. The few exceptions, such
  as fitted cubic profile offsets, are documented where they occur.
- Mesh Booleans make their topological decisions with exact-sign predicates
  and report what they cannot do as typed refusals. They check that each
  operand is closed with positive volume, and that it does not pass through
  itself where the other operand meets it, and certify the faces each result
  creates, so a chain that starts from valid solids only sees valid operands.
  On well-shaped meshes their time grows near-linearly with the operands plus
  the cut (measured, single-threaded). Results that would cross themselves
  only through `f32` rounding are refused by default; accepting them is for
  display and export, not further modeling. Open or untriangulable results
  are refused either way.
- Implicit meshing reports its completeness: a complete mesh is a closed
  manifold with protected creases and corners, and anything left unmet, such
  as gyroid sheets or the cut tips of very sharp knife edges, is counted in
  the report rather than hidden.
- The analytic head retains exact boundaries for a bounded set of surface
  and curve families and exports them to STEP; every operation outside its
  stated domain is a typed refusal. Recipes lower to it only on request and
  only where the result is exact: leaves, pockets, attached solids, plane
  cuts, bores, passages, axial finishes, Booleans of axis-aligned bodies and
  circular through-cuts. Revolution, sweep and loft refuse Bezier segments,
  and so do extrusions of unevenly weighted cubics with a retracted handle (a
  control point on its endpoint).

What is not claimed: a general B-rep or CAD kernel (no freeform surfaces,
general surface-surface intersection, 3D blends or STEP import), universal
Boolean coverage, subdivision, CAD-grade exact arithmetic everywhere, or
structural analysis.

The deliberately small forward plan lives in [`ROADMAP.md`](ROADMAP.md).
Structural and historical showcase experiments remain separate from the core
roadmap.

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE) or
  <http://www.apache.org/licenses/LICENSE-2.0>)
- MIT license ([LICENSE-MIT](LICENSE-MIT) or
  <http://opensource.org/licenses/MIT>)

at your option.
