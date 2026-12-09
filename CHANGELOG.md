# Changelog

All notable changes to the published Exedra crates are recorded here. The
format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and the crates follow [Semantic Versioning](https://semver.org/) from their
first release.

## [Unreleased]

The first release of the `exedra` facade and the `exedra_*` crates. All crates
are `no_std` + `alloc` unless noted, deterministic for identical input bits,
and report unsupported cases as typed refusals rather than repaired output.

### Facade

- `exedra`: feature-gated namespaces over the crates below, with `Mesh`,
  `Recipe` and `Assembly` as the only root types. The default features
  (`std`, `compile`, `mesh_ops`) expose mesh, recipe, compilation and direct
  mesh-operation namespaces; `libm` supports `no_std` applications.

### Mesh kernel and operations

- `exedra_mesh`: half-edge polygon mesh with generational IDs, explicit
  boundary faces, typed vertex/face/edge/corner attributes, eager edit
  sessions with change and dirty summaries, polygon-soup preparation, UV
  projection and deterministic render extraction.
- `exedra_mesh_ops`: direct mesh modeling and queries: face edits, bridges,
  tube junctions, Booleans with measured near-linear scaling on well-shaped
  meshes, operand checks, certified created faces and typed refusals, edge
  rounding, sections, workplanes, clearance, stretch, measurement, normal
  edits and UV authoring with quality inspection, all with source
  correspondence.
- `exedra_meshopt` generates display LODs for extracted triangle meshes. The
  native adapter carries authored vertex streams and per-triangle region IDs
  through simplification and reports the achieved triangle count.
- `exedra_edit`: optional mesh command execution: compile, preview-on-clone
  and apply, stale-plan rejection, diagnostics, timings, change reports and
  Boolean orchestration.
- `exedra_primitives`: quad, grid, box, cylinder, cone, torus, UV-sphere and
  icosphere generators with face regions, named selections and sharpness.
- `exedra_triangulate`: 2D triangulation of polygons with holes: ear
  clipping, optional constrained-Delaunay legalization and budgeted Steiner
  refinement with recorded vertex origins.
- `exedra_math`: shared vectors, placements, planes, quaternions, keyed
  hashing and exact-sign predicates (`orient2d`, `orient3d`, `incircle`,
  `insphere`).
- `exedra_measurements`: exact lengths, offsets and angles in fixed integer
  units with explicit conversions.

### Construction, compilation and structure

- `exedra_constructive`: immutable, fingerprinted recipes over 2D profiles:
  extrude, revolve, loft, planar and curved sweeps, grids, primitives,
  stretch, implicit leaves, CSG, blind pockets, edge finishes, plane cuts,
  UV mapping, workplane attachments, transforms and instances, with
  deterministic tessellation, source maps, regions, fidelity reports, plane
  sections, JSON interchange (`serde`) and evaluation caching. Profiles lower
  to the shared exact profiles, cubic segments included.
- `exedra_curves`: cubic, Hermite and rational B-spline evaluation,
  tolerance-driven sampling, arc length, rotation-minimizing frames, tubes
  and ribbons, realization plans for GPU tessellation, and the exact line,
  arc and rational Bezier profiles shared by the constructive and analytic
  heads, validated by outward-rounded enclosure proofs.
- `exedra_compile`: scene-independent compilation of recipes, analytic
  bodies and baked meshes into content-cached snapshots with extraction
  buffers and retained geometric queries, and explicit lowering of recipes
  to exact native bodies (`NativeSource::from_recipe`) with typed
  `NativeLoweringError` refusals.
- `exedra_assembly`: part definitions, instance trees with stable paths,
  material-slot binding, shared part compilation and deterministic
  flattening.
- `exedra_scene`: optional native LayerStack stages over Exedra
  construction: procedural schemas and host generators evaluated through
  `exedra_compile` and published as polygon meshes, plus a native boundary
  archive.

### Analytic geometry and exchange

- `exedra_analytic`: retained boundary bodies over plane, cylinder, cone,
  sphere, torus and ruled surfaces bounded by line, circle, ellipse and NURBS
  edges; extrusions and pockets of line, arc and rational Bezier profiles,
  revolution, sweep, loft and bored-plate constructors;
  bounded Booleans (exact rectilinear arrangements, plane clips of convex
  planar solids, through-cylinder machining); boundary validation and
  certified mesh realization. It is not a general B-rep kernel.
- `exedra_step`: deterministic ISO 10303-21 (AP214) export of supported
  closed analytic boundaries, independent of display meshes.
- `exedra_gltf`: glTF 2.0 and GLB export of compiled geometry with
  caller-owned hierarchy, materials, instancing and face-region provenance.
  Requires `std`.

### Implicit surfaces

- `exedra_implicit`: fields written once as formulas, answering values,
  exact gradients, interval bounds, creases and regions from one definition,
  with shapes, profiles, sharp and blended combinations and placement.
- `exedra_isosurface`: surface meshes from implicit fields by restricted
  Delaunay refinement, with protected creases and corners and a completeness
  report for anything left unmet.
- `exedra_tetrahedralize`: incremental 3D Delaunay and regular
  tetrahedralization on exact predicates.
- `exedra_fidget`: adapter from Fidget expression shapes to
  `exedra_implicit` fields. Requires `std` and Rust 1.92.

[Unreleased]: https://github.com/forest-rs/exedra/commits/main
