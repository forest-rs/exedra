# `exedra_mesh_ops`

Direct mesh modeling and geometric queries over `exedra_mesh`.

Operations take plain meshes, explicit parameters and operation-specific policy.
Their typed results carry geometric evidence and source correspondence for callers
to interpret. They require no recipe, runner, clock, or application state.

The kernel owns topology and primitive edits. Constructive owns authored recipes
and semantic provenance. Applications own execution and history.

See the [boundary decision](docs/adr-0001-mesh-operation-boundary.md).

## Texture and triangulate a face

Add the kernel and operations crates to a Cargo application.

```sh
cargo add exedra_mesh@0.1 exedra_mesh_ops@0.1
```

This example projects UVs onto an L-shaped face and extracts a triangle mesh
with tangents for rendering.

```rust
use exedra_mesh::{ExtractParams, FaceTriangulation, Mesh, TangentUv};
use exedra_mesh_ops::uv::{UvPlanarParams, project_planar};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let outline = [
        [0., 0., 0.], [2., 0., 0.], [2., 1., 0.],
        [1., 1., 0.], [1., 2., 0.], [0., 2., 0.],
    ];
    let mut mesh = Mesh::from_polygons(&outline, &[&[0, 1, 2, 3, 4, 5]])?;
    let mut edit = mesh.edit();
    project_planar(&mut edit, &UvPlanarParams::default())?;
    let _: () = edit.finish();

    let (triangles, stats) = mesh.to_trimesh(&ExtractParams {
        face_triangulation: FaceTriangulation::Robust,
        tangents: Some(TangentUv::Primary),
        ..ExtractParams::default()
    });
    assert_eq!(stats.robust_fallback_count, 0);
    assert_eq!(triangles.indices.len() / 3, 4);
    assert_eq!(triangles.tangents.len(), triangles.positions.len());
    triangles.validate_geometry()?;
    Ok(())
}
```

Use robust triangulation for concave faces. The default fan can produce
overlapping triangles, and `robust_fallback_count` tells you how many faces
fell back to a fan during robust extraction.

## Choosing an operation

| Need | Module |
| --- | --- |
| Extrude, inset, solidify, cut a rectangular opening | `face_edit` |
| Bridge or subdivide selected faces | `bridge`, `poke` |
| Join open tube ends at a branch node | `junction` |
| Boolean solids or finish selected edges | `boolean`, `round` |
| Section or split a mesh with capped halves | `section` |
| Resolve an authored planar frame or measure clearance | `workplane`, `clearance` |
| Measure the gap and locate closest features on two triangle surfaces | `measure::surface_distance` |
| Reduce signed or unsigned triangle indices with source correspondence | `simplify::simplify_indexed` |
| Transform or stretch a mesh | `transform`, `stretch`, `stretch::stretch_vertices` |
| Project a mesh loop, measure boundaries, inspect bounds | `planar`, `measure`, `inspect` |
| Select regions, author normals or UVs | `region`, `normal_edit`, `uv` |

Mesh Booleans scale near-linearly with the operands plus the cut on
well-shaped meshes (bounded vertex valence, faces crossed by few cut segments),
as measured by `exedra_boolean_bench`; the `boolean` module's cost notes give
the assumptions and where costs grow faster.

Each operation documents its supported inputs and failure semantics. Kernel
edit sessions are eager; use a clone when an application needs transactional
behavior. Geometric source IDs are transient evidence, not persistent feature
selectors. The crate-level rustdoc includes a direct edit example.

## Reducing indexed triangles

`simplify::simplify_indexed` takes borrowed positions and triangles directly.
It checks oriented manifold connectivity and contracts interior edges onto
existing vertices. Compare the returned count with the requested target.
Some surfaces have no admissible contractions. Read `stats` for the number of
locked vertices and counts of rejected attempts.

- Output indices still address the input point tables.
- Gather categorical per-face attributes with `source_faces`. Supply their
  region labels up front to keep interfaces fixed.
- Supply `SimplifyOptions::protected_uvs` for texture sets that must retain
  seams and local orientation. `ProtectedUv` borrows vertex values, corner
  values or separate signed or unsigned corner indices. Both endpoints of
  every seam are locked. Distinct UV indices count even for equal values.
  The reducer skips contractions that flatten or turn a surviving texture
  triangle. An already mirrored chart keeps its direction.
- To bound stretch or texel density, add a `UvQualityConstraint` per selected
  protected map to `SimplifyOptions::uv_quality`. The input must meet the
  limits. Inspect `stats.first_uv_quality_rejection` for a proposed triangle
  that would exceed them. Existing callers retain orientation and seam
  protection without a quality pass. Check global overlap independently.
- For other corner data, lock vertices along every discontinuity first. Gather
  each corner stream or its own index stream with `source_corners`. These
  rows identify samples, even when an adjacent triangle supplied the sample.
  A reduced triangle can cover a different patch of the original surface.
- Measure distortion independently. The travel limit bounds accumulated
  endpoint motion. To check for crossings or coplanar overlaps, provide
  `max_intersection_pairs`. An incomplete check refuses the edit.

The [reduction benchmark](../../benchmarks/exedra_boolean_bench/src/bin/indexed_reduction.rs)
checks source rows and times flat and curved sheets.

## Closest surface witnesses

Use `measure::surface_distance(&[a], &[b], 1)` for a single pair of
`[[f64; 3]; 3]` triangles. For small patches, pass two borrowed slices and
an explicit maximum number of pairs. Put both surfaces in one frame and
unit first. Open surfaces and either winding work. The operation scans
every pair without allocating, includes shared features and changes no
geometry.

The result preserves the unsigned Euclidean gap in model units. Each
witness identifies a triangle row, a local vertex, edge or face interior,
a point and barycentric weights in input order. Retain the original rows
and their placement and revision to reconstruct a highlight. The selected
triangle pair may be separated, touching, crossing or overlapping in one
plane. Exact orientation signs decide contact. Positive distances and
witness coordinates are rounded. A crossing may have a witness on an
endpoint of the crossing segment. Zero gives no penetration depth, and
separated surfaces can still belong to nested solids.

On `SurfaceDistanceError::PairLimit`, inspect `required` before retrying.
Invalid and degenerate triangle errors locate the affected input and row.
`Unresolved` identifies the pair that defeated numerical checks. Recenter
or rescale source coordinates if appropriate. No refusal supplies a usable
partial minimum. See the function rustdoc for precision limits and tie
ordering, and the [two-box example](../../examples/geometry_queries/src/bin/surface_witnesses.rs)
for budget recovery and witness reconstruction.

For repeated queries, build `measure::SurfaceIndex::new(&triangles)?` once
per immutable slice. Use `left.distance(&right, max_pairs)` to get the same
kind of witnesses. The budget now counts triangle tests after spatial
pruning. A `SearchLimit` error gives the number tested. Increase the budget
to retry. Pruned pairs never undergo numerical witness checks. Overlapping
boxes can still require the full Cartesian product.

For instanced geometry, keep one local index and create a view with
`index.placed(world)?`. Measure two views with `a.distance(&b, max_pairs)`.
Node boxes and tested triangles are transformed during traversal, so
distances and witness points are in world units even under shear. Row
indices and barycentric weights still address the local triangles.
Use `SurfaceIndex::from_owned(rows)?` to keep generated rows with the index.

To measure a reduction in a shared frame, call
`before.sampled_deviation(&after, subdivisions, max_tests)?`. A
`core::num::NonZeroU16` subdivision count of three tests ten points per
triangle including the centroid. The forward result helps locate missing
features and the reverse result can expose a new bridge. Each reports the
worst sample and its nearest point with triangle rows and barycentrics.
The budget covers point-to-triangle tests across both directions.

Check `sample_span` against feature sizes. Finer grids cost quadratically
more samples per triangle. The maximum observed gap can miss narrow
features and a nearby shell can hide an error. Measure intersections
separately before accepting an edit.

Use `index.interior_intersections(max_pairs, max_examples)` to count
crossings and coplanar overlaps within one surface. Set the example limit
to zero for counts alone. Otherwise the first pairs in source order can
be mapped through the caller's triangulation records. Only intersections
through **both** relative interiors count. Shared boundaries and
T-junctions need separate checks. Overlapping neighbors and duplicate
triangles count even when they share vertices. The index borrows the
original coordinates. Rebuild it after an edit.

### Outward winding of one shell

Use `measure::orient_indexed_shell` on signed or unsigned polygon loops when
the input is intended to bound one solid. Unlike relative winding repair this
can reverse the majority of the faces. Inspect `flipped_faces` and apply one
permutation per face to the original rows and all its corner attributes.
A reflected instance changes handedness independently of the source mesh.

The check uses original indices, strict planar faces and an explicit triangle
pair budget. It refuses disconnected shells, pinches and contacts beyond
shared source features. The volume sign has a numerical guard. Keep open
sheets, nested cavities and deliberately double-sided geometry separate.
For open surfaces continue using relative winding in `exedra_mesh`.

For an existing half-edge mesh, `measure::orient_mesh_shell` runs the same
check on retained topology. This avoids treating hard normals and UV seams
as open edges. Resolve face offsets in `mesh.faces()` order on that revision.
Deleted slots can leave gaps between live face IDs.

**Migration.** Existing orientation calls still return the first contact
in preparation order. For diagnostics, use `measure::inspect_indexed_shell`
or `measure::inspect_mesh_shell` with a pair budget and example limit.
A completed search returns either an orientation proposal or counts of
crossings, coplanar overlaps and unexpected touches. Examples retain each
triangle's original face and three corner offsets. Zero examples still
counts every pair. An incomplete search returns an error.

## Inspecting indexed polygons

Use `measure::PolygonSurface::new(&points, loops, &params)` for borrowed
signed or unsigned loops. The preparation policy defaults to refusing
geometry that requires cleanup. Consult `preparation()` for discarded
corners, omitted faces and projected warped polygons under other policies.

`interior_intersections(max_pairs, max_examples)` counts intersecting
triangle pairs from distinct polygons. A single polygon pair can produce
multiple pieces. Crossings along internal diagonals of planar polygons
count once per piece. The examples preserve original face and corner
offsets, so callers can check attributes before choosing what to remove.

`preview_removal(faces, max_pairs, max_examples)` measures both versions
in one traversal and returns the retained face and corner ranges. An
intersection-free result can still contain open boundaries or bad topology.
Review those properties independently before applying an edit.

## Booleans

`boolean::boolean_mesh` combines two closed solids and returns the result with
face and vertex provenance, or a typed `BooleanError` plus diagnostics. Its
stages (broad and narrow phase, intersection graph, splitting, classification,
stitching) are internal; `preview_intersections` exposes the traced curves.

Operands are checked before splitting. Each must have finite coordinates, no
open boundary and positive enclosed volume, and its faces must have area;
these hold everywhere and cost one scan or come from the broad phase's own
triangle pass. Where the other operand meets it, every vertex must have one
fan of faces and the surface must not pass through itself; touching at a
point, along an edge or face to face is fine. Elsewhere the operand is
trusted: checking the whole surface would roughly double the cost of a large
Boolean, so a crossing away from the cut is carried into the result
unreported. A violation is
`BooleanError::InvalidOperand` naming the operand and a `BooleanOperandIssue`.
Later errors therefore describe the operation, never a malformed input, and
`InternalInvariantViolation` always means a pipeline bug.

Use `FaceTriangulation::Robust` for modeling chains. It tiles every planar
face, keeping collinear seam vertices as triangle corners so adjacent faces
share their edges exactly. `FaceTriangulation::Fan` is cheaper but only tiles
faces whose fan from the first corner does not fold; Boolean results carry
concave faces and collinear seams, so a fan operand that fails this is refused
as `BooleanOperandIssue::FanUnsafeFace`.

Results that touch themselves only along an edge, such as the union of boxes
sharing an edge, are returned as separate shells with their own copies of the
contact edge. Before a result is returned, the faces the operation created
are checked at stored `f32` precision for degenerate triangulations and for
crossing the rest of the surface (`BooleanError::OutputSurface`), so a chain
of Booleans starting from valid solids only ever sees valid operands.

Every decision is exact, but intersection points are rounded when stored,
and on fine or nearly tangent tessellations that can tilt a created face
through its neighbour. `BooleanParams::rounding_crossings` chooses what
happens then: `RoundingCrossingPolicy::Refuse`, the default, refuses the
result as `OutputSurface` with `SelfIntersection`, because the next Boolean
could not use it; `RoundingCrossingPolicy::Accept` returns it with the
crossings counted in `BooleanStats::rounding_crossings`, up to 16 witnessed
in `BooleanOutput::rounding_crossings`, and a diagnostic. Open or untriangulable
results are refused either way. An accepted result is not a valid operand: a
later Boolean refuses it only if its cut reaches a crossing, and otherwise
carries the crossing on unreported, so accepted results suit rendering and
export, not further modeling. Snap rounding or wider position storage is the
planned fix.

## Texture coordinates

`uv::map_uvs` authors either built-in corner UV channel on loaded or generated
meshes. Choose existing coordinates, arbitrary planar frames, signed box faces,
per-face planes, cylindrical, spherical, toroidal or perspective projection,
then apply an affine UV transform. Box layouts independently swap and flip axes
on each face pair; authored corner normals select sides when available.
`UvMappingOptions` chooses source/target channels, seam lifting and pole recovery.
Angular correction operates per face and preserves topology.

Use `inspect_uvs` for coverage, finite bounds and offending corner IDs;
`preview_uvs` computes the same report as authoring without mutation. Reports
include writes, unchanged/skipped corners, normal fallbacks, seam lifts, pole
repairs, coarse angular faces and retained scratch capacity. All selections and
coordinates are checked before the first write. Unchanged bit patterns create
no dirty corners. Finish the caller's edit session to advance revision and
obtain its change output.

Retain `UvAuthoringScratch` and call `map_uvs_with_scratch` for repeated work.
Gathering uses small batches for linear modes and reusable per-face buffers for
angular/normal-dependent modes. Sorted pending writes merge into sparse storage
without per-corner insertion shifts; small selected-face edits avoid scanning
the whole authored layer. Scratch capacity is explicit and can be released.
The returned report owns its selected-face list separately.

`UvTransform::rotate_offset_scale` uses radians and applies rotation, offset,
then nonuniform scale. Zero and negative scales are supported. `then` composes
in call order; `around_pivot` and `fit_bounds` provide explicit authoring helpers.
Existing mapping refuses missing coordinates. Use projection with
`write_missing_only` to fill gaps, or select distinct source/target channels to
copy and transform coordinates while retaining the original channel.

`project_planar`, `project_box`, and `project_cylinder` apply scale, then
offset. `UvOutput` carries mapping evidence and finite bounds.

For independently indexed triangles, call
`uv::quality::UvTriangleMetrics::from_indexed` with matching triples of
position and UV indices. Both tables stay borrowed. After simplification,
gather UV indices using `source_corners` and compare the orientation with
the original triangle at `source_faces`. A correct gather can still produce
a collapsed or newly mirrored UV triangle. Record refusals separately.

`uv::quality::inspect_uv_quality` measures the stored triangle map in texels per
position unit, using explicit image dimensions and triangulation. Reports expose
principal densities, directional anisotropy, mirrored orientation, missing or
degenerate coordinates, optional acceptance bounds, and bounded source-corner
witnesses. Reports retain the channel, image dimensions, triangulation and limits,
and expose the surface area outside limits as well as triangle counts. This
distinguishes ill-conditioned slivers from large distorted patches. Mirroring is permitted unless explicitly forbidden. `visit_uv_quality`
streams the same triangle results for heatmaps without storing a whole-mesh
report. Select faces and retain `UvQualityScratch` for local repeated inspection.

These are f64 differential measurements of piecewise affine triangles, not a
certificate of global overlap, smooth-surface fidelity or an unknown rest chart.
Match the renderer's triangulation when inspecting its output. Robust polygon
fallbacks are reported and excluded; the kernel may allocate for robust polygons.
Returned revisions belong to the caller's source mesh, not a cross-mesh cache key.

Quality inspection does not change UV authoring. Thresholds are opt-in and
image dimensions have no implicit model-unit conversion. The default `[1, 1]`
reports repeats per position unit.

## Edge finishing

`round_sharp_edges` selects authored sharp edges. `round_edges` accepts an
explicit transient edge set and returns `RoundResult`: work counters and the
input faces responsible for each replacement, strip, or corner patch. Twins
and duplicate targets are canonicalized; failures leave the input mesh
byte-identical. Stable construction targets belong in the caller, not in mesh IDs.

Both operations author radial fillet normals and retain hard chamfer/end
boundaries. Extract with `NormalsSource::CustomOrDerived`. Unchanged faces keep
all attributes; rewritten faces preserve their regions and valid authored
normals at surviving corners. New faces use the requested region or the first
source face's region. Source faces are listed in ascending input-ID order.

Surviving corners keep their exact UVs. New corners interpolate the source
face's robust triangulation; bands and patches project onto the first source
face's chart, matching material ownership. Textures stretch toward perpendicular
tangencies and can fold on surfaces turning beyond them.
Different charts meet at explicit edge seams. Incomplete or non-finite source
charts supply no new UVs. Untextured inputs remain untextured; callers can use
the face provenance to apply a different mapping after finishing.

Explicit segments must be in `1..=256` and control both strip bands and corner
radial layers. Otherwise chord tolerance controls the arc and triangle surfaces,
including corner interiors. A tolerance requiring more than 256 bands or layers
is an error. Finer spherical patches cost more triangles; use an explicit count
or a coarser tolerance when that tradeoff suits the caller.

Radius and clearance decisions use the stored mesh coordinates. Faces that
collapse at final f32 precision, rewritten faces that reverse orientation, and
edge trims that cross are refused. Convex trihedral corners
and gently turning chains are supported. Adjacent edges sharing a planar
flank and equal dihedral angles meet at an exact miter, preserving the setback
or radius on both edges. Set `max_tangent_turn` to `FRAC_PI_2` for square rims;
the default remains 0.7 radians. Fillet miters keep a crease between cylinders,
and automatic band counts account for their elliptical seam curves.

Straight concave chains between planar flanks and perpendicular planar end caps
also support fillets and chamfers.
These fill an internal corner with material; fillet normals point toward the
cylinder center in the void. Collinear chain subdivisions and triangulated end
caps are supported. The existing cap faces retain their ownership and UVs; added
cap triangles extend the first incident cap face's chart and material. Concave
turns, closed rings, and junctions with other selected chains are refused.
Separate convex and concave chains can finish together in one atomic pass.

Concave clearance uses the swept triangle between the original corner and its
two tangencies. It conservatively refuses obstructions even just beyond the
fillet arc. End tangencies must fit before the next existing cap-boundary vertex;
finishing does not dissolve collinear Boolean subdivisions to gain clearance.

Straight concave selections add material; `ConcaveEdge` identifies the
unsupported concave turns and junctions.

Use `round_edges` when selection or provenance is needed, and choose
`CustomOrDerived` to consume the rounded normal overrides. A chord
tolerance that needs more bands than supported is a typed
`RoundError::InvalidPolicy`, never a silently clamped count.

## Polygon footprints

`PlanarPatch::polygon_clearance` checks a simple filled polygon against the whole
material domain, including concavities and holes. Inspect containment separately
from nearest boundary distance: a plate can enclose a hole while its edges remain
clear. Results include footprint/source-boundary witnesses and bounded query work.
See [polygon clearance semantics](docs/adr-0002-polygon-footprint-clearance.md).

[Changelog](https://github.com/forest-rs/exedra/blob/main/crates/exedra_mesh_ops/CHANGELOG.md)

## Minimum supported Rust version (MSRV)

This crate requires Rust 1.89 or later.

## License

Apache-2.0 OR MIT
