# Native STEP exchange

This example exports native analytic bodies directly, before or independently of
any display mesh. It exercises shared topology and orientation, through holes,
a blind pocket, translated and rotated occurrences, a 270° circular boundary,
metre units, and a full periodic cylinder whose wall reuses one seam edge twice.
Additional native revolutions exercise positive/negative conical slopes, inward
wall sense, full and partial turns, a toroidal cavity joined by partial-turn caps,
small radii, near-horn regular tori, near-cylinder cones, near-rigid placement and
near-seam trims. A single-face torus shares both periodic seam curves twice.
Actual native Revolution constructors also export full spheres and pointed
cones, both apex directions, placed metre occurrences, and scales from `1e-6`
to `1e6`. The cap constructor covers shallow, hemispherical, tall and full-sphere
heights, plus the shallow R25/H0.25, R25/H0.5 and R60/H0.5 sections at scales
from `1e-6` to `1e6`. Cap measures use independent requested-dimension formulas.
Constructor inputs and occurrence frames accompany these fixtures.
Their exact mass centroids are checked against the exporter's deviation
bound, independently of the CAD reader's bounding-box padding.
Explicit native boundary fixtures add full spheres with retained meridian seams,
a sphere with only a point loop, a placed sphere in metre units, a hemisphere,
and a hollow spherical sector with oppositely oriented spherical walls. Pole
correspondence maps to vertices while emitted curve counts remain literal.
Two oblique-bore fixtures retain ellipse rims and include material witnesses,
including a rotated occurrence in metre units. The periodic cylinder also exercises quote, backslash, BMP and non-BMP text encoding.
Two lofts, from a square to a smaller square and from a circle to a smaller
circle, have walls ruled between lines and between arcs of equal sweep, written as
B-spline surfaces; the oracle checks they arrive as B-spline surfaces, with their
closed-form frustum volumes and areas.

```sh
cargo run --release -p step_exchange --bin step_exchange -- /tmp/step-fixtures
```

Each STEP file has an entry in `expected.json`: exact native volume and area,
expected bounds, physical unit scale, used topology counts and the exporter's
agreement/uncertainty report. Files declare `AUTOMOTIVE_DESIGN` (AP214). The
exporter itself checks native incidence/support agreement and budgets; it does
not establish arbitrary trim nesting or global regular-solid validity.

## Machining placed stock

The [machining example](src/bin/native_machining_exchange.rs) drills the same
three holes in two occurrences of a plate. Define the tools once in body-local
coordinates, then export the result with the original extrusion's frame.
The second plate's local Z axis points along world +Y. Its expected bounds,
three hole centers and a point in the remaining material are in world coordinates.

```sh
cargo run --release -p step_exchange --bin native_machining_exchange -- /tmp/machining-fixtures
```

Pass `/tmp/machining-fixtures` to the independent reader below to check the
exported placements.

## Independent CAD reader

Install the reader into an isolated environment; it is not an Exedra dependency:

```sh
python3 -m venv /tmp/step-oracle
/tmp/step-oracle/bin/pip install cadquery-ocp==8.0.1.1.0
/tmp/step-oracle/bin/python examples/step_exchange/scripts/validate.py /tmp/step-fixtures
```

The script refuses model syntax/semantic checks and transfer warnings/failures,
then checks the imported boundary with OCCT's `BRepCheck_Analyzer`. It requires
one solid and the declared boundary-shell count, preserved unique face/edge/vertex counts, exact reference
volume and area within numeric tolerance, retained elementary support families,
positive canonical cone angles, placed bounds and metre-to-millimetre scaling.
Bounding-box comparisons report OCCT's separate extrema-padding allowance;
measure checks use relative error without absolute floors that could mask errors
in small solids. The nine unplaced shallow-cap regressions use reader-derived
plane/sphere support-domain boxes at zero added tolerance. This avoids the
whole-shape bounding path’s observed parameter padding on a large meridian,
while retaining its raw box and the selected comparison method in the report.
This box method is restricted to canonical unplaced caps; arbitrary trimmed or
rotated faces retain the general whole-shape oracle. Pole fixtures
separately report serialized topology counts and reader-reconstructed natural
pole/seam topology; the oracle checks both. No additional shape-repair operation is applied. This is independent
reader evidence for these fixtures, not a general CAD certification claim.

Success prints JSON with reader package version and per-fixture evidence.
Missing bindings print `status: unavailable` and exit 77; failed checks print
`status: failed` and fail. Neither outcome is a passed validation.

## Export timing

```sh
cargo run --release -p step_exchange --bin step_exchange -- /tmp/step-fixtures --bench
```

This writes `benchmark.json` for plates with 0, 4, 64 and 256 circular holes.
After a warm export, 21 iterations time validation, output allocation and STEP
serialization. Native authoring, file writes and document destruction are
outside the timed interval. Counts/bytes accompany minimum and median times so
results can be interpreted across machines. The exporter uses one bounded
String plus topology tables and reusable reference scratch; it does not build a
temporary String for every entity. This timing does not measure peak residency
or allocator call counts.

## Exact bore workload

```sh
cargo run --release -p step_exchange --bin bore_study > /tmp/bore-study.json
python3 examples/step_exchange/scripts/profile_bores.py --output /tmp/bore-allocation-profile
```

The first command times 101 release iterations at 0°, 30° and 60°: construction,
display realization and native STEP export separately. Preauthored source/axis,
output destruction, compiler caches, JavaScript, GPU and file I/O are excluded.
Each result retains its original Extrusion construction history. Capability
counts separate required scale/angle cases from exploratory numeric limits.
A supported native model can still refuse f32 emission or report an unmet display
target. The translated small model explicitly records curve-budget exhaustion
with small emission error; it is not classified as an unrepresentable placement.

The second command creates an isolated QA package using dhat, outside the
workspace and production dependency graph. Its three-result allocation window
starts after source/request/container preparation and warmup. Checkpoints retain
all outputs, release display meshes/STEP text while retaining native models, then
release models. Original Extrusion copies inside each result are included;
the shared preauthored input is excluded.

`native_rectilinear` also exports a closed box cavity and a nonconvex lug housing
with two separate cavities. The OCCT oracle checks their shell counts, material
volume and points in each void and the retained material. The example prints
certificate time separately from complete export time (which includes that
certificate), cells/face scans, plane vertices, link bytes and flat scratch bytes.
Single-shell fixtures retain the existing support-agreement path.

## Inspect an exchange file

With Rust 1.91 or later, use the optional reader to inspect one or more
files without constructing geometry.

```sh
cargo run --release -p step_exchange --features read --bin inventory -- /tmp/step-fixtures/block.step
```

Each JSON line contains the input path and either an inventory or a read
error. The inventory includes declared schemas, the number of DATA entities,
counts by component name and up to eight missing reference examples with
source byte ranges. One complex entity can contribute multiple components.
Missing targets leave the rest of the inventory available. A read error
sets a failing exit status after all files have been attempted.

This checks exchange structure only. See the [reader's supported subset
and limits](../../crates/exedra_step_read/README.md).

The `assembly_uses` section counts resolved and failed direct product links,
with up to eight examples of each. Names retain STEP escaping. The count
describes source relationships before expansion of repeated assemblies.

The `structure` section checks for broken uses and cycles before walking
product paths. It counts isolated roots and repeated subassemblies. It
shows up to eight occurrences when the total fits the 100,000 entry
budget. Parent indices refer to earlier rows. An expansion limit leaves
the count available unless the count itself overflowed.

For supported assemblies, the sampled rows include the representation
number, geometry representation number, metres per source unit and the 3 by 4 row-major rigid transform
from local metres to root metres. The last column gives translation.
If a required frame cannot be resolved, the structural rows remain
available and `structure.placement` reports the reason.

The appearance report counts source surface color assignments, including
duplicates. Each sampled placement lists up to eight effective fills on
direct representation items with their style numbers and optional usage
overrides. An unsupported fill leaves the structure and placements available.

Run `cargo test -p step_exchange --features analytic --bin step_exchange read::`
to read the writer's blocks, rings and cylinders into native bodies. The
tests check source correspondence, topology, physical measures and the open
bore at two display tolerances.

## Check and replay STEP boundaries

`check_step` reads each direct `MANIFOLD_SOLID_BREP` in an advanced B-rep
shape representation. It emits one JSON line per item in file order.
It records source face numbers, shell Euler characteristics and findings
with source IDs. It works in representation space without healing or expanding
assembly instances. Meshing is opt-in.

When chart closure causes a geometry refusal, `trim_gaps` summarizes a
second reconstruction. It counts open chart joins, measured separations
above `--gap` (`over_gap`) and unevaluable distances (`unavailable`).
`worst` identifies the largest measured gap, its source face and edges,
zero-based loop and coedge, chart endpoints and distance in metres.
A failed diagnostic reports `error` instead of partial counts. A gap
can reflect how the reader restricted a curve to an edge.

For shells with many spline faces, `--source-work 16000000` gives each
geometry check up to sixteen million work units. The default is one
million. Nondefault limits appear in `source_work_limit` on each replay
row. A refused row with code `source_budget` gives the STEP face in
`source`, the `resource`, the first denied cumulative amount in `required`
and its `maximum`. Raising the work limit does not raise the control limit,
geometry gap or contact budgets.
Mesh checks still require a verified boundary.

```sh
cargo build --release -p step_exchange --features analytic --bin check_step
target/release/check_step --gap 0.00001 fixtures/*.step > observed.jsonl
```

The default gap is 1 nm. The command above requests 10 µm in metres.
In ordinary use any result other than `verified` exits nonzero.

- `verified` requires one closed shell and a proof for each face.
- `unverified` means at least one face lacks a proof.
- `invalid` means at least one check failed, even if other proofs are missing.
- `refused` means the input or requested work could not be admitted. A
  parse failure, dangling item or file without direct solids cannot silently pass.

These checks do not establish global non-intersection or outward orientation.
Use the [native inspection scope](../../crates/exedra_analytic/docs/adr-0001-analytic-head-scope.md)
when interpreting local results.

After reviewing the observations, keep a reference alongside the fixture
set. Use the same paths, order and tolerance on replay.

```sh
target/release/check_step --gap 0.00001 --expect reviewed.jsonl fixtures/*.step > observed.jsonl
diff -u reviewed.jsonl observed.jsonl
```

With `--expect`, a match is a successful regression check even for a known
invalid fixture. A changed verdict, source identity, finding, shell
characteristic or missing or extra record fails the run. Review newly
successful cases too. The command never updates the reference.
The output is a comparison aid for a fixed corpus. It does not detect all
coordinate changes. Keep separate physical assertions for dimensions,
volume, mesh deviation and intersection behavior.

### Try opening a nearly tangent planar join

```sh
target/release/check_step --gap 1e-5 --trial-arc-inset 0.001 \
  --mesh-tolerance 1e-5 --contact-tests 10000000 part.step
```

An arc can double back along another arc or a line. Rounding can make a tiny
second crossing indistinguishable from tangency. For an unverified source,
`--trial-arc-inset F` adds a separate `arc_trial` result. The source
verdict still determines the exit status and `--expect` compares both.
No edits are saved.

The experiment considers unresolved planar outer loops and inferred arcs
shorter than a full turn. It keeps the original angular parameters.
At equal evaluated corners the two departing unit tangents must differ
by less than F in Euclidean distance. For two arcs it selects the shorter
chord. For a line and an arc it selects only the arc. It reduces the
selected arc's bulge toward its chord by the fraction F (0.001 means
0.1%). This is a selection heuristic. Only a fresh boundary inspection
can establish a local result.

Alternatively, `--trial-arc-offset F` chooses the direction at a nested
return. When both arcs turn to the same side as they leave the corner
and the shorter chord belongs to the flatter arc, it increases that
arc's bulge. A negative `applied_fraction` records this outward change.
The trial refuses conflicting proposals at opposite ends of one arc.
Use only one trial mode at a time.

Each edit must preserve both evaluated endpoints exactly and stay within
`--gap` of the unchanged 3D edge over the entire curve. The trial records
the face, edge, zero-based outer loop occurrence and bound in metres.
If rounding would move an endpoint, the trial can reduce the magnitude by up to
64 times machine epsilon. It records the adjusted value in
`applied_fraction` on that edit.

It skips solids without eligible joins and refuses the trial if any edit
fails. Requested pair and mesh checks use the same limits again on the
candidate. A locally verified candidate can still have unresolved contacts.

### Inspect native face pairs

```sh
target/release/check_step --gap 1e-5 --face-box-tests 1000000 fixtures/*.step
```

For each body available to inspection, `face_pairs` counts distinct pairs
whose conservative native enclosures could meet within the requested gap.
Up to eight examples identify the source STEP faces. Adjacent faces also
qualify. These are candidates for further geometric tests, never defects by
themselves. The search runs independently of tessellation and local findings.

The limit counts box comparisons per body, including rejected branches.
An incomplete search gives a refusal without partial examples and fails an
ordinary run. Repeat the option when replaying a reviewed reference. Index
storage and the completed comparison count are reported on stderr.

### Classify straight-edged convex polygons

```sh
target/release/check_step --gap 1e-5 --polygon-tests 10000000 fixtures/*.step
```

This also enables the native face search. Its default limit of ten million
box comparisons can be overridden with `--face-box-tests`. The independent
polygon budget counts corner pairs across preparation and classification.
Each pair uses the original vertex positions, with no gap-based snapping.

`face_pairs.polygons` separates shared vertices and edges from unexpected
touches, crossings and coplanar overlaps. Up to eight contact examples name
STEP face pairs. A curved, holed, nonconvex or warped face leaves its pair
unsupported. Only a complete search with every candidate classified and no
unexpected contact yields `clear`. Ordinary runs fail on contacts, incomplete
coverage or budget refusal. Local, polygon and mesh results are independent.

### Include native curved contacts

```sh
target/release/check_step --gap 1e-5 --contact-tests 10000000 fixtures/*.step
```

This mode runs the polygon checks first and tries whole-section checks on
unsupported pairs. It reports `face_pairs.contacts` with a separate
`shared_rims` count. A transverse plane cut through a cylinder wall can
establish a crossing or miss, including a miss through a planar hole.
The checker clips the section against polygon outlines, wall rims and
sector sides before deciding whether any common arc remains.
Parallel cylinder walls can also establish separation or crossing. The
angular limits of either face can rule out contact even on a cylinder
with a split seam. Crossings still require two complete bands. A washer
can therefore pass with four shared rims and one separated pair of walls.
A shared rim can be a circle, ellipse, arc or projected spline on a
cylinder or cone, or a retained spline side. When several common edges
cover one spline side, the checker reports the pair once under
`shared_chains` (omitted when zero). It requires evidence covering the whole
section. Disjoint projections of complete charts can also rule out
contact between planes, cones, cylinders, spheres and tori.
These tests require certified trims on both faces. Unresolved pairs
count as unsupported.
The supplied limit applies independently to polygon corner pairs and
section work. Each section attempt costs one unit. Pairs involving a
sphere or torus use chart tests and precomputed rim evidence. For two other supported faces
with certified trims, add one per planar edge, one per wall use beyond the
first four on each wall, and one per spline control on either boundary,
including projected rim sources.

**Migration.** `--contact-tests` now also tries native surface subdivision
when the cheaper checks are inconclusive and both trims are certified.
Allow 1,024 additional tests per such search, or 8,705 for an edge shared
by the faces. Small limits may now produce `section_budget`. The checker
prints the remaining section work separately from the polygon budget.
If subdivision cannot prove clearance or confine all possible contact
to shared geometry, the pair stays in `unsupported` with its original
STEP face IDs available through `--unresolved-pairs`. The checks leave
the geometry, model gap and source-work allowance unchanged.

A face pair counts once in `shared_vertices` when every contact lies
within the model gap of a shared vertex, even if there are several.
A straight section counts in `shared_edges` when one shared edge covers
it within the model gap.
Either limit refuses the contact summary. Choose one of
`--contact-tests` and `--polygon-tests` per run.

### Investigate an incomplete pair check

```sh
target/release/check_step --contact-tests 10000000 --unresolved-pairs part.step
```

Add `--unresolved-pairs` to either contact mode to group the pairs counted
by `unsupported`. Each group in `face_pairs.contacts.unresolved_pairs`
or `face_pairs.polygons.unresolved_pairs` gives the two supporting surface
kinds, the pair count, and one pair of STEP face numbers in the same order.
The example is the smallest pair in surface then source-number order.

`trims_certified` is true when both local face arrangements passed. If
false, look up the example faces in the solid's `findings`. This flag
reports available evidence, not the cause of a failed contact proof.
Unsupported pairs are distinct from positive contact examples. A refused
query omits the groups because the search may be incomplete.

The option leaves the verdict and exit status unchanged. Use the same
flags when recording and replaying expectations. Existing rows are unchanged
when the option is absent.

### Check the realized shell

Pass `--mesh-tolerance` in metres to also realize each locally verified solid
and check its triangles for unexpected contacts and outward winding.

```sh
target/release/check_step --gap 1e-5 --mesh-tolerance 1e-5 --mesh-pairs 25000000 fixtures/*.step
```

Standard error gives the triangle count and deviation bound in metres,
including the endpoint, support, curve, surface and displacement terms.
These measurements are diagnostics. The JSON comparison uses the verdict
so harmless changes to tessellation density do not invalidate a replay.

The top-level verdict still describes the analytic boundary. The separate
`mesh` result applies only to this realization. An outward mesh cannot rule
out intersections between the original curved faces. In ordinary use the
command now requires both `verified` and `outward`. For `--expect`, repeat
the same mesh options as the reference run.

- `contacts` counts crossing, overlapping and unexpectedly touching triangle
  pairs. Up to eight examples link zero-based triangle rows to STEP face IDs.
  No winding decision is made in this case.
- `inward` and `mixed` report the number of triangles needing reversal and
  examples. The command never changes winding.
- `skipped` indicates a boundary that did not pass local inspection.
  `over_tolerance` means the deviation bound exceeded the request.
- `refused` includes incomplete work. The default limit of 10 million candidate
  pairs per solid is independent of the analytic checks. Raising it cannot
  override a realization storage budget. No partial search counts as a pass.

Triangle counts, deviation bounds and completed search sizes go to stderr
so they can be monitored separately from the regression verdicts.

## Measure and export an assembly

```sh
cargo run --release -p step_exchange --features assembly --bin assembly -- input.step output.glb
```

By default each part must pass the convex solid check. To display parts
with bores or cylindrical walls, opt into local boundary validation.

```sh
cargo run --release -p step_exchange --features assembly --bin assembly -- --boundary input.step output.glb
```

This mode requires a connected, closed shell with every face arrangement
checked. It refuses an unchecked face by STEP number. Global self-intersection
and outward orientation remain unproved. The JSON report records the selected
validation mode and the two display tolerances. On a curved wall the mesh
clearance can differ from the exact surface distance.

Use `--export-only` to skip the coarse mesh and clearance query while retaining
all geometry checks. The clearance tolerance and hit list are then JSON
`null`. An empty hit list means the query ran and found no pairs.

The example expects a single product root. Each definition is a parent
frame or contains one or more supported solids. A single solid keeps the
product path. Multiple solids get individual `solid-<number>` children with
their own mesh transforms under the product frame. A node's `stepSolid` extra
records its source number as a decimal string. Usage numbers distinguish
equally named instances. The report counts distinct installed parts and
their placed solids separately. An unsupported
item, empty leaf, unresolved reference or unmapped face style stops the
conversion. Choose a new output path. No existing file is overwritten.

Each supported definition is centered once before the display mesh is
narrowed to f32. The assembly applies the inverse offset in f64 for every
occurrence, including rotated uses. A single-solid product can therefore
have a different node transform while keeping its world geometry and child
placements. Read the transform together with its mesh. The JSON fields
`max_local_deviation_mm` and `within_local_tolerance` describe the fine
meshes before file encoding or viewer transforms. `complete` still refers
to coverage of parts and styles.

The example treats the input as Z up and maps RGB triples directly to
linear display colors. It recognizes the eight basic draughting colors.
It binds whole-solid finishes to individual occurrences. Each drawable
node gets a separate mesh record to avoid disappearing placements in macOS
Preview. Repeated uses still share geometry buffers and retain their local
transforms. `glb_triangles` now counts each placed copy of a repeated mesh.
Earlier reports counted matching mesh records once. See the
[glTF instancing decision](../../crates/exedra_io_gltf/docs/adr-0005-gpu-instancing.md).
The display file omits analytic topology and other STEP-specific metadata.

The JSON report gives mesh clearances within 12 mm at a display tolerance
of 0.1 mm. Each witness includes its occurrence path, source solid and
face numbers, world point in metres and compiled triangle index. A second
compilation at 0.01 mm resolves the same native selection and reports an
example triangle of the selected face. Triangle numbers are local to a
compiled body at that tolerance. They are not GLB indices. Distances
measure the emitted mesh and include its floating-point rounding.

### Inspect a partially supported assembly

```sh
cargo run --release -p step_exchange --features assembly --bin assembly -- --boundary --partial input.step preview.glb > preview.json
```

Use `--gap METRES` to set the same maximum geometric disagreement for STEP
admission and native realization. The default is 1 nm. The report records
`gap_m` separately from mesh tolerance. A larger gap can admit approximate
edges. The face arrangement checks still apply.

`--partial` is an export-only preview. Each solid must pass the chosen
geometry checks to contribute triangles. A refused solid leaves a frame at
its original path with the string extras `stepOmitted="true"` and `stepSolid`.
This keeps sibling and descendant placements stable. No clearance query runs.

Check `complete` before using the preview. Each row in `omissions` identifies
the product definition, representation, solid, first failing stage, source
entity and its STEP components. Repeated uses share a row. Add
`omitted_placements` to `placed_solids` to recover the number of requested
solid placements. `omitted_styles` lists assignments targeting missing solids
or other unmapped items such as faces. Either kind of loss sets `complete`
to false. These fields describe the supported solid and fill projection.

Broken references, placement failures, unsupported item types, empty leaves,
unreadable style chains, compilation failures and inputs with no exportable
solids still fail the command. Without `--partial`, even a single refused
solid or unmapped assignment stops export.

### Preview adjusted planar returns

```sh
cargo run --release -p step_exchange --features assembly --bin assembly -- \
  --boundary --partial --gap 1e-5 --adjust-returns 0.001 input.step adjusted.glb > adjusted.json
```

This opts into the same direction choice as `check_step --trial-arc-offset`.
Only unresolved separation findings are eligible. A new single-shell
inspection must verify every face before the candidate can enter the
display assembly. The source and the strict export path stay unchanged.
Measurement and full export reject the option.

Each accepted candidate has one `adjustments` entry per definition and
solid. It records the source finding, requested fraction and changed face,
edge and zero-based coedge. Each edit reports the signed applied fraction,
the whole-edge gap bound and the displacement bound from the source trim
in metres. All its placements carry `stepAdjusted="planar_returns"`.
`complete` describes display coverage. Global analytic contacts and mesh
orientation require the separate checks in `check_step`. See the
[native trim adjustment decision](../../crates/exedra_analytic/docs/adr-0001-analytic-head-scope.md).
