# Geometry queries

Run the existing compiled-surface example with `cargo run -p geometry_queries --bin geometry_queries`.

## Repair and verify an indexed sheet

```sh
cargo run -p geometry_queries --bin repair_indexed
cargo test -p geometry_queries --bin repair_indexed
```

The four signed quad loops in [repair_indexed](src/bin/repair_indexed.rs)
contain three different situations.

- Faces 0 and 1 meet only at vertex 0. They need two vertex rows for the
  half-edge kernel. The example appends a copy at row 13.
- Face 2 traverses the shared edge in the same direction as face 0. Its
  reversal keeps corner zero fixed. Corner attributes follow the remaining
  corners in reverse order. Outgoing edge flags reverse as a whole.
- Faces 2 and 3 share positions but have distinct vertex weights and UVs.
  Exact weld labels let the example orient and group them together while
  retaining the original rows. The seam stays split in the built mesh.

The host checks its revision before applying a preview. This fixture assumes
static geometry, authored normals already pointing toward the intended side
and a common position frame. An importer needs a separate policy for skinning,
animation and other time-varying attributes.

The example reads all 16 corners back through the half-edge API, using
destination vertices to locate the original data. One test deliberately
omits a corner permutation to check that the comparison catches misplaced UVs.
The example also compacts the two positional components and triangulates them.
Three source boundary loops remain, including the split seam. All eight triangles
face +Z. A second pass requests no more splits or flips.

## Surface witnesses

The surface witness example measures two unit boxes separated by one
millionth of a model unit. It checks an insufficient pair budget, retries
all 144 pairs, reconstructs the witness points and moves one box flush.

```sh
cargo run --release -p geometry_queries --bin surface_witnesses -- --timing
```

The optional timing reports the median of 11 batches of 100 complete
queries on prepared triangle arrays. Add `--sample` for a ten-second
profiling loop. Input construction and witness verification are outside
the timed interval.

## Native mesh quality

The native mesh sample compares 80 × 40 × 6 plates with zero, one and four R2
holes, a blind cylindrical pocket and a tall cylinder. It times native body
construction and `Body::realize` separately, then writes shape/accuracy/closure
and independent volume/membership evidence as JSON/CSV, per-triangle native-face
provenance CSV, and four-view SVG wireframes from the emitted triangles.
Measurements, checks and drawing run outside the timing windows. The normalized
aspect measure is `sqrt(3) * longest_edge² / (4 * area)`, with one for equilateral.

```sh
cargo run -p geometry_queries --bin native_mesh_quality --release -- 31 /tmp/exedra-native-quality current default
cargo run -p geometry_queries --bin native_mesh_quality --release -- 31 /tmp/exedra-native-quality current quality
```

The opt-in quality run requests native boundary spacing at most 4 model units,
a circumradius/shortest-edge bound of 2.5 and at most 4,096 interior Steiner
points. Final emitted shape measurements remain separate from chord accuracy;
the request does not imply that every triangle reaches the shape target.
For CPU sampling, `native_mesh_quality --profile 10000 quality` repeats only the
four-hole plate realization, with the retained body and warmup prepared first.

The native solid example builds a 60 × 40 × 20 block with two joined R4 through
passages and a blind stepped bore: R5 to depth 6, then R2 to depth 12. It prepares
one retained-body query and prints point inputs, material/void/boundary results,
native boundary witnesses, preparation storage and actual query work.

```sh
cargo run -p geometry_queries --bin native_solid_query --release -- 10 /tmp/exedra-solid-sections
```

The optional output directory receives `valve-sections.svg` and
`valve-sections.csv`. Four sections at heights 3.3, 8, 14 and 17 show material,
void and boundary at the floor/shoulder levels. Every CSV row contains the query
coordinates, result, boundary face/edge identity and work. These are point samples
of the retained native solid; they do not approximate geometry used by the query.

The first argument is timed batch repetitions. Preparation and repeated-query
windows are measured separately; geometry construction and section export are
outside both. The fixed batch has 2,277 probes. Timings include scalar result
handling and work counters, with no mesh, scene, STEP, JS or rendering work.
Boundary preparation assumes an embedded outward-oriented regular solid; local
validation does not prove global validity. The example also prints a bounded-work
refusal without changing the retained body.

Allocation profiling uses the existing isolated QA harness. No profiling dependency
is added to production crates:

```sh
python3 benchmarks/constructive_wind_tunnel/profile_authoring.py --workload native_solid_query --output /tmp/exedra-query-heap
env EXEDRA_SOLID_QUERY_PHASE=prepare python3 benchmarks/constructive_wind_tunnel/profile_authoring.py --workload native_solid_query --output /tmp/exedra-prepare-heap
```
