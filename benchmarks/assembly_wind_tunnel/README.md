# assembly_wind_tunnel

Wind-tunnel scenarios for assembly flattening at placement scale, following
the workspace convention: argv-selected profiles, one `key=value` summary
line per run, and a determinism assertion before any timing.

**AS-1** places one compiled part (a subdivided icosphere standing in for a
vegetation asset) thousands of times under one frame, once as individual
instances and once as a placement set, and times assembly construction and
flattening with the default transformed-box bounds and with exact bounds.
Both representations must agree on placed triangles and bounds.

```sh
cargo run --release -p assembly_wind_tunnel -- --quick
cargo run --release -p assembly_wind_tunnel -- --stress
```

**AS-2** measures a clearance query over one flattened placement set of
10,000 unit boxes (100,000 with `--stress`). A spacing of two world units
and an inclusive threshold of one select just the grid edges. The default
100-column grid tests rejection along a second axis. Use `--line` for one
row, where every pair visited by the sweep qualifies.

```sh
cargo run --release -p assembly_wind_tunnel -- --clearance
cargo run --release -p assembly_wind_tunnel -- --clearance --line --stress
```

AS-2 checks determinism, edge counts and distances before reporting the
median of seven queries including result allocation and release. Compilation
and flattening are outside timing. Add `--sample` to repeat the prepared
query for 12 seconds before timing so a CPU profiler can attach.

**AS-3** measures surface gaps on the same grid. It checks every result
against the sweep and the known grid spacing. The first two timings
cover index construction and one full measurement. The final timing
is the median of seven groups of 200 preview moves and focused rechecks
with a reused report. The moving corner alternates between its original
pose and a half-unit slide. Use `--sample` to repeat that loop for 12 seconds.

```sh
cargo run --release -p assembly_wind_tunnel -- --spatial
cargo run --release -p assembly_wind_tunnel -- --spatial --stress
```

**AS-4** retains the AS-3 measurements in a clearance graph. Each timed
move also updates incident pairs and evaluates a minimum gap of 0.75
with a decision tolerance of 0.01. Only the shifted pose should violate
the requirement. An untimed move out of range and back checks retraction
and compares the complete restored graph with a fresh measurement.

```sh
cargo run --release -p assembly_wind_tunnel -- --graph
cargo run --release -p assembly_wind_tunnel -- --graph --stress
```

Use the same machine and placement count for AS-3 and AS-4. The AS-4
build timing includes the first full search and adjacency construction.
Both scenarios accept `--sample`.

**AS-5** checks a single closed sphere under a reflected frame with
alternating local reflections in a placement set. Every occurrence must
refer to the same local assessment. Report its triangle pair count and
time separately from the median of nine placement scans. Use `--sample`
to repeat the scans for 12 seconds.

```sh
cargo run --release -p assembly_wind_tunnel -- --winding --stress
```

Add `--indexed` to AS-5 to borrow signed polygon buffers for the same sphere
with one reversed face. The check must recover exactly that face. Buffer
validation is timed separately. Here the scan composes each transform on
demand, while the compiled snapshot already holds world matrices.
Add `--instances` to the indexed run to visit separate sibling instances.

**AS-6** triangulates a quad grid once for 100 placements. It checks every
emitted corner against the signed source buffer and measures the median of
nine extractions from the same plan. The default UV map shares each grid
point. With `--seams`, each quad has its own tile, so all four corners split
from neighboring quads. Add `--sample` to repeat extraction for 12 seconds.

```sh
cargo run --release -p assembly_wind_tunnel -- --indexed-render --stress
cargo run --release -p assembly_wind_tunnel -- --indexed-render --stress --seams
```
