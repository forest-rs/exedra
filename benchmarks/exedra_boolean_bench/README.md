# exedra_boolean_bench

Scaling benchmark for `exedra_mesh_ops::boolean::boolean_mesh`.

Two overlapping icospheres, the second rotated and offset so the intersection
curve crosses faces at general angles, are combined with `Union`,
`Intersection` and `Difference` at increasing subdivision. Level `n` has
`20 * 4^n` triangles per operand. The `studded_icosphere` scenario subtracts
`5 * 4^(n - 3)` small spheres straddling one icosphere's surface, so the cut
splits into many short curves and one patch per stud on each side. On these
well-shaped operands every stage stays near-linear in the operands plus the
cut, so `median_ns_per_operand_triangle` stays roughly flat across the sweep.

The `fan_bipyramid` scenario is the adversarial counterpart: a bipyramid with
`10 * 4^n` ring vertices, so one apex has that valence, less a box whose floor
crosses every upper spoke. The whole cut passes through one vertex, and the
box floor becomes one face crossed by every cut segment, so its time per
triangle grows with the level; it tracks how far high-valence cuts fall from
linear.

```sh
cargo run --release -p exedra_boolean_bench
cargo run --release -p exedra_boolean_bench -- 7 8 --reps 3
cargo run --release -p exedra_boolean_bench -- 3 4 5 6 --scenario fan_bipyramid
```

`--scenario NAME` (repeatable) restricts the run to `icosphere_pair`,
`studded_icosphere` or `fan_bipyramid`.

Output follows the wind-tunnel `key=value` convention, one line per level and
operation. Each operation is evaluated twice and must produce the same mesh
signature (positions, face loops and edge tags), or the same typed refusal,
before it is timed. A refusal is reported as `status=refused` with its
`refusal` message and the sweep continues.

## Comparison with Manifold

`manifold_compare.py` builds the same `icosphere_pair` operands and times
[Manifold](https://github.com/elalish/manifold)'s Python bindings from
operands already built as `Manifold`s to the evaluated result, printing the
same keys. Exedra's time includes operand validation and certification of
the created faces.

```sh
cargo run --release -p exedra_boolean_bench -- 5 6 7 8 --reps 5 --scenario icosphere_pair
python benchmarks/exedra_boolean_bench/manifold_compare.py 5 6 7 8 --reps 5
```

Measured 2026-11-29 on an Apple M3 Max (12 performance and 4 efficiency
cores, 64 GB) under macOS 27.2, with Rust 1.100.0, Python 3.12, numpy 2.5.5
and manifold3d 3.5.5 in two builds: the PyPI wheel, which runs in parallel
through TBB, and a source build without TBB
(`pip install --no-binary manifold3d manifold3d==3.5.5`), which runs on one
thread. Each level ran Exedra and both Manifold builds in turn, twice; the
table gives the lower of each one's two medians of five runs, in
milliseconds. The two rounds agreed within 2%. The machine was not idle (load
average about 5), which affects the parallel build most.

| Level | Operand triangles | Operation | Exedra | Manifold, 1 thread | Manifold, TBB | Exedra / 1 thread | Exedra / TBB |
| ---: | ---: | --- | ---: | ---: | ---: | ---: | ---: |
| 5 | 20,480 | Union | 18.3 | 14.7 | 5.3 | 1.24x | 3.4x |
| 5 | 20,480 | Intersection | 15.3 | 10.8 | 4.0 | 1.41x | 3.8x |
| 5 | 20,480 | Difference | 16.6 | 12.5 | 4.4 | 1.33x | 3.8x |
| 6 | 81,920 | Union | 61.6 | 53.2 | 10.1 | 1.16x | 6.1x |
| 6 | 81,920 | Intersection | 51.0 | 37.9 | 8.6 | 1.35x | 6.0x |
| 6 | 81,920 | Difference | 56.0 | 44.4 | 9.7 | 1.26x | 5.7x |
| 7 | 327,680 | Union | 237.0 | 202.4 | 27.8 | 1.17x | 8.5x |
| 7 | 327,680 | Intersection | 190.5 | 140.8 | 19.8 | 1.35x | 9.6x |
| 7 | 327,680 | Difference | 213.2 | 167.9 | 22.9 | 1.27x | 9.3x |
| 8 | 1,310,720 | Union | 926.0 | 794.3 | 91.7 | 1.17x | 10.1x |
| 8 | 1,310,720 | Intersection | 743.1 | 543.9 | 64.6 | 1.37x | 11.5x |
| 8 | 1,310,720 | Difference | 818.0 (refused) | 658.2 | 78.2 | 1.24x | 10.5x |

Exedra takes 1.16-1.41x as long as single-threaded Manifold at every level,
and 8.5-11.5x as long as the parallel build from level 7 up. At level 8 it
refuses the difference: storing the cut's points as `f32` tilts a created
face through its neighbour, which `RoundingCrossingPolicy::Refuse`
withholds; the time shown is the whole pipeline up to that refusal.

## Triangle surface queries

Run `cargo run --release -p exedra_boolean_bench -- --deviation` to remove
one patch from spaced and stacked rows, then compare a curved sheet with a
coarser version (20,000 and 5,000 triangles). The medians cover seven
bidirectional queries on existing indexes. Each triangle contributes ten
samples. Add `--sample` to repeat the curved query for 12 seconds.

Run `cargo run --release -p exedra_boolean_bench -- --surface` for median
build, distance and self-intersection times over seven runs. The two
256-row cases compare witnesses against exhaustive search. Spaced patches
permit pruning while identical boxes exercise the quadratic case. The
connected grid checks that shared edges never count as overlaps.

Run `cargo run --release -p exedra_boolean_bench -- --polygon-removal`
to inspect 10,000 quads and 100 duplicates. The benchmark verifies that
a removal preview agrees with measuring the retained sheet from scratch.
Both timed paths begin with the original surface indexed. The separate
path builds a second index and scans both versions. The preview traverses
once. Each time is a median over seven runs. Add `--sample` for a 12-second
loop over previews for CPU profiling.

Run `cargo run --release -p exedra_boolean_bench --bin shell_orientation`
to recover a reversed hemisphere on a subdivided sphere. The median covers
the edge survey, contact search and volume decision. Verify the exact source
selection and compare the measured volume with the unit sphere.

### Reduction quality on a thin wall

```sh
cargo run --release -p exedra_boolean_bench --bin indexed_reduction -- --quality
```

Keep one curved sheet fixed and reduce the other at four targets. The
separation along Z is 0.025 model units. Check component count, material
regions and corner samples at a UV seam. Measure the moving sheet against
its own source in both directions so the fixed sheet cannot mask errors.
The example accepts sampled gaps up to 0.02 and requires zero interior
crossings or overlaps. These are fixture-specific checks. They cannot
certify a maximum deviation or a minimum wall thickness. Each rejected
intersection must identify the same original faces as an independent
scan of the candidate.

Run `cargo run --release -p exedra_boolean_bench --bin indexed_reduction -- --uv`
to measure a curved sheet with a nonlinear UV shear. The UV table has its own
index order. The source starts with positive orientation everywhere. Report
orientation reversals, collapsed UV triangles and worst measured anisotropy
after gathering through source corners. Run both with and without the
orientation guard and verify that protected triangles stay positive. Timings
cover only the scan and gather.
