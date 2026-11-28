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
