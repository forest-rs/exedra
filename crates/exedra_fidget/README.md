# `exedra_fidget`

Adapts [Fidget](https://crates.io/crates/fidget) expression shapes to
`exedra_implicit::ScalarField`.

```rust
use exedra_fidget::VmField;
use exedra_implicit::ScalarField;
use fidget::{context::Tree, vm::VmShape};

let x = Tree::x();
let y = Tree::y();
let z = Tree::z();
let sphere = (x.square() + y.square() + z.square()).sqrt() - 1.0;
let field = VmField::new(VmShape::from(sphere)).expect("shape uses only x/y/z");

let mut values = [0.0; 2];
field.eval_points(&[[0.0, 0.0, 0.0], [2.0, 0.0, 0.0]], &mut values);
assert_eq!(values, [-1.0, 1.0]);
```

`VmField` uses Fidget's portable VM backend. Enable the `jit` feature for the
`JitField` alias on supported native targets. Both cache and reuse evaluator
storage for interval queries, point batches, and gradient batches.

Fidget evaluates in single precision: points are rounded to `f32`, and
interval bounds are taken over the box rounded outward and widened by one
`f32` step. The adapter claims nothing about distance and reports no
creases, so extraction treats the shape as an opaque field.
`FidgetField::specialize` prunes the branches of `min` and `max` that never
win in a box, giving a smaller field for that region.

## Boundary

The adapter accepts shapes that depend only on the `x`, `y`, and `z` axes;
additional variables are rejected at construction. Field semantics live in
`exedra_implicit` and surface extraction in `exedra_isosurface`.

[Changelog](https://github.com/forest-rs/exedra/blob/main/crates/exedra_fidget/CHANGELOG.md)

## Minimum supported Rust version (MSRV)

This crate requires Rust 1.92 or later.

## License

Apache-2.0 OR MIT
