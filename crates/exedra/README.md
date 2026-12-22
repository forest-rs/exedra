# Exedra

Exedra is the application-facing facade for the Exedra modeling suite. It
offers stable, domain-named entry points while leaving each behavior in its
own owning crate.

The facade owns feature selection, namespace curation, and three root anchors:
`Mesh`, `Recipe`, and `Assembly`. It does not implement geometry, topology,
evaluation, assembly state, workflows, or conversion rules.

It is a curated entry point, not a mirror of every workspace crate. Specialist
support libraries, backend adapters, and domain-specific layers remain direct
dependencies until they earn a stable application-facing namespace.

## Feature selection

`mesh` is always available. The default feature set is suited to a typical
native application:

```toml
[dependencies]
exedra = "0.1"
```

It enables `std`, `compile`, and `mesh_ops`; `compile` also enables
`constructive`. `assembly` selects the same compilation service. The
`assembly`, `edit`, `analytic`, `implicit`, `isosurface`, `primitives`,
`gltf`, `step`, `stl`, `scene`, and `serde` features are opt-in. `gltf` and `serde`
also select `std`, `step` selects `analytic`, and `isosurface` selects
`implicit`.

Features select namespaces, not the whole dependency graph. Compilation and
constructive evaluation themselves depend on `exedra_analytic`,
`exedra_implicit`, `exedra_isosurface`, `exedra_primitives` and their support
crates, so a default build already compiles them; on top of the defaults,
selecting those namespaces adds no crates, and only `assembly`, `edit`, `gltf`,
`step`, `stl`, `scene`, and `serde` do.

The backends differ only in trigonometry, which neither rounds correctly.
Every geometry crate uses `libm` for it whenever its `libm` feature is
enabled, even alongside `std`, and compilation and constructive evaluation
always enable it in the crates they call, so a build with either (the
default) does not depend on the platform's math library. A `std`-only build
without them uses platform trigonometry, except in analytic realization and
curve profile sampling, which always use `libm`.

For a `no_std` application, disable defaults and select `libm` plus the needed
heads:

```toml
[dependencies]
exedra = { version = "0.1", default-features = false, features = ["libm", "constructive"] }
```

Direct modeling and queries use `mesh_ops`. Enable `edit` only when you need
mesh command execution, preview and runtime reports. Native domains expose
their own operations and conversions directly.

## Namespaces

- `exedra::mesh`: mesh topology, attributes, construction, editing, and extraction.
- `exedra::constructive`: immutable recipes, profiles, evaluation, and tessellation.
- `exedra::compile`: independent compilation, extraction and retained geometry queries.
- `exedra::assembly`: parts, instances, material bindings, compilation, and flattening.
- `exedra::mesh_ops`: direct mesh modeling, geometric queries and correspondence.
- `exedra::edit`: opt-in mesh command execution, preview and reporting.
- `exedra::primitives`: deterministic primitive mesh generators and selections.
- `exedra::analytic`: retained analytic boundaries over plane, cylinder, cone,
  sphere, torus and ruled surfaces; specialized constructors, bounded Booleans
  and certified mesh realization.
- `exedra::curves`: curve evaluation, sampling, frames and sweep paths, and in
  `curves::profile` the line, arc and rational Bezier profiles `constructive`
  and `analytic` share.
- `exedra::implicit`: implicit fields written once as formulas.
- `exedra::isosurface`: surface meshes extracted from implicit fields.
- `exedra::io::stl` reads and writes raw facets and indexed triangles.
- `exedra::gltf`: glTF and GLB export.
- `exedra::step`: exact native analytic STEP exchange with explicit units and reports.
- `exedra::scene`: caller-owned native Layerstack composition, generation and publication.

The primitive, analytic, implicit, isosurface, and export namespaces are opt-in. Use the
namespace that owns an operation instead of expecting the facade to add
behavior between domains.

## Exchange namespaces

The `gltf`, `step` and `stl` features enable `exedra::io::gltf`,
`exedra::io::step` and `exedra::io::stl`, respectively. Existing imports through
`exedra::gltf` or `exedra::step` continue to work. Direct glTF users should update the
unpublished crate name from `exedra_gltf` to `exedra_io_gltf`.

## Compilation and structure

Standalone compilation and extraction use `compile` without an `Assembly`.
Assembly compilation and export APIs are adapters over the same service, and
the defaults select `compile`, not `assembly`. Enable `assembly` explicitly when
using its root anchor or namespace:

```toml
[dependencies]
exedra = { version = "0.1", features = ["assembly"] }
```

`gltf` selects independent compilation and `serde` selects recipe interchange;
neither selects `assembly`. Assembly export callers select `assembly,gltf`;
Assembly interchange callers select `assembly,serde`.

The [caller-owned export example](../../examples/caller_owned_export/) serializes
a recipe, compiles it, resolves a hierarchy and materials, and exports GLB using
only `gltf,serde`. The exporter owns format records and encoding; callers own
authored structure and appearance resolution.

`scene` selects the optional Layerstack adapter and independent compilation; it
does not select Assembly. Default geometry, standalone compilation and glTF
remain independent of USD composition.

## Mixed geometry sources

```rust
use exedra::{Mesh, Recipe};
use exedra::compile::{CompilePolicy, PartCompiler, PartInput, PartSource};
use exedra::constructive::ir::{NodeKind, Placement3, PrimitiveSpec, RecipeBuilder};

# fn main() -> Result<(), Box<dyn std::error::Error>> {
let mut builder = RecipeBuilder::new();
let root = builder.add_node(NodeKind::Primitive {
    spec: PrimitiveSpec::Box { size: [1.0, 1.0, 1.0] },
    placement: Placement3::IDENTITY,
})?;
let recipe: Recipe = builder.finish(root)?;

let body = PartSource::Recipe(recipe);
let detail = PartSource::Baked(Mesh::new());
let inputs = [
    PartInput::new("body", &body),
    PartInput::new("detail", &detail),
];
let geometry = PartCompiler::new().compile_snapshot(&inputs, &CompilePolicy::default())?;
assert_eq!(geometry.compiled().parts().len(), 2);
# Ok(())
# }
```

For the boundary and extension rule, see the
[facade boundary decision](https://github.com/forest-rs/exedra/blob/main/crates/exedra/docs/adr-0001-facade-boundary.md).

## Status

The 0.1 API is intentionally early. The facade identifies the supported crate
boundaries and common flow; it does not imply universal Boolean, analytic, or
implicit-surface coverage. Domain crates document their current refusal and
fidelity contracts.

[Changelog](https://github.com/forest-rs/exedra/blob/main/crates/exedra/CHANGELOG.md)

## Minimum supported Rust version (MSRV)

This crate requires Rust 1.89 or later.

## License

Apache-2.0 OR MIT
