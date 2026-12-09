# `exedra_meshopt`

Build a display level of detail from an extracted Exedra triangle mesh. Pass a
triangle budget, then read the achieved count to see whether it fits. The
default settings keep open edges, split render seams and their vertices in
place. You can also lock individual render vertices and supply a material or
picking ID for each triangle.

```rust
use exedra_mesh::TriMesh;
use exedra_meshopt::{DisplayLod, LodError, LodOptions, simplify};

fn display_lod(source: &TriMesh, budget: usize, materials: &[u32])
    -> Result<DisplayLod, LodError>
{
    let mut options = LodOptions::new(budget);
    options.triangle_regions = Some(materials);
    let lod = simplify(source, &options)?;
    println!("{} triangles in the display mesh", lod.report.output_triangles);
    // lod.triangle_regions carries the material for each output triangle.
    Ok(lod)
}
```

Every output vertex corresponds to an input render vertex. Its position,
normal, primary UV, tangent and extra attribute values are copied exactly.
Primary normals and UVs also guide the simplifier. A categorical attribute
that must stay on one side of a face boundary should be supplied as a
triangle region. New triangles can cover parts of several source faces.

This crate uses meshoptimizer through the Rust `meshopt` bindings. Building it
requires a native C++ compiler. Applications opt in by
depending on this crate directly.

[Changelog](https://github.com/forest-rs/exedra/blob/main/crates/exedra_meshopt/CHANGELOG.md)

## Minimum supported Rust version (MSRV)

This crate requires Rust 1.89 or later.
