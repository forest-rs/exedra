---
id: em-p99i
status: closed
deps: []
links: []
created: 2026-12-09T13:39:25Z
type: feature
priority: 2
assignee: Bruce Mitchener
---
# Build display LODs from extracted meshes

Generate a smaller display mesh from an Exedra TriMesh with an explicit triangle budget. Preserve authored streams, feature locks and region labels.

## Design

Keep meshoptimizer in a standalone native adapter. Return compact render buffers, correspondence to source vertices, and a report of the achieved reduction.

## Acceptance Criteria

A textured housing with an opening reduces while keeping protected edges and material IDs. Impossible budgets, malformed streams, and empty meshes have deterministic outcomes. Check Rust 1.89 and workspace CI.


## Notes

**2026-12-09T13:50:42Z**

The native adapter accepts an extracted TriMesh and returns a compact mesh, source render indices, output triangle regions and the achieved budget. Region borders, authored seams and caller locks survive simplification. An input that loses a protected feature during a trial collapse can still be returned intact. The crate ADR explains the render-mesh boundary and how to opt in.

The two-hole faceplate goes from 464 to 348 triangles at the requested budget. With a budget of one, it stops at 252. At both sizes, rays through all 96 cells agree with the analytical hole, material and UV expectations. Blender 5.3 Decimate on the same split input also passed those sampled checks at 348 and 252 triangles.

Passed cargo +1.89 test -p exedra_meshopt, workspace Clippy with all targets and features and warnings denied, workspace rustdoc with warnings denied, cargo fmt --all --check, taplo fmt --check and typos. Cargo built and verified the package archives for exedra_math, exedra_triangulate, exedra_mesh and exedra_meshopt together. The libm build of exedra_mesh_ops still passes on x86_64-unknown-none.
