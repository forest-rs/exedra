# Simplify after render extraction

A display LOD belongs to the extracted triangle mesh. By this stage Exedra has
already split corners at UV charts, hard normals and other authored
discontinuities. Running meshoptimizer here lets a renderer request a
triangle budget while keeping editable topology, stable IDs and the native
C++ dependency out of the same API.

Each collapse selects an existing render vertex. A compact output carries its
source render index, so callers can remap external streams alongside Exedra's
streams. Picking a simplified triangle can recover a caller-supplied region.
A collapse can span multiple source faces within that region.

Triangle regions share one global triangle budget. The adapter gives each
region its own copy of a shared vertex internally and locks common positions.
This also works for inputs already split at a material boundary. Open render
edges and split vertices are locked by default. A caller can relax those
locks separately from the guarantees for explicit features and regions.
If a collapse loses a protected feature, the adapter returns the compacted
input and records that outcome.

Existing mesh users can opt in by adding `exedra_meshopt` and passing the
result of `Mesh::to_trimesh` to `simplify`. The facade and mesh kernel build
without meshoptimizer. Layerstack owns hierarchical cluster selection.
