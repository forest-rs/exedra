# ADR 0001. Tetrahedralization in the isosurface crate

The restricted Delaunay mesher is the only production caller of the 3D
tetrahedralization code in Exedra. Both can ship and be tested as one crate.
The public `tetrahedralize` module owns point insertion, exact predicate
decisions, vertex and tetrahedron IDs, and adjacency. Field sampling,
crease protection and surface extraction belong to the mesher.

Callers that work directly with tetrahedra can use the module without
constructing a field. They now build the isosurface crate and its dependencies.
The 2D polygon triangulator stays independently usable by Layerstack.
