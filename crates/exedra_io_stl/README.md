# `exedra_io_stl`

Allocation-free raw STL exchange. Both `read` and `write` are enabled by default.
Positions are in the caller's units. STL declares no physical scale.
Facets preserve their order, winding, authored normals and raw attribute
words. No automatic repair, normal inference or color interpretation occurs.

With `read`, parse the header and check the byte and facet limits. Iterate
`facets()` to decode records in order. **Exhaust the iterator** to validate
every number. Degenerate triangles and zero normals remain available for
inspection. Nonfinite components are rejected.

With `write`, send each complete binary record to a callback. A callback or
encoding failure stops immediately and may leave a prefix in the destination.
Use `exedra_io::slice_sink` for a fixed-size buffer or pass a buffered file's
`write_all` method through a closure.

## Encodings

`Document::parse` prefers a binary record count that exactly matches the
input length, even for headers starting with `solid`. Otherwise a leading
`solid` selects ASCII. Use `Document::ascii` or `Document::binary` when
the encoding is known. A single ASCII solid is supported. Its opening
name occupies the rest of the first line. A closing name, if present,
must match. Trailing data or additional solids are rejected at exhaustion.

`write_ascii` requires zero attribute words to prevent silent data loss.
It emits a single named solid using scientific notation. Both writers stop
before emitting an invalid facet. A callback error may interrupt a facet.

## Indexed triangles

Enable `mesh` with either direction for indexed geometry. Through the
`exedra` facade, `stl` selects both directions and `mesh`. Existing
callers need no changes.

`Document::indexed(IndexOptions::default())` welds exact matches
directly into one position table and an array of index triples. Set
`scale` to the number of destination units per input unit. For example,
use 0.001 to convert millimetres to metres. Positions are scaled in
`f64` then rounded to `f32`, so rounding can itself merge nearby points.
`weld_tolerance` applies after scaling and uses the earliest matching
representative. Inspect the resulting triangles before any repair.

Use `write_binary_indexed` or `write_ascii_indexed` for borrowed position
and triangle buffers. These writers accept signed or unsigned indices and
compute normals in `f64` from the supplied winding. They refuse degenerate
triangles and emit zero binary attribute words. Use raw facets instead to
preserve declared normals and attributes.

STL has no shared vertex or part identifiers. Flattening two individually
closed solids that touch along a face can produce reversed duplicates and
non-manifold edges even with exact welding. Keep separate parts in distinct
streams when their identity matters. Inspect the combined triangles with
`exedra_mesh::indexed_mesh_facts` before treating them as one shell.
