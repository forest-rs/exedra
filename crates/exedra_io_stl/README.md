# `exedra_io_stl`

Allocation-free STL exchange. Both `read` and `write` are enabled by default.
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
