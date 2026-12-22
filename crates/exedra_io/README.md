# `exedra_io`

Format writers accept a callback of the form
`FnMut(&[u8]) -> Result<(), E>`. It must consume an entire chunk on
success. For a file or buffered writer, pass `|chunk| file.write_all(chunk)`.
For a fixed buffer, use [`slice_sink`]. The first error stops delivery.
A failed write can leave a prefix at its destination. The caller owns
flushing, finalization and any rollback.

[`WriteError`] keeps format errors distinct from errors returned by the
destination. Format crates re-export it with their writers. This crate
uses only `core` and depends on no formats or geometry libraries.
