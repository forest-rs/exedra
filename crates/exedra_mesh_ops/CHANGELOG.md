<!-- Instructions

This changelog follows the patterns described here: <https://keepachangelog.com/en/>.

Subheadings to categorize changes are `added, changed, deprecated, removed, fixed, security`.

-->

# Changelog

Exedra Mesh Ops has not had a published release yet.

## [Unreleased]

### Added

- Added face edits, bridges, junctions, solid Booleans, edge rounding,
  sections, transforms and clearance measurements. The default Boolean
  policy reports an error if rounding a cut to `f32` would make the result
  cross itself.
- Added normal and UV authoring and texture-stretch measurements on render
  triangles. Modeling operations track how the result maps to the input.

[Unreleased]: https://github.com/forest-rs/exedra/compare/HEAD

[MSRV]: README.md#minimum-supported-rust-version-msrv
