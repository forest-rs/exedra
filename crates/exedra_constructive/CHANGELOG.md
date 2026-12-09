<!-- Instructions

This changelog follows the patterns described here: <https://keepachangelog.com/en/>.

Subheadings to categorize changes are `added, changed, deprecated, removed, fixed, security`.

-->

# Changelog

Exedra Constructive has not had a published release yet.

## [Unreleased]

### Added

- Added immutable recipes for extrusion, revolution, lofts and sweeps over
  2D profiles, including cubic segments. Recipes also support grids,
  primitives, stretch, implicit shapes, CSG, blind pockets, edge finishes,
  plane cuts, UV mapping, workplane attachments, transforms and instances.
- Added deterministic tessellation with source maps, face regions and
  fidelity reports, along with plane sections, evaluation caching and
  optional JSON interchange through `serde`.

[Unreleased]: https://github.com/forest-rs/exedra/compare/HEAD

[MSRV]: README.md#minimum-supported-rust-version-msrv
