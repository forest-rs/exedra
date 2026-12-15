<!-- Instructions

This changelog follows the patterns described here: <https://keepachangelog.com/en/>.

Subheadings to categorize changes are `added, changed, deprecated, removed, fixed, security`.

-->

# Changelog

Exedra Scene has not had a published release yet.

## [Unreleased]

### Changed

- Workspace builds use Layerstack 0.1 from crates.io. Git consumers should
  switch their direct Layerstack dependencies to the same registry release.

### Added

- Added procedural schemas and host generators for native LayerStack stages.
  Generated geometry is evaluated through `exedra_compile` and published to
  the stage as polygon meshes.
- Added an archive for native boundary geometry.

[Unreleased]: https://github.com/forest-rs/exedra/compare/HEAD

[MSRV]: README.md#minimum-supported-rust-version-msrv
