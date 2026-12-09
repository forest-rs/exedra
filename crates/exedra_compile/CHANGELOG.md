<!-- Instructions

This changelog follows the patterns described here: <https://keepachangelog.com/en/>.

Subheadings to categorize changes are `added, changed, deprecated, removed, fixed, security`.

-->

# Changelog

Exedra Compile has not had a published release yet.

## [Unreleased]

### Added

- Added compilation of recipes, analytic bodies and baked meshes into cached
  snapshots with render buffers and geometric queries.
- Added `NativeSource::from_recipe` to lower supported recipes to exact
  native bodies. `NativeLoweringError` describes unsupported cases.

[Unreleased]: https://github.com/forest-rs/exedra/compare/HEAD

[MSRV]: README.md#minimum-supported-rust-version-msrv
