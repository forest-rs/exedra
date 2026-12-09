<!-- Instructions

This changelog follows the patterns described here: <https://keepachangelog.com/en/>.

Subheadings to categorize changes are `added, changed, deprecated, removed, fixed, security`.

-->

# Changelog

Exedra Meshopt has not had a published release yet.

## [Unreleased]

### Added

- Added meshoptimizer simplification for extracted display meshes. Callers
  set a triangle budget and get the achieved count, source vertices and
  per-triangle region IDs back. Feature locks and region IDs preserve picking
  and material boundaries. Building the adapter requires a native C++ compiler.

[Unreleased]: https://github.com/forest-rs/exedra/compare/HEAD

[MSRV]: README.md#minimum-supported-rust-version-msrv
