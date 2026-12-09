<!-- Instructions

This changelog follows the patterns described here: <https://keepachangelog.com/en/>.

Subheadings to categorize changes are `added, changed, deprecated, removed, fixed, security`.

-->

# Changelog

Exedra has not had a published release yet.

## [Unreleased]

### Added

- Added feature-gated namespaces for modeling, compiling and editing geometry.
  The root types are `Mesh`, `Recipe` and `Assembly`. The default features
  expose meshes, constructive recipes, compilation and direct mesh operations. Use the `libm` feature for `no_std` applications.

[Unreleased]: https://github.com/forest-rs/exedra/compare/HEAD

[MSRV]: README.md#minimum-supported-rust-version-msrv
