<!-- Instructions

This changelog follows the patterns described here: <https://keepachangelog.com/en/>.

Subheadings to categorize changes are `added, changed, deprecated, removed, fixed, security`.

-->

# Changelog

The latest published Exedra Math release is [0.1.0](#010-2026-12-10) which was released on 2026-12-10.
You can find its changes [documented below](#010-2026-12-10).

## [Unreleased]

### Added

- Use `Placement3::scale(x, y, z)` to scale or mirror local geometry without
  editing matrix coefficients. Existing placement code needs no changes.

## [0.1.0][] (2026-12-10)

This release has an [MSRV][] of 1.89.

This is the initial release.

### Added

- Added shared vectors, planes, placements and quaternions for geometry
  calculations, along with keyed hashing for deterministic random samples.
- Added exact-sign orientation, in-circle and in-sphere predicates.

[Unreleased]: https://github.com/forest-rs/exedra/compare/exedra_math-v0.1.0...HEAD
[0.1.0]: https://github.com/forest-rs/exedra/releases/tag/exedra_math-v0.1.0

[MSRV]: README.md#minimum-supported-rust-version-msrv
