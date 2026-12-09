<!-- Instructions

This changelog follows the patterns described here: <https://keepachangelog.com/en/>.

Subheadings to categorize changes are `added, changed, deprecated, removed, fixed, security`.

-->

# Changelog

The latest published Exedra Curves release is [0.1.0](#010-2026-12-10) which was released on 2026-12-10.
You can find its changes [documented below](#010-2026-12-10).

## [Unreleased]

## [0.1.0][] (2026-12-10)

This release has an [MSRV][] of 1.89.

This is the initial release.

### Added

- Added evaluation, tolerance-based sampling and arc length for cubic, Hermite
  and rational B-spline curves. Rotation-minimizing frames support tubes and
  ribbons, and sampling plans can be used for CPU or GPU tessellation.
- Added 2D profiles made from lines, arcs and rational Bezier segments with
  validated error bounds.

[Unreleased]: https://github.com/forest-rs/exedra/compare/exedra_curves-v0.1.0...HEAD
[0.1.0]: https://github.com/forest-rs/exedra/releases/tag/exedra_curves-v0.1.0

[MSRV]: README.md#minimum-supported-rust-version-msrv
