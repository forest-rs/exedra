<!-- Instructions

This changelog follows the patterns described here: <https://keepachangelog.com/en/>.

Subheadings to categorize changes are `added, changed, deprecated, removed, fixed, security`.

-->

# Changelog

Exedra Analytic has not had a published release yet.

## [Unreleased]

### Added

- Added `Body::mass_properties` to measure volume, area and centroid directly
  on checked planar, cylindrical and conical boundaries.
- Added boundary bodies with planar, cylindrical, conical, spherical, toroidal
  and ruled surfaces, bounded by line, circle, ellipse and NURBS edges.
- Added extrusions and pockets from line, arc and rational Bezier profiles,
  plus revolution, sweep, loft and bored-plate constructors.
- Added Booleans for rectilinear arrangements, plane cuts of convex planar
  solids and through-cylinder machining, with boundary validation and
  certified mesh realization.

[Unreleased]: https://github.com/forest-rs/exedra/compare/HEAD

[MSRV]: README.md#minimum-supported-rust-version-msrv
