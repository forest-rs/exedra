<!-- Instructions

This changelog follows the patterns described here: <https://keepachangelog.com/en/>.

Subheadings to categorize changes are `added, changed, deprecated, removed, fixed, security`.

-->

# Changelog

Exedra Assembly has not had a published release yet.

## [Unreleased]

### Added

- `ClearanceGraph` tracks nearby pairs across preview moves, reports
  previous and current neighbors, and assesses minimum gaps without
  repeating geometric searches. Existing index callers need no changes.

- `ClearanceIndex` measures gaps between placed render surfaces and
  supports preview moves with focused rechecks. Existing box queries
  need no migration.

- Added `RenderList::clearance_candidates` to find nearby instance and
  placement-set pairs using world bounds, explicit work limits and an
  inclusive distance threshold. Existing flattening and snapshot APIs are unchanged.
- Added reusable part definitions, instance trees with stable paths and
  material-slot bindings. Instances share compiled parts and can be
  flattened into a single mesh in a deterministic order.

[Unreleased]: https://github.com/forest-rs/exedra/compare/HEAD

[MSRV]: README.md#minimum-supported-rust-version-msrv
