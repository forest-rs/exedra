<!-- Instructions

This changelog follows the patterns described here: <https://keepachangelog.com/en/>.

Subheadings to categorize changes are `added, changed, deprecated, removed, fixed, security`.

-->

# Changelog

Exedra Measurements has not had a published release yet.

## [Unreleased]

### Added

- Added exact lengths, offsets and angles in fixed integer units with
  explicit conversions.
- Use `Length::as_millimeters` and `Offset::as_millimeters` in models
  authored in millimeters. Existing meter-based callers need no changes.

[Unreleased]: https://github.com/forest-rs/exedra/compare/HEAD

[MSRV]: README.md#minimum-supported-rust-version-msrv
