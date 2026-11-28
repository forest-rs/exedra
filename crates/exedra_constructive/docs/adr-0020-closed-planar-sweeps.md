# ADR-0020: Explicit closed planar mitered sweeps

## Decision

Extend `Path3::MiteredPolyline` with `closure: PathClosure` and
`section_origin: [f64; 2]`. `Open` retains ordinary spatial rails;
`ClosedPlanar { normal }` declares a plane through the first point and a
last-to-first segment. Authors supply unique stations, without a duplicated
closing endpoint. No proximity test infers closure or repairs the path.

The authored section datum maps to the path: sample coordinates are relative
to `section_origin`. Section X is the projection of `section_x` perpendicular
to the first outgoing tangent; section Y is tangent cross X. Closed planar
frames derive their orientation from the plane and initial frame at each run,
avoiding accumulated closure rotation. Reversing traversal does not implicitly
mirror the section: callers must author the corresponding frame/profile when
they intend identical geometry. Changing the first station likewise requires
the section-X direction at that station.

Every corner, including station zero, uses the same bounded miter cut. The
last band reuses the first ring's vertex identities. Closed paths require
`CapMode::None`. Local forward-span and f32 wall checks include the closing
band. They do not certify unsampled profile interiors or distant intersections.
Curved closed paths and arbitrary spatial frame closure remain unsupported.

Sweep construction belongs to constructive; no crate ownership or dependency
changes are needed. Boolean surface ancestry retains originating sweep evidence,
separately from checks on the current result.

`SourceMap::sweep_sampling(face)` retrieves the original profile sampling policy
and, for curved open sweeps, authored path spans and bounds. Boolean splits carry
this alongside the original surface role. Shared `Arc` storage avoids copying
the span table per face or per Boolean descendant. The current body's
`sweep_checks` and `path_sampling` remain absent after CSG; ancestral bounds do
not describe the changed body's world-space accuracy or solid validity.

Controlled sweeps honor `sweep_path.max_path_edges` and `max_sweep_vertices`;
the latter bounds the ring product before vertex allocation. The default is
one million vertices. Profile and curved-path sampling retain their own budgets.
The closing band participates in both limits and all local checks.

Closed analytic paths and authored curved-path corners are added by
[ADR-0022](adr-0022-closed-curved-sweeps.md).
