# Native authoring Wasm bridge

The browser adapter for immutable profile/construction descriptions, retained
native documents and binary display buffers. Used by the
[TypeScript SDK](../../packages/exedra/README.md) and
[interactive sample](../exedra_authoring_demo/README.md).

Rust owns validated profile geometry, native construction, queries, realization
and STEP exchange. The bridge owns document handles, per-document named feature
tables, bounded compiler caching and structured diagnostics. Hosts choose units,
request display quality, own transferred arrays and explicitly release documents.
The request graph is a private application wire seam, not a persistent format.

`AuthoringKernel` creates at most eight immutable documents and caches at most
eight realizations. It preflights references/depth/work limits, evaluates
profile and path expressions once, writes the construction nodes as one
constructive recipe and builds each named root from it with `exedra_compile`'s
native recipe lowering, then atomically registers the root sources after
metadata is validated. Each root, and each host a face workplane is found on,
is built once and reused; the work budget counts each of those builds, and
within one, each subtree once at each depth it is reached at, as lowering
shares it, and a pocket or finish with the extrusion it is cut from each time,
every rebuild of its boundary counted, a finish's side at every corner
included, as lowering builds them together. The budget counts boundary
segments built; a Boolean counts one, and its arrangement is bounded instead by
its own caps of 32,768 cells and 4,000,000 face tests. A part's evidence is the operations that built it, and its faces keep the
caps and floors lowering followed to them. A solid is written in its own
construction coordinates beneath the placement or attachment that moves it, so
an operation's local coordinates, such as a bore's axis or a half-space's
plane, reach lowering as authored. A Boolean's result has no such form: its
first solid's frame is kept as the placements that place it, as lowering chains
them: its placement, and for a solid on a face, its host's, the face's frame in
the host and its offset across the face. An operation on the
result is written beneath those placements, over the result with their
`exedra_compile::rigid_inverse`s between, which lowering cancels against the
placements exactly, so the operation stands in the result's own coordinates as
authored, and nothing about it rounds, however the first solid is turned, where
it lies, or how far across a face it stands. Reports stay in that frame.
Refusals leave older documents intact.
Releasing the final document clears the compiler cache. Metadata preserves
fingerprints as strings and native IDs as bounded u32 numbers.

`NativeBuffers` transfers packed f32 positions/normals and u32 indices/native
face IDs through wasm-bindgen; geometry never travels as JSON number arrays.
Triangle correspondence comes from the compiler's final extraction order.
Small metadata/reports use JSON. Generated handles are freed explicitly by the
SDK, including error paths. `NativeStepFile` exports an independent native part
and carries native-to-STEP correspondence and tolerance evidence.

```sh
cargo test -p exedra_authoring_web_bridge
cargo clippy -p exedra_authoring_web_bridge --all-targets --all-features -- -D warnings
```

Build the browser package with the demo's `npm run prepare:sdk` command. The
bridge is a Wasm host adapter; portable native/core checks remain on their owning
crates.

Set operations, half-space cuts, bores and passages lower to the analytic
rectilinear Boolean, convex planar half-space and machining kernels. The SDK
exposes them as `union`, `intersect`, `subtract`, `intersectHalfSpace`,
`throughBore`, `subtractThroughCylinder`, `subtractBore` and
`subtractParallelPassages`; their support, frame, budget and empty-result
contracts are documented in the [SDK guide](../../packages/exedra/README.md).
Typed operation reports, the lowering's own, retain source correspondence in
intermediate authoring-node scope.

After building the SDK and Wasm, verify the actual public boundary with:

```sh
node --experimental-strip-types apps/exedra_authoring_demo/scripts/smoke-solid-operations.mjs
```
