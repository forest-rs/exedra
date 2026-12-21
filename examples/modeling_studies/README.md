# Modeling studies

Build a lounge chair or a mechanical camera and open the resulting GLB in
a glTF viewer. Each run replaces the named files in the working directory.

| Run with `cargo run --release -p modeling_studies --` | Output | Parts | Placements |
| --- | --- | ---: | ---: |
| `cove` | `Cove.glb` and `clearance.json` | 14 | 33 |
| `alto` | `Alto.glb` | 76 | 285 |
| `alto --compact` | `Alto-compact.glb` | 76 | 285 |

## Cove

Try `cargo run --release -p modeling_studies -- cove 620.5 7` to widen the chair
and add a channel to each cushion. The first argument is the seat width in
millimeters (480–800, default 576, up to three decimal places). The second sets the number of
channels (3–10, default 6).

In [cove.rs](src/cove.rs), start with `build`. The seat and back each define
a local frame for their woodwork, cushion and piping. Edit the back's tilt
to move the entire group. The cushion and its piping share a corner radius
and edge lift. The two inlays share geometry through a local reflection.

The clearance query examines pairs of surfaces within 12 mm. It follows
part handles to check that piping stays more than 1 mm from the bentwood
sides. With default dimensions, the nearest of these gaps is about 1.51 mm.
Look for `piping_to_sides_mm` in the report. Other contacts include joints
and overlapping upholstery. This is a mesh study with a specific clearance
check, without structural or manufacturing validation.

## Alto

In [alto.rs](src/alto.rs), start with `optics`. Change a turned profile,
inspect the placement of its lens marks, then compare the two detail levels.
Compact mode replaces rounded printed strokes and scale marks with boxes.
It keeps all placements, including each stroke of the lettering. Each
inscription uses one mesh stretched, rotated and placed for every stroke.

## Conventions

- Exact dimensions and signed offsets use `exedra_measurements`. The
  [shape helpers](src/shape.rs) work in floating-point millimeters, convert
  positions to meters at the assembly boundary and use Z up. Export maps
  Z up to glTF's Y up.
- [Model](src/main.rs) registers each mesh once. Its local convention gives
  every part one finish slot and each individual placement a stable name
  derived from the part name and its position in the sequence.
- `cargo test --release -p modeling_studies` checks the four default piping
  gaps and compares Alto's instance names and transforms across detail levels.
