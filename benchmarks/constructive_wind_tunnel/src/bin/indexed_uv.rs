// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Compare a direct polygon edit with a round trip through a fresh half-edge
//! mesh. Run `cargo run --release -p constructive_wind_tunnel --bin indexed_uv`.
//! Input generation, warmup and exact source-corner comparisons are untimed.

use exedra_mesh::{IndexedPolygons, Mesh, PolygonAttribute, op};
use exedra_mesh_ops::uv::{
    IndexedUvChannels, IndexedUvOutput, UvAuthoringScratch, UvFrame, UvMapping, UvMappingOptions,
    UvMappingParams, UvProjection, UvScope, UvSet, UvTransform, corner_uv, map_indexed_uvs,
    map_uvs_with_scratch,
};
use std::{
    hint::black_box,
    time::{Duration, Instant},
};

fn main() {
    println!("faces=16384 corners=65536");
    run(None, |case, edit| {
        let mut times = [Duration::ZERO; 7];
        for dt in &mut times {
            let start = Instant::now();
            edit();
            *dt = start.elapsed();
        }
        times.sort_unstable();
        println!("{case} median={:?}", times[times.len() / 2]);
    });
}

/// Isolate one edit, excluding input generation, parity checks and warmup.
/// The cold cases include destruction. Warm buffers predate the checkpoint.
pub fn allocation_window(mut checkpoint: impl FnMut(&str)) {
    let case = std::env::var("EXEDRA_INDEXED_UV_PROFILE").expect("choose a UV profile case");
    let mut found = false;
    run(Some(&case), |name, edit| {
        if name == case {
            found = true;
            checkpoint("ready");
            edit();
            checkpoint("released");
        }
    });
    assert!(found, "unknown UV profile case {case}");
}

fn run(only: Option<&str>, mut observe: impl FnMut(&str, &mut dyn FnMut())) {
    let side = 128_u32;
    let stride = side + 1;
    let points: Vec<_> = (0..stride * stride)
        .map(|v| [(v % stride) as f32, (v / stride) as f32, 0.])
        .collect();
    let faces: Vec<_> = (0..side * side)
        .map(|i| {
            let a = i % side + i / side * stride;
            [a, a + 1, a + stride + 1, a + stride]
        })
        .collect();
    let loops: Vec<_> = faces.iter().map(|v| v.as_slice()).collect();
    let counts = vec![4; faces.len()];
    let values: Vec<_> = points
        .iter()
        .rev()
        .map(|&[x, y, _]| [x / 128., y / 128.])
        .collect();
    let rows: Vec<_> = faces
        .iter()
        .flatten()
        .map(|&v| stride * stride - 1 - v)
        .collect();
    for (kind, projection) in [
        ("project", UvProjection::Planar(UvFrame::XY)),
        ("transform", UvProjection::Existing),
    ] {
        if only.is_some_and(|case| !case.starts_with(kind)) {
            continue;
        }
        let mapping = UvMapping {
            projection,
            transform: UvTransform::rotate_offset_scale(0.2, [1., 2.], [-0.5, 2.]).unwrap(),
        };
        let indexed = |out: &mut IndexedUvOutput<u32>| {
            let polygons = IndexedPolygons::new(&points, &counts, faces.as_flattened()).unwrap();
            let channels = IndexedUvChannels {
                primary: projection
                    .uses_existing()
                    .then_some(PolygonAttribute::IndexedCorner {
                        values: &values,
                        indices: &rows,
                    }),
                ..Default::default()
            };
            map_indexed_uvs(
                &polygons,
                channels,
                &UvMappingParams {
                    mapping,
                    scope: UvScope::WholeMesh,
                    options: UvMappingOptions::default(),
                    write_missing_only: false,
                },
                out,
            )
            .unwrap();
            black_box(&*out);
        };
        let roundtrip = |scratch: &mut UvAuthoringScratch, gathered: &mut Vec<[f32; 2]>| {
            let mut mesh = Mesh::from_polygons(&points, &loops).unwrap();
            if projection.uses_existing() {
                let mut source: Vec<_> = corners(&mesh, &faces)
                    .map(|(c, i)| (c, values[rows[i] as usize]))
                    .collect();
                source.sort_unstable_by_key(|(c, _)| c.index());
                op::set_corner_uvs(&mut mesh.edit(), UvSet::Primary, &source).unwrap();
            }
            let mut edit = mesh.edit();
            map_uvs_with_scratch(
                &mut edit,
                &UvMappingParams {
                    mapping,
                    scope: UvScope::WholeMesh,
                    options: UvMappingOptions::default(),
                    write_missing_only: false,
                },
                scratch,
            )
            .unwrap();
            let _: () = edit.finish();
            gathered.resize(rows.len(), [0.; 2]);
            for (corner, flat) in corners(&mesh, &faces) {
                gathered[flat] = corner_uv(&mesh, UvSet::Primary, corner).unwrap();
            }
            black_box(&*gathered);
        };
        let mut out = IndexedUvOutput::default();
        let mut scratch = UvAuthoringScratch::default();
        let mut gathered = Vec::new();
        indexed(&mut out);
        roundtrip(&mut scratch, &mut gathered);
        for (i, &uv) in gathered.iter().enumerate() {
            let row = if out.indices.is_empty() {
                i
            } else {
                out.indices[i] as usize
            };
            assert_eq!(out.values[row], uv, "source corner {i}");
        }
        let labels = [
            "indexed/cold",
            "indexed/warm",
            "roundtrip/cold",
            "roundtrip/warm",
        ]
        .map(|suffix| format!("{kind}/{suffix}"));
        observe(&labels[0], &mut || {
            indexed(&mut IndexedUvOutput::default());
        });
        observe(&labels[1], &mut || indexed(&mut out));
        observe(&labels[2], &mut || {
            roundtrip(&mut UvAuthoringScratch::default(), &mut Vec::new());
        });
        observe(&labels[3], &mut || {
            roundtrip(&mut scratch, &mut gathered);
        });
    }
}

// A polygon loop can start on any corner. Locate the original offset on
// these quads for import and readback.
fn corners<'a>(
    mesh: &'a Mesh,
    faces: &'a [[u32; 4]],
) -> impl Iterator<Item = (exedra_mesh::CornerId, usize)> + 'a {
    mesh.faces().enumerate().flat_map(move |(i, f)| {
        mesh.face_loop(f).map(move |c| {
            let v = mesh.to_vertex(c).unwrap().index();
            let flat = 4 * i + faces[i].iter().position(|&id| id == v).unwrap();
            (c, flat)
        })
    })
}
