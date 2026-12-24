// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;
use SimplifyError as Error;
use exedra_mesh::{indexed_mesh_facts, partition_faces};

const POINTS: [[f32; 3]; 6] = [
    [1., 0., 0.],
    [-1., 0., 0.],
    [0., 1., 0.],
    [0., -1., 0.],
    [0., 0., 1.],
    [0., 0., -1.],
];
const OCT: [[u32; 3]; 8] = [
    [0, 2, 4],
    [2, 1, 4],
    [1, 3, 4],
    [3, 0, 4],
    [2, 0, 5],
    [1, 2, 5],
    [3, 1, 5],
    [0, 3, 5],
];

#[test]
fn closed_components_cannot_be_reduced_past_tetrahedra() {
    let mut points = POINTS.to_vec();
    points.extend(POINTS.map(|[x, y, z]| [x + 4., y, z]));
    let mut faces = OCT.to_vec();
    faces.extend(OCT.map(|t| t.map(|id| id + 6)));
    let mut options = SimplifyOptions::new(0);
    options.max_intersection_pairs = Some(1000);
    let reduced = simplify_indexed(&points, &faces, &options).unwrap();

    assert_eq!(reduced.stats.collapses, 4);
    assert_eq!(reduced.triangles.len(), 8);
    assert!(reduced.stats.link_rejections > 0);
    let labels = PartitionIndices::Original(points.len());
    assert!(
        indexed_mesh_facts(&reduced.triangles, labels)
            .unwrap()
            .has_closed_topology()
    );
    let partition = partition_faces(&reduced.triangles, labels).unwrap();
    assert_eq!(
        partition.components().map(<[_]>::len).collect::<Vec<_>>(),
        [4, 4]
    );
    assert_eq!(
        reduced,
        simplify_indexed(&points, &faces, &options).unwrap()
    );
}

#[test]
fn sheet_preserves_boundary_region_seam_and_corner_samples() {
    let side = 12_u32;
    let points: Vec<_> = (0..side * side)
        .map(|i| [(i % side) as f32, (i / side) as f32, 0.])
        .collect();
    let mut input = Vec::new();
    let mut regions = Vec::new();
    for y in 0..side - 1 {
        for x in 0..side - 1 {
            let v = y * side + x;
            input.extend([[v, v + 1, v + side], [v + 1, v + side + 1, v + side]]);
            regions.extend([u32::from(x >= 6); 2]);
        }
    }
    let lock = 4 + 4 * side;
    let mut options = SimplifyOptions::new(121);
    options.locked_vertices = core::slice::from_ref(&lock);
    options.triangle_regions = Some(&regions);
    let result = simplify_indexed(&points, &input, &options).unwrap();
    assert_eq!(result.triangles.len(), 120);
    assert_eq!(result.stats.locked_vertices, 44 + 10 + 1);
    assert!(result.source_faces.windows(2).all(|w| w[0] < w[1]));
    let signed: Vec<_> = input
        .iter()
        .map(|row| row.map(|id| i32::try_from(id).unwrap()))
        .collect();
    assert_eq!(
        result,
        simplify_indexed(&points, &signed, &options).unwrap()
    );
    let mut changed = 0;
    for (r, indices) in result.triangles.iter().enumerate() {
        let source = result.source_faces[r];
        for (j, &v) in indices.iter().enumerate() {
            let sample = result.source_corners[r][j];
            assert_eq!(input[sample / 3][sample % 3], v);
            assert_eq!(regions[source], regions[sample / 3]);
            if v != input[source][j] {
                changed += 1;
            } else {
                assert_eq!(sample, 3 * source + j);
            }
        }
    }
    assert!(changed > 0);
    assert!(result.triangles.iter().flatten().any(|&v| v == lock));
    let boundary = |tris: &[[u32; 3]]| {
        inspect_indexed_edges(tris, PartitionIndices::Original(points.len()))
            .unwrap()
            .edges()
            .filter(|e| e.kind == IndexedEdgeKind::Boundary)
            .map(|e| e.endpoints)
            .collect::<Vec<_>>()
    };
    assert_eq!(boundary(&result.triangles), boundary(&input));
    for y in 0..side - 1 {
        let a = y * side + 6;
        let touching: Vec<_> = result
            .triangles
            .iter()
            .enumerate()
            .filter(|(_, t)| t.contains(&a) && t.contains(&(a + side)))
            .map(|(r, _)| regions[result.source_faces[r]])
            .collect();
        assert_eq!(touching, [0, 1]);
    }
}

#[test]
fn travel_limits_and_locked_vertices_can_block_progress() {
    let mut options = SimplifyOptions::new(0);
    options.max_displacement = 1.;
    let unchanged = simplify_indexed(&POINTS, &OCT, &options).unwrap();
    assert_eq!(unchanged.triangles, OCT);
    assert_eq!(unchanged.stats.displacement_rejections, 24);
    options.max_displacement = norm([1., 1., 0.]);
    options.locked_vertices = &[1, 3, 4, 5];
    let result = simplify_indexed(&POINTS, &OCT, &options).unwrap();
    assert_eq!(result.triangles.len(), 6);
    assert_eq!(result.stats.max_displacement, options.max_displacement);
    assert!(result.triangles.iter().flatten().all(|&v| v != 0));
}

#[test]
fn guard_detects_a_new_crossing_through_a_separate_sheet() {
    // Lock all but 0 and 2. The first collapse removes 0 and moves the
    // adjacent right-hand faces through x=0, cutting the internal sheet.
    let mut points = POINTS.to_vec();
    points.extend([[-0.1, 0., 0.3], [0.1, -0.2, 0.3], [0.1, 0.2, 0.3]]);
    let mut input = OCT.to_vec();
    input.push([6, 7, 8]);
    let mut options = SimplifyOptions::new(9);
    options.locked_vertices = &[1, 3, 4, 5];
    options.max_intersection_pairs = Some(100);
    assert_eq!(
        simplify_indexed(&points, &input, &options)
            .unwrap()
            .triangles,
        input
    );
    options.target_triangles = 7;
    assert_eq!(
        simplify_indexed(&points, &input, &options),
        Err(Error::Intersection {
            source_faces: [3, 8],
            relation: TriangleRelation::Crossing
        })
    );
    options.max_intersection_pairs = Some(0);
    assert_eq!(
        simplify_indexed(&points, &input, &options),
        Err(Error::Check(SurfaceDistanceError::SearchLimit {
            examined: 0
        }))
    );
}

#[test]
fn malformed_input_is_refused_even_when_target_is_already_met() {
    let mut options = SimplifyOptions::new(8);
    let run = |t: &[[i32; 3]]| simplify_indexed(&POINTS, t, &options);
    assert_eq!(
        run(&[[1, -1, 0]]),
        Err(Error::Index(PartitionError {
            face: 0,
            corner: 1,
            index: -1,
            vertex_count: 6
        }))
    );
    assert_eq!(run(&[[0, 0, 1]]), Err(Error::Degenerate(0)));
    assert_eq!(run(&[[0, 1, 2], [2, 1, 0]]), Err(Error::Duplicate([0, 1])));
    assert_eq!(
        run(&[[0, 1, 2], [0, 1, 3]]),
        Err(Error::Edge {
            endpoints: [0, 1],
            kind: IndexedEdgeKind::SameDirection
        })
    );
    assert_eq!(
        run(&[[0, 1, 2], [0, 1, 3], [1, 0, 4]]),
        Err(Error::Edge {
            endpoints: [0, 1],
            kind: IndexedEdgeKind::NonManifold
        })
    );
    assert_eq!(
        run(&[[0, 1, 2], [0, 3, 4]]),
        Err(Error::DisconnectedFans(0))
    );
    assert!(run(&[]).unwrap().triangles.is_empty());
    let mut nonfinite = POINTS;
    nonfinite[4][1] = f32::INFINITY;
    assert_eq!(
        simplify_indexed(&nonfinite, &OCT, &options),
        Err(Error::NonFiniteVertex(4))
    );
    options.locked_vertices = &[5];
    assert_eq!(
        simplify_indexed(&POINTS, &OCT[..1], &options),
        Err(Error::UnreferencedLock(5))
    );
    options.triangle_regions = Some(&[]);
    assert_eq!(
        simplify_indexed(&POINTS, &OCT, &options),
        Err(Error::RegionCount {
            expected: 8,
            actual: 0
        })
    );
    options.max_displacement = f64::NAN;
    assert_eq!(
        simplify_indexed(&POINTS, &OCT, &options),
        Err(Error::InvalidDisplacement)
    );
}

#[test]
fn translation_and_binary_scale_preserve_choices_and_scale_travel() {
    let mut options = SimplifyOptions::new(4);
    options.max_intersection_pairs = Some(100);
    let base = simplify_indexed(&POINTS, &OCT, &options).unwrap();
    assert!(
        base.stats.orientation_rejections > 0,
        "flattening the closed shell must be rejected"
    );
    for factor in [1.0e-30_f32, 1.0e30] {
        let scaled = POINTS.map(|p| p.map(|x| x * factor));
        let result = simplify_indexed(&scaled, &OCT, &options).unwrap();
        assert_eq!(result.triangles.len(), 4);
        assert!(result.stats.max_displacement.is_finite());
    }
    let transformed = POINTS.map(|p| p.map(|x| x * 8. + 1_000_000.));
    let moved = simplify_indexed(&transformed, &OCT, &options).unwrap();
    assert_eq!(moved.triangles, base.triangles);
    assert_eq!(
        moved.stats.max_displacement,
        base.stats.max_displacement * 8.
    );
}

#[test]
fn reducing_a_curved_sheet_keeps_both_sampled_errors_small() {
    // On this saddle many edges have similar costs. Unconditionally
    // refreshing after the cheapest eighth raised the maximum sampled
    // gap from about 0.041 to 0.061 at the same target.
    let side = 24_u32;
    let stride = side + 1;
    let positions: Vec<_> = (0..stride * stride)
        .map(|i| {
            let x = (i % stride) as f32 - 12.;
            let y = (i / stride) as f32 - 12.;
            [x, y, (x * x - y * y) / 32.]
        })
        .collect();
    let input: Vec<_> = (0..side * side)
        .flat_map(|i| {
            let a = i + i / side;
            [[a, a + 1, a + stride], [a + 1, a + stride + 1, a + stride]]
        })
        .collect();
    let target = input.len() / 2;
    let reduced = simplify_indexed(&positions, &input, &SimplifyOptions::new(target)).unwrap();
    assert_eq!(reduced.triangles.len(), target);
    let surface = |rows: &[[u32; 3]]| {
        SurfaceIndex::from_owned(
            rows.iter()
                .map(|t| t.map(|v| positions[v as usize].map(f64::from)))
                .collect(),
        )
        .unwrap()
    };
    let deviation = surface(&input)
        .sampled_deviation(
            &surface(&reduced.triangles),
            core::num::NonZeroU16::new(3).unwrap(),
            1_000_000,
        )
        .unwrap();
    assert!(deviation.maximum() < 0.05, "{deviation:?}");
}

#[test]
fn protected_maps_keep_independent_seams_even_when_rows_have_equal_values() {
    let side = 11_u32;
    let size = side * side;
    let points: Vec<_> = (0..size)
        .map(|i| [(i % side) as f32, (i / side) as f32, 0.])
        .collect();
    let mut faces = Vec::new();
    let mut first = Vec::new();
    let mut second = Vec::new();
    let mut raw = Vec::new();
    let uv: Vec<_> = points
        .iter()
        .cycle()
        .take(2 * points.len())
        .map(|&[x, y, _]| [x, y])
        .collect();
    for y in 0..side - 1 {
        for x in 0..side - 1 {
            let v = y * side + x;
            for row in [[v, v + 1, v + side], [v + 1, v + side + 1, v + side]] {
                faces.push(row);
                first.extend(row.map(|i| i + u32::from(x >= 5) * size));
                second.extend(row.map(|i| i32::try_from(i + u32::from(y >= 5) * size).unwrap()));
                raw.extend(row.map(|i| [i as f32, -((i / side) as f32)]));
            }
        }
    }
    let maps = [
        ProtectedUv::IndexedU32(&uv, &first),
        ProtectedUv::IndexedI32(&uv, &second),
        ProtectedUv::Corner(&raw),
    ];
    let mut options = SimplifyOptions::new(140);
    options.protected_uvs = &maps;
    let result = simplify_indexed(&points, &faces, &options).unwrap();
    assert_eq!(result.stats.locked_vertices, 40 + 9 + 9 - 1);
    assert_eq!(result.triangles.len(), 140);
    for ((t, c), &f) in result
        .triangles
        .iter()
        .zip(&result.source_corners)
        .zip(&result.source_faces)
    {
        for (j, &v) in t.iter().enumerate() {
            assert_eq!(first[c[j]], v + first[3 * f] / size * size);
            assert_eq!(second[c[j]] as u32, v + second[3 * f] as u32 / size * size);
        }
        let [a, b, d] = c.map(|i| raw[i]);
        assert!((b[0] - a[0]) * (d[1] - a[1]) < (d[0] - a[0]) * (b[1] - a[1]));
    }
}

#[test]
fn skip_contractions_that_fold_an_interior_texture_triangle() {
    let side = 12_u32;
    let points: Vec<_> = (0..side * side)
        .map(|i| [(i % side) as f32, (i / side) as f32, 0.])
        .collect();
    // Alternating shear. Each column is upright on the input.
    let uv: Vec<_> = (0..side * side)
        .map(|i| [(i % side) as f32, (i / side + 4 * (i % 2)) as f32])
        .collect();
    let mut faces = Vec::new();
    for y in 0..side - 1 {
        for x in 0..side - 1 {
            let v = y * side + x;
            faces.extend([[v, v + 1, v + side], [v + 1, v + side + 1, v + side]]);
        }
    }
    let mut options = SimplifyOptions::new(80);
    let valid = |t: &[u32; 3]| {
        let [a, b, c] = t.map(|i| uv[i as usize]);
        (b[0] - a[0]) * (c[1] - a[1]) > (c[0] - a[0]) * (b[1] - a[1])
    };
    assert!(faces.iter().all(valid));
    let maps = [ProtectedUv::Vertex(&uv)];
    options.protected_uvs = &maps;
    let reduced = simplify_indexed(&points, &faces, &options).unwrap();
    assert!(reduced.stats.uv_rejections > 0);
    assert!(reduced.stats.collapses > 0);
    assert!(reduced.triangles.iter().all(valid));
}

#[test]
fn invalid_protected_maps_are_diagnosed_even_when_the_target_is_met() {
    let uv = [[0., 0.], [1., 0.], [0., 1.]];
    let read = |map| {
        let mut options = SimplifyOptions::new(1);
        let maps = [ProtectedUv::Corner(&uv), map];
        options.protected_uvs = &maps;
        simplify_indexed(&POINTS, &OCT[..1], &options).unwrap_err()
    };
    assert!(matches!(
        read(ProtectedUv::IndexedI32(&uv, &[0, -1, 2])),
        Error::UvIndex {
            set: 1,
            index: -1,
            source: exedra_mesh::SourceCorner { face: 0, corner: 1 }
        }
    ));
    assert!(matches!(
        read(ProtectedUv::IndexedU32(&uv, &[0, 1, u32::MAX])),
        Error::UvIndex {
            index: 4294967295,
            ..
        }
    ));
    assert!(matches!(
        read(ProtectedUv::Vertex(&uv)),
        Error::UvCount {
            set: 1,
            expected: 6,
            actual: 3
        }
    ));
    assert!(matches!(
        read(ProtectedUv::Corner(&[[0.; 2]; 3])),
        Error::DegenerateUv { face: 0, set: 1 }
    ));
    assert!(matches!(
        read(ProtectedUv::Corner(&[[f32::NAN; 2]; 3])),
        Error::NonFiniteUv { set: 1, .. }
    ));
}

#[test]
fn quality_checks_use_the_destination_corner_of_each_contraction() {
    use crate::uv::quality::{UvQualityLimits, UvTriangleMetrics};
    let side = 11_u32;
    let points: Vec<_> = (0..side * side)
        .map(|i| [(i % side) as f32, (i / side) as f32, 0.])
        .collect();
    let mut faces = Vec::new();
    for y in 0..side - 1 {
        for x in 0..side - 1 {
            let v = y * side + x;
            faces.extend([[v, v + 1, v + side], [v + 1, v + side + 1, v + side]]);
        }
    }
    let primary: Vec<_> = points.iter().map(|&[x, y, _]| [x, y]).collect();
    // A mirrored, alternating shear. Every original triangle has unit density.
    // Leave unreferenced rows at the front so position-based gathering fails.
    let mut uv = vec![[f32::NAN; 2]; points.len()];
    uv.extend(points.iter().map(|&[x, y, _]| [-x, y + 0.25 * (x % 2.)]));
    let indices: Vec<_> = faces.iter().flatten().map(|&v| v + side * side).collect();
    let maps = [
        ProtectedUv::Vertex(&primary),
        ProtectedUv::IndexedU32(&uv, &indices),
    ];
    let mut options = SimplifyOptions::new(60);
    options.protected_uvs = &maps;
    let unconstrained = simplify_indexed(&points, &faces, &options).unwrap();
    let limits = UvQualityLimits {
        max_anisotropy: Some(1.45),
        min_density: Some(0.9),
        max_density: Some(1.1),
        forbid_mirrored: false,
    };
    let acceptable = |result: &SimplifiedTriangles| {
        result
            .triangles
            .iter()
            .zip(&result.source_corners)
            .all(|(&t, &c)| {
                assert_eq!(t, c.map(|i| faces[i / 3][i % 3]));
                let m =
                    UvTriangleMetrics::from_indexed(&points, t, &uv, c.map(|j| indices[j]), [1, 1])
                        .unwrap();
                assert!(m.mirrored);
                !limits.check(m).any()
            })
    };
    assert!(!acceptable(&unconstrained));
    let constraints = [UvQualityConstraint {
        set: 1,
        texture_size: [1, 1],
        limits,
    }];
    options.uv_quality = &constraints;
    let guarded = simplify_indexed(&points, &faces, &options).unwrap();
    assert!(guarded.stats.uv_quality_rejections > 0);
    assert!(guarded.stats.collapses > 0);
    let rejection = guarded.stats.first_uv_quality_rejection.unwrap();
    assert_eq!(rejection.set, 1);
    assert_eq!(rejection.issue, UvQualityIssue::LimitExceeded);
    let c = rejection.source_corners;
    let proposal = c.map(|i| faces[i / 3][i % 3]);
    assert_ne!(proposal, faces[rejection.face]);
    let m = UvTriangleMetrics::from_indexed(&points, proposal, &uv, c.map(|i| indices[i]), [1, 1])
        .unwrap();
    assert!(limits.check(m).any());
    assert!(
        guarded
            .source_corners
            .iter()
            .flatten()
            .any(|i| !guarded.source_faces.contains(&(i / 3)))
    );
    assert!(acceptable(&guarded));
}

#[test]
fn invalid_quality_constraints_and_source_violations_are_distinct() {
    use crate::uv::quality::UvQualityLimits;
    let points = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]];
    let maps = [ProtectedUv::Corner(&[[0., 0.], [1., 0.], [0., 1.]])];
    let check = |q| {
        let mut options = SimplifyOptions::new(1);
        options.protected_uvs = &maps;
        let constraints = [q];
        options.uv_quality = &constraints;
        simplify_indexed(&points, &[[0, 1, 2]], &options).unwrap_err()
    };
    let q = UvQualityConstraint {
        set: 0,
        texture_size: [1024, 512],
        limits: UvQualityLimits {
            max_anisotropy: Some(1.5),
            ..Default::default()
        },
    };
    assert_eq!(
        check(UvQualityConstraint { set: 1, ..q }),
        Error::InvalidUvQuality {
            set: 1,
            field: "set"
        }
    );
    assert_eq!(
        check(UvQualityConstraint {
            texture_size: [0, 1],
            ..q
        }),
        Error::InvalidUvQuality {
            set: 0,
            field: "texture_size"
        }
    );
    assert_eq!(
        check(q),
        Error::UvQuality {
            set: 0,
            face: 0,
            issue: UvQualityIssue::LimitExceeded
        }
    );
}
