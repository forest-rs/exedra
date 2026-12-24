// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;
use crate::body::{LoopTrims, ValidationPolicy, trims::tests::cylinder_parts};
use crate::extrusion::Extrusion;
use crate::geometry::Curve;
use crate::machining::{BoreDepth, BoreStep, BoreTool, MachiningPolicy, subtract_bore};
use alloc::vec;
use core::f64::consts::{FRAC_PI_2, PI};
use exedra_curves::profile::{Loop, Profile, ProfilePolicy, Segment};

fn extrude(outline: Loop, height: f64) -> Body {
    let profile = Profile::new(outline, vec![], &ProfilePolicy::new(1e-9)).unwrap();
    Extrusion::new(profile, Placement3::IDENTITY, height)
        .unwrap()
        .body()
        .clone()
        .map_roles(|_| (), |_| ())
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-10, "{a} vs {b}");
}

#[test]
fn shallow_spherical_caps_keep_their_centroid_above_the_base_at_either_pole() {
    let h = 1e-9;
    let rim = libm::sqrt(h * (2. - h));
    let latitude = libm::atan2(1. - h, rim);
    for (sign, base, top) in [(1., latitude, FRAC_PI_2), (-1., -FRAC_PI_2, -latitude)] {
        // Place the integration origin on the rim. The planar disk and
        // the lower latitude then contribute zero flux and first moment.
        let mut cap = Integrals::default();
        cap.zone(
            Placement3::IDENTITY,
            [-rim, 0., sign * (h - 1.)],
            1.,
            base,
            &TrimCurve::Line {
                start: [0., top],
                end: [TAU, top],
            },
            -1.,
        )
        .unwrap();
        let volume = cap.flux.value() / 3.;
        let z = cap.moment.map(Sum::value)[2] / (4. * volume);
        let expected = sign * h * (4. - h) / (4. * (3. - h));
        assert!((volume / (PI * h * h * (1. - h / 3.)) - 1.).abs() < 1e-6);
        assert!((z / expected - 1.).abs() < 1e-6, "{z} vs {expected}");
    }
}

#[test]
fn off_axis_spherical_zone_between_two_disks() {
    use crate::body::{Coedge, EdgeId, LoopId, Sense};
    // Two 2-unit disks, three units apart, bound a zone of a sphere
    // with radius 2.5 centered halfway between their planes.
    let mut p = crate::body::tests::cylinder_parts();
    p.edges.pop();
    p.loops.remove(0);
    p.faces.remove(0);
    for (i, f) in p.faces.iter_mut().enumerate() {
        f.loops[0] = LoopId(crate::usize_to_u32(i));
    }
    let frame = Placement3::from_axes([0., 1., 0.], [-1., 0., 0.], [0., 0., 1.], [0., 0., 1.5]);
    let checks = ValidationPolicy { max_gap: 1e-9 };
    let (_, seam) = p
        .push_circular_band(
            Surface::sphere(frame, 2.5).unwrap(),
            Sense::Forward,
            [
                Coedge {
                    edge: EdgeId(0),
                    reversed: false,
                },
                Coedge {
                    edge: EdgeId(1),
                    reversed: true,
                },
            ],
            (),
            (),
            &checks,
        )
        .unwrap();
    let body = Body::try_from_parts(p, &checks).unwrap();
    let midpoint = body.edge_point(seam, 0.5).unwrap();
    close(midpoint[0], 2.5);
    close(midpoint[1], 0.);
    close(midpoint[2], 1.5);
    let m = body
        .mass_properties(&BoundaryValidationPolicy::default())
        .unwrap();
    close(m.surface_area, 23. * PI);
    close(m.volume, 16.5 * PI);
    close(m.centroid[0], 0.);
    close(m.centroid[1], 0.);
    close(m.centroid[2], 1.5);
}

#[test]
fn turned_cylinder_far_from_the_origin_uses_only_active_geometry() {
    let mut p = cylinder_parts();
    let place = Placement3::from_axes([0., 1., 0.], [0., 0., 1.], [1., 0., 0.], [1e5, -1e5, 1e5]);
    for v in &mut p.vertices {
        *v = place.transform_point(*v);
    }
    p.vertices.push([1e100; 3]);
    for e in &mut p.edges {
        let (c, _) = e.regular_mut().unwrap();
        *c = c.transformed(place).unwrap();
    }
    for f in &mut p.faces {
        let frame = place * f.surface.frame();
        f.surface = match &f.surface {
            Surface::Cylinder(c) => Surface::cylinder(frame, c.radius()).unwrap(),
            _ => Surface::plane(frame).unwrap(),
        };
    }
    let body = Body::try_from_parts(p, &ValidationPolicy { max_gap: 1e-7 }).unwrap();
    let m = body
        .mass_properties(&BoundaryValidationPolicy {
            max_gap: 1e-7,
            ..Default::default()
        })
        .unwrap();
    close(m.volume, 12. * PI);
    close(m.surface_area, 20. * PI);
    assert_eq!(m.centroid, [1e5 + 1.5, -1e5, 1e5]);
}

#[test]
fn cone_frustum_integrates_changing_radius_and_axial_first_moment() {
    let mut p = cylinder_parts();
    p.faces[0].surface = Surface::cone(Placement3::IDENTITY, 2., -1. / 3.).unwrap();
    p.vertices[1][0] = 1.;
    *p.edges[1].regular_mut().unwrap().0 =
        Curve::circle(Placement3::translate(0., 0., 3.), 1.).unwrap();
    *p.edges[2].regular_mut().unwrap().0 = Curve::line([2., 0., 0.], [-1., 0., 3.]).unwrap();
    p.trims.pop(); // Infer the smaller planar end from its circle.
    let body = Body::try_from_parts(p, &ValidationPolicy { max_gap: 1e-9 }).unwrap();
    let m = body
        .mass_properties(&BoundaryValidationPolicy::default())
        .unwrap();
    close(m.volume, 7. * PI);
    close(m.surface_area, PI * (5. + 3. * libm::sqrt(10.)));
    close(m.centroid[2], 33. / 28.);
}

#[test]
fn quarter_disk_requires_checked_rims_and_includes_the_arc_segment() {
    let ring = Loop::new(vec![
        Segment::line([2., 0.]),
        // Use the evaluated endpoint so the cap chart joins exactly.
        Segment::arc_centered([2. * libm::cos(FRAC_PI_2), 2.], [0.; 2], false),
        Segment::line([0., 0.]),
    ])
    .unwrap();
    let mut body = extrude(ring, 3.);
    let policy = BoundaryValidationPolicy::default();
    let wall = body
        .faces()
        .iter()
        .position(|f| matches!(f.surface, Surface::Cylinder(_)))
        .unwrap();
    assert_eq!(
        body.mass_properties(&policy),
        Err(MassPropertiesError::UncheckedTrim {
            face: FaceId(crate::usize_to_u32(wall)),
            reason: UnsupportedTrim::MissingChart
        })
    );
    let line = |start, end| TrimCurve::Line { start, end };
    body.parts.trims.push(LoopTrims {
        loop_id: body.faces()[wall].loops[0],
        curves: vec![
            line([0., 0.], [FRAC_PI_2, 0.]),
            line([FRAC_PI_2, 0.], [FRAC_PI_2, 3.]),
            line([0., 3.], [FRAC_PI_2, 3.]),
            line([0., 0.], [0., 3.]),
        ],
    });
    let m = body.mass_properties(&policy).unwrap();
    close(m.volume, 3. * PI);
    close(m.surface_area, 5. * PI + 12.);
    close(m.centroid[0], 8. / (3. * PI));
    close(m.centroid[1], 8. / (3. * PI));
    close(m.centroid[2], 1.5);
}

#[test]
fn offset_stepped_bore_subtracts_material_but_adds_the_walls() {
    let body = extrude(
        Loop::new(vec![
            Segment::line([10., 0.]),
            Segment::line([10., 10.]),
            Segment::line([0., 10.]),
            Segment::line([0., 0.]),
        ])
        .unwrap(),
        5.,
    );
    let tool = BoreTool::new(
        [3., 4., 0.],
        [0., 0., 1.],
        &[
            BoreStep {
                radius: 2.,
                end: BoreDepth::ToDepth(2.),
            },
            BoreStep {
                radius: 1.,
                end: BoreDepth::Through,
            },
        ],
    )
    .unwrap();
    let cut = subtract_bore(&body, &tool, &MachiningPolicy::default()).unwrap();
    let m = cut
        .body
        .mass_properties(&BoundaryValidationPolicy::default())
        .unwrap();
    let volume = 500. - 11. * PI;
    close(m.volume, volume);
    close(m.surface_area, 400. + 12. * PI);
    close(m.centroid[0], (2500. - 33. * PI) / volume);
    close(m.centroid[1], (2500. - 44. * PI) / volume);
    close(m.centroid[2], (1250. - 18.5 * PI) / volume);
}
