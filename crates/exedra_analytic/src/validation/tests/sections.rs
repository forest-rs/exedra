// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;
use SectionContact as Contact;
use SectionContactError as Error;

fn bore(z: f64, x: f64, slope: f64, radius: f64) -> crate::machining::MachiningResult {
    subtract_through_cylinder(
        &cube([-10., -10., z], 20.),
        &CylinderTool::new([x, 0., z], [slope, 0., 1.], radius).unwrap(),
        &MachiningPolicy::default(),
    )
    .unwrap()
}

#[test]
fn both_oblique_rims_are_shared_in_either_order() {
    let cut = bore(0., 0., 0.1, 1.);
    let mut query =
        SectionContacts::prepare(&cut.body, &BoundaryValidationPolicy::default(), 12).unwrap();
    let wall = cut.report.wall;
    for (cap, rim) in cut.report.trimmed_faces.into_iter().zip(cut.report.rims) {
        assert_eq!(query.classify([cap, wall]), Ok(Contact::SharedRim(rim)));
    }
    assert_eq!(query.remaining(), 0);
    assert_eq!(
        query.classify([wall, wall]),
        Err(Error::InvalidPair([wall, wall]))
    );
    let invalid = [FaceId(u32::MAX), wall];
    assert_eq!(query.classify(invalid), Err(Error::InvalidPair(invalid)));
    let pair = [wall, cut.report.trimmed_faces[1]];
    assert_eq!(query.classify(pair), Err(Error::WorkLimit));
    let mut query =
        SectionContacts::prepare(&cut.body, &BoundaryValidationPolicy::default(), 6).unwrap();
    assert_eq!(
        query.classify(pair),
        Ok(Contact::SharedRim(cut.report.rims[1]))
    );
}

#[test]
fn full_section_must_clear_the_outline_and_both_rims() {
    let cut = bore(0., 0., 0., 1.);
    let wall = cut.report.wall;
    let cap = FaceId(crate::usize_to_u32(cut.body.faces().len()));
    for (x, z, expected) in [
        (-4., 5., Contact::Crossing),
        (2., 5., Contact::Separated),
        (-4., 25., Contact::Separated),
        (0., 5., Contact::Unresolved),
        (1., 5., Contact::Unresolved),
        (-4., 1e-10, Contact::Unresolved),
    ] {
        let body = join(cut.body.clone(), cube([x, -4., z], 8.), None);
        let mut query =
            SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 20).unwrap();
        assert_eq!(query.classify([wall, cap]), Ok(expected), "x={x}, z={z}");
        assert_eq!(query.classify([cap, wall]), Ok(expected));
        assert_eq!(
            query.classify([wall, FaceId(cap.0 + 2)]),
            Ok(Contact::Unresolved)
        );
    }
}

#[test]
fn section_inside_a_hole_misses_the_face_and_matching_geometry_is_not_identity() {
    let cut = bore(0., 0., 0., 1.);
    for (z, radius, expected) in [
        (5., 3., Contact::Separated),
        (5., 0.5, Contact::Crossing),
        (5., 1., Contact::Unresolved),
        (0., 1., Contact::Unresolved),
    ] {
        let other = bore(z, 0., 0., radius);
        let cap = FaceId(crate::usize_to_u32(
            cut.body.faces().len() + other.report.trimmed_faces[0].index(),
        ));
        let body = join(cut.body.clone(), other.body, None);
        let mut query =
            SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 6).unwrap();
        assert_eq!(
            query.classify([cut.report.wall, cap]),
            Ok(expected),
            "z={z}, radius={radius}"
        );
    }
}

fn walls(a: &crate::machining::MachiningResult, b: crate::machining::MachiningResult) -> Contact {
    let first = a.report.wall;
    let second = FaceId(crate::usize_to_u32(
        a.body.faces().len() + b.report.wall.index(),
    ));
    let body = join(a.body.clone(), b.body, None);
    let mut query =
        SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 2).unwrap();
    let contact = query.classify([first, second]).unwrap();
    assert_eq!(query.classify([second, first]), Ok(contact));
    assert_eq!(query.classify([first, second]), Err(Error::WorkLimit));
    contact
}

#[test]
fn parallel_walls_need_radial_and_axial_overlap() {
    let a = bore(0., 0., 0., 2.);
    for (z, x, expected) in [
        (0., 0., Contact::Separated),
        (0., 0.5, Contact::Separated),
        (0., 1., Contact::Unresolved),
        (0., 1.5, Contact::Crossing),
        (0., 3., Contact::Unresolved),
        (0., 3. + 1e-10, Contact::Unresolved),
        (0., 3.5, Contact::Separated),
        (19., 2., Contact::Crossing),
        (20., 2., Contact::Unresolved),
        (21., 2., Contact::Separated),
        (-21., 2., Contact::Separated),
    ] {
        assert_eq!(walls(&a, bore(z, x, 0., 1.)), expected, "z={z}, x={x}");
    }
    assert_eq!(walls(&a, bore(0., 0., 0., 2.)), Contact::Unresolved);
    assert_eq!(walls(&a, bore(0., 1.5, 1e-13, 1.)), Contact::Unresolved);
}

#[test]
fn oblique_and_reversed_axes_use_a_common_height_coordinate() {
    let a = bore(0., 0., 0.1, 1.);
    assert_eq!(walls(&a, bore(0., 1., 0.1, 1.)), Contact::Crossing);
    // At z=21 the second axis is offset one unit in X from the first.
    assert_eq!(walls(&a, bore(21., 3.1, 0.1, 1.)), Contact::Separated);
    assert_eq!(walls(&a, bore(19.99, 2.999, 0.1, 1.)), Contact::Unresolved);
    let reverse = |z| {
        subtract_through_cylinder(
            &cube([-10., -10., z], 20.),
            &CylinderTool::new([1. + 0.1 * z, 0., z], [-0.1, 0., -1.], 1.).unwrap(),
            &MachiningPolicy::default(),
        )
        .unwrap()
    };
    assert_eq!(walls(&a, reverse(2.)), Contact::Crossing);
    assert_eq!(walls(&a, reverse(21.)), Contact::Separated);
}
