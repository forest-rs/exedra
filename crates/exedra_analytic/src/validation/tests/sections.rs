// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;
use crate::query::section::SectionSite;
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
fn transverse_sections_can_cross_the_outline_but_refuse_grazing() {
    let cut = bore(0., 0., 0., 1.);
    let wall = cut.report.wall;
    let cap = FaceId(crate::usize_to_u32(cut.body.faces().len()));
    for (x, z, expected) in [
        (-4., 5., Contact::Crossing),
        (2., 5., Contact::Separated),
        (-4., 25., Contact::Separated),
        (0., 5., Contact::Crossing),
        (1., 5., Contact::Unresolved),
        (-4., 1e-10, Contact::Unresolved),
    ] {
        let body = join(cut.body.clone(), cube([x, -4., z], 8.), None);
        let mut query =
            SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 20).unwrap();
        assert_eq!(query.classify([wall, cap]), Ok(expected), "x={x}, z={z}");
        assert_eq!(query.classify([cap, wall]), Ok(expected));
        // The side at constant X is parallel to the bore. Values
        // inside or tangent to the radius still require a section.
        let side = if x.abs() > 1. {
            Contact::Separated
        } else {
            Contact::Unresolved
        };
        assert_eq!(
            query.classify([wall, FaceId(cap.0 + 2)]),
            Ok(side),
            "x={x}, z={z}"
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

fn disk_sector(end: [f64; 2]) -> Body {
    let outline = Loop::new(vec![
        Segment::line([0., 0.]),
        Segment::line([1., 0.]),
        Segment::arc_centered(end, [0., 0.], false),
    ])
    .unwrap();
    let profile = Profile::new(outline, vec![], &ProfilePolicy::new(1e-9)).unwrap();
    let mut body = Extrusion::new(profile, Placement3::IDENTITY, 5.)
        .unwrap()
        .body()
        .clone()
        .map_roles(|_| (), |_| ());
    trim_rectangle(&mut body, FaceId(4));
    body
}

fn trim_rectangle(body: &mut Body, id: FaceId) {
    use crate::body::{LoopTrims, TrimCurve};
    let face = &body.parts.faces[id.index()];
    let [u, v] = face.domain.u.bounds();
    let [a, b] = face.domain.v.bounds();
    let line = |start, end| TrimCurve::Line { start, end };
    body.parts.trims.push(LoopTrims {
        loop_id: face.loops[0],
        curves: vec![
            line([u, a], [v, a]),
            line([v, a], [v, b]),
            line([u, b], [v, b]),
            line([u, a], [u, b]),
        ],
    });
}

fn quarter_disk(end_x: f64) -> Body {
    disk_sector([end_x, 1.])
}

#[test]
fn sectors_keep_shared_arcs_without_inheriting_full_turn_crossings() {
    // Use the evaluated endpoint to close the planar chart exactly.
    let disk = quarter_disk(libm::cos(core::f64::consts::FRAC_PI_2));
    // The support circles intersect at x=-0.5, outside the first quadrant.
    let cut = bore(0., -1., 0., 1.);
    let other = FaceId(crate::usize_to_u32(
        disk.faces().len() + cut.report.wall.index(),
    ));
    let body = join(disk, cut.body, None);
    let mut q = SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 100).unwrap();
    let wall = FaceId(4);
    let rim = &body.loops()[body.faces()[wall.index()].loops[0].index()].coedges;
    for (cap, i) in [(FaceId(0), 0), (FaceId(1), 2)] {
        assert_eq!(q.classify([wall, cap]), Ok(Contact::SharedRim(rim[i].edge)));
    }
    assert_eq!(q.classify([wall, other]), Ok(Contact::Separated));
    assert_eq!(q.classify([other, wall]), Ok(Contact::Separated));
}

#[test]
fn sector_clearance_checks_both_endpoints_and_the_interior() {
    let disk = quarter_disk(libm::cos(core::f64::consts::FRAC_PI_2));
    let major = disk_sector([0., -1.]);
    assert!(major.faces()[4].domain.u.span() > core::f64::consts::PI);
    for (sector, x, y, radius, expected) in [
        // Distance from the axis at (1,1) ranges from sqrt(2)-1 to 1.
        (&disk, 1., 1., 0.4, Contact::Separated),
        (&disk, 1., 1., 0.5, Contact::Unresolved),
        (&disk, 1., 1., 1.1, Contact::Separated),
        // The farthest point from (-1,-1) is also in the sector interior.
        (&disk, -1., -1., 2.3, Contact::Unresolved),
        (&disk, -1., -1., 2.5, Contact::Separated),
        (&disk, -1., 0., libm::sqrt(2.) - 1e-10, Contact::Unresolved),
        (&disk, 0., -1., libm::sqrt(2.), Contact::Unresolved),
        // The major arc omits only the fourth quadrant.
        (&major, 1., -1., 0.5, Contact::Separated),
        (&major, -1., 1., 0.5, Contact::Unresolved),
        (&major, 1., -1., 2.3, Contact::Unresolved),
    ] {
        let cut = subtract_through_cylinder(
            &cube([-10., -10., 0.], 20.),
            &CylinderTool::new([x, y, 0.], [0., 0., -1.], radius).unwrap(),
            &MachiningPolicy::default(),
        )
        .unwrap();
        let other = FaceId(crate::usize_to_u32(
            sector.faces().len() + cut.report.wall.index(),
        ));
        let body = join(sector.clone(), cut.body, None);
        let mut q =
            SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 2).unwrap();
        assert_eq!(
            q.classify([FaceId(4), other]),
            Ok(expected),
            "axis ({x}, {y}), radius {radius}"
        );
        assert_eq!(q.classify([other, FaceId(4)]), Ok(expected));
        assert_eq!(q.remaining(), 0);
    }
}

#[test]
fn split_seams_can_exclude_contact_but_do_not_imply_full_coverage() {
    let split = crate::body::trims::tests::split_seam_cylinder();
    let wall = FaceId(0);
    assert!(
        split
            .cylindrical_band(wall, &ValidationPolicy { max_gap: 1e-9 })
            .is_err()
    );
    for (x, expected) in [(0., Contact::Separated), (1.5, Contact::Unresolved)] {
        let cut = bore(0., x, 0., 1.);
        let other = FaceId(crate::usize_to_u32(
            split.faces().len() + cut.report.wall.index(),
        ));
        let body = join(split.clone(), cut.body, None);
        let mut q =
            SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 6).unwrap();
        assert_eq!(q.classify([wall, other]), Ok(expected));
        assert_eq!(q.classify([other, wall]), Ok(expected));
    }
}

#[test]
fn a_cut_at_rim_height_can_miss_the_entire_plane_face() {
    let sector = quarter_disk(libm::cos(core::f64::consts::FRAC_PI_2));
    let cap = FaceId(crate::usize_to_u32(sector.faces().len()));
    // Both squares intersect the full circle. Only the one at positive
    // X meets the retained quarter arc.
    for (x, expected) in [(-1., Contact::Separated), (1., Contact::Unresolved)] {
        let body = join(sector.clone(), cube([x - 0.2, -0.2, 0.], 0.4), None);
        let mut q =
            SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 10).unwrap();
        let wall = FaceId(4);
        assert_eq!(q.classify([cap, wall]), Ok(expected));
        assert_eq!(q.classify([wall, cap]), Ok(expected));
        assert_eq!(q.remaining(), 0);
    }
}

#[test]
fn concentric_disk_clearance_needs_a_strict_gap() {
    let disk = crate::body::trims::tests::split_seam_cylinder();
    for (radius, expected) in [
        (2.1, Contact::Separated),
        (2. + 1e-10, Contact::Unresolved),
        (1.9, Contact::Unresolved),
    ] {
        let cut = bore(0., 0., 0., radius);
        let wall = FaceId(crate::usize_to_u32(
            disk.faces().len() + cut.report.wall.index(),
        ));
        let body = join(disk.clone(), cut.body, None);
        let mut q =
            SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 2).unwrap();
        assert_eq!(q.classify([FaceId(1), wall]), Ok(expected));
    }
}

#[test]
fn a_shared_arc_cannot_override_an_unverified_cap() {
    // The exact source vertex and the evaluated arc endpoint differ
    // by cos(pi/2). The local outline proof requires an exact join.
    let disk = quarter_disk(0.);
    let report = disk
        .validate_boundary(&BoundaryValidationPolicy::default())
        .unwrap();
    assert!(matches!(
        report.face_trims[0],
        TrimValidation::Unsupported(_)
    ));
    let mut q = SectionContacts::prepare(&disk, &BoundaryValidationPolicy::default(), 100).unwrap();
    assert_eq!(q.classify([FaceId(4), FaceId(0)]), Ok(Contact::Unresolved));
}

#[test]
fn a_section_through_a_sector_corner_stays_unresolved() {
    for (x, expected) in [
        (-2., Contact::Crossing),
        (0., Contact::Unresolved),
        (2., Contact::Separated),
    ] {
        let disk = quarter_disk(libm::cos(core::f64::consts::FRAC_PI_2));
        let cap = FaceId(crate::usize_to_u32(disk.faces().len()));
        let body = join(disk, cube([x, -2., 2.], 4.), None);
        let mut q =
            SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 5).unwrap();
        assert_eq!(q.classify([cap, FaceId(4)]), Ok(expected));
    }
}

fn tapered_sector(sweep: f64) -> (Body, FaceId) {
    use crate::revolve::Revolution;
    let ring = Loop::new(vec![
        Segment::line([2., 0.]),
        Segment::line([3., 1.]),
        Segment::line([1., 1.]),
        Segment::line([1., 0.]),
    ])
    .unwrap();
    let profile = Profile::new(ring, vec![], &ProfilePolicy::new(1e-9)).unwrap();
    let solid = Revolution::new(profile, Placement3::IDENTITY, sweep).unwrap();
    let sector = solid.body().clone().map_roles(|_| (), |_| ());
    let wall = FaceId(crate::usize_to_u32(
        sector
            .faces()
            .iter()
            .position(|f| matches!(f.surface, Surface::Cone(_)))
            .unwrap(),
    ));
    (sector, wall)
}

#[test]
fn a_full_cone_section_identifies_both_shared_circles() {
    let (mut body, wall) = tapered_sector(core::f64::consts::TAU);
    trim_rectangle(&mut body, wall);
    let mut q = SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 100).unwrap();
    let uses = &body.loops()[body.faces()[wall.index()].loops[0].index()].coedges;
    let mut rims = vec![];
    for (i, f) in body.faces().iter().enumerate() {
        if matches!(f.surface, Surface::Plane(_)) {
            rims.push(q.classify([FaceId(crate::usize_to_u32(i)), wall]).unwrap());
        }
    }
    assert_eq!(rims.len(), 2);
    for i in [0, 2] {
        assert!(rims.contains(&Contact::SharedRim(uses[i].edge)), "{rims:?}");
    }
}

#[test]
fn tapered_sector_clearance_uses_the_whole_rim_and_the_model_gap() {
    let (mut sector, wall) = tapered_sector(core::f64::consts::PI);
    let cap = FaceId(crate::usize_to_u32(sector.faces().len()));
    let probe = |r: f64| cube([-0.2, 0.1, -r], 0.4);
    let policy = BoundaryValidationPolicy::default();
    // The same distant face must stay unresolved without the cone trim.
    let body = join(sector.clone(), probe(4.), None);
    let mut q = SectionContacts::prepare(&body, &policy, 1).unwrap();
    assert_eq!(q.classify([wall, cap]), Ok(Contact::Unresolved));

    trim_rectangle(&mut sector, wall);
    // The semicircle reaches z = -2.5 at y = 0.5 even though both
    // endpoints have z near zero. The outer rim reaches z = -3 at y = 1.
    for (r, expected) in [
        (2.4, Contact::Crossing),
        (2.5 + 1e-10, Contact::Unresolved),
        (2.6, Contact::Separated),
    ] {
        let body = join(sector.clone(), probe(r), None);
        let mut q = SectionContacts::prepare(&body, &policy, 10).unwrap();
        assert_eq!(q.classify([wall, cap]), Ok(expected), "r={r}");
        assert_eq!(q.classify([cap, wall]), Ok(expected));
        assert_eq!(q.classify([cap, wall]), Err(Error::WorkLimit));
    }
}

#[test]
fn planar_sections_keep_the_shared_edge_and_both_vertex_identities() {
    for b in [cube([0.; 3], 4.), explicit(cube([0.; 3], 4.))] {
        let pair = [FaceId(0), FaceId(2)];
        let policy = BoundaryValidationPolicy::default();
        let mut query = SectionContacts::prepare(&b, &policy, 27).unwrap();
        assert_eq!(
            query.planar_section([FaceId(0); 2]).unwrap_err(),
            Error::InvalidPair([FaceId(0); 2])
        );
        let section = query.planar_section(pair).unwrap().unwrap();
        let [span] = section.spans else { panic!() };
        let edge = span.edges[0].unwrap();
        assert_eq!(span.edges[1], Some(edge));
        let source = b.edge(edge).unwrap();
        for v in [source.start, source.end] {
            assert!(
                span.ends
                    .iter()
                    .any(|e| e.sites == [Some(SectionSite::Vertex(v)); 2])
            );
        }
        assert_eq!(query.classify(pair), Ok(Contact::SharedEdge(edge)));
        assert_eq!(
            query.classify([pair[1], pair[0]]),
            Ok(Contact::SharedEdge(edge))
        );
        assert_eq!(query.remaining(), 0);
        assert_eq!(query.planar_section(pair).unwrap_err(), Error::WorkLimit);
    }
}

#[test]
fn split_a_section_at_the_hole_and_clip_both_ends_to_the_other_face() {
    let cut = bore(0., 0., 0., 1.);
    let cap = cut
        .report
        .trimmed_faces
        .into_iter()
        .find(|id| cut.body.faces()[id.index()].surface.frame().rows[2][3] == 0.)
        .unwrap();
    let side = FaceId(crate::usize_to_u32(cut.body.faces().len() + 2));
    let body = join(cut.body, cube([0., -5., -2.], 10.), None);
    let mut q = SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 100).unwrap();
    for pair in [[cap, side], [side, cap]] {
        let cut = q.planar_section(pair).unwrap().unwrap();
        assert_eq!(cut.spans.len(), 2);
        for span in cut.spans {
            assert_eq!(span.edges, [None; 2]);
            let [a, b] = span.ends;
            assert!((b.parameter - a.parameter - 4.).abs() < 1e-12);
            for end in span.ends {
                let uv = cut.support.parameters(end.parameter).unwrap();
                let [a, b] = [0, 1].map(|i| {
                    body.faces()[pair[i].index()]
                        .surface
                        .evaluate(uv[i])
                        .unwrap()
                        .point
                });
                assert!(exedra_math::norm(exedra_math::sub(a, b)) < 1e-12);
                assert!(a[0].abs() < 1e-12 && a[2].abs() < 1e-12);
                let id = if (a[1].abs() - 1.).abs() < 1e-12 {
                    cap
                } else {
                    side
                };
                let index = usize::from(pair[0] != id);
                assert!(matches!(end.sites[index], Some(SectionSite::Edge(_))));
                assert_eq!(end.sites[1 - index], None);
            }
        }
        assert_eq!(q.classify(pair), Ok(Contact::Crossing));
    }
}

#[test]
fn plane_slice_distinguishes_a_miss_from_tangency_and_coincidence() {
    let cut = bore(0., 0., 0., 1.);
    let cap = cut.report.trimmed_faces[0];
    let side = FaceId(crate::usize_to_u32(cut.body.faces().len() + 2));
    let z = cut.body.faces()[cap.index()].surface.frame().rows[2][3];
    for x in [0., 1., 1. + 1e-10] {
        let body = join(cut.body.clone(), cube([x, -0.25, z - 0.25], 0.5), None);
        let mut q =
            SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 100).unwrap();
        assert!(
            q.planar_section(cut.report.trimmed_faces)
                .unwrap()
                .is_none()
        );
        let answer = q.planar_section([cap, side]).unwrap();
        if x == 0. {
            assert!(answer.unwrap().spans.is_empty());
            assert_eq!(q.classify([cap, side]), Ok(Contact::Separated));
        } else {
            assert!(answer.is_none());
            assert_eq!(q.classify([cap, side]), Ok(Contact::Unresolved));
        }
    }
}

fn bowed_plate() -> Body {
    use crate::geometry::NurbsCurve;
    let mut plate = double_face(vec![[-2., 0.], [2., 0.], [2., 3.], [-2., 3.]], vec![]);
    let (edge, _) = plate.parts.edges[0].regular_mut().unwrap();
    *edge = Curve::nurbs(
        NurbsCurve::new(
            3,
            vec![0., 0., 0., 1., 1., 1.],
            vec![[-2., 0., 0.], [0., 0.25, 0.], [2., 0., 0.]],
            Some(vec![1., 2., 1.]),
        )
        .unwrap(),
    )
    .unwrap();
    plate
}

#[test]
fn a_bowed_spline_on_the_cut_at_both_ends_leaves_two_isolated_points() {
    let body = join(bowed_plate(), cube([-3., 0., -2.], 6.), None);
    let mut q = SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 48).unwrap();
    let wall = body
        .faces()
        .iter()
        .position(|f| {
            let rows = f.surface.frame().rows;
            rows[1][2].abs() == 1. && rows[1][3] == 0.
        })
        .unwrap();
    let side = FaceId(crate::usize_to_u32(wall));
    for pair in [[FaceId(0), side], [side, FaceId(0)]] {
        let cut = q.planar_section(pair).unwrap().unwrap();
        let [a, b] = cut.spans else { panic!() };
        let slot = usize::from(pair[0] == side);
        for span in [a, b] {
            assert_eq!(span.ends[0], span.ends[1]);
            assert!(matches!(
                span.ends[0].sites[slot],
                Some(SectionSite::Vertex(_))
            ));
            assert_eq!(span.ends[0].sites[1 - slot], None);
        }
        assert_ne!(a.ends[0].sites, b.ends[0].sites);
        // A vertex against the other face's interior is not a shared site.
        assert_eq!(q.classify(pair), Ok(Contact::Unresolved));
    }
}

#[test]
fn monotone_spline_cut_preserves_the_source_edge_and_charges_its_controls() {
    let body = join(bowed_plate(), cube([0., -1., -2.], 6.), None);
    let pair = [FaceId(0), FaceId(4)];
    let policy = BoundaryValidationPolicy::default();
    let mut q = SectionContacts::prepare(&body, &policy, 11).unwrap();
    assert_eq!(q.planar_section(pair).unwrap_err(), Error::WorkLimit);
    assert_eq!(q.remaining(), 11);
    let mut q = SectionContacts::prepare(&body, &policy, 12).unwrap();
    let cut = q.planar_section(pair).unwrap().unwrap();
    let [span] = cut.spans else { panic!() };
    let end = span
        .ends
        .iter()
        .find(|end| end.sites[0] == Some(SectionSite::Edge(EdgeId(0))))
        .unwrap();
    // At x=0 this symmetric rational quadratic is at y=1/6.
    let [uv, _] = cut.support.parameters(end.parameter).unwrap();
    assert!((uv[1] - 1. / 6.).abs() <= end.uncertainty);
    assert_eq!(q.remaining(), 0);
}

#[test]
fn two_tangent_arc_walls_share_only_their_common_generator() {
    let outline = Loop::new(vec![
        Segment::line([0., -1.]),
        Segment::arc_centered([1., 0.], [0., 0.], false),
        Segment::arc_centered([0.5, 0.5], [0.5, 0.], false),
        Segment::line([0., 0.5]),
    ])
    .unwrap();
    let profile = Profile::new(outline, vec![], &ProfilePolicy::new(1e-9)).unwrap();
    let mut body = Extrusion::new(profile, Placement3::IDENTITY, 2.)
        .unwrap()
        .body()
        .clone()
        .map_roles(|_| (), |_| ());
    let walls = [FaceId(3), FaceId(4)];
    for id in walls {
        trim_rectangle(&mut body, id);
    }
    let common = body.loops()[body.faces()[3].loops[0].index()].coedges[1].edge;
    let policy = BoundaryValidationPolicy {
        max_gap: 1e-5,
        ..Default::default()
    };
    let mut query = SectionContacts::prepare(&body, &policy, 100).unwrap();
    assert_eq!(query.classify(walls), Ok(Contact::SharedEdge(common)));
    assert_eq!(
        query.classify([walls[1], walls[0]]),
        Ok(Contact::SharedEdge(common))
    );
}

#[test]
fn a_shared_ruling_requires_a_single_branch_over_the_wall() {
    // Both radial end planes also contain the opposite generator of
    // the cylinder. The other generator lies outside the quarter turn,
    // but strictly inside the major sector.
    for (end, unique) in [
        ([libm::cos(core::f64::consts::FRAC_PI_2), 1.], true),
        ([0., -1.], false),
    ] {
        let body = disk_sector(end);
        let wall = FaceId(4);
        let mut q =
            SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 100).unwrap();
        let uses = &body.loops()[body.faces()[4].loops[0].index()].coedges;
        for (i, face) in [(1, FaceId(2)), (3, FaceId(3))] {
            let expected = if unique {
                Contact::SharedEdge(uses[i].edge)
            } else {
                Contact::Unresolved
            };
            for pair in [[face, wall], [wall, face]] {
                assert_eq!(q.classify(pair), Ok(expected));
            }
        }
    }
}

#[test]
fn a_shared_ruling_pays_for_the_projected_offset_once() {
    let policy = BoundaryValidationPolicy {
        max_gap: 1e-6,
        ..Default::default()
    };
    let wall = FaceId(4);
    // Chords from one side of a quarter turn have a worst-case
    // projection factor of sqrt(2). Translate the cylinder within the gap.
    for (fraction, proven) in [(0.6, true), (0.8, false)] {
        let mut body = quarter_disk(libm::cos(core::f64::consts::FRAC_PI_2));
        let edge = body.loops()[body.faces()[4].loops[0].index()].coedges[3].edge;
        let surface = &mut body.parts.faces[wall.index()].surface;
        let mut frame = surface.frame();
        frame.rows[0][3] += fraction * policy.max_gap;
        *surface = Surface::cylinder(frame, 1.).unwrap();
        let mut q = SectionContacts::prepare(&body, &policy, 10).unwrap();
        let expected = if proven {
            Contact::SharedEdge(edge)
        } else {
            Contact::Unresolved
        };
        assert_eq!(q.classify([wall, FaceId(3)]), Ok(expected));
    }
}

#[test]
fn a_slot_splits_a_closed_section_into_two_arcs_in_both_face_orders() {
    let cut = bore(-5., 0., 0., 1.);
    let plane = FaceId(crate::usize_to_u32(cut.body.faces().len()));
    let plate = double_face(
        vec![[-3., -3.], [3., -3.], [3., 3.], [-3., 3.]],
        vec![vec![[-0.5, -2.], [-0.5, 2.], [0.5, 2.], [0.5, -2.]]],
    );
    let body = join(cut.body, plate, None);
    let wall = cut.report.wall;
    let policy = BoundaryValidationPolicy::default();
    let mut q = SectionContacts::prepare(&body, &policy, 36).unwrap();
    for pair in [[plane, wall], [wall, plane]] {
        let slot = usize::from(pair[0] != plane);
        let section = q.cylindrical_section(pair).unwrap().unwrap();
        assert_eq!(section.spans.len(), 2);
        let mut signs = 0.;
        for span in section.spans {
            let [lo, hi] = span.ends.map(|e| e.parameter);
            assert!((hi - lo - core::f64::consts::TAU / 3.).abs() < 1e-10);
            let point = |t| section.support.curve().evaluate(t).unwrap().point;
            let mid = point(lo.midpoint(hi));
            assert!(mid[0].abs() > 0.99);
            signs += mid[0].signum();
            for e in span.ends {
                let p = point(e.parameter);
                assert!((p[0].abs() - 0.5).abs() < 1e-10);
                let Some(SectionSite::Edge(id)) = e.sites[slot] else {
                    panic!()
                };
                assert_eq!(e.sites[1 - slot], None);
                let source = body.edge(id).unwrap();
                assert_eq!(
                    body.vertices()[source.start.index()][0],
                    p[0].signum() * 0.5
                );
            }
        }
        assert_eq!(signs, 0.);
        assert_eq!(q.classify(pair), Ok(Contact::Crossing));
    }
    assert_eq!(
        q.cylindrical_section([wall, plane]).unwrap_err(),
        Error::WorkLimit
    );
}

#[test]
fn an_oblique_ellipse_stops_at_the_native_rim() {
    let cut = bore(0., 0., 0.1, 1.);
    let plane = FaceId(crate::usize_to_u32(cut.body.faces().len() + 2));
    let body = join(cut.body, cube([0.5, -10., -5.], 30.), None);
    let wall = cut.report.wall;
    let mut q = SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 10).unwrap();
    let section = q.cylindrical_section([wall, plane]).unwrap().unwrap();
    let [span] = section.spans else { panic!() };
    for end in span.ends {
        let Some(SectionSite::Edge(id)) = end.sites[0] else {
            panic!()
        };
        assert!(cut.report.rims.contains(&id));
        let t = end.parameter % core::f64::consts::TAU;
        let p = section.support.curve().evaluate(t).unwrap().point;
        assert!(p[2].abs() < 1e-10);
        let u = section.support.cylinder_angle(t).unwrap();
        let v = section.support.axial().at(u).unwrap();
        let w = body.faces()[wall.index()]
            .surface
            .evaluate([u, v])
            .unwrap()
            .point;
        assert!(exedra_math::norm(exedra_math::sub(p, w)) < 1e-10);
    }
    assert_eq!(q.classify([plane, wall]), Ok(Contact::Crossing));
}

#[test]
fn sector_side_and_planar_edge_clip_the_same_arc() {
    let disk = quarter_disk(libm::cos(core::f64::consts::FRAC_PI_2));
    let plane = FaceId(crate::usize_to_u32(disk.faces().len()));
    let body = join(disk, cube([0.5, -2., 2.], 4.), None);
    let pair = [plane, FaceId(4)];
    let mut q = SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 10).unwrap();
    let section = q.cylindrical_section(pair).unwrap().unwrap();
    let [span] = section.spans else { panic!() };
    assert!(
        (span.ends[1].parameter - span.ends[0].parameter - core::f64::consts::PI / 3.).abs()
            < 1e-10
    );
    for slot in [0, 1] {
        assert!(
            span.ends
                .iter()
                .any(|e| e.sites[slot].is_some() && e.sites[1 - slot].is_none())
        );
    }
    assert_eq!(q.classify(pair), Ok(Contact::Crossing));
}

#[test]
fn periodic_coverage_matches_independent_rectangle_membership() {
    use core::f64::consts::TAU;
    let cut = bore(-5., 0., 0., 1.);
    let plane = FaceId(crate::usize_to_u32(cut.body.faces().len()));
    let wall = cut.report.wall;
    let policy = BoundaryValidationPolicy::default();
    for (x, y, width) in [
        (-2., -2., 4.),
        (-0.25, -0.25, 0.5),
        (-0.8, -0.8, 1.6),
        (-0.7, -0.2, 1.5),
        (0.2, 0.3, 1.5),
    ] {
        let body = join(cut.body.clone(), cube([x, y, 0.], width), None);
        let mut q = SectionContacts::prepare(&body, &policy, 10).unwrap();
        for pair in [[wall, plane], [plane, wall]] {
            let cut = q.cylindrical_section(pair).unwrap().unwrap();
            if width == 4. {
                let [span] = cut.spans else { panic!() };
                assert_eq!(span.ends.map(|e| e.parameter), [0., TAU]);
                assert!(span.ends.iter().all(|e| e.sites == [None; 2]));
            }
            for i in 0..257 {
                let t = TAU * (f64::from(i) + 0.25) / 257.;
                let [a, b, _] = cut.support.curve().evaluate(t).unwrap().point;
                let covered = cut.spans.iter().any(|span| {
                    let [lo, hi] = span.ends.map(|e| e.parameter);
                    (lo..=hi).contains(&t) || (lo..=hi).contains(&(t + TAU))
                });
                assert_eq!(
                    covered,
                    (x..=x + width).contains(&a) && (y..=y + width).contains(&b)
                );
            }
        }
    }
}

// The cone has radius 2+y, axis +Y and radial direction
// (cos(u), 0, -sin(u)). A plane z=h+k*y gives an independent
// expression y=-(h+2*sin(u))/(k+sin(u)) for testing the intervals.
fn sloping_plate(h: f64, k: f64, x: [f64; 2]) -> Body {
    let mut plate = double_face(
        vec![[x[0], -4.], [x[1], -4.], [x[1], 4.], [x[0], 4.]],
        vec![],
    );
    let frame = Placement3::rotate_x_then_translate(libm::atan(k), 0., 0., h);
    for p in &mut plate.parts.vertices {
        *p = frame.transform_point(*p);
    }
    for edge in &mut plate.parts.edges {
        let a = plate.parts.vertices[edge.start.index()];
        let b = plate.parts.vertices[edge.end.index()];
        let (curve, _) = edge.regular_mut().unwrap();
        *curve = Curve::line(a, exedra_math::sub(b, a)).unwrap();
    }
    for face in &mut plate.parts.faces {
        face.surface = Surface::plane(frame).unwrap();
    }
    plate
}

#[test]
fn cone_arcs_stop_at_real_boundaries_and_never_join_across_infinity() {
    use core::f64::consts::TAU;
    let (mut cone, wall) = tapered_sector(TAU);
    trim_rectangle(&mut cone, wall);
    let plane = FaceId(crate::usize_to_u32(cone.faces().len()));
    let uses = &cone.loops()[cone.faces()[wall.index()].loops[0].index()].coedges;
    let rims = [uses[0].edge, uses[2].edge];
    let policy = BoundaryValidationPolicy::default();
    for (h, k, x, count) in [
        (-1.5, 0., [-4., 4.], 2),  // hyperbola
        (-1., -1., [-4., 4.], 2),  // parabola
        (-0.5, -2., [-4., 4.], 2), // ellipse
        (-1.5, 0., [1.8, 4.], 1),  // the plane removes one arc and clips the other
        (-3.5, 0., [-4., 4.], 0),  // finite section beyond the band
    ] {
        let body = join(cone.clone(), sloping_plate(h, k, x), None);
        let mut q = SectionContacts::prepare(&body, &policy, 20).unwrap();
        for pair in [[plane, wall], [wall, plane]] {
            let slot = usize::from(pair[0] != wall);
            let result = q.conical_section(pair).unwrap().unwrap();
            assert_eq!(result.spans.len(), count, "h={h} k={k} x={x:?}");
            for span in result.spans {
                for e in span.ends {
                    let u = e.parameter;
                    let point = result.support.point(u).unwrap();
                    let [flat, st] = result.support.parameters(u).unwrap();
                    let lift = |id: FaceId, uv| {
                        body.faces()[id.index()].surface.evaluate(uv).unwrap().point
                    };
                    assert!(exedra_math::norm(exedra_math::sub(point, lift(wall, st))) < 1e-10);
                    assert!(exedra_math::norm(exedra_math::sub(point, lift(plane, flat))) < 1e-10);
                    if let Some(SectionSite::Edge(id)) = e.sites[slot] {
                        assert!(rims.contains(&id));
                        assert!((point[1] - f64::from(id == rims[1])).abs() < 1e-10);
                    } else {
                        assert!(e.sites[1 - slot].is_some());
                        assert!((point[0] - x[0]).abs() < 1e-10);
                    }
                }
            }
            for i in 0..257 {
                let u = TAU * (f64::from(i) + 0.25) / 257.;
                let (s, c) = libm::sincos(u);
                let y = -(h + 2. * s) / (k + s);
                let xx = (2. + y) * c;
                let expected = (0.0..=1.).contains(&y) && (x[0]..=x[1]).contains(&xx);
                let inside = result.spans.iter().any(|span| {
                    let [a, b] = span.ends.map(|e| e.parameter);
                    (a..=b).contains(&u) || (a..=b).contains(&(u + TAU))
                });
                assert_eq!(inside, expected, "h={h} k={k} x={x:?} u={u}");
            }
            assert_eq!(
                q.classify(pair),
                Ok(if count == 0 {
                    Contact::Separated
                } else {
                    Contact::Crossing
                })
            );
        }
        assert_eq!(
            q.conical_section([wall, plane]).unwrap_err(),
            Error::WorkLimit
        );
    }
}

#[test]
fn a_circle_on_a_cone_stops_at_sector_sides_but_passes_through_a_seam() {
    use core::f64::consts::TAU;
    for sweep in [1.1, TAU] {
        let (mut cone, wall) = tapered_sector(sweep);
        trim_rectangle(&mut cone, wall);
        let plane = FaceId(crate::usize_to_u32(cone.faces().len() + 3));
        let body = join(cone, cube([-4., 0.5, -4.], 8.), None);
        let uses = &body.loops()[body.faces()[wall.index()].loops[0].index()].coedges;
        let mut q =
            SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 5).unwrap();
        let section = q.conical_section([wall, plane]).unwrap().unwrap();
        let [arc] = section.spans else {
            panic!("expected one arc")
        };
        for (end, angle, side) in [(arc.ends[0], 0., 3), (arc.ends[1], sweep, 1)] {
            assert!((end.parameter - angle).abs() < 1e-12);
            let site = (sweep < TAU).then_some(SectionSite::Edge(uses[side].edge));
            assert_eq!(end.sites, [site, None]);
        }
    }
}

#[test]
fn cone_sections_refuse_apex_and_grazing_cuts() {
    let (mut cone, wall) = tapered_sector(core::f64::consts::TAU);
    trim_rectangle(&mut cone, wall);
    let plane = FaceId(crate::usize_to_u32(cone.faces().len()));
    for h in [0., 1e-12, -2., -3.] {
        let body = join(cone.clone(), sloping_plate(h, 0., [-4., 4.]), None);
        let mut q =
            SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 10).unwrap();
        assert!(q.conical_section([wall, plane]).unwrap().is_none());
        assert_eq!(q.classify([wall, plane]), Ok(Contact::Unresolved));
    }
}

#[test]
fn the_plane_can_limit_both_ends_of_a_shared_arc() {
    let mut body = quarter_disk(libm::cos(core::f64::consts::FRAC_PI_2));
    let wall = FaceId(4);
    let cap = FaceId(0);
    let [a, b] = body.faces()[wall.index()].domain.u.bounds();
    for [lo, hi] in [
        [a - 0.5, b + 0.5],
        [a, a + core::f64::consts::TAU],
        [b - core::f64::consts::TAU, b],
    ] {
        let face = &mut body.parts.faces[wall.index()];
        face.domain.u = ParameterRange::new(lo, hi).unwrap();
        let edge = body.parts.loops[face.loops[0].index()].coedges[0].edge;
        let policy = BoundaryValidationPolicy::default();
        let mut q = SectionContacts::prepare(&body, &policy, 10).unwrap();
        for pair in [[cap, wall], [wall, cap]] {
            assert_eq!(q.classify(pair), Ok(Contact::SharedRim(edge)));
        }
    }
}

#[test]
fn neither_half_of_a_split_rim_proves_the_whole_contact() {
    use crate::body::{TrimCurve, VertexId};
    let mut body = quarter_disk(libm::cos(core::f64::consts::FRAC_PI_2));
    let parts = &mut body.parts;
    let wall = FaceId(4);
    let ring = parts.faces[wall.index()].loops[0];
    let edge = parts.loops[ring.index()].coedges[0].edge;
    let next = EdgeId(crate::usize_to_u32(parts.edges.len()));
    let vertex = VertexId(crate::usize_to_u32(parts.vertices.len()));
    let source = &parts.edges[edge.index()];
    let (curve, range) = source.regular().unwrap();
    let [a, b] = range.bounds();
    let mid = a.midpoint(b);
    parts.vertices.push(curve.evaluate(mid).unwrap().point);
    let first = Edge::new(
        curve.clone(),
        ParameterRange::new(a, mid).unwrap(),
        source.start,
        vertex,
        (),
    );
    let second = Edge::new(
        curve.clone(),
        ParameterRange::new(mid, b).unwrap(),
        vertex,
        source.end,
        (),
    );
    parts.edges[edge.index()] = first;
    parts.edges.push(second);
    for l in &mut parts.loops {
        if let Some(i) = l.coedges.iter().position(|co| co.edge == edge) {
            let reversed = l.coedges[i].reversed;
            l.coedges.insert(
                i + usize::from(!reversed),
                Coedge {
                    edge: next,
                    reversed,
                },
            );
        }
    }
    let curves = &mut parts
        .trims
        .iter_mut()
        .find(|r| r.loop_id == ring)
        .unwrap()
        .curves;
    let [start, middle, end] = [0., 0.5, 1.].map(|t| curves[0].evaluate(t).unwrap());
    curves[0] = TrimCurve::Line { start, end: middle };
    curves.insert(1, TrimCurve::Line { start: middle, end });
    let mut q = SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 12).unwrap();
    assert_eq!(q.classify([FaceId(0), wall]), Ok(Contact::Unresolved));
    assert_eq!(
        q.classify([FaceId(1), wall]),
        Ok(Contact::SharedRim(
            body.loops()[ring.index()].coedges[3].edge
        ))
    );
}

#[test]
fn a_diagonal_trim_can_clear_a_wall_inside_its_chart_box() {
    let cylinder = crate::body::trims::tests::split_seam_cylinder();
    let plane = FaceId(crate::usize_to_u32(cylinder.faces().len()));
    let wall = FaceId(0);
    let policy = BoundaryValidationPolicy::default();
    // The triangle is beyond x + y = d. Both ends of the diagonal
    // clear the cylinder of radius two even when its middle cuts it.
    let tangent = 2. * core::f64::consts::SQRT_2;
    for (d, expected) in [
        (3., Contact::Separated),
        (tangent + policy.max_gap, Contact::Unresolved),
        (2.5, Contact::Unresolved),
    ] {
        let mut plate = double_face(vec![[d, 0.], [d, d], [0., d]], vec![]);
        for f in &mut plate.parts.faces {
            let range = ParameterRange::new(0., d).unwrap();
            f.domain = ParameterDomain { u: range, v: range };
        }
        let body = join(cylinder.clone(), plate, None);
        let mut q = SectionContacts::prepare(&body, &policy, 15).unwrap();
        assert_eq!(q.classify([plane, wall]), Ok(expected));
        assert_eq!(q.classify([wall, plane]), Ok(expected));
        assert_eq!(q.classify([plane, wall]), Err(Error::WorkLimit));
        assert_eq!(q.remaining(), 3);
    }
}

#[test]
fn a_cylinder_and_cone_can_share_an_orbit_in_either_order() {
    use crate::revolve::Revolution;
    for (sweep, radius) in [(1.2, 3.), (core::f64::consts::TAU, 1.5)] {
        let ring = Loop::new(vec![
            Segment::line([2., 0.]),
            Segment::line([2., 1.]),
            Segment::line([radius, 2.]),
            Segment::line([1., 2.]),
            Segment::line([1., 0.]),
        ])
        .unwrap();
        let profile = Profile::new(ring, vec![], &ProfilePolicy::new(1e-9)).unwrap();
        let solid = Revolution::new(profile, Placement3::translate(100., 0., 0.), sweep).unwrap();
        let mut body = solid.body().clone().map_roles(|_| (), |_| ());
        let face = |test: fn(&Surface) -> bool| {
            FaceId(crate::usize_to_u32(
                body.faces().iter().position(|f| test(&f.surface)).unwrap(),
            ))
        };
        let cone = face(|s| matches!(s, Surface::Cone(_)));
        let cylinder = face(|s| matches!(s,Surface::Cylinder(c) if c.radius()==2.));
        trim_rectangle(&mut body, cone);
        trim_rectangle(&mut body, cylinder);
        let rim = body.loops()[body.faces()[cylinder.index()].loops[0].index()].coedges[2].edge;
        let policy = BoundaryValidationPolicy::default();
        let mut q = SectionContacts::prepare(&body, &policy, 2).unwrap();
        for pair in [[cone, cylinder], [cylinder, cone]] {
            assert_eq!(q.classify(pair), Ok(Contact::SharedRim(rim)));
        }
        if sweep < core::f64::consts::TAU {
            // The edge can no longer account for all permitted generators.
            body.parts.faces[cylinder.index()].domain.u =
                ParameterRange::new(0., sweep + 0.1).unwrap();
            let mut q = SectionContacts::prepare(&body, &policy, 1).unwrap();
            assert_eq!(q.classify([cylinder, cone]), Ok(Contact::Unresolved));
        }
    }
}

#[test]
fn an_annular_sector_can_exclude_the_opposite_generator() {
    // The same major sweep as the disk control above, but each radial
    // end face now stops before the axis. The other line is unreachable.
    let ring = Loop::new(vec![
        Segment::arc_centered([1., 0.], [0., 0.], true),
        Segment::line([2., 0.]),
        Segment::arc_centered([0., -2.], [0., 0.], false),
        Segment::line([0., -1.]),
    ])
    .unwrap();
    let profile = Profile::new(ring, vec![], &ProfilePolicy::new(1e-9)).unwrap();
    let mut body = Extrusion::new(profile, Placement3::IDENTITY, 5.)
        .unwrap()
        .body()
        .clone()
        .map_roles(|_| (), |_| ());
    let wall = FaceId(4);
    trim_rectangle(&mut body, wall);
    let mut q = SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 20).unwrap();
    let uses = &body.loops()[body.faces()[wall.index()].loops[0].index()].coedges;
    for (id, index) in [(FaceId(3), 3), (FaceId(5), 1)] {
        assert_eq!(
            q.classify([id, wall]),
            Ok(Contact::SharedEdge(uses[index].edge))
        );
    }
}

#[test]
fn a_bounded_shared_line_can_qualify_without_a_construction_span() {
    let policy = BoundaryValidationPolicy {
        max_gap: 1e-6,
        ..Default::default()
    };
    let pair = [FaceId(0), FaceId(2)];
    for (offset, proven) in [(0.25, true), (0.8, false)] {
        let mut body = explicit(cube([100., -2., 0.], 4.));
        let edge = body.loops()[body.faces()[2].loops[0].index()].coedges[0].edge;
        // Both trimmed planes move toward the cube interior. Each
        // still fits the edge, but the combined offset can exceed the gap.
        for (id, axis) in [(pair[0], 2), (pair[1], 0)] {
            let surface = &mut body.parts.faces[id.index()].surface;
            let mut frame = surface.frame();
            frame.rows[axis][3] += offset * policy.max_gap;
            *surface = Surface::plane(frame).unwrap();
        }
        let mut q = SectionContacts::prepare(&body, &policy, 27).unwrap();
        assert!(q.planar_section(pair).unwrap().is_none());
        let expected = if proven {
            Contact::SharedEdge(edge)
        } else {
            Contact::Unresolved
        };
        assert_eq!(q.classify(pair), Ok(expected));
        assert_eq!(q.classify([pair[1], pair[0]]), Ok(expected));
        assert_eq!(q.remaining(), 0);
    }
}

fn split_quad(body: &mut Body, cap: FaceId) -> [VertexId; 2] {
    let mut triangle = body.faces()[cap.index()].clone();
    let ring = triangle.loops[0];
    let second = body.parts.loops[ring.index()].coedges.split_off(2);
    let [a, b] = [second[0], body.loops()[ring.index()].coedges[0]]
        .map(|co| body.coedge_vertices(co).unwrap()[0]);
    let [p, q] = [a, b].map(|v| body.vertices()[v.index()]);
    let edge = EdgeId(crate::usize_to_u32(body.edges().len()));
    body.parts.edges.push(Edge::new(
        Curve::line(p, exedra_math::sub(q, p)).unwrap(),
        ParameterRange::UNIT,
        a,
        b,
        (),
    ));
    body.parts.loops[ring.index()].coedges.push(Coedge {
        edge,
        reversed: false,
    });
    triangle.loops[0] = LoopId(crate::usize_to_u32(body.loops().len()));
    let mut other = BoundaryLoop { coedges: second };
    other.coedges.push(Coedge {
        edge,
        reversed: true,
    });
    body.parts.loops.push(other);
    body.parts.faces.push(triangle);
    [a, b]
}

#[test]
fn a_diagonal_on_the_cap_leaves_two_sides_touching_at_one_vertex_each() {
    let mut body = cube([0.; 3], 2.);
    let cap = FaceId(1);
    let [a, b] = split_quad(&mut body, cap);
    for body in [explicit(body.clone()), body] {
        let mut q =
            SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 64).unwrap();
        let mut polygon = PolygonContacts::new(&body, 1000);
        let mut vertices = vec![];
        for side in (2..6).map(FaceId) {
            let expected = match polygon.classify([cap, side]).unwrap() {
                PolygonContact::SharedVertex(v) => {
                    vertices.push(v);
                    Contact::SharedVertex(v)
                }
                PolygonContact::SharedEdge(e) => Contact::SharedEdge(e),
                other => panic!("{other:?}"),
            };
            assert_eq!(q.classify([cap, side]), Ok(expected));
            assert_eq!(q.classify([side, cap]), Ok(expected));
        }
        assert_eq!(q.remaining(), 0);
        assert_eq!(vertices.len(), 2);
        assert!(vertices.contains(&a) && vertices.contains(&b));
    }
}

#[test]
fn a_cylindrical_sector_meets_only_one_corner_of_the_split_side() {
    let mut body = quarter_disk(libm::cos(core::f64::consts::FRAC_PI_2));
    let wall = FaceId(4);
    let side = FaceId(3);
    let other = FaceId(crate::usize_to_u32(body.faces().len()));
    let [a, b] = split_quad(&mut body, side);
    let ring = body.faces()[wall.index()].loops[0];
    let is_wall_vertex = |v| {
        body.loops()[ring.index()]
            .coedges
            .iter()
            .any(|co| body.coedge_vertices(*co).unwrap().contains(&v))
    };
    assert_ne!(is_wall_vertex(a), is_wall_vertex(b));
    let expected = Contact::SharedVertex(if is_wall_vertex(a) { a } else { b });
    let mut q = SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 16).unwrap();
    let mut point = None;
    for tri in [side, other] {
        let c = q.classify([tri, wall]).unwrap();
        if c == expected {
            assert!(point.replace(tri).is_none());
        } else {
            assert!(matches!(c, Contact::SharedEdge(_)));
        }
        assert_eq!(q.classify([wall, tri]), Ok(c));
    }
    let tri = point.unwrap();
    assert_eq!(q.remaining(), 0);
    assert_eq!(q.classify([tri, wall]), Err(Error::WorkLimit));
    // A fresh query starting in reverse order must agree with reuse.
    let mut other =
        SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 7).unwrap();
    assert_eq!(other.classify([wall, tri]), Ok(expected));
    assert_eq!(other.classify([tri, wall]), Err(Error::WorkLimit));
    assert_eq!(other.remaining(), 3);
}

#[test]
fn coplanar_triangles_can_clear_each_other_inside_the_same_chart() {
    let policy = BoundaryValidationPolicy::default();
    for (offset, expected) in [
        (0.25, Contact::Separated),
        (policy.max_gap, Contact::Unresolved),
        (0., Contact::Unresolved),
        (-0.25, Contact::Unresolved),
    ] {
        // Overlapping axis boxes. The only clearance is across x+y=2.
        let a = double_face(vec![[0., 0.], [2., 0.], [0., 2.]], vec![]);
        let b = double_face(vec![[offset, 2.], [2., offset], [2., 2.]], vec![]);
        let body = join(a, b, None);
        let mut query = SectionContacts::prepare(&body, &policy, 14).unwrap();
        let pair = [FaceId(0), FaceId(2)];
        assert_eq!(query.classify(pair), Ok(expected), "{offset}");
        assert_eq!(query.classify([pair[1], pair[0]]), Ok(expected));
        assert_eq!(query.remaining(), 0);
    }
}

#[test]
fn splitting_a_cap_along_a_bowed_curve_leaves_two_shared_vertices() {
    use crate::geometry::NurbsCurve;
    let mut body = cube([0.; 3], 4.);
    let mut strip = body.faces()[0].clone();
    let ring = strip.loops[0];
    let wall = body.faces()[2].loops[0];
    let rim = body.loops()[wall.index()].coedges[0].edge;
    let edge = body.edge(rim).unwrap();
    let [a, b] = [edge.start, edge.end];
    let [p, q] = [a, b].map(|v| body.vertices()[v.index()]);
    let curve = NurbsCurve::new(
        3,
        vec![0., 0., 0., 1., 1., 1.],
        vec![p, [1., 2., 0.], q],
        None,
    )
    .unwrap();
    let bow = EdgeId(crate::usize_to_u32(body.edges().len()));
    body.parts.edges.push(Edge::new(
        Curve::nurbs(curve).unwrap(),
        ParameterRange::UNIT,
        a,
        b,
        (),
    ));
    let co = body.parts.loops[ring.index()]
        .coedges
        .iter_mut()
        .find(|co| co.edge == rim)
        .unwrap();
    let straight = *co;
    co.edge = bow;
    strip.loops[0] = LoopId(crate::usize_to_u32(body.loops().len()));
    body.parts.loops.push(BoundaryLoop {
        coedges: vec![
            straight,
            Coedge {
                edge: bow,
                reversed: !straight.reversed,
            },
        ],
    });
    body.parts.faces.push(strip);
    let base = explicit(body);
    let policy = BoundaryValidationPolicy {
        max_gap: 1e-6,
        ..Default::default()
    };
    for fraction in [0., 0.01, 0.9] {
        let mut body = base.clone();
        let plane = &mut body.parts.faces[2].surface;
        let mut frame = plane.frame();
        frame.rows[0][3] += fraction * policy.max_gap;
        *plane = Surface::plane(frame).unwrap();
        let mut q = SectionContacts::prepare(&body, &policy, 128).unwrap();
        for pair in [[FaceId(0), FaceId(2)], [FaceId(2), FaceId(0)]] {
            let cut = q.planar_section(pair).unwrap();
            if fraction == 0. {
                let cut = cut.unwrap();
                assert_eq!(cut.spans.len(), 2);
                for id in [a, b] {
                    assert!(cut.spans.iter().any(|s| s.ends[0] == s.ends[1]
                        && s.ends[0].sites == [Some(SectionSite::Vertex(id)); 2]));
                }
            } else {
                assert!(cut.is_none());
            }
            let expected = if fraction < 0.9 {
                Contact::MultipleSharedVertices
            } else {
                Contact::Unresolved
            };
            assert_eq!(q.classify(pair), Ok(expected), "{fraction}");
        }
    }
}

#[test]
fn a_spherical_chart_includes_its_interior_and_both_poles() {
    let policy = BoundaryValidationPolicy::default();
    for (z, expected) in [
        (0., Contact::Unresolved),
        (-2., Contact::Unresolved),
        (2., Contact::Unresolved),
        (2. + policy.max_gap, Contact::Unresolved),
        (2.1, Contact::Separated),
        (-2.1, Contact::Separated),
    ] {
        let body = join(sphere_with_poles(), cube([-3., -3., z], 6.), None);
        let mut q = SectionContacts::prepare(&body, &policy, 2).unwrap();
        let [a, b] = [FaceId(0), FaceId(1)];
        assert_eq!(q.classify([a, b]), Ok(expected), "{z}");
        assert_eq!(q.classify([b, a]), Ok(expected));
        assert_eq!(q.remaining(), 0);
    }
}

fn spline_caps() -> (Body, [FaceId; 2]) {
    use crate::geometry::NurbsSurface;

    let mut body = cube([0.; 3], 2.);
    let mut caps = Vec::new();
    for (i, face) in body.parts.faces.iter_mut().enumerate() {
        if face.surface.frame().rows[2][2].abs() != 1. {
            continue;
        }
        let [u, v] = [face.domain.u, face.domain.v].map(|axis| axis.bounds());
        let knots = [u, v].map(|[a, b]| vec![a, a, b, b]);
        let mut points = Vec::new();
        for x in u {
            for y in v {
                points.push(face.surface.evaluate([x, y]).unwrap().point);
            }
        }
        face.surface = Surface::spline(NurbsSurface::new([2, 2], knots, points, None).unwrap());
        caps.push(FaceId(u32::try_from(i).unwrap()));
    }
    (body, caps.try_into().unwrap())
}

#[test]
fn opposite_spline_faces_charge_both_nets_even_on_a_cache_hit() {
    let (body, [a, b]) = spline_caps();
    let policy = BoundaryValidationPolicy::default();
    // Each cap has four controls and four boundary uses.
    let mut q = SectionContacts::prepare(&body, &policy, 50).unwrap();
    assert_eq!(q.classify([a, b]), Ok(Contact::Separated));
    assert_eq!(q.classify([b, a]), Ok(Contact::Separated));
    assert_eq!(q.remaining(), 16);
    assert_eq!(q.classify([a, b]), Err(Error::WorkLimit));
    assert_eq!(q.remaining(), 16);
}

#[test]
fn the_control_net_and_a_side_plane_meet_only_at_the_shared_edge() {
    let (body, caps) = spline_caps();
    let mut q = SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 512).unwrap();
    for cap in caps {
        for (i, face) in body.faces().iter().enumerate() {
            let side = FaceId(u32::try_from(i).unwrap());
            if caps.contains(&side) {
                continue;
            }
            let coedges = |f: &Face| &body.loops()[f.loops[0].index()].coedges;
            let shared = coedges(face)
                .iter()
                .find(|a| {
                    coedges(&body.faces()[cap.index()])
                        .iter()
                        .any(|b| b.edge == a.edge)
                })
                .unwrap();
            for pair in [[side, cap], [cap, side]] {
                assert_eq!(q.classify(pair), Ok(Contact::SharedEdge(shared.edge)));
            }
        }
    }
}

#[test]
fn a_curved_spline_side_keeps_its_edge_identity_against_a_plane() {
    use crate::geometry::{NurbsCurve, NurbsSurface};
    let mut body = cube([0.; 3], 2.);
    let cap = FaceId(0);
    let face = &body.faces()[cap.index()];
    let [u, v] = [face.domain.u, face.domain.v].map(|axis| axis.bounds());
    let mut points = Vec::new();
    for x in [u[0], u[0].midpoint(u[1]), u[1]] {
        for y in v {
            points.push(face.surface.evaluate([x, y]).unwrap().point);
        }
    }
    // Bow the middle control of the V-minimum side up the adjacent wall.
    // The opposite side of the cap stays straight.
    points[2][2] = 0.25;
    let i = body
        .edges()
        .iter()
        .position(|edge| {
            let [a, b] = [edge.start, edge.end].map(|id| body.vertices()[id.index()]);
            [a, b] == [points[0], points[4]] || [b, a] == [points[0], points[4]]
        })
        .unwrap();
    let id = EdgeId(crate::usize_to_u32(i));
    let edge = &mut body.parts.edges[i];
    let [a, b] = [edge.start, edge.end].map(|id| body.parts.vertices[id.index()]);
    let mid = points[2];
    let curve = |a, m, b| {
        let span = NurbsCurve::new(3, vec![0., 0., 0., 1., 1., 1.], vec![a, m, b], None).unwrap();
        Curve::nurbs(span).unwrap()
    };
    let (support, range) = edge.regular_mut().unwrap();
    *support = curve(a, mid, b);
    *range = ParameterRange::UNIT;
    let knots = [
        vec![u[0], u[0], u[0], u[1], u[1], u[1]],
        vec![v[0], v[0], v[1], v[1]],
    ];
    body.parts.faces[cap.index()].surface =
        Surface::spline(NurbsSurface::new([3, 2], knots, points, None).unwrap());
    let other = body
        .faces()
        .iter()
        .enumerate()
        .skip(1)
        .find(|(_, f)| {
            body.loops()[f.loops[0].index()]
                .coedges
                .iter()
                .any(|co| co.edge == id)
        })
        .unwrap()
        .0;
    let other = FaceId(crate::usize_to_u32(other));
    let mut q = SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 512).unwrap();
    for pair in [[cap, other], [other, cap]] {
        assert_eq!(q.classify(pair), Ok(Contact::SharedRim(id)));
    }

    // Split the exact same quadratic in half and start each loop at
    // the new vertex. Neither native edge alone covers the section.
    let left = exedra_math::lerp(a, mid, 0.5);
    let right = exedra_math::lerp(mid, b, 0.5);
    let split = exedra_math::lerp(left, right, 0.5);
    let vertex = VertexId(crate::usize_to_u32(body.parts.vertices.len()));
    body.parts.vertices.push(split);
    let tail = EdgeId(crate::usize_to_u32(body.parts.edges.len()));
    let edge = &mut body.parts.edges[i];
    let end = edge.end;
    edge.end = vertex;
    *edge.regular_mut().unwrap().0 = curve(a, left, split);
    body.parts.edges.push(Edge::new(
        curve(split, right, b),
        ParameterRange::UNIT,
        vertex,
        end,
        (),
    ));
    for f in [cap, other] {
        let l = body.parts.faces[f.index()].loops[0];
        let uses = &mut body.parts.loops[l.index()].coedges;
        let k = uses.iter().position(|c| c.edge == id).unwrap();
        let reversed = uses[k].reversed;
        uses.insert(
            k + usize::from(!reversed),
            Coedge {
                edge: tail,
                reversed,
            },
        );
        uses.rotate_left(k + 1);
    }
    let mut q = SectionContacts::prepare(&body, &BoundaryValidationPolicy::default(), 512).unwrap();
    for pair in [[cap, other], [other, cap]] {
        assert_eq!(q.classify(pair), Ok(Contact::SharedChain));
    }
}

#[test]
fn refinement_checks_the_interior_of_a_bowed_cap_and_charges_cache_hits() {
    use crate::geometry::NurbsSurface;

    // The center control contributes at most 1/4 to this biquadratic.
    // Even with identical straight outlines, the lower face can miss,
    // touch or cross the opposite face at z = 2.
    let policy = BoundaryValidationPolicy::default();
    for (height, result) in [
        (4., Contact::Separated),
        (8., Contact::Unresolved),
        (12., Contact::Unresolved),
    ] {
        let (mut body, [a, b]) = spline_caps();
        let face = &mut body.parts.faces[a.index()];
        let [u, v] = [face.domain.u, face.domain.v].map(|axis| axis.bounds());
        let knots = [u, v].map(|[x, y]| vec![x, x, x, y, y, y]);
        let sites = |[x, y]: [f64; 2]| [x, x.midpoint(y), y];
        let mut points = Vec::new();
        for x in sites(u) {
            for y in sites(v) {
                points.push(face.surface.evaluate([x, y]).unwrap().point);
            }
        }
        assert_eq!(points[4][2], 0.);
        points[4][2] = height;
        face.surface = Surface::spline(NurbsSurface::new([3, 3], knots, points, None).unwrap());
        let base = 1 + 8 + 9 + 4;
        let mut fast = SectionContacts::prepare(&body, &policy, base).unwrap();
        assert_eq!(fast.classify([a, b]), Ok(Contact::Unresolved));
        assert_eq!(fast.remaining(), 0);
        let cost = base + 1024;
        let mut q = SectionContacts::prepare_refined(&body, &policy, 3 * cost - 1).unwrap();
        assert_eq!(q.classify([b, a]), Ok(result));
        assert_eq!(q.classify([a, b]), Ok(result));
        assert_eq!(q.remaining(), cost - 1);
        assert_eq!(q.classify([b, a]), Err(Error::WorkLimit));
        assert_eq!(q.remaining(), 1023);
        let mut short = SectionContacts::prepare_refined(&body, &policy, cost - 1).unwrap();
        assert_eq!(short.classify([a, b]), Err(Error::WorkLimit));
        assert_eq!(short.remaining(), q.remaining());
    }
}

#[test]
fn refinement_confines_a_major_sector_to_each_shared_generator() {
    // Both generators of the supporting plane occur on the cylindrical
    // chart. Only one is on the finite radial wall.
    let body = disk_sector([0., -1.]);
    let policy = BoundaryValidationPolicy {
        max_gap: 0.02,
        ..Default::default()
    };
    let wall = FaceId(4);
    let ring = &body.loops()[body.faces()[wall.index()].loops[0].index()].coedges;
    let mut fast = SectionContacts::prepare(&body, &policy, 100).unwrap();
    let mut q = SectionContacts::prepare_refined(&body, &policy, 40_000).unwrap();
    for side in [FaceId(2), FaceId(3)] {
        let edges = &body.loops()[body.faces()[side.index()].loops[0].index()].coedges;
        let shared = ring
            .iter()
            .find(|c| edges.iter().any(|d| c.edge == d.edge))
            .unwrap()
            .edge;
        assert_eq!(fast.classify([side, wall]), Ok(Contact::Unresolved));
        for pair in [[side, wall], [wall, side]] {
            assert_eq!(q.classify(pair), Ok(Contact::SharedEdge(shared)));
        }
    }
}
