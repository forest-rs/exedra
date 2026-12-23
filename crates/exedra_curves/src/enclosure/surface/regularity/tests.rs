// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{EnclosureScratch, Error, NurbsSurface, SurfaceRegularity, SurfaceRegularity::*};
use alloc::{vec, vec::Vec};

fn check(net: &NurbsSurface) -> SurfaceRegularity {
    net.regularity(&mut EnclosureScratch::new(8).unwrap(), || true)
        .unwrap()
}
const FLAT: SurfaceRegularity = Regular {
    collapsed: [[false; 2]; 2],
};

#[test]
fn a_fold_can_hide_behind_an_unchanged_perimeter() {
    let make = |center| {
        let mut points: Vec<_> = (0..5)
            .flat_map(|u| (0..5).map(move |v| [u as f64 / 4., v as f64 / 4., 0.]))
            .collect();
        points[12][0] = center;
        NurbsSurface::new(
            [5, 5],
            core::array::from_fn(|_| vec![0., 0., 0., 0., 0., 1., 1., 1., 1., 1.]),
            points,
            None,
        )
        .unwrap()
    };
    let flat = make(0.5);
    let fold = make(4.);
    for t in [0., 1.] {
        assert_eq!(flat.iso_u(t), fold.iso_u(t));
        assert_eq!(flat.iso_v(t), fold.iso_v(t));
    }
    // The V coordinate is v. The planar Jacobian is dx/du.
    for u in [0., 0.5, 1.] {
        assert!(fold.evaluation([u, 0.5]).unwrap().du[0] > 0.);
    }
    assert!(fold.evaluation([0.75, 0.5]).unwrap().du[0] < 0.);
    assert_eq!(check(&flat), FLAT);
    assert!(matches!(check(&fold), Unresolved { .. }));
}

fn strip(xs: &[f64], u: Vec<f64>) -> NurbsSurface {
    NurbsSurface::new(
        [2, 2],
        [u, vec![0., 0., 1., 1.]],
        xs.iter()
            .flat_map(|&x| [[x, 0., 0.], [x, 1., 0.]])
            .collect(),
        None,
    )
    .unwrap()
}

#[test]
fn a_regular_span_can_fold_back_over_its_neighbor() {
    let knots = vec![0., 0., 0.25, 1., 1.];
    assert_eq!(check(&strip(&[0., 2., 3.], knots.clone())), FLAT);
    let folded = strip(&[0., 2., 1.], knots);
    let Unresolved { range } = check(&folded) else {
        panic!("missed reversal at the join")
    };
    assert_eq!(range[0][0], 0.25);
    let jump = strip(&[0., 1., 2., 3.], vec![0., 0., 0.25, 0.25, 1., 1.]);
    assert_eq!(
        jump.regularity(&mut EnclosureScratch::new(2).unwrap(), || true),
        Err(Error::InvalidInput)
    );
}

#[test]
fn cancel_only_an_exact_pole_and_still_check_the_neighboring_interior() {
    let make = |last| {
        NurbsSurface::new(
            [2, 2],
            [vec![0., 0., 1., 1.], vec![0., 0., 1., 1.]],
            vec![[0., 0., 0.], [0., 1., 0.], [1., 0., 0.], last],
            Some(vec![1., 2., 3., 4.]),
        )
        .unwrap()
    };
    assert_eq!(
        check(&make([0., 1., 0.])),
        Regular {
            collapsed: [[false, false], [false, true]]
        }
    );
    assert!(matches!(check(&make([-1e-11, 1., 0.])), Unresolved { .. }));
    let line = strip(&[0., 0.], vec![0., 0., 1., 1.]);
    assert!(matches!(check(&line), Unresolved { .. }));
}

#[test]
fn both_axes_and_both_ends_support_poles() {
    for axis in 0..2 {
        for end in 0..2 {
            let points = (0_usize..4)
                .map(|i| {
                    let uv = [i / 2, i % 2];
                    let x = uv[axis].abs_diff(end) as f64;
                    [x, uv[1 - axis] as f64 * x, 0.]
                })
                .collect();
            let s = NurbsSurface::new(
                [2; 2],
                core::array::from_fn(|_| vec![0., 0., 1., 1.]),
                points,
                None,
            )
            .unwrap();
            let mut collapsed = [[false; 2]; 2];
            collapsed[axis][end] = true;
            assert_eq!(check(&s), Regular { collapsed });
        }
    }
}

#[test]
fn translated_rational_net_with_nonuniform_knots_and_reusable_scratch() {
    let net = NurbsSurface::new(
        [3, 2],
        [
            vec![-1., 0., 0., 0.25, 0.5, 0.5, 1., 1., 1.],
            vec![3., 3., 7., 7.],
        ],
        (0..6)
            .flat_map(|i| [0., 1.].map(|y| [1e12 + i as f64 / 512., -1e12 + y, 0.]))
            .collect(),
        Some(vec![1., 2., 1., 1., 2., 1., 1., 2., 1., 1., 2., 1.]),
    )
    .unwrap();
    let mut scratch = EnclosureScratch::new(3).unwrap();
    let mut work = 0;
    assert_eq!(
        net.regularity(&mut scratch, || {
            work += 1;
            true
        }),
        Ok(FLAT)
    );
    let mut remaining = work;
    assert_eq!(
        net.regularity(&mut scratch, || {
            remaining -= 1;
            remaining > 0
        }),
        Err(Error::WorkLimit)
    );
    assert_eq!(
        net.regularity(&mut EnclosureScratch::new(2).unwrap(), || true),
        Err(Error::Capacity)
    );
    assert_eq!(net.regularity(&mut scratch, || true), Ok(FLAT));
}

#[test]
fn check_the_left_limit_at_a_repeated_quadratic_knot_in_either_axis() {
    for axis in 0..2 {
        let mut knots = [
            vec![0., 0., 0., 0.75, 0.75, 1., 1., 1.],
            vec![0., 0., 1., 1.],
        ];
        let mut orders = [3, 2];
        knots.swap(0, axis);
        orders.swap(0, axis);
        let points = (0..10)
            .map(|i| {
                let (j, k) = if axis == 0 {
                    (i / 2, i % 2)
                } else {
                    (i % 5, i / 5)
                };
                [[0., 1., 2., 1., 0.][j], k as f64, 0.]
            })
            .collect();
        let s = NurbsSurface::new(orders, knots, points, Some(vec![1.; 10])).unwrap();
        let Unresolved { range } = check(&s) else {
            panic!("missed quadratic reversal")
        };
        assert_eq!(range[axis][0], 0.75);
    }
}
