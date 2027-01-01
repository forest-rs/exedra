// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Filled-region arrangement wind tunnel with geometry identity checked first.

use exedra_curves::profile::{
    Curve, Loop, Profile, ProfilePolicy, RegionOp, RegionPolicy, RegionResult, Segment,
};
use std::{hint::black_box, time::Instant};

const POLICY: RegionPolicy = RegionPolicy::new(ProfilePolicy::new(1e-8));

fn rectangle(x: f64, y: f64) -> Profile {
    Profile::new(
        Loop::new(vec![
            Segment::line([x, -y]),
            Segment::line([x, y]),
            Segment::line([-x, y]),
            Segment::line([-x, -y]),
        ])
        .unwrap(),
        vec![],
        &POLICY.profile,
    )
    .unwrap()
}

fn radial(count: u32, offset: f64, phase: f64) -> Profile {
    let segments = (0..count)
        .map(|i| {
            let angle = std::f64::consts::TAU * f64::from(i) / f64::from(count);
            let radius = 12.0 + 1.5 * (6.0 * angle + phase).sin();
            Segment::line([offset + radius * angle.cos(), radius * angle.sin()])
        })
        .collect();
    Profile::new(Loop::new(segments).unwrap(), vec![], &POLICY.profile).unwrap()
}

fn signature(result: &RegionResult) -> u64 {
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    let mut add = |value: u64| {
        hash = (hash ^ value).wrapping_mul(0x0000_0100_0000_01b3);
    };
    for profile in &result.profiles {
        for loop_ in std::iter::once(profile.outer()).chain(profile.holes()) {
            add(loop_.segments().len() as u64);
            for segment in loop_.segments() {
                for coordinate in segment.to {
                    add(coordinate.to_bits());
                }
                add(match &segment.curve {
                    Curve::Line => 0,
                    Curve::Arc { bulge } => bulge.to_bits(),
                    Curve::ArcCenter { center, clockwise } => {
                        center[0].to_bits()
                            ^ center[1].to_bits().rotate_left(19)
                            ^ u64::from(*clockwise)
                    }
                    // Region results keep lines and arcs only.
                    Curve::Bezier(_) => u64::MAX,
                });
                add(segment.tag.map_or(u64::MAX, |tag| u64::from(tag.0)));
            }
        }
    }
    hash
}

fn run(name: &str, left: &Profile, right: &Profile, iterations: u32) {
    let first = left.combine(right, RegionOp::Union, &POLICY).unwrap();
    let repeat = left.combine(right, RegionOp::Union, &POLICY).unwrap();
    assert_eq!(
        first, repeat,
        "geometry and correspondence must be deterministic before timing"
    );
    let signature = signature(&first);
    for _ in 0..4 {
        black_box(left.combine(right, RegionOp::Union, &POLICY).unwrap());
    }
    let mut samples = Vec::with_capacity(7);
    for _ in 0..7 {
        let start = Instant::now();
        for _ in 0..iterations {
            black_box(left.combine(right, RegionOp::Union, &POLICY).unwrap());
        }
        samples.push(start.elapsed().as_secs_f64() * 1e6 / f64::from(iterations));
    }
    samples.sort_by(f64::total_cmp);
    println!(
        "scenario={name} segments={} events={} fragments={} classifications={} output_segments={} signature={signature:016x} median_us={:.3} iterations={iterations}",
        left.outer().segments().len() + right.outer().segments().len(),
        first.report.events,
        first.report.fragments,
        first.report.classification_tests,
        first.report.retained_segments,
        samples[3]
    );
}

fn ordered_slots(count: u32, iterations: u32) {
    let stock = rectangle(52., 24.);
    let tools: Vec<_> = (0..count)
        .map(|i| {
            let x = 6. * f64::from(i % 16) - 45.;
            let y = 5. * f64::from(i / 16) - 17.5;
            Profile::new(
                Loop::new(vec![
                    Segment::line([x + 1., y - 1.]),
                    Segment::arc([x + 1., y + 1.], 1.),
                    Segment::line([x - 1., y + 1.]),
                    Segment::arc([x - 1., y - 1.], 1.),
                ])
                .unwrap(),
                vec![],
                &POLICY.profile,
            )
            .unwrap()
        })
        .collect();

    let cut = |seen: &mut dyn FnMut(usize, &RegionResult)| {
        let mut part = stock.clone();
        for (i, tool) in tools.iter().enumerate() {
            let result = part.combine(tool, RegionOp::Difference, &POLICY).unwrap();
            seen(i, &result);
            part = result.into_single().unwrap();
        }
        part
    };
    let mut expected = Vec::new();
    let finished = cut(&mut |i, result| {
        assert_eq!(
            result.profiles[0].holes().len(),
            i + 1,
            "each slot must add one hole"
        );
        expected.push(result.clone());
    });
    let area = stock.area() - f64::from(count) * (4. + std::f64::consts::PI);
    assert!(
        (finished.area() - area).abs() < 1e-8,
        "slot cuts must remove the analytic area"
    );
    cut(&mut |i, result| {
        assert_eq!(
            *result, expected[i],
            "cut {i} changed geometry or correspondence"
        );
    });
    let signature = signature(expected.last().unwrap());
    drop(expected);
    let mut samples = [0.; 7];
    for sample in &mut samples {
        let start = Instant::now();
        for _ in 0..iterations {
            black_box(cut(&mut |_, _| {}));
        }
        *sample = start.elapsed().as_secs_f64() * 1e3 / f64::from(iterations);
    }
    samples.sort_by(f64::total_cmp);
    println!(
        "scenario=ordered_slots cuts={count} signature={signature:016x} median_ms={:.3} iterations={iterations}",
        samples[3]
    );
}

fn main() {
    let multiplier = std::env::args().nth(1).map_or(1, |v| {
        v.parse::<u32>().expect("positive repetition multiplier")
    });
    assert!(multiplier > 0, "repetition multiplier must be positive");
    run(
        "cross",
        &rectangle(20.0, 5.0),
        &rectangle(5.0, 20.0),
        200 * multiplier,
    );
    for (count, iterations) in [(48, 30), (192, 5), (384, 2)] {
        run(
            &format!("radial_{count}"),
            &radial(count, 0.0, 0.0),
            &radial(count, 0.35, 1.0),
            iterations * multiplier,
        );
    }
    for count in [1, 4, 16, 64, 128] {
        ordered_slots(count, multiplier);
    }
}
