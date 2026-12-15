// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

/// Visit one input at a time, outside the measured interval.
pub(super) fn cases(count: u32, mut visit: impl FnMut(&str, &[[f32; 3]], f32)) {
    let mut points: Vec<_> = (0..count)
        .map(|i| [(i % 512) as f32, (i / 512) as f32, 0.0])
        .collect();
    visit("sheet", &points, 0.01);
    visit("exact", &points, 0.0);

    // Overlapping search neighborhoods, with an outlier far beyond the grid.
    for point in &mut points {
        *point = point.map(|v| v * 0.75);
    }
    if let Some(last) = points.last_mut() {
        last[0] = 1.0e30;
    }
    visit("clustered", &points, 1.0);

    for (i, point) in points.iter_mut().enumerate() {
        *point = [(i % 32) as f32, (i / 32 % 32) as f32, 0.0];
    }
    visit("repeated", &points, 0.01);
}
