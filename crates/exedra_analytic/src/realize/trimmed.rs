// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Explicit chart polygons and conforming, boundary-preserving refinement.

mod rectangle;
mod spline;
pub(super) use spline::Plan as SplinePlan;

use super::{
    Body, Chains, FaceId, RealizationError, RealizationPolicy, VertexSource, distance, emit,
    placement_roundoff,
};
use crate::body::{Face, Sense};
use crate::geometry::Surface;
use alloc::vec::Vec;
use exedra_math::{Placement3, cross, dot, narrow, sub};
use exedra_triangulate::{PolygonInput, TriParams, triangulate_preserving_boundary};

#[derive(Default)]
pub(super) struct Work {
    spline_proof_work: u32,
    pub batches: usize,
    pub triangle_tests: usize,
    pub vertices: usize,
    pub normal_scratch_bytes: usize,
}

pub(super) struct TriangleNormals {
    pub triangle: u32,
    pub normals: [[f32; 3]; 3],
}

/// Uniform bounds on the norms of `S_uu`, `S_uv`, `S_vv` throughout a face domain.
fn hessian<F>(face: &Face<F>) -> [f64; 3] {
    let bound = match &face.surface {
        Surface::Plane(_) => [0.0; 3],
        Surface::Cylinder(c) => [c.radius(), 0.0, 0.0],
        Surface::Cone(c) => [
            face.domain
                .v
                .bounds()
                .into_iter()
                .filter_map(|v| c.radius_at(v))
                .fold(0.0, f64::max),
            c.slope().abs(),
            0.0,
        ],
        Surface::Sphere(s) => [s.radius(); 3],
        Surface::Torus(t) => [
            t.major_radius() + t.minor_radius(),
            t.minor_radius(),
            t.minor_radius(),
        ],
        Surface::Spline(_) => [f64::INFINITY; 3],
        Surface::Ruled(r) => {
            let [a, b] = r.curves();
            [
                a.second_bound().max(b.second_bound()),
                a.speed() + b.speed(),
                0.0,
            ]
        }
    };
    bound.map(|v| {
        if v == 0.0 {
            0.0
        } else {
            (v * (1.0 + 16.0 * crate::geometry::FRAME_TOLERANCE)).next_up()
        }
    })
}

fn deviation(points: &[[f64; 2]], triangle: [u32; 3], h: [f64; 3]) -> f64 {
    let p = triangle.map(|i| points[i as usize]);
    let width: [f64; 2] = core::array::from_fn(|axis| {
        p.iter().map(|v| v[axis]).fold(f64::NEG_INFINITY, f64::max)
            - p.iter().map(|v| v[axis]).fold(f64::INFINITY, f64::min)
    });
    // Taylor's remainder at any point of the parameter triangle, followed by
    // barycentric interpolation. The affine terms cancel. The weighted
    // squared offsets are variances, each at most width²/4. Cauchy-Schwarz
    // gives width_u * width_v / 4 for the mixed absolute product.
    let error = 0.125
        * (h[0] * width[0] * width[0]
            + 2.0 * h[1] * width[0] * width[1]
            + h[2] * width[1] * width[1]);
    if error == 0.0 { 0.0 } else { error.next_up() }
}

// Inspect whole oriented trims, including the join across the loop origin.
// The angular correspondence requires identical limits at every
// height. Even small gaps accepted by body validation disqualify it.
fn rectangular_chart<F, E>(body: &Body<F, E>, face: &Face<F>) -> bool {
    let [ring] = face.loops.as_slice() else {
        return false;
    };
    let uses = &body.boundary_loop(*ring).expect("validated loop").coedges;
    let Some(trims) = body.trims().iter().find(|t| t.loop_id == *ring) else {
        return false;
    };
    let mut previous = None;
    let mut turns = 0;
    for (coedge, curve) in uses.iter().zip(&trims.curves).cycle().take(uses.len() + 1) {
        let Some([start, end]) = curve.straight_endpoints() else {
            return false;
        };
        let (a, b) = if coedge.reversed {
            (end, start)
        } else {
            (start, end)
        };
        if let Surface::Cone(cone) = &face.surface
            && (!face.domain.v.contains(a[1]) || cone.radius_at(a[1]).is_none())
        {
            return false;
        }
        if matches!(face.surface, Surface::Sphere(_)) && a[1].abs() >= core::f64::consts::FRAC_PI_2
        {
            return false;
        }
        let axis = usize::from(a[0] == b[0]);
        if a[axis] == b[axis] || a[1 - axis] != b[1 - axis] {
            return false;
        }
        let increasing = a[axis] < b[axis];
        if let Some((last, direction, forward)) = previous {
            if last != a || (direction == axis && forward != increasing) {
                return false;
            }
            turns += usize::from(direction != axis);
        }
        previous = Some((b, axis, increasing));
    }
    turns == 4
}

#[expect(
    clippy::cast_possible_truncation,
    reason = "finite positive segment counts are checked against the u32 policy limit before conversion"
)]
pub(super) fn prepare_counts<F, E>(
    body: &Body<F, E>,
    patches: &[super::Patch],
    counts: &mut [u32],
    policy: &RealizationPolicy,
    splines: &mut [SplinePlan],
) -> Result<(), RealizationError> {
    let mut splines = splines.iter_mut();
    let mut turn_pair_tests = 0;
    for (i, patch) in patches.iter().enumerate() {
        if !matches!(patch, super::Patch::Trimmed) {
            continue;
        }
        let id = FaceId(crate::usize_to_u32(i));
        let face = &body.faces()[i];
        if let Surface::Spline(net) = &face.surface {
            spline::prepare(
                net,
                id,
                splines.next().expect("validated spline"),
                counts,
                policy,
            )?;
            continue;
        }
        if [face.domain.u, face.domain.v]
            .into_iter()
            .zip(face.surface.periods())
            .any(|(range, period)| {
                period.is_some_and(|p| range.span() > p * (1.0 + 64.0 * f64::EPSILON))
            })
            && !crate::validation::separate_turns(body, id, &mut turn_pair_tests)
        {
            return Err(RealizationError::UnsupportedSurfaceTrim { face: id });
        }
        let h = hessian(face);
        // A boundary interval with metric <= tolerance consumes at
        // most tolerance/8 in deviation(), half the refinement target.
        // Cones, spheres and tori restore interior diagonals after each split. Oversampling
        // the fixed boundary forces slivers that propagate into the cover.
        let factor = match face.surface {
            Surface::Cone(_) | Surface::Torus(_) | Surface::Sphere(_) => 1.,
            Surface::Cylinder(_) if rectangular_chart(body, face) => 1.,
            // A cylinder is affine in height. Walking two separated
            // monotone rims spans at most one angular step per triangle.
            Surface::Cylinder(_) if crate::validation::separated_cylinder_rims(body, id) => 1.,
            _ => 16.,
        };
        for &loop_id in &face.loops {
            for (j, coedge) in body
                .boundary_loop(loop_id)
                .expect("validated loop")
                .coedges
                .iter()
                .enumerate()
            {
                let d = body
                    .trim_curve(loop_id, j)
                    .expect("explicit trim")
                    .derivative_bounds();
                let metric = h[0] * d[0] * d[0] + 2.0 * h[1] * d[0] * d[1] + h[2] * d[1] * d[1];
                let required = libm::ceil(libm::sqrt(factor * metric / policy.tolerance)).max(1.0);
                if !required.is_finite() || required > f64::from(policy.max_edge_segments) {
                    return Err(RealizationError::SurfaceSampling {
                        face: id,
                        intervals: [
                            if required > f64::from(u32::MAX) {
                                u32::MAX
                            } else {
                                required as u32
                            },
                            0,
                        ],
                        maximum: policy.max_edge_segments,
                    });
                }
                counts[coedge.edge.index()] = counts[coedge.edge.index()].max(required as u32);
            }
        }
    }
    Ok(())
}

struct ChartMetric {
    scale: f64,
    points: Vec<[f64; 2]>,
}

impl ChartMetric {
    fn new(radius: f64, meridian: f64) -> Self {
        // Binary scaling preserves the signs of all chart orientations.
        let ratio = radius / meridian;
        let scale = if ratio.is_normal() {
            libm::scalbn(1., libm::frexp(ratio).1 - 1)
        } else {
            1.
        };
        Self {
            scale,
            points: Vec::new(),
        }
    }

    fn update(
        &mut self,
        points: &[[f64; 2]],
        face: FaceId,
    ) -> Result<&[[f64; 2]], RealizationError> {
        self.points.reserve(points.len() - self.points.len());
        for &[u, v] in &points[self.points.len()..] {
            let x = u * self.scale;
            if x / self.scale != u || !x.is_finite() {
                return Err(RealizationError::UnsupportedSurfaceTrim { face });
            }
            self.points.push([x, v]);
        }
        Ok(&self.points)
    }
}

fn edge(a: u32, b: u32) -> (u32, u32) {
    (a.min(b), a.max(b))
}

// All covers preserve the original ring edges. The outer loop and
// holes occupy consecutive ranges in the chart, followed by interior
// samples. Use chart indices here so seam copies remain distinct.
fn boundary_edge((a, b): (u32, u32), boundary: usize, holes: &[core::ops::Range<usize>]) -> bool {
    let (a, b) = (a as usize, b as usize);
    if b >= boundary {
        return false;
    }
    let ring = holes.partition_point(|hole| hole.start <= a);
    let start = if ring == 0 { 0 } else { holes[ring - 1].start };
    let end = holes.get(ring).map_or(boundary, |hole| hole.start);
    b < end && (b == a + 1 || (a == start && b + 1 == end))
}

fn uv_average(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    core::array::from_fn(|i| 0.5 * a[i] + 0.5 * b[i])
}

// Walk two rims in increasing U to avoid diagonals across a long arc.
// For a periodic cylinder require the same two vertices at both copies
// of the seam. A verified cone rectangle can also have distinct sides.
fn angular_strip(points: &[[f64; 2]], seam: Option<&[u32]>) -> Option<Vec<[u32; 3]>> {
    use exedra_math::predicates::{Orientation, orient2d};
    let n = points.len();
    if n < 6 || n > u32::MAX as usize {
        return None;
    }
    let next = |i: usize| if i + 1 == n { 0 } else { i + 1 };
    let prev = |i: usize| if i == 0 { n - 1 } else { i - 1 };
    let u = |i: usize| points[i][0];
    let mut sides =
        (0..n).filter(|&i| (u(i) - u(next(i))).abs() <= 256. * f64::EPSILON * u(i).abs().max(1.));
    let (mut left, mut right) = (sides.next()?, sides.next()?);
    if sides.next().is_some() {
        return None;
    }
    if u(left) > u(right) {
        core::mem::swap(&mut left, &mut right);
    }
    if seam.is_some_and(|vertices| {
        vertices[left] != vertices[next(right)] || vertices[right] != vertices[next(left)]
    }) || points[left][1] <= points[next(left)][1]
        || points[right][1] >= points[next(right)][1]
    {
        return None;
    }
    let (mut low, mut high) = (next(left), left);
    let mut cover = Vec::with_capacity(n - 2);
    for _ in 0..n - 2 {
        let (a, b) = (next(low), prev(high));
        let triangle = if high == next(right) || (low != right && u(a) <= u(b)) {
            if low == right || u(a) <= u(low) {
                return None;
            }
            let t = [low, a, high];
            low = a;
            t
        } else {
            if u(b) <= u(high) {
                return None;
            }
            let t = [low, b, high];
            high = b;
            t
        };
        let [a, b, c] = triangle.map(|i| points[i]);
        if orient2d(a, b, c) != Orientation::Ccw {
            return None;
        }
        cover.push(triangle.map(crate::usize_to_u32));
    }
    (low == right && high == next(right)).then_some(cover)
}

pub(super) fn emit_face<F, E>(
    body: &Body<F, E>,
    id: FaceId,
    placement: Placement3,
    policy: &RealizationPolicy,
    chains: &Chains,
    emitted: &mut Vec<[f32; 3]>,
    sources: &mut Vec<VertexSource>,
    displacement: &mut f64,
    region: u32,
    triangles: &mut Vec<[u32; 3]>,
    regions: &mut Vec<u32>,
    faces: &mut Vec<FaceId>,
    normals: &mut Vec<TriangleNormals>,
    work: &mut Work,
    plan: Option<&SplinePlan>,
) -> Result<f64, RealizationError> {
    let face = &body.faces()[id.index()];
    let initial_vertices = emitted.len();
    // The triangulator numbers the outer ring followed by each hole.
    // Emit directly in that order and reuse the buffers for refinement.
    let coedges = |loop_id| &body.boundary_loop(loop_id).expect("validated loop").coedges;
    let boundary = face
        .loops
        .iter()
        .flat_map(|&ring| coedges(ring))
        .map(|edge| chains.get(edge.edge).len() - 1)
        .fold(0_usize, usize::saturating_add);
    super::check_table_capacity::<[f64; 2]>("face parameters", boundary)?;
    let mut points = Vec::with_capacity(boundary);
    let mut indices = Vec::with_capacity(boundary);
    let mut holes = Vec::with_capacity(face.loops.len() - 1);
    let mut spline = if let Surface::Spline(net) = &face.surface {
        Some(spline::Chart::new(
            body,
            id,
            net,
            plan.expect("validated spline"),
            chains,
            &mut points,
            &mut indices,
            &mut holes,
        )?)
    } else {
        for &loop_id in &face.loops {
            let start = points.len();
            for (occurrence, coedge) in coedges(loop_id).iter().enumerate() {
                let chain = chains.get(coedge.edge);
                let trim = body
                    .trim_curve(loop_id, occurrence)
                    .expect("complete explicit trims");
                for k in 0..chain.len() - 1 {
                    let j = if coedge.reversed {
                        chain.len() - 1 - k
                    } else {
                        k
                    };
                    let uv = trim
                        .evaluate(j as f64 / (chain.len() - 1) as f64)
                        .ok_or(RealizationError::UnsupportedSurfaceTrim { face: id })?;
                    points.push(uv);
                    indices.push(chain[j]);
                }
            }
            // The triangulator always consumes forward-chart CCW outers/CW holes.
            if face.sense == Sense::Reverse {
                points[start..].reverse();
                indices[start..].reverse();
            }
            if start > 0 {
                holes.push(start..points.len());
            }
        }
        None
    };
    let rectangle = matches!(
        face.surface,
        Surface::Cone(_) | Surface::Torus(_) | Surface::Sphere(_)
    ) && rectangular_chart(body, face);
    let strip = if rectangle && matches!(face.surface, Surface::Cone(_)) {
        angular_strip(&points, None)
    } else if matches!(face.surface, Surface::Cylinder(_)) && holes.is_empty() {
        angular_strip(&points, Some(&indices))
    } else {
        None
    };
    let mut h = spline.as_ref().map_or_else(|| hessian(face), |s| s.spacing);
    if rectangle {
        // At fixed interpolated v, weight the angle by the vertex radii:
        // w_i = lambda_i * r_i / sum(lambda_j * r_j). Interpolating the
        // radial unit vector then costs at most r_max * width_u² / 8.
        // The remaining error is linear interpolation of (radius, height)
        // along the profile: zero on a cone, r_minor * width_v² / 8 on
        // a ring torus, or R * width_v² / 8 on a sphere without poles.
        // There is no mixed term. This map is continuous
        // across shared edges and fixes both angular endpoints at each v,
        // so every horizontal slice still covers the entire interval.
        h[1] = 0.;
    }
    // Match the physical scales of the two axes for diagonal choices
    // only. The torus major radius sets the mean azimuth scale. Keep
    // native parameters for evaluation and all error bounds.
    let mut metric = match &face.surface {
        Surface::Cone(c) if !rectangle => Some(ChartMetric::new(h[0], libm::hypot(1., c.slope()))),
        Surface::Torus(t) if !rectangle => {
            Some(ChartMetric::new(t.major_radius(), t.minor_radius()))
        }
        _ => None,
    };
    let layout = if let Some(s) = &spline {
        s.layout
    } else if holes.is_empty()
        && (matches!(face.surface, Surface::Torus(_))
            || (rectangle && matches!(face.surface, Surface::Sphere(_))))
    {
        rectangle::corners(&points)
    } else {
        None
    };
    let mut cover = if let Some(layout) = layout {
        rectangle::fill(
            &mut points,
            layout,
            h,
            policy,
            id,
            emitted.len(),
            |uv, points| {
                push_point(
                    body,
                    id,
                    uv,
                    placement,
                    policy,
                    emitted,
                    sources,
                    displacement,
                    points,
                    &mut indices,
                    spline.as_mut().map(|s| &mut s.xyz),
                )
            },
        )?
    } else if let Some(triangles) = strip {
        triangles
    } else {
        let points = match &mut metric {
            Some(metric) => metric.update(&points, id)?,
            None => points.as_slice(),
        };
        let outer = &points[..holes.first().map_or(points.len(), |range| range.start)];
        let holes: Vec<_> = holes.iter().map(|r| &points[r.clone()]).collect();
        triangulate_preserving_boundary(
            &PolygonInput {
                outer,
                holes: &holes,
            },
            &TriParams::constrained_delaunay(),
        )
        .map_err(|error| RealizationError::Arrangement { face: id, error })?
        .triangles
    };
    let target = policy.tolerance * 0.25;
    // All chart boundary samples stay authoritative. Only interior edges split;
    // every incident triangle sees the same split in a deterministic batch.
    // This preserves shared native chains, seam copies and hole boundaries.

    // A valid parameter triangle can turn over after lifting to a
    // curved surface. Test the actual shared vertices, including the
    // effect of narrowing and native boundary displacement.
    let outward = |t: [u32; 3], points: &[[f64; 2]], indices: &[u32], emitted: &[[f32; 3]]| {
        let p = t.map(|j| emitted[indices[j as usize] as usize].map(f64::from));
        let uv =
            core::array::from_fn(|axis| t.iter().map(|&j| points[j as usize][axis] / 3.).sum());
        let normal = body
            .evaluate_support(id, uv)
            .ok_or(RealizationError::DegenerateFace { face: id })?
            .normal;
        Ok::<_, RealizationError>(
            face.sense.sign()
                * dot(
                    cross(sub(p[1], p[0]), sub(p[2], p[0])),
                    placement.transform_vector(normal),
                )
                > 0.,
        )
    };
    // Splitting cannot always resolve a rounded or displaced boundary.
    // Limit the extra work and reject any remaining inversion.
    const MAX_LIFT_REFINEMENTS: usize = 4;
    let mut lift_refinements = 0;
    let mut bad = Vec::new();
    let mut split = Vec::new();
    let mut bound;
    loop {
        bound = 0.0_f64;
        work.triangle_tests += cover.len();
        bad.clear();
        if let Some(s) = &spline {
            let mut inverted = false;
            for (i, &t) in cover.iter().enumerate() {
                if !outward(t, &points, &indices, emitted)? {
                    if lift_refinements >= MAX_LIFT_REFINEMENTS {
                        return Err(RealizationError::DegenerateFace { face: id });
                    }
                    inverted = true;
                    bad.push(i);
                } else if layout.is_none() && deviation(&points, t, h) > target {
                    bad.push(i);
                }
            }
            if bad.is_empty() {
                bound = s.measure(&points, &cover, &mut work.spline_proof_work)?;
            } else if inverted {
                lift_refinements += 1;
            }
        } else {
            for (i, &t) in cover.iter().enumerate() {
                let gap = deviation(&points, t, h);
                bound = bound.max(gap);
                if gap > target {
                    bad.push(i);
                }
            }
        }
        if bad.is_empty() {
            break;
        }
        work.batches += 1;
        // Each failing triangle nominates one interior edge. Retain
        // only those needing a center instead, already in cover order.
        split.clear();
        split.reserve(bad.len());
        bad.retain(|&i| {
            let t = cover[i];
            let candidate = (0..3)
                .map(|k| edge(t[k], t[(k + 1) % 3]))
                .filter(|&e| !boundary_edge(e, boundary, &holes))
                .max_by(|a, b| {
                    let metric = |e: &(u32, u32)| {
                        let d: [f64; 2] = core::array::from_fn(|axis| {
                            points[e.0 as usize][axis] - points[e.1 as usize][axis]
                        });
                        h[0] * d[0] * d[0] + 2.0 * h[1] * (d[0] * d[1]).abs() + h[2] * d[1] * d[1]
                    };
                    metric(a).total_cmp(&metric(b)).then_with(|| b.cmp(a))
                });
            if let Some(e) = candidate {
                split.push(e);
            }
            candidate.is_none()
        });
        // Appending in edge order gives a shared midpoint its index
        // directly from the edge's rank, including across hole bridges.
        split.sort_unstable();
        split.dedup();
        let first_midpoint = points.len();
        for &(a, b) in &split {
            let uv = uv_average(points[a as usize], points[b as usize]);
            push_point(
                body,
                id,
                uv,
                placement,
                policy,
                emitted,
                sources,
                displacement,
                &mut points,
                &mut indices,
                spline.as_mut().map(|s| &mut s.xyz),
            )?;
        }
        let maximum_triangles = cover
            .len()
            .saturating_add(split.len().saturating_mul(2))
            .saturating_add(bad.len().saturating_mul(2));
        if maximum_triangles > u32::MAX as usize {
            return Err(RealizationError::Budget {
                storage: "triangles",
                required: maximum_triangles,
                maximum: u32::MAX,
            });
        }
        super::check_table_capacity::<[u32; 3]>("triangles", maximum_triangles)?;
        let mut refined = Vec::with_capacity(maximum_triangles);
        for (i, t) in cover.into_iter().enumerate() {
            let mids: [Option<u32>; 3] = core::array::from_fn(|k| {
                split
                    .binary_search(&edge(t[k], t[(k + 1) % 3]))
                    .ok()
                    .map(|rank| crate::usize_to_u32(first_midpoint + rank))
            });
            if mids.iter().all(Option::is_none) && bad.binary_search(&i).is_err() {
                refined.push(t);
                continue;
            }
            let marked = mids.iter().filter(|m| m.is_some()).count();
            if marked == 3 {
                let [ab, bc, ca] = mids.map(|m| m.expect("three marked edges"));
                refined.extend([[t[0], ab, ca], [ab, t[1], bc], [ca, bc, t[2]], [ab, bc, ca]]);
            } else if marked == 2 {
                let k = (0..3)
                    .find(|&k| mids[k].is_some() && mids[(k + 1) % 3].is_some())
                    .expect("adjacent marked edges");
                let [a, b, c] = [t[k], t[(k + 1) % 3], t[(k + 2) % 3]];
                let ab = mids[k].expect("marked");
                let bc = mids[(k + 1) % 3].expect("marked");
                refined.extend([[ab, b, bc], [a, ab, c], [ab, bc, c]]);
            } else if marked == 1 {
                let k = mids
                    .iter()
                    .position(Option::is_some)
                    .expect("one marked edge");
                let [a, b, c] = [t[k], t[(k + 1) % 3], t[(k + 2) % 3]];
                let m = mids[k].expect("marked");
                refined.extend([[a, m, c], [m, b, c]]);
            } else {
                let p = t.map(|j| points[j as usize]);
                let uv = core::array::from_fn(|axis| {
                    p[0][axis] / 3.0 + p[1][axis] / 3.0 + p[2][axis] / 3.0
                });
                let center = push_point(
                    body,
                    id,
                    uv,
                    placement,
                    policy,
                    emitted,
                    sources,
                    displacement,
                    &mut points,
                    &mut indices,
                    spline.as_mut().map(|s| &mut s.xyz),
                )?;
                refined.extend([
                    [t[0], t[1], center],
                    [t[1], t[2], center],
                    [t[2], t[0], center],
                ]);
            }
        }
        // A split shared with a thin neighbor can leave a sliver that
        // flips when lifted to the surface. Restore Delaunay diagonals before
        // testing the new cover. The next pass rechecks every error bound.
        if metric.is_some()
            || (spline.is_some() && layout.is_none())
            || (matches!(face.surface, Surface::Sphere(_)) && !rectangle)
        {
            let chart = match &mut metric {
                Some(m) => m.update(&points, id)?,
                None => points.as_slice(),
            };
            exedra_triangulate::legalize(chart, &mut refined)
                .map_err(|error| RealizationError::Arrangement { face: id, error })?;
        }
        cover = refined;
    }
    super::check_table_capacity::<[f32; 3]>("trim parameter normals", points.len())?;
    let mut parameter_normals = Vec::with_capacity(points.len());
    for &parameter in &points {
        let field = body
            .evaluate_support(id, parameter)
            .and_then(|e| crate::geometry::transformed_normal(placement, e.normal))
            .ok_or(RealizationError::DegenerateFace { face: id })?;
        let normal = narrow(field);
        if !normal.iter().all(|value| value.is_finite()) {
            return Err(RealizationError::DegenerateFace { face: id });
        }
        parameter_normals.push(normal);
    }
    let records = normals.len().saturating_add(cover.len());
    let normal_corners = records.saturating_mul(3);
    if normal_corners > u32::MAX as usize {
        return Err(RealizationError::Budget {
            storage: "trim corner normals",
            required: normal_corners,
            maximum: u32::MAX,
        });
    }
    super::check_table_capacity::<TriangleNormals>("trim triangle normals", records)?;
    normals.reserve(cover.len());
    for t in cover {
        let mut corners = t.map(|j| indices[j as usize]);
        if face.sense == Sense::Reverse {
            corners.swap(1, 2);
        }
        if spline.is_none() && !outward(t, &points, &indices, emitted)? {
            return Err(RealizationError::DegenerateFace { face: id });
        }
        let required = triangles.len().saturating_add(1);
        if required > u32::MAX as usize {
            return Err(RealizationError::Budget {
                storage: "triangles",
                required,
                maximum: u32::MAX,
            });
        }
        let mut corner_normals = t.map(|j| parameter_normals[j as usize]);
        if face.sense == Sense::Reverse {
            corner_normals.swap(1, 2);
        }
        normals.push(TriangleNormals {
            triangle: crate::usize_to_u32(triangles.len()),
            normals: corner_normals,
        });
        emit(triangles, corners, id, region, emitted, regions, faces)?;
    }
    work.normal_scratch_bytes = work.normal_scratch_bytes.max(
        parameter_normals.capacity() * size_of::<[f32; 3]>()
            + normals.capacity() * size_of::<TriangleNormals>(),
    );
    work.vertices += emitted.len() - initial_vertices;
    Ok(bound)
}

fn push_point<F, E>(
    body: &Body<F, E>,
    id: FaceId,
    uv: [f64; 2],
    placement: Placement3,
    policy: &RealizationPolicy,
    emitted: &mut Vec<[f32; 3]>,
    sources: &mut Vec<VertexSource>,
    displacement: &mut f64,
    points: &mut Vec<[f64; 2]>,
    indices: &mut Vec<u32>,
    xyz: Option<&mut Vec<[f64; 3]>>,
) -> Result<u32, RealizationError> {
    let required_parameters = points.len().saturating_add(1);
    if required_parameters > u32::MAX as usize {
        return Err(RealizationError::Budget {
            storage: "face parameters",
            required: required_parameters,
            maximum: u32::MAX,
        });
    }
    let required = emitted.len().saturating_add(1);
    if required > policy.max_vertices as usize {
        return Err(RealizationError::Budget {
            storage: "vertices",
            required,
            maximum: policy.max_vertices,
        });
    }
    let p = body
        .evaluate_support(id, uv)
        .ok_or(RealizationError::NonFiniteFaceSample { face: id, uv })?
        .point;
    if let Some(xyz) = xyz {
        super::check_table_capacity::<[f64; 3]>("spline triangle positions", required_parameters)?;
        xyz.push(p);
    }
    let exact = placement.transform_point(p);
    let value = narrow(exact);
    if !value.iter().all(|v| v.is_finite()) {
        return Err(RealizationError::NonFiniteFaceSample { face: id, uv });
    }
    *displacement =
        displacement.max(distance(value.map(f64::from), exact) + placement_roundoff(placement, p));
    let local = crate::usize_to_u32(points.len());
    let mapped = crate::usize_to_u32(emitted.len());
    emitted.push(value);
    sources.push(VertexSource::Face { face: id, uv });
    points.push(uv);
    indices.push(mapped);
    Ok(local)
}

#[test]
fn chart_boundary_distinguishes_ring_closures_from_bridges_and_diagonals() {
    for holes in [&[][..], &[4..7, 7..11][..]] {
        let boundary = if holes.is_empty() { 4 } else { 11 };
        let mut expected = alloc::vec![(0, 1), (1, 2), (2, 3), (0, 3)];
        if !holes.is_empty() {
            expected.extend([(4, 5), (5, 6), (4, 6), (7, 8), (8, 9), (9, 10), (7, 10)]);
        }
        for a in 0..12 {
            for b in a + 1..13 {
                assert_eq!(
                    boundary_edge(edge(b, a), boundary, holes),
                    expected.contains(&(a, b)),
                    "edge {a}..{b}"
                );
            }
        }
    }
}

#[test]
fn cylinder_strip_follows_unequal_rims_and_refuses_crossings() {
    let mut points = [
        [0., 0.],
        [1., 0.1],
        [3., 0.],
        [6., 0.],
        [6., 2.],
        [4., 2.5],
        [0., 2.],
    ];
    let mut ids = [0, 1, 2, 0, 3, 4, 3];
    for _ in 0..points.len() {
        let triangles = angular_strip(&points, Some(&ids)).unwrap();
        assert_eq!(triangles.len(), points.len() - 2);
        for t in triangles {
            let [a, b, c] = t.map(|i| ids[i as usize]);
            assert!(a != b && b != c && c != a);
        }
        points.rotate_left(1);
        ids.rotate_left(1);
    }
    points[1][1] = 4.;
    assert!(angular_strip(&points, Some(&ids)).is_none());
    points[1][1] = 0.1;
    ids[3] = 5;
    assert!(angular_strip(&points, Some(&ids)).is_none());
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::{
        BodyParts, BoundaryLoop, Coedge, Edge, EdgeId, Face, LoopId, LoopTrims, TrimCurve,
        ValidationPolicy, VertexId,
    };
    use crate::geometry::{Curve, ParameterDomain, ParameterRange};
    use alloc::vec;

    fn rounded_cone() -> Body {
        // The reference circles are just far enough off axis to rule
        // out the stricter 3D strip. Their checked charts are rectangular.
        let mut parts = crate::body::trims::tests::cylinder_parts();
        parts.faces[0].surface = Surface::cone(Placement3::IDENTITY, 2., -0.5).unwrap();
        parts.vertices[1][0] = 0.5;
        *parts.edges[1].regular_mut().unwrap().0 =
            Curve::circle(Placement3::translate(1e-10, 0., 3.), 0.5).unwrap();
        *parts.edges[2].regular_mut().unwrap().0 =
            Curve::line([2., 0., 0.], [-1.5, 0., 3.]).unwrap();
        let TrimCurve::Harmonic { cosine, sine, .. } = &mut parts.trims[2].curves[0] else {
            unreachable!()
        };
        *cosine = [0.5, 0.];
        *sine = [0., 0.5];
        Body::try_from_parts(parts, &ValidationPolicy { max_gap: 1e-9 }).unwrap()
    }

    #[test]
    fn a_split_rim_can_start_midway_along_a_rectangle_side() {
        use core::f64::consts::{FRAC_PI_2, TAU};
        let mut parts = rounded_cone().into_parts();
        let first = ParameterRange::new(0., FRAC_PI_2).unwrap();
        let second = ParameterRange::new(FRAC_PI_2, TAU).unwrap();
        parts.vertices.push([0., 2., 0.]);
        let rim = parts.edges[0].regular().unwrap().0.clone();
        parts.edges[0] = Edge::new(rim.clone(), first, VertexId(0), VertexId(2), ());
        parts
            .edges
            .push(Edge::new(rim, second, VertexId(2), VertexId(0), ()));
        // Start the wall on the major arc and end it on the quarter arc.
        let arc = |a, b| TrimCurve::Line {
            start: [a, 0.],
            end: [b, 0.],
        };
        parts.loops[0].coedges.push(Coedge {
            edge: EdgeId(0),
            reversed: false,
        });
        parts.loops[0].coedges[0].edge = EdgeId(3);
        parts.trims[0].curves[0] = arc(FRAC_PI_2, TAU);
        parts.trims[0].curves.push(arc(0., FRAC_PI_2));
        parts.loops[1].coedges.push(Coedge {
            edge: EdgeId(3),
            reversed: true,
        });
        parts.trims[1].curves = [first, second]
            .map(|range| {
                TrimCurve::from_conic(
                    &parts.faces[1].surface,
                    parts.edges[0].regular().unwrap().0,
                    range,
                )
                .unwrap()
            })
            .into();
        let body = Body::try_from_parts(parts, &ValidationPolicy { max_gap: 1e-9 }).unwrap();
        assert!(rectangular_chart(&body, &body.faces()[0]));
        let policy = RealizationPolicy {
            max_edge_segments: 100,
            ..Default::default()
        };
        let output = body.realize(Placement3::IDENTITY, &policy).unwrap();
        assert!(output.report.within_tolerance());
        assert_eq!(output.report.work.trim_generated_vertices, 0);
        assert!(output.mesh.boundary_loops().unwrap().is_empty());
    }

    #[test]
    fn rounded_cone_seam_preserves_closed_mesh_and_radial_error() {
        let body = rounded_cone();
        assert!(rectangular_chart(&body, &body.faces()[0]));

        // A gap small enough for trim validation still disqualifies the
        // angular correspondence. The sides must meet exactly in the chart.
        let mut near = body.clone().into_parts();
        let TrimCurve::Line { start, end } = &mut near.trims[0].curves[1] else {
            unreachable!()
        };
        start[0] -= 1e-14;
        end[0] -= 1e-14;
        let near = Body::try_from_parts(near, &ValidationPolicy { max_gap: 1e-9 }).unwrap();
        assert!(!rectangular_chart(&near, &near.faces()[0]));

        // The general cover can refine its interior without spending the
        // entire edge budget on a much denser, fixed boundary. At radius
        // two, 29 segments already give r * (TAU / n)^2 < 0.1.
        let policy = RealizationPolicy {
            tolerance: 0.1,
            max_edge_segments: 40,
            ..Default::default()
        };
        let general = near.realize(Placement3::IDENTITY, &policy).unwrap();
        assert!(general.report.within_tolerance());
        assert!(general.report.work.trim_generated_vertices > 0);
        assert!(general.mesh.boundary_loops().unwrap().is_empty());

        let result = body
            .realize(Placement3::IDENTITY, &RealizationPolicy::default())
            .unwrap();
        let report = &result.report;
        assert!(report.within_tolerance());
        assert!(report.work.trim_triangle_tests > 0);
        assert_eq!(report.work.trim_generated_vertices, 0);
        assert!(result.mesh.boundary_loops().unwrap().is_empty());
        for &(face, source) in &result.mesh_faces {
            if source != FaceId(0) {
                continue;
            }
            let mut points = result.mesh.face_loop(face).map(|e| {
                result
                    .mesh
                    .vertex_position(result.mesh.to_vertex(e).unwrap())
                    .unwrap()
                    .map(f64::from)
            });
            let [a, b, c] = core::array::from_fn(|_| points.next().unwrap());
            for t in [0., 0.25, 0.5, 0.75, 1.] {
                for u in [0., 0.5, 1.] {
                    let [x, y, z] = core::array::from_fn(|i| {
                        t * a[i] + (1. - t) * (u * b[i] + (1. - u) * c[i])
                    });
                    let error = (libm::hypot(x, y) - (2. - 0.5 * z)).abs();
                    assert!(
                        error
                            <= report.max_surface_deviation
                                + 2. * report.max_vertex_displacement
                                + 2. * report.geometry_gap
                    );
                }
            }
        }
    }

    #[test]
    fn split_cylinder_seams_keep_optimized_sampling_and_authoritative_vertices() {
        let body = crate::body::trims::tests::split_seam_cylinder();
        let output = body
            .realize(
                Placement3::IDENTITY,
                &RealizationPolicy {
                    tolerance: 0.05,
                    ..Default::default()
                },
            )
            .unwrap();
        assert!(output.report.within_tolerance(), "{:?}", output.report);
        assert_eq!(output.report.max_surface_deviation, 0.0);
        assert_eq!(output.report.work.trim_refinement_batches, 0);
        assert!(
            output
                .mesh_vertices
                .iter()
                .any(|(_, s)| *s == VertexSource::Vertex(VertexId(2)))
        );
        assert!(output.mesh.validate_deep().is_empty());
        assert!(output.mesh.boundary_loops().unwrap().is_empty());
        let mut constrained = RealizationPolicy {
            tolerance: 0.05,
            max_vertices: 20,
            ..Default::default()
        };
        assert!(matches!(
            body.realize(Placement3::IDENTITY, &constrained),
            Err(RealizationError::Budget { .. })
        ));
        constrained.max_vertices = 1 << 20;
        constrained.max_edge_segments = 8;
        assert!(matches!(
            body.realize(Placement3::IDENTITY, &constrained),
            Err(RealizationError::Sampling { .. } | RealizationError::SurfaceSampling { .. })
        ));
    }
    fn spherical_rectangle() -> Body {
        let surface = Surface::sphere(Placement3::IDENTITY, 2.0).unwrap();
        let (u, v) = (
            ParameterRange::new(0.2, 1.0).unwrap(),
            ParameterRange::new(-0.3, 0.4).unwrap(),
        );
        let corners = [[0.2, -0.3], [1.0, -0.3], [1.0, 0.4], [0.2, 0.4]];
        let vertices = corners
            .map(|uv| surface.evaluate(uv).unwrap().point)
            .to_vec();
        let latitude = |lat: f64| {
            Curve::circle(
                Placement3::translate(0.0, 0.0, 2.0 * libm::sin(lat)),
                2.0 * libm::cos(lat),
            )
            .unwrap()
        };
        let meridian = |angle: f64| {
            Curve::circle(
                Placement3::from_axes(
                    [libm::cos(angle), libm::sin(angle), 0.0],
                    [0.0, 0.0, 1.0],
                    [libm::sin(angle), -libm::cos(angle), 0.0],
                    [0.0; 3],
                ),
                2.0,
            )
            .unwrap()
        };
        let edges = vec![
            Edge::new(latitude(-0.3), u, VertexId(0), VertexId(1), ()),
            Edge::new(meridian(1.0), v, VertexId(1), VertexId(2), ()),
            Edge::new(latitude(0.4), u, VertexId(3), VertexId(2), ()),
            Edge::new(meridian(0.2), v, VertexId(0), VertexId(3), ()),
        ];
        let loop_ = BoundaryLoop {
            coedges: vec![
                Coedge {
                    edge: EdgeId(0),
                    reversed: false,
                },
                Coedge {
                    edge: EdgeId(1),
                    reversed: false,
                },
                Coedge {
                    edge: EdgeId(2),
                    reversed: true,
                },
                Coedge {
                    edge: EdgeId(3),
                    reversed: true,
                },
            ],
        };
        Body::try_from_parts(
            BodyParts {
                vertices,
                edges,
                loops: vec![loop_],
                faces: vec![Face {
                    surface,
                    domain: ParameterDomain { u, v },
                    sense: Sense::Forward,
                    loops: vec![LoopId(0)],
                    role: (),
                }],
                trims: vec![LoopTrims {
                    loop_id: LoopId(0),
                    curves: vec![
                        TrimCurve::Line {
                            start: corners[0],
                            end: corners[1],
                        },
                        TrimCurve::Line {
                            start: corners[1],
                            end: corners[2],
                        },
                        TrimCurve::Line {
                            start: corners[3],
                            end: corners[2],
                        },
                        TrimCurve::Line {
                            start: corners[0],
                            end: corners[3],
                        },
                    ],
                }],
            },
            &ValidationPolicy { max_gap: 1e-10 },
        )
        .unwrap()
    }
    #[test]
    fn unusable_subnormal_surface_budget_is_refused_before_sampling() {
        let body = spherical_rectangle();
        let policy = RealizationPolicy {
            tolerance: f64::from_bits(1),
            ..Default::default()
        };
        assert_eq!(
            body.realize(Placement3::IDENTITY, &policy).unwrap_err(),
            RealizationError::InvalidPolicy
        );
        assert_eq!(
            deviation(&[[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]], [0, 1, 2], [0.0; 3]),
            0.0
        );
    }
    #[test]
    fn spherical_rectangle_uses_a_grid_and_bounds_every_triangle() {
        let body = spherical_rectangle();
        let mut last = f64::INFINITY;
        for tolerance in [0.1, 0.025, 0.005] {
            let output = body
                .realize(
                    Placement3::IDENTITY,
                    &RealizationPolicy {
                        tolerance,
                        ..Default::default()
                    },
                )
                .unwrap();
            assert!(output.report.within_tolerance());
            assert_eq!(output.report.work.trim_refinement_batches, 0);
            assert!(output.report.work.trim_triangle_tests >= output.mesh_faces.len());
            assert!(output.report.work.trim_generated_vertices > 0);
            assert!(output.report.max_deviation < last);
            last = output.report.max_deviation;
            assert!(output.mesh.validate_deep().is_empty());
            assert_eq!(output.mesh.boundary_loops().unwrap().len(), 1);
            // Independent barycentric witnesses on every emitted triangle.
            for face in output.mesh.faces() {
                let p: Vec<_> = output
                    .mesh
                    .face_loop(face)
                    .map(|c| {
                        output
                            .mesh
                            .vertex_position(output.mesh.from_vertex(c).unwrap())
                            .unwrap()
                            .map(f64::from)
                    })
                    .collect();
                // Distance alone allowed slivers whose normals pointed
                // almost tangentially to the sphere. Check the final f32 mesh.
                let ratio = crate::realize::quality::radius_edge_ratio([p[0], p[1], p[2]]);
                assert!(ratio < 1.5, "radius-edge ratio {ratio}");
                let center: [f64; 3] =
                    core::array::from_fn(|axis| p.iter().map(|p| p[axis] / 3.0).sum());
                assert!((exedra_math::norm(center) - 2.0).abs() <= output.report.max_deviation);
                let normal =
                    exedra_math::normalize(cross(sub(p[1], p[0]), sub(p[2], p[0]))).unwrap();
                let radial = exedra_math::normalize(center).unwrap();
                assert!(dot(normal, radial) > 1. - tolerance / 2.);
            }
        }
    }
}

#[test]
fn interpolation_bound_covers_a_mixed_term_at_its_extremum() {
    // For z = u*v the midpoint of the diagonal has height 1/4.
    // Linear interpolation between the endpoints gives 1/2 instead.
    let points = [[0., 0.], [1., 0.], [1., 1.]];
    let error = deviation(&points, [0, 1, 2], [0., 1., 0.]);
    assert!((0.25..0.25 + f64::EPSILON).contains(&error));
    // For z = u², the same edge reaches the same error with no mixed term.
    assert_eq!(deviation(&points, [0, 1, 2], [2., 0., 0.]), error);
}

#[test]
fn refined_cone_can_invert_a_positive_chart_triangle() {
    let cone = Surface::cone(Placement3::IDENTITY, 0.00175, 1.75).unwrap();
    let points = [
        [0., 0.00032],
        [0.03, 0.00030],
        [0.06, 0.000281],
        [0.03, 0.00045],
    ];
    check_diagonal(
        cone,
        points,
        ChartMetric::new(0.0026, libm::hypot(1., 1.75)),
    );
}

#[test]
fn a_positive_chart_triangle_can_turn_inside_out_on_a_ring_torus() {
    let surface = Surface::torus(Placement3::IDENTITY, 15., 1.).unwrap();
    let points = [[0., -1.5], [0.03, -1.48], [0.06, -1.459], [0.03, -1.4]];
    check_diagonal(surface, points, ChartMetric::new(15., 1.));
}

#[cfg(test)]
fn check_diagonal(surface: Surface, points: [[f64; 2]; 4], mut metric: ChartMetric) {
    let mut cover = [[0, 1, 2], [0, 2, 3]];
    let outward = |t: [u32; 3]| {
        let [a, b, c] = t.map(|i| surface.evaluate(points[i as usize]).unwrap().point);
        let uv = core::array::from_fn(|k| t.iter().map(|&i| points[i as usize][k] / 3.).sum());
        dot(
            cross(sub(b, a), sub(c, a)),
            surface.evaluate(uv).unwrap().normal,
        ) > 0.
    };
    assert!(!outward(cover[0]));
    metric.update(&points[..3], FaceId(0)).unwrap();
    let scaled = metric.update(&points, FaceId(0)).unwrap();
    assert_eq!(exedra_triangulate::legalize(scaled, &mut cover), Ok(1));
    assert!(cover.into_iter().all(outward));
    assert_eq!(cover, [[0, 1, 3], [1, 2, 3]]);
}
