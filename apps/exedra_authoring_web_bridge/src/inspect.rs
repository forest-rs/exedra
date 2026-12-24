// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Small wire metadata adapted from native queries, independent of display meshes.
use crate::Error;
use alloc::{
    collections::BTreeMap,
    string::{String, ToString},
    vec::Vec,
};
use exedra_analytic::{
    End,
    body::{Body, FaceId},
    geometry::Surface,
};
use exedra_compile::{NativeFamily, NativeGeometryRef, NativeMeasureError, NativeSource};
use exedra_constructive::{source_map::SurfaceOrigin, tessellate::Feature};
use exedra_curves::profile::SegTag;
use serde_json::{Value, json};

pub(crate) fn family(value: NativeFamily) -> &'static str {
    match value {
        NativeFamily::Extrusion => "extrusion",
        NativeFamily::Revolution => "revolution",
        NativeFamily::Sweep => "sweep",
        NativeFamily::Loft => "loft",
        NativeFamily::BoredPlate => "boredPlate",
        NativeFamily::Body => "body",
    }
}
fn chart_kind(kind: exedra_constructive::chart::SurfaceChartKind) -> &'static str {
    use exedra_constructive::chart::SurfaceChartKind;
    match kind {
        SurfaceChartKind::Extrude => "extrude",
        SurfaceChartKind::Revolve => "revolve",
        SurfaceChartKind::Sweep => "sweep",
        SurfaceChartKind::Loft => "loft",
    }
}
fn measure(value: Result<f64, NativeMeasureError>, measure: &'static str) -> Value {
    match value {
        Ok(value) => json!({"status":"available","value":value}),
        Err(error) => {
            let (status, code, family_name) = match error {
                NativeMeasureError::Unavailable { family, .. } => {
                    ("unavailable", "measurement.unavailable", family)
                }
                NativeMeasureError::NumericLimit { family, .. } => {
                    ("numericLimit", "measurement.numericLimit", family)
                }
            };
            json!({"status":status,"diagnostic":{"code":code,"operation":"part.measure","message":error.to_string(),"family":family(family_name),"measure":measure}})
        }
    }
}
/// What lowering recorded of a part's faces: the origin of each face a
/// selector can name, and the faces that merge surfaces of several
/// origins, which stand for none of them.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct FaceOrigins<'a> {
    pub surfaces: &'a [(FaceId, SurfaceOrigin)],
    pub merged: &'a [FaceId],
}

impl FaceOrigins<'_> {
    /// The one feature a selector can name `face` by, unless it merges
    /// several.
    fn feature(&self, face: FaceId) -> Option<Feature> {
        if self.merged.contains(&face) {
            return None;
        }
        let mut features = self
            .surfaces
            .iter()
            .filter(|(at, _)| *at == face)
            .map(|(_, origin)| origin.feature);
        let first = features.next()?;
        features.all(|other| other == first).then_some(first)
    }

    /// The face, alone, that is the cap at `end`: a body's caps are its
    /// construction's only where exactly one face carries the cap.
    fn cap(&self, end: End) -> Option<FaceId> {
        let wanted = match end {
            End::Start => Feature::CapStart,
            End::End => Feature::CapEnd,
        };
        let mut caps = self
            .surfaces
            .iter()
            .filter(|(face, origin)| origin.feature == wanted && !self.merged.contains(face))
            .map(|(face, _)| *face);
        let first = caps.next()?;
        caps.all(|other| other == first).then_some(first)
    }
}

/// The role of `face` of `native` in its construction.
fn role(native: &NativeSource, origins: FaceOrigins<'_>, face: FaceId) -> &'static str {
    use exedra_analytic::{extrusion, loft, revolve, sweep};
    let index = face.index();
    match native.geometry() {
        NativeGeometryRef::Extrusion(v) => match v.body().faces()[index].role {
            extrusion::FaceRole::Cap(_) => "cap",
            extrusion::FaceRole::Wall { .. } => "wall",
            extrusion::FaceRole::Floor { .. } => "floor",
        },
        NativeGeometryRef::Revolution(v) => match v.body().faces()[index].role {
            revolve::FaceRole::Cap { .. } => "cap",
            revolve::FaceRole::Wall { .. } => "wall",
        },
        NativeGeometryRef::Sweep(v) => match v.body().faces()[index].role {
            sweep::FaceRole::Cap { .. } => "cap",
            sweep::FaceRole::Wall { .. } => "wall",
        },
        NativeGeometryRef::Loft(v) => match v.body().faces()[index].role {
            loft::FaceRole::Cap { .. } => "cap",
            loft::FaceRole::Wall { .. } => "wall",
        },
        // A body keeps no construction roles of its own, only the origins
        // lowering followed to its faces.
        NativeGeometryRef::Body { .. } | NativeGeometryRef::BoredPlate(_) => {
            match origins.feature(face) {
                Some(Feature::CapStart | Feature::CapEnd) => "cap",
                Some(Feature::PocketFloor) => "floor",
                _ => "boundary",
            }
        }
    }
}

fn faces(
    native: &NativeSource,
    body: &Body<Vec<SegTag>>,
    names: &BTreeMap<u32, String>,
    origins: FaceOrigins<'_>,
) -> Vec<Value> {
    let caps = match native.geometry() {
        NativeGeometryRef::Body { .. } | NativeGeometryRef::BoredPlate(_) => {
            [origins.cap(End::Start), origins.cap(End::End)]
        }
        _ => [native.cap(End::Start), native.cap(End::End)],
    };
    body.faces()
        .iter()
        .enumerate()
        .map(|(id, face)| {
            let face_id = FaceId(u32::try_from(id).expect("native face IDs fit u32"));
            let surface = match face.surface {
                Surface::Plane(_) => "plane",
                Surface::Cylinder(_) => "cylinder",
                Surface::Cone(_) => "cone",
                Surface::Torus(_) => "torus",
                Surface::Sphere(_) => "sphere",
                Surface::Ruled(_) => "ruled",
                Surface::Spline(_) => "spline",
            };
            let mut features: Vec<_> = face
                .role
                .iter()
                .filter_map(|tag| names.get(&tag.0))
                .collect();
            features.sort();
            features.dedup();
            let role = role(native, origins, face_id);
            let mut value = json!({"id":id,"role":role,"surface":surface,"features":features});
            if caps[0] == Some(face_id) {
                value["end"] = json!("start");
            } else if caps[1] == Some(face_id) {
                value["end"] = json!("end");
            }
            if features.len() == 1 {
                value["feature"] = json!(features[0]);
            }
            value
        })
        .collect()
}

pub(crate) fn metadata(
    native: &NativeSource,
    names: &BTreeMap<u32, String>,
    origins: FaceOrigins<'_>,
) -> Result<Value, Error> {
    let body = native.to_body();
    let faces = faces(native, &body, names, origins);
    let step_support = match exedra_step::check_geometry_support(&body) {
        Ok(()) => json!({"status":"supported"}),
        Err(error) => {
            json!({"status":"unsupported","diagnostic":Error::step("part.stepSupport",error)})
        }
    };
    let storage = native.boundary_storage();
    let bounds = native
        .conservative_bounds()
        .map_err(|error| Error::new("bounds.numericLimit", "part.inspect", error.to_string()))?;
    Ok(
        json!({"family":family(native.family()),"stepSupport":step_support,"chartKind":native.chart_kind().map(chart_kind),"faces":faces,"measurements":{
            "volume":measure(native.volume(),"volume"),"surfaceArea":measure(native.surface_area(),"surfaceArea"),
            "bounds":bounds,"boundsKind":"conservativeNativeSupport","faces":storage.faces,"edges":storage.edges,"vertices":storage.vertices
        }}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use exedra_analytic::loft::{Loft, LoftPolicy};
    use exedra_constructive::builders;
    use exedra_curves::profile::ProfilePolicy;
    use exedra_math::Placement3;
    #[test]
    fn valid_loft_inspection_preserves_unavailable_integrals_without_fabrication() {
        let profile = builders::rect_centered(4.0, 3.0).unwrap();
        let loft = Loft::from_profiles(
            [
                (Placement3::IDENTITY, &profile),
                (Placement3::translate(0.0, 0.0, 8.0), &profile),
            ],
            Placement3::IDENTITY,
            &LoftPolicy::new(ProfilePolicy::new(1e-6)),
        )
        .unwrap();
        let value = metadata(
            &NativeSource::from(loft),
            &BTreeMap::new(),
            FaceOrigins::default(),
        )
        .unwrap();
        assert_eq!(value["family"], "loft");
        // Its ruled walls export exactly as B-spline surfaces.
        assert_eq!(value["stepSupport"]["status"], "supported");
        for measure in ["volume", "surfaceArea"] {
            assert_eq!(value["measurements"][measure]["status"], "unavailable");
            assert_eq!(
                value["measurements"][measure]["diagnostic"]["code"],
                "measurement.unavailable"
            );
            assert!(value["measurements"][measure].get("value").is_none());
        }
        assert_eq!(
            value["measurements"]["boundsKind"],
            "conservativeNativeSupport"
        );
    }
}
