// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Two modeling studies with dimensions in millimeters and Z up.

mod alto;
mod cove;
mod shape;

use exedra_assembly::{Assembly, CompilePolicy, EvaluationSnapshot, PartCompiler, PartId};
use exedra_gltf::{GlbDocument, GltfExportOptions, export_glb_with_materials};
use exedra_math::Placement3;
use exedra_measurements::Length;
use exedra_mesh::Mesh;
use serde_json::{Value, json};
use std::error::Error;

type Result<T> = std::result::Result<T, Box<dyn Error>>;

// Each model names its parts once, then places as many copies as needed.
#[derive(Default)]
struct Model {
    assembly: Assembly,
}

impl Model {
    fn place(&mut self, name: &str, mesh: Mesh, finish: &str, pose: Placement3) -> PartId {
        self.repeat(name, mesh, finish, [pose])
    }

    fn repeat(
        &mut self,
        name: &str,
        mesh: Mesh,
        finish: &str,
        poses: impl IntoIterator<Item = Placement3>,
    ) -> PartId {
        let errors = mesh.validate_deep();
        assert!(errors.is_empty(), "{name} failed validation {errors:?}");
        let part = self
            .assembly
            .add_baked_part(name, mesh, &["finish"])
            .expect("unique part");
        self.assembly
            .bind_region_slot(part, 0, "finish")
            .expect("single finish");
        for (i, at) in poses.into_iter().enumerate() {
            let instance = self
                .assembly
                .add_instance(None, &format!("{name}-{i}"), part, at)
                .expect("unique occurrence");
            self.assembly
                .bind_material(instance, "finish", finish)
                .expect("known slot");
        }
        part
    }
}

fn finish(color: [f64; 3], metal: f64, roughness: f64) -> Value {
    json!({"pbrMetallicRoughness": {
        "baseColorFactor": [color[0], color[1], color[2], 1.0],
        "metallicFactor": metal, "roughnessFactor": roughness
    }})
}

// Parse at micrometer resolution, keeping the authored dimension exact.
fn seat_width(value: &str) -> Option<Length> {
    let (whole, fraction) = value.split_once('.').unwrap_or((value, ""));
    if fraction.len() > 3 || !fraction.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    let mm = whole.parse::<u64>().ok()?;
    let extra = format!("{fraction:0<3}").parse::<u64>().ok()?;
    let um = mm.checked_mul(1000)?.checked_add(extra)?;
    (480_000..=800_000)
        .contains(&um)
        .then(|| Length::micrometers(um))
        .flatten()
}

fn main() -> Result<()> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    let mut model = Model::default();
    match args.first().map(String::as_str) {
        Some("cove") if args.len() <= 3 => {
            let width = seat_width(args.get(1).map_or("576", String::as_str))
                .ok_or("expected 480–800 millimeters with up to three decimal places")?;
            let channels = args
                .get(2)
                .map_or("6", String::as_str)
                .parse::<usize>()
                .map_err(|_| "expected a channel count (3–10)")?;
            if !(3..=10).contains(&channels) {
                return Err("expected 3–10 channels".into());
            }
            let survey = cove::build(&mut model, width, channels);
            let snapshot = model.compile()?;
            let report = survey.report(&snapshot)?;
            model.write("Cove", &snapshot, cove::palette)?;
            std::fs::write("clearance.json", serde_json::to_string_pretty(&report)?)?;
            Ok(())
        }
        Some("alto") if args.len() == 1 || args[1..] == ["--compact"] => {
            let compact = args.len() == 2;
            alto::build(&mut model, compact);
            let name = if compact { "Alto-compact" } else { "Alto" };
            model.write(name, &model.compile()?, alto::palette)
        }
        _ => Err("usage: modeling_studies cove [width_mm [channels]] | alto [--compact]".into()),
    }
}

impl Model {
    fn compile(&self) -> Result<EvaluationSnapshot> {
        Ok(PartCompiler::new().compile_snapshot(&self.assembly, &CompilePolicy::default())?)
    }

    fn write(
        &self,
        name: &str,
        snapshot: &EvaluationSnapshot,
        palette: fn(&str) -> Option<Value>,
    ) -> Result<()> {
        let assembly = &self.assembly;
        let asset = export_glb_with_materials(
            assembly,
            snapshot.compiled(),
            &palette,
            GltfExportOptions::z_up_to_y_up(),
        )?;
        let doc = GlbDocument::parse(&asset.bytes)?;
        println!(
            "{name}.glb  {} parts, {} placements, {} stored triangles",
            assembly.parts().len(),
            assembly.instances().len(),
            doc.triangle_count()
        );
        std::fs::write(format!("{name}.glb"), asset.bytes)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fractional_seat_dimensions_keep_their_units() {
        assert_eq!(seat_width("576.5"), Length::micrometers(576_500));
        assert_eq!(seat_width("480.001"), Length::micrometers(480_001));
        assert_eq!(seat_width("800"), Length::millimeters(800));
        for value in ["479.999", "800.001", "600.0001", "NaN", "-600"] {
            assert_eq!(seat_width(value), None);
        }
    }

    #[test]
    fn cove_piping_clears_both_sides() -> Result<()> {
        let mut model = Model::default();
        let survey = cove::build(&mut model, Length::millimeters(576).unwrap(), 6);
        let snapshot = model.compile()?;
        let report = survey.report(&snapshot)?;
        let mut gaps: Vec<_> = report["piping_to_sides_mm"]
            .as_array()
            .unwrap()
            .iter()
            .map(|gap| gap.as_f64().unwrap())
            .collect();
        gaps.sort_by(f64::total_cmp);
        assert_eq!(gaps.len(), 4, "each pad has a gap on each side");
        for (gap, expected) in gaps.into_iter().zip([1.506, 1.506, 8.289, 8.289]) {
            assert!((gap - expected).abs() < 0.01, "unexpected gap of {gap} mm");
        }
        Ok(())
    }

    #[test]
    fn compact_markings_keep_the_same_camera_placements() -> Result<()> {
        let camera = |compact| {
            let mut model = Model::default();
            alto::build(&mut model, compact);
            model
        };
        let detailed = camera(false);
        let compact = camera(true);
        let triangles =
            |model: &Model| -> Result<u64> { Ok(model.compile()?.render().triangle_count()) };
        assert!(
            triangles(&compact)? < triangles(&detailed)?,
            "simplified marks reduce placed triangles"
        );
        let (compact, detailed) = (compact.assembly, detailed.assembly);
        assert_eq!(detailed.instances().len(), 285);
        assert_eq!(detailed.instances().len(), compact.instances().len());
        for (a, b) in detailed.instances().iter().zip(compact.instances()) {
            assert_eq!(a.key(), b.key());
            assert_eq!(a.placement(), b.placement());
        }
        Ok(())
    }
}
