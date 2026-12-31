// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Inspect placed STEP solids and their closest faces, then export a display copy.

use exedra_analytic::validation::{BoundaryValidationPolicy, TrimValidation};
use exedra_assembly::{
    Assembly, ClearanceIndex, ClearanceWitness, CompilePolicy, EvaluationSnapshot, InstanceId,
    PartCompiler, PartId, SurfaceClearanceLimits,
};
use exedra_compile::{NativeSource, rigid_inverse};
use exedra_io_gltf::{GlbDocument, GltfExportOptions, GltfInstancing, export_glb_with_materials};
use exedra_math::Placement3;
use exedra_step_read::solid::SolidError;
use exedra_step_read::{
    Document, Entity, Limits,
    appearance::{Color, SurfaceColor},
};
use serde_json::{Value, json};
use std::{
    collections::BTreeMap,
    error::Error,
    fs::File,
    io::{Read, Write},
};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

#[derive(Clone, Copy)]
struct Inspection {
    check: Check,
    policy: BoundaryValidationPolicy,
}

#[derive(Clone, Copy)]
enum Check {
    Convex,
    Boundary,
}

#[derive(Clone, Copy, PartialEq)]
enum Output {
    Measure,
    Export,
    Partial,
}

struct Refusal {
    source: u64,
    stage: &'static str,
    detail: String,
}

impl From<SolidError> for Refusal {
    fn from(error: SolidError) -> Self {
        let (source, stage) = match &error {
            SolidError::Data(e) => (e.source, "data"),
            SolidError::Geometry { source, .. } => (*source, "geometry"),
            SolidError::Boundary { source, .. } => (*source, "boundary"),
            SolidError::Validation { source, .. } => (*source, "convex"),
        };
        Self {
            source,
            stage,
            detail: error.to_string(),
        }
    }
}

struct Item {
    solid: u64,
    part: Option<(PartId, exedra_analytic::realize::MeshFrame)>,
}

struct Part {
    solid: u64,
    faces: Vec<u64>,
}

#[derive(Default)]
struct Scene {
    assembly: Assembly,
    parts: BTreeMap<PartId, Part>,
    materials: BTreeMap<String, Value>,
    omissions: Vec<Value>,
    omitted_styles: Vec<Value>,
    omitted_uses: usize,
}

impl Scene {
    fn bind_color(&mut self, node: InstanceId, fill: &SurfaceColor<'_>) -> Result<()> {
        let rgb = match fill.color {
            Color::Named("blue") => [0., 0., 1.],
            Color::Named("red") => [1., 0., 0.],
            Color::Named("green") => [0., 1., 0.],
            Color::Named("yellow") => [1., 1., 0.],
            Color::Named("cyan") => [0., 1., 1.],
            Color::Named("magenta") => [1., 0., 1.],
            Color::Named("white") => [1.; 3],
            Color::Named("black") => [0.; 3],
            Color::Rgb(rgb) => rgb,
            Color::Named(name) => {
                return Err(format!("unmapped display color {name}").into());
            }
        };
        let [r, g, b] = rgb;
        let material = format!("color-{}", fill.color_source);
        self.materials.entry(material.clone()).or_insert_with(|| {
            json!({
                "pbrMetallicRoughness":{"baseColorFactor":[r,g,b,1.],"metallicFactor":0.}
            })
        });
        self.assembly.bind_material(node, "finish", &material)?;
        Ok(())
    }
}

// Keep a product occurrence as a frame when it owns several solids. Each
// solid gets its own finish, source-face table and reusable native part.
fn install(
    doc: &Document<'_>,
    scene: &mut Scene,
    definition: u64,
    rep: Entity<'_>,
    inspection: Inspection,
    partial: bool,
) -> Result<Vec<Item>> {
    let mut solids = Vec::new();
    for item in rep.shape_items()? {
        let item = item?;
        match item.components().next().and_then(|v| v.name()) {
            Some("AXIS2_PLACEMENT_3D") => (),
            Some("MANIFOLD_SOLID_BREP") => solids.push(item.number()),
            _ => return Err(format!("unsupported shape item #{}", item.number()).into()),
        }
    }
    if solids.len() > 100_000 {
        return Err("more than 100000 solids in a definition".into());
    }
    let mut items = Vec::with_capacity(solids.len());
    for &solid in &solids {
        let key = if solids.len() == 1 {
            format!("part-{definition}")
        } else {
            format!("part-{definition}-{solid}")
        };
        let body = match read_solid(rep, solid, inspection) {
            Ok(body) => body,
            Err(issue) if partial => {
                let components: Vec<_> = doc
                    .entity(issue.source)
                    .into_iter()
                    .flat_map(|e| e.components())
                    .filter_map(|c| c.name())
                    .collect();
                scene.omissions.push(json!({
                    "definition":definition, "representation":rep.number(), "solid":solid,
                    "stage":issue.stage, "source":issue.source, "components":components, "detail":issue.detail
                }));
                items.push(Item { solid, part: None });
                continue;
            }
            Err(issue) => return Err(issue.detail.into()),
        };
        // Keep full-width source face numbers outside the authored feature tags.
        let faces = body.faces().iter().map(|f| f.role).collect();
        let frame = body.mesh_frame()?;
        let source =
            NativeSource::from_body(body.map_roles(|_| Vec::new(), |_| ()), frame.body_to_mesh())?;
        let id = scene.assembly.add_native_part(&key, source, &["finish"])?;
        scene.assembly.bind_region_slot(id, 0, "finish")?;
        scene.parts.insert(id, Part { solid, faces });
        items.push(Item {
            solid,
            part: Some((id, frame)),
        });
    }
    Ok(items)
}

fn read_solid(
    rep: Entity<'_>,
    solid: u64,
    inspection: Inspection,
) -> std::result::Result<exedra_analytic::body::Body<u64, u64>, Refusal> {
    let Inspection { check, policy } = inspection;
    let body = match check {
        Check::Convex => rep.convex_solid(solid, &policy)?.body,
        Check::Boundary => {
            let boundary = rep.boundary(solid, &policy)?;
            for (face, status) in boundary
                .body
                .faces()
                .iter()
                .zip(&boundary.report.face_trims)
            {
                if let TrimValidation::Unsupported(reason) = status {
                    return Err(Refusal {
                        source: face.role,
                        stage: "unchecked_trims",
                        detail: format!("unchecked trims on STEP face #{} ({reason:?})", face.role),
                    });
                }
            }
            boundary.body
        }
    };
    Ok(body)
}

fn scene(doc: &Document<'_>, inspection: Inspection, partial: bool) -> Result<Scene> {
    if let Some((entity, target)) = doc.unresolved().next() {
        return Err(format!(
            "unresolved reference {} in #{}",
            target.text(),
            entity.number()
        )
        .into());
    }
    let graph = doc.product_graph()?;
    if graph.roots().count() != 1 {
        return Err("expected one assembly root".into());
    }
    let placed = graph.placements(100_000)?;
    let links = doc.shape_links()?;
    let colors = doc.surface_colors()?;
    let mut scene = Scene::default();
    let mut definitions = BTreeMap::new();
    let names = doc
        .assembly_uses()
        .flatten()
        .map(|u| (u.source.number(), u.name))
        .collect::<BTreeMap<_, _>>();
    let mut has_children = vec![false; placed.len()];
    for parent in placed.iter().filter_map(|p| p.occurrence.parent) {
        has_children[parent] = true;
    }
    let mut nodes: Vec<(InstanceId, Placement3)> = Vec::with_capacity(placed.len());
    let mut remaining = 100_000;
    for (i, p) in placed.iter().enumerate() {
        let definition = p.occurrence.definition.number();
        let usage = p.occurrence.usage.map(Entity::number);
        let key = usage.map_or_else(|| format!("root-{definition}"), |id| format!("use-{id}"));
        let parent = p.occurrence.parent.map(|i| nodes[i].0);
        let local = p
            .occurrence
            .parent
            .map_or(p.world, |i| rigid_inverse(nodes[i].1) * p.world);
        let parts = match definitions.entry(definition) {
            std::collections::btree_map::Entry::Occupied(entry) => entry.into_mut(),
            std::collections::btree_map::Entry::Vacant(entry) => {
                let parts = install(
                    doc,
                    &mut scene,
                    definition,
                    links.geometry(p.representation)?,
                    inspection,
                    partial,
                )
                .map_err(|e| format!("definition #{definition}: {e}"))?;
                entry.insert(parts)
            }
        };
        // Bound the product of repeated uses and solids per representation.
        if parts.len() > remaining {
            return Err("more than 100000 placed solids".into());
        }
        remaining -= parts.len();
        // The mesh of a single solid shares its product path. Store its
        // actual world frame so children can undo the local mesh offset.
        let (node, world) = match parts.as_slice() {
            [
                Item {
                    part: Some((id, frame)),
                    ..
                },
            ] => {
                let shift = frame.mesh_to_body();
                (
                    scene
                        .assembly
                        .add_instance(parent, &key, *id, local * shift)?,
                    p.world * shift,
                )
            }
            [] if !has_children[i] => {
                return Err(format!("leaf definition #{definition} has no supported solid").into());
            }
            _ => (scene.assembly.add_frame(parent, &key, local)?, p.world),
        };
        nodes.push((node, world));
        scene
            .assembly
            .set_metadata(node, "stepDefinition", &definition.to_string())?;
        if let Some(id) = usage {
            scene
                .assembly
                .set_metadata(node, "stepUsageName", names[&id])?;
        }
        for item in parts.iter() {
            let child = if parts.len() == 1 {
                node
            } else {
                let key = format!("solid-{}", item.solid);
                match item.part {
                    Some((id, frame)) => {
                        scene
                            .assembly
                            .add_instance(Some(node), &key, id, frame.mesh_to_body())?
                    }
                    None => scene
                        .assembly
                        .add_frame(Some(node), &key, Placement3::IDENTITY)?,
                }
            };
            scene
                .assembly
                .set_metadata(child, "stepSolid", &item.solid.to_string())?;
            if item.part.is_none() {
                scene.assembly.set_metadata(child, "stepOmitted", "true")?;
                scene.omitted_uses += 1;
            } else if let Some(fill) = colors.get(item.solid, usage) {
                scene.bind_color(child, fill)?;
            }
        }
    }
    if scene.parts.is_empty() {
        return Err(format!("no exportable solids ({} omitted)", scene.omissions.len()).into());
    }
    let mapped = scene
        .parts
        .values()
        .map(|item| item.solid)
        .collect::<std::collections::BTreeSet<_>>();
    for fill in colors.assignments() {
        if !mapped.contains(&fill.target) {
            if partial {
                scene
                    .omitted_styles
                    .push(json!({"style":fill.source,"target":fill.target, "usage":fill.usage}));
                continue;
            }
            return Err(format!("unmapped style #{} on item #{}", fill.source, fill.target).into());
        }
    }
    Ok(scene)
}

fn main() -> Result<()> {
    let mut args = std::env::args_os().skip(1).peekable();
    let mut check = Check::Convex;
    let mut policy = BoundaryValidationPolicy::default();
    let mut output_mode = Output::Measure;
    while let Some(arg) = args.peek() {
        if arg == "--boundary" {
            check = Check::Boundary;
        } else if arg == "--gap" {
            args.next();
            policy.max_gap = args
                .next()
                .and_then(|v| v.to_str()?.parse().ok())
                .filter(|gap: &f64| gap.is_finite() && *gap >= 0.)
                .ok_or("expected a finite non-negative gap in metres")?;
            continue;
        } else if arg == "--export-only" {
            if output_mode != Output::Partial {
                output_mode = Output::Export;
            }
        } else if arg == "--partial" {
            output_mode = Output::Partial;
        } else {
            break;
        }
        args.next();
    }
    let (Some(input), Some(output), None) = (args.next(), args.next(), args.next()) else {
        return Err(
            "expected [--boundary] [--gap METRES] [--export-only | --partial] INPUT.step OUTPUT.glb".into(),
        );
    };
    let limits = Limits::default();
    let mut text = String::new();
    File::open(input)?
        .take(limits.bytes as u64 + 1)
        .read_to_string(&mut text)?;
    let doc = Document::parse(&text, &limits)?;
    let (bytes, report) = convert(&doc, Inspection { check, policy }, output_mode)?;
    File::create_new(output)?.write_all(&bytes)?;
    println!("{report}");
    Ok(())
}

fn convert(doc: &Document<'_>, inspection: Inspection, output: Output) -> Result<(Vec<u8>, Value)> {
    let measure = output == Output::Measure;
    let scene = scene(doc, inspection, output == Output::Partial)?;
    let mut compiler = PartCompiler::new();
    let mut policy = CompilePolicy::default();
    policy.native.geometry_gap = inspection.policy.max_gap;
    policy.native.tolerance = 0.0001;
    let clearance_tolerance = policy.native.tolerance;
    let coarse = measure
        .then(|| compiler.compile_snapshot(&scene.assembly, &policy))
        .transpose()?;
    policy.native.tolerance = 0.00001;
    let fine = compiler.compile_snapshot(&scene.assembly, &policy)?;
    let mut max_deviation = 0.0_f64;
    for &part in scene.parts.keys() {
        let body = fine.body(part, 0).ok_or("missing part body")?;
        let realization = body
            .native_realization()
            .ok_or("missing native realization")?;
        max_deviation = max_deviation.max(realization.report.max_deviation);
    }
    let gaps = coarse
        .as_ref()
        .map(|c| clearances(&scene, c, &fine))
        .transpose()?;
    let asset = export_glb_with_materials(
        &scene.assembly,
        fine.compiled(),
        &|key: &str| scene.materials.get(key).cloned(),
        // Preview can hide occurrences that share a mesh record. Keep the
        // placement hierarchy and share the underlying geometry instead.
        GltfExportOptions::z_up_to_y_up().with_instancing(GltfInstancing::NodesWithUniqueMeshes),
    )?;
    let glb = GlbDocument::parse(&asset.bytes)?;
    let validation = match inspection.check {
        Check::Convex => "convex_solid",
        Check::Boundary => "boundary_and_face_trims",
    };
    let result = json!({
        "validation":validation,
        "gap_m":inspection.policy.max_gap,
        "complete":scene.omissions.is_empty() && scene.omitted_styles.is_empty(),
        "omitted_styles":scene.omitted_styles,
        "omissions":scene.omissions,
        "omitted_placements":scene.omitted_uses,
        "clearance_tolerance_mm":measure.then_some(clearance_tolerance*1000.),
        "export_tolerance_mm":policy.native.tolerance*1000.,
        "max_local_deviation_mm":max_deviation*1000.,
        "within_local_tolerance":max_deviation<=policy.native.tolerance,
        "parts":scene.parts.len(),
        "placed_solids":scene.assembly.instances().iter().filter(|node|node.part().is_some()).count(),
        "nodes":scene.assembly.instances().len(),
        "native_realizations":compiler.counters().native_realizations,
        "glb_triangles":glb.triangle_count(),
        "within_12mm":gaps,
    });
    Ok((asset.bytes, result))
}

fn clearances(
    scene: &Scene,
    coarse: &EvaluationSnapshot,
    fine: &EvaluationSnapshot,
) -> Result<Vec<Value>> {
    let index = ClearanceIndex::new(coarse)?;
    let report = index.query(
        None,
        0.012,
        SurfaceClearanceLimits {
            max_box_tests: 100_000,
            max_triangle_pairs: 10_000_000,
            max_hits: 1024,
        },
    )?;
    let witness = |hit: ClearanceWitness<'_>| -> Result<Value> {
        let body = coarse.body(hit.part, hit.body).ok_or("missing body")?;
        let face = body
            .native_realization()
            .ok_or("missing realization")?
            .render_face(hit.surface.triangle)
            .ok_or("unmapped triangle")?;
        let selected = body
            .native()
            .ok_or("missing native source")?
            .select_face(face)?;
        let refined = fine
            .body(hit.part, hit.body)
            .ok_or("missing refined body")?;
        let same = refined
            .native()
            .ok_or("missing source")?
            .resolve_face(&selected)?;
        let triangle = refined
            .native_realization()
            .ok_or("missing realization")?
            .render_faces()
            .iter()
            .position(|&id| id == same)
            .ok_or("selected face disappeared")?;
        let part = scene.parts.get(&hit.part).ok_or("missing part")?;
        Ok(json!({
            "path":hit.occurrence.to_string(),
            "solid":part.solid,
            "step_face":part.faces[same.index()],
            "point_m":hit.surface.point,
            "coarse_triangle":hit.surface.triangle,
            "fine_face_example_triangle":triangle,
        }))
    };
    let mut gaps = Vec::new();
    for hit in &report.hits {
        gaps.push(json!({
            "first":witness(hit.first)?,
            "second":witness(hit.second)?,
            "distance_mm":hit.distance*1000.,
        }));
    }
    Ok(gaps)
}

#[cfg(test)]
#[path = "assembly/tests.rs"]
mod tests;
