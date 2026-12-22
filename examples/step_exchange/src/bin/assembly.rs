// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Inspect placed STEP solids and their closest faces, then export a display copy.

use exedra_analytic::validation::{BoundaryValidationPolicy, TrimValidation};
use exedra_assembly::{
    Assembly, ClearanceIndex, ClearanceWitness, CompilePolicy, EvaluationSnapshot, PartCompiler,
    PartId, SurfaceClearanceLimits,
};
use exedra_compile::{NativeSource, rigid_inverse};
use exedra_gltf::{GlbDocument, GltfExportOptions, export_glb_with_materials};
use exedra_math::Placement3;
use exedra_step_read::{Document, Entity, Limits, appearance::Color};
use serde_json::{Value, json};
use std::{
    collections::BTreeMap,
    error::Error,
    fs::File,
    io::{Read, Write},
};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

#[derive(Clone, Copy)]
enum Check {
    Convex,
    Boundary,
}

struct Part {
    id: PartId,
    solid: u64,
    faces: Vec<u64>,
}

#[derive(Default)]
struct Scene {
    assembly: Assembly,
    parts: BTreeMap<PartId, Part>,
    materials: BTreeMap<String, Value>,
}

fn install(
    assembly: &mut Assembly,
    definition: u64,
    rep: Entity<'_>,
    check: Check,
) -> Result<Option<Part>> {
    let mut solid = None;
    for item in rep.shape_items()? {
        let item = item?;
        match item.components().next().and_then(|v| v.name()) {
            Some("AXIS2_PLACEMENT_3D") => (),
            Some("MANIFOLD_SOLID_BREP") if solid.is_none() => solid = Some(item.number()),
            _ => {
                return Err(
                    format!("unsupported or additional shape item #{}", item.number()).into(),
                );
            }
        }
    }
    let Some(solid) = solid else { return Ok(None) };
    let policy = BoundaryValidationPolicy::default();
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
                    return Err(format!(
                        "unchecked trims on STEP face #{} ({reason:?})",
                        face.role
                    )
                    .into());
                }
            }
            boundary.body
        }
    };
    // STEP file numbers are u64. Retain a full-width table alongside the
    // installation rather than narrowing them to authored feature tags.
    let faces = body.faces().iter().map(|f| f.role).collect();
    let body = body.map_roles(|_| Vec::new(), |_| ());
    let source = NativeSource::from_body(body, Placement3::IDENTITY)?;
    let id = assembly.add_native_part(&format!("part-{definition}"), source, &["finish"])?;
    assembly.bind_region_slot(id, 0, "finish")?;
    Ok(Some(Part { id, solid, faces }))
}

fn scene(doc: &Document<'_>, check: Check) -> Result<Scene> {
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
    let mut nodes = Vec::with_capacity(placed.len());
    for (i, p) in placed.iter().enumerate() {
        let definition = p.occurrence.definition.number();
        let usage = p.occurrence.usage.map(Entity::number);
        let key = usage.map_or_else(|| format!("root-{definition}"), |id| format!("use-{id}"));
        let parent = p.occurrence.parent.map(|i| nodes[i]);
        let local = p
            .occurrence
            .parent
            .map_or(p.world, |i| rigid_inverse(placed[i].world) * p.world);
        let part = match definitions.entry(definition) {
            std::collections::btree_map::Entry::Occupied(entry) => *entry.get(),
            std::collections::btree_map::Entry::Vacant(entry) => {
                let part = install(
                    &mut scene.assembly,
                    definition,
                    links.geometry(p.representation)?,
                    check,
                )
                .map_err(|e| format!("definition #{definition}: {e}"))?;
                *entry.insert(part.map(|part| {
                    let id = part.id;
                    scene.parts.insert(id, part);
                    id
                }))
            }
        };
        let node = match part {
            Some(id) => scene.assembly.add_instance(parent, &key, id, local)?,
            None if has_children[i] => scene.assembly.add_frame(parent, &key, local)?,
            None => {
                return Err(format!("leaf definition #{definition} has no supported solid").into());
            }
        };
        nodes.push(node);
        scene
            .assembly
            .set_metadata(node, "stepDefinition", &definition.to_string())?;
        if let Some(id) = usage {
            scene
                .assembly
                .set_metadata(node, "stepUsageName", names[&id])?;
        }
        let Some(id) = part else { continue };
        let part = &scene.parts[&id];
        if let Some(fill) = colors.get(part.solid, usage) {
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
                Color::Named(name) => return Err(format!("unmapped display color {name}").into()),
            };
            let [r, g, b] = rgb;
            let material = format!("color-{}", fill.color_source);
            scene.materials.entry(material.clone()).or_insert_with(|| {
                json!({
                    "pbrMetallicRoughness":{"baseColorFactor":[r,g,b,1.],"metallicFactor":0.}
                })
            });
            scene.assembly.bind_material(node, "finish", &material)?;
        }
    }
    let mapped = scene
        .parts
        .values()
        .map(|p| p.solid)
        .collect::<std::collections::BTreeSet<_>>();
    for fill in colors.assignments() {
        if !mapped.contains(&fill.target) {
            return Err(format!("unmapped style #{} on item #{}", fill.source, fill.target).into());
        }
    }
    Ok(scene)
}

fn main() -> Result<()> {
    let mut args = std::env::args_os().skip(1).peekable();
    let mut check = Check::Convex;
    let mut measure = true;
    while let Some(arg) = args.peek() {
        if arg == "--boundary" {
            check = Check::Boundary;
        } else if arg == "--export-only" {
            measure = false;
        } else {
            break;
        }
        args.next();
    }
    let (Some(input), Some(output), None) = (args.next(), args.next(), args.next()) else {
        return Err("expected [--boundary] [--export-only] INPUT.step OUTPUT.glb".into());
    };
    let limits = Limits::default();
    let mut text = String::new();
    File::open(input)?
        .take(limits.bytes as u64 + 1)
        .read_to_string(&mut text)?;
    let doc = Document::parse(&text, &limits)?;
    let (bytes, report) = convert(&doc, check, measure)?;
    File::create_new(output)?.write_all(&bytes)?;
    println!("{report}");
    Ok(())
}

fn convert(doc: &Document<'_>, check: Check, measure: bool) -> Result<(Vec<u8>, Value)> {
    let scene = scene(doc, check)?;
    let mut compiler = PartCompiler::new();
    let mut policy = CompilePolicy::default();
    policy.native.tolerance = 0.0001;
    let clearance_tolerance = policy.native.tolerance;
    let coarse = measure
        .then(|| compiler.compile_snapshot(&scene.assembly, &policy))
        .transpose()?;
    policy.native.tolerance = 0.00001;
    let fine = compiler.compile_snapshot(&scene.assembly, &policy)?;
    let gaps = coarse
        .as_ref()
        .map(|c| clearances(&scene, c, &fine))
        .transpose()?;
    let asset = export_glb_with_materials(
        &scene.assembly,
        fine.compiled(),
        &|key: &str| scene.materials.get(key).cloned(),
        GltfExportOptions::z_up_to_y_up(),
    )?;
    let glb = GlbDocument::parse(&asset.bytes)?;
    let validation = match check {
        Check::Convex => "convex_solid",
        Check::Boundary => "boundary_and_face_trims",
    };
    let result = json!({
        "validation":validation,
        "clearance_tolerance_mm":measure.then_some(clearance_tolerance*1000.),
        "export_tolerance_mm":policy.native.tolerance*1000.,
        "parts":scene.parts.len(),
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
