// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Survey STEP exchange structure without loading geometry.

use exedra_step_read::{
    Document, Limits,
    appearance::Color,
    assembly::{GraphError, PlacementError, UseField, UseProblem},
};
use serde_json::json;
use std::{collections::BTreeMap, error::Error, fs::File, io::Read, path::Path};

fn structure(doc: &Document<'_>) -> serde_json::Value {
    let graph = match doc.product_graph() {
        Ok(graph) => graph,
        Err(GraphError::Use(e)) => return json!({"status":"invalid_use","source":e.source}),
        Err(GraphError::Cycle(ids)) => {
            return json!({"status":"cycle","length":ids.len(),"uses":&ids[..ids.len().min(8)]});
        }
    };
    let Ok(items) = graph.occurrences(100_000) else {
        return json!({"status":"expansion_limit","root_count":graph.roots().count(),
            "occurrences":graph.occurrence_count()});
    };
    let mut sample = Vec::new();
    for item in items.take(8) {
        sample.push(json!({
            "definition":item.definition.number(),
            "usage":item.usage.map(|e|e.number()),
            "parent_index":item.parent
        }));
    }
    let colors = doc.surface_colors();
    let appearance = match &colors {
        Ok(index) => json!({"status":"ok","assignments":index.assignments().len()}),
        Err(e) => json!({"status":"unavailable","source":e.source,"reason":e.to_string()}),
    };
    let placement = match graph.placements(100_000) {
        Ok(placed) => {
            let links = doc.shape_links();
            for (row, part) in sample.iter_mut().zip(placed) {
                row["representation"] = json!(part.representation.number());
                row["metres_per_unit"] = json!(part.metres_per_unit);
                row["world_metres"] = json!(part.world.rows);
                let geometry = match links
                    .as_ref()
                    .map_err(|e| *e)
                    .and_then(|links| links.geometry(part.representation))
                {
                    Ok(g) => g,
                    Err(e) => {
                        row["geometry_error"] = json!({"source":e.source,"reason":e.to_string()});
                        continue;
                    }
                };
                row["geometry_representation"] = json!(geometry.number());
                if let Ok(colors) = &colors {
                    let usage = part.occurrence.usage.map(|u| u.number());
                    let fills=geometry.shape_items().into_iter().flatten().flatten()
                        .filter_map(|item|colors.get(item.number(),usage)).take(8)
                        .map(|a|{
                            let color=match a.color { Color::Named(s)=>json!(s),Color::Rgb(v)=>json!(v) };
                            json!({"item":a.target, "style":a.source, "usage":a.usage, "color":color})
                        }).collect::<Vec<_>>();
                    row["fills"] = json!(fills);
                }
            }
            json!({"status":"placed"})
        }
        Err(error) => {
            let source = match error {
                PlacementError::Data { source, .. } => Some(source),
                _ => None,
            };
            json!({"status":"unavailable","source":source,"reason":error.to_string()})
        }
    };
    json!({
        "status":"ok","placement":placement,"appearance":appearance,
        "root_count":graph.roots().count(),
        "roots":graph.roots().take(8).map(|e|e.number()).collect::<Vec<_>>(),
        "occurrences":graph.occurrence_count(),"examples":sample
    })
}

fn inspect(path: &Path) -> Result<serde_json::Value, Box<dyn Error>> {
    let limits = Limits::default();
    let mut source = String::new();
    File::open(path)?
        .take(limits.bytes as u64 + 1)
        .read_to_string(&mut source)?;
    let doc = Document::parse(&source, &limits)?;
    let mut components = BTreeMap::new();
    for entity in doc.entities() {
        for component in entity.components() {
            *components
                .entry(component.name().expect("typed component"))
                .or_insert(0_usize) += 1;
        }
    }
    let mut missing = Vec::new();
    let mut count = 0;
    for (owner, value) in doc.unresolved() {
        count += 1;
        if missing.len() < 8 {
            missing.push(
                json!({"owner":owner.number(),"target":value.reference(),"bytes":value.span()}),
            );
        }
    }
    let mut links = Vec::new();
    let mut problems = Vec::new();
    let (mut resolved, mut failed) = (0_usize, 0_usize);
    for result in doc.assembly_uses() {
        match result {
            Ok(link) => {
                resolved += 1;
                if links.len() < 8 {
                    links.push(json!({
                        "source":link.source.number(),"name":link.name,
                        "parent":link.parent.number(),"child":link.child.number()
                    }));
                }
            }
            Err(e) => {
                failed += 1;
                if problems.len() < 8 {
                    let field = match e.field {
                        UseField::Layout => "layout",
                        UseField::Name => "name",
                        UseField::Parent => "parent",
                        UseField::Child => "child",
                    };
                    let (problem, target) = match e.problem {
                        UseProblem::Complex => ("complex", None),
                        UseProblem::Parameter => ("parameter", None),
                        UseProblem::Missing(n) => ("missing", Some(n)),
                        UseProblem::UnsupportedTarget(n) => ("unsupported_target", Some(n)),
                    };
                    problems.push(json!({"source":e.source,"field":field,"problem":problem,"target":target,"bytes":e.span}));
                }
            }
        }
    }
    Ok(json!({
        "schemas":doc.schemas(),
        "structure":structure(&doc),
        "entities":doc.entities().len(),
        "components":components,
        "assembly_uses":{"resolved":resolved,"failed":failed,"examples":links,"problems":problems},
        "missing_references":{"count":count,"examples":missing}
    }))
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut paths = std::env::args_os().skip(1).peekable();
    if paths.peek().is_none() {
        return Err("expected one or more STEP paths".into());
    }
    let mut failures = 0;
    for name in paths {
        let path = Path::new(&name);
        let result = match inspect(path) {
            Ok(report) => json!({"file":path.to_string_lossy(),"inventory":report}),
            Err(error) => {
                failures += 1;
                json!({"file":path.to_string_lossy(),"error":error.to_string()})
            }
        };
        println!("{result}");
    }
    if failures > 0 {
        return Err(format!("{failures} files could not be indexed").into());
    }
    Ok(())
}
