// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Survey STEP exchange structure without loading geometry.

use exedra_step_read::{Document, Limits};
use serde_json::json;
use std::{collections::BTreeMap, error::Error, fs::File, io::Read, path::Path};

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
    Ok(json!({
        "schemas":doc.schemas(),
        "entities":doc.entities().len(),
        "components":components,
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
