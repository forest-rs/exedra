// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Replay direct STEP solids without assembly expansion, healing or tessellation.

use exedra_analytic::validation::{
    BoundaryStatus, BoundaryValidationError as Issue, BoundaryValidationPolicy, TrimValidation,
    UnsupportedTrim,
};
use exedra_step_read::{
    Document, Entity, Limits,
    solid::{InspectedBoundary, SolidError},
};
use serde_json::{Value, json};
use std::{
    error::Error,
    fs::File,
    io::{BufRead, BufReader, Read},
};

fn issue_code(issue: &Issue) -> &'static str {
    match issue {
        Issue::Empty => "empty",
        Issue::LoopOwnership { .. } => "loop_ownership",
        Issue::CollapsedLoop { .. } => "collapsed_loop",
        Issue::EdgeIncidence { .. } => "edge_incidence",
        Issue::DisconnectedVertexLink { .. } => "vertex_link",
        Issue::PolygonArrangement { .. } => "polygon_arrangement",
        Issue::ChartLoop { .. } => "chart_loop",
        Issue::ChartDomain { .. } => "chart_domain",
        Issue::Winding { .. } => "winding",
        Issue::HoleContainment { .. } => "hole_containment",
        Issue::CylinderWidth { .. } => "cylinder_width",
        Issue::InvalidPolicy => "policy",
        Issue::WorkLimit { .. } => "work_limit",
        Issue::Geometry(_) => "geometry",
    }
}

fn evidence(b: &InspectedBoundary) -> Value {
    let mut findings = Vec::new();
    for (source, issue) in b.violations() {
        eprintln!("solid #{} entity #{source} {issue}", b.solid);
        let mut finding = json!({"source":source, "code":issue_code(issue)});
        if let Issue::EdgeIncidence { uses, .. } = issue {
            finding["uses"] = json!(uses);
        }
        findings.push(finding);
    }
    if b.report.shells.len() > 1 {
        findings.push(json!({"source":b.solid,"code":"multiple_shells"}));
    }
    let mut faces = Vec::new();
    for (f, trim) in b.body.faces().iter().zip(&b.report.face_trims) {
        faces.push(f.role);
        if let Some(TrimValidation::Unsupported(reason)) = trim {
            let code = match reason {
                UnsupportedTrim::MissingChart => "missing_chart",
                UnsupportedTrim::CurveFamily => "curve_family",
                UnsupportedTrim::SeparationUnresolved => "separation_unresolved",
                UnsupportedTrim::NumericLimit => "numeric_limit",
            };
            findings.push(json!({"source":f.role, "code":code}));
        }
    }
    let status = match b.status() {
        BoundaryStatus::Verified => "verified",
        BoundaryStatus::Unverified => "unverified",
        BoundaryStatus::Invalid => "invalid",
    };
    let euler: Vec<_> = b
        .report
        .shells
        .iter()
        .map(|s| s.euler_characteristic)
        .collect();
    json!({"status":status, "faces":faces, "findings":findings, "euler":euler})
}

fn inspect(rep: Entity<'_>, solid: u64, policy: &BoundaryValidationPolicy) -> Value {
    match rep.inspect_boundary(solid, policy) {
        Ok(boundary) => evidence(&boundary),
        Err(error) => {
            eprintln!("solid #{solid} {error}");
            let (source, code) = match error {
                SolidError::Data(e) => (e.source, "data"),
                SolidError::Geometry { source, .. } => (source, "geometry"),
                SolidError::Boundary { source, error } => (source, issue_code(&error)),
                SolidError::Validation { source, .. } => (source, "convex"),
            };
            json!({"status":"refused", "source":source, "code":code})
        }
    }
}

fn replay(text: &str, policy: &BoundaryValidationPolicy, mut emit: impl FnMut(Value)) {
    let doc = match Document::parse(text, &Limits::default()) {
        Ok(doc) => doc,
        Err(e) => {
            emit(json!({"status":"refused","code":"parse","error":e.to_string()}));
            return;
        }
    };
    let mut found = false;
    for rep in doc.entities().filter(|e| {
        e.components()
            .any(|c| c.name() == Some("ADVANCED_BREP_SHAPE_REPRESENTATION"))
    }) {
        let id = rep.number();
        let unresolved = |e: exedra_step_read::DataError| json!({"representation":id,"status":"refused","code":"item","source":e.source,"error":e.to_string()});
        let items = match rep.shape_items() {
            Ok(items) => items,
            Err(e) => {
                emit(unresolved(e));
                continue;
            }
        };
        for item in items {
            let item = match item {
                Ok(item) => item,
                Err(e) => {
                    emit(unresolved(e));
                    continue;
                }
            };
            if item
                .components()
                .any(|c| c.name() == Some("MANIFOLD_SOLID_BREP"))
            {
                found = true;
                let mut row = inspect(rep, item.number(), policy);
                row["representation"] = json!(id);
                row["solid"] = json!(item.number());
                emit(row);
            }
        }
    }
    if !found {
        emit(json!({"status":"refused","code":"no_direct_solids"}));
    }
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut paths = std::env::args().skip(1).peekable();
    let mut policy = BoundaryValidationPolicy::default();
    let mut reference = None;
    while let Some(flag) = paths.next_if(|s| s.starts_with("--")) {
        match flag.as_str() {
            "--expect" => {
                let path = paths.next().ok_or("missing expectations path")?;
                reference = Some(BufReader::new(File::open(path)?).lines());
            }
            "--gap" => {
                policy.max_gap = paths.next().ok_or("missing gap in metres")?.parse()?;
                if !policy.max_gap.is_finite() || policy.max_gap < 0. {
                    return Err("invalid gap".into());
                }
            }
            "--" => break,
            _ => return Err(format!("unknown flag {flag}").into()),
        }
    }
    if paths.peek().is_none() {
        return Err("expected at least one STEP file".into());
    }
    let mut failed = false;
    for path in paths {
        let mut text = String::new();
        File::open(&path)?
            .take(Limits::default().bytes as u64 + 1)
            .read_to_string(&mut text)?;
        replay(&text, &policy, |mut row| {
            row["file"] = json!(path);
            row["gap_m"] = json!(policy.max_gap);
            println!("{row}");
            if let Some(lines) = &mut reference {
                let expected = lines
                    .next()
                    .and_then(Result::ok)
                    .and_then(|line| serde_json::from_str::<Value>(&line).ok());
                if expected.as_ref() != Some(&row) {
                    failed = true;
                    eprintln!(
                        "expectation mismatch for {path} representation {} solid {}",
                        row["representation"], row["solid"]
                    );
                }
            } else if row["status"] != "verified" {
                failed = true;
            }
        });
    }
    if reference.is_some_and(|mut lines| lines.next().is_some()) {
        return Err("missing results at end of replay".into());
    }
    if failed {
        return Err("boundary checks failed".into());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use exedra_analytic::extrusion::Extrusion;
    use exedra_curves::profile::{Loop, Profile, ProfilePolicy, Segment};
    use exedra_math::Placement3;
    use exedra_step::{StepOptions, export_body};

    #[test]
    fn removing_a_cap_preserves_the_other_faces_and_reports_every_open_edge() {
        let outline = Loop::new(vec![
            Segment::line([0., 0.]),
            Segment::line([2., 0.]),
            Segment::line([2., 3.]),
            Segment::line([0., 3.]),
        ])
        .unwrap();
        let profile = Profile::new(outline, vec![], &ProfilePolicy::new(1e-9)).unwrap();
        let block = Extrusion::new(profile, Placement3::IDENTITY, 4.).unwrap();
        let mut text = export_body(block.body(), Placement3::IDENTITY, &StepOptions::default())
            .unwrap()
            .text;
        let run = |text: &str| {
            let mut rows = Vec::new();
            replay(text, &BoundaryValidationPolicy::default(), |row| {
                rows.push(row);
            });
            assert_eq!(rows.len(), 1);
            rows.pop().unwrap()
        };
        let good = run(&text);
        assert_eq!(good["status"], "verified");
        assert_eq!(good["euler"], json!([2]));
        assert_eq!(good["faces"].as_array().unwrap().len(), 6);
        let removed = {
            let doc = Document::parse(&text, &Limits::default()).unwrap();
            let shell = doc
                .entities()
                .flat_map(Entity::components)
                .find(|c| c.name() == Some("CLOSED_SHELL"))
                .unwrap();
            let mut faces = shell.children().nth(1).unwrap().children();
            let start = faces.next().unwrap().span().start;
            let end = faces.next().unwrap().span().start;
            start..end
        };
        text.replace_range(removed, "");
        let damaged = run(&text);
        assert_eq!(damaged["status"], "invalid");
        assert_eq!(
            damaged["faces"],
            json!(&good["faces"].as_array().unwrap()[1..])
        );
        let findings = damaged["findings"].as_array().unwrap();
        assert_eq!(findings.len(), 4);
        assert!(
            findings
                .iter()
                .all(|f| f["code"] == "edge_incidence" && f["source"].is_u64())
        );
    }
}
