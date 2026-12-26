// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Replay direct STEP solids with optional checks on the realized shell.

#[path = "check_step/mesh.rs"]
mod mesh;

#[derive(Clone, Copy)]
struct MeshCheck {
    tolerance: f64,
    max_pairs: usize,
}

use exedra_analytic::bounds::{FaceIndex, FacePairError};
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

// A completed search only identifies where to look more closely. Keep
// candidate counts separate from findings and traversal costs off stdout.
fn candidates(b: &InspectedBoundary, gap: f64, limit: usize) -> Value {
    let index = match FaceIndex::build(&b.body) {
        Ok(index) => index,
        Err(error) => {
            eprintln!("solid #{} {error}", b.solid);
            return json!({"status":"refused", "code":"bounds"});
        }
    };
    let mut examples = std::collections::BinaryHeap::with_capacity(8);
    let result = index.visit_pairs(gap, limit, |pair| {
        let pair = pair.map(|id| b.body.faces()[id.index()].role);
        if examples.len() < 8 {
            examples.push(pair);
        } else if let Some(mut largest) = examples.peek_mut()
            && pair < *largest
        {
            *largest = pair;
        }
    });
    match result {
        Ok(work) => {
            eprintln!(
                "solid #{} face index {} bytes, {} box tests",
                b.solid,
                index.capacity_bytes(),
                work.box_tests
            );
            json!({"status":"complete", "candidates":work.candidates, "examples":examples.into_sorted_vec()})
        }
        Err(FacePairError::SearchLimit(work)) => {
            json!({"status":"refused", "code":"box_budget", "examined":work.box_tests})
        }
        Err(FacePairError::InvalidGap) => json!({"status":"refused", "code":"invalid_gap"}),
    }
}

fn inspect(
    rep: Entity<'_>,
    solid: u64,
    policy: &BoundaryValidationPolicy,
    mesh_check: Option<MeshCheck>,
    face_box_tests: Option<usize>,
) -> Value {
    match rep.inspect_boundary(solid, policy) {
        Ok(boundary) => {
            let mut result = evidence(&boundary);
            if let Some(limit) = face_box_tests {
                result["face_pairs"] = candidates(&boundary, policy.max_gap, limit);
            }
            if let Some(check) = mesh_check {
                result["mesh"] = if boundary.status() == BoundaryStatus::Verified {
                    mesh::check(&boundary, policy, check)
                } else {
                    json!({"status":"skipped"})
                };
            }
            result
        }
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

fn replay(
    text: &str,
    policy: &BoundaryValidationPolicy,
    mesh_check: Option<MeshCheck>,
    face_box_tests: Option<usize>,
    mut emit: impl FnMut(Value),
) {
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
                let mut row = inspect(rep, item.number(), policy, mesh_check, face_box_tests);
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
    let mut mesh_tolerance = None;
    let mut mesh_pairs = None;
    let mut face_box_tests = None;
    while let Some(flag) = paths.next_if(|s| s.starts_with("--")) {
        match flag.as_str() {
            "--expect" => {
                let path = paths.next().ok_or("missing expectations path")?;
                reference = Some(BufReader::new(File::open(path)?).lines());
            }
            "--mesh-tolerance" => {
                let value: f64 = paths
                    .next()
                    .ok_or("missing mesh tolerance in metres")?
                    .parse()?;
                if !value.is_finite() || value <= 0. {
                    return Err("invalid mesh tolerance".into());
                }
                mesh_tolerance = Some(value);
            }
            "--mesh-pairs" => {
                mesh_pairs = Some(paths.next().ok_or("missing pair limit")?.parse()?);
            }
            "--face-box-tests" => {
                face_box_tests = Some(paths.next().ok_or("missing box test limit")?.parse()?);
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
    if mesh_pairs.is_some() && mesh_tolerance.is_none() {
        return Err("--mesh-pairs requires --mesh-tolerance".into());
    }
    let mesh_check = mesh_tolerance.map(|tolerance| MeshCheck {
        tolerance,
        max_pairs: mesh_pairs.unwrap_or(10_000_000),
    });
    let mut failed = false;
    for path in paths {
        let mut text = String::new();
        File::open(&path)?
            .take(Limits::default().bytes as u64 + 1)
            .read_to_string(&mut text)?;
        replay(&text, &policy, mesh_check, face_box_tests, |mut row| {
            if let Some(limit) = face_box_tests {
                row["face_box_limit"] = json!(limit);
            }
            row["file"] = json!(path);
            row["gap_m"] = json!(policy.max_gap);
            if let Some(check) = mesh_check {
                row["mesh_tolerance_m"] = json!(check.tolerance);
                row["mesh_pair_limit"] = json!(check.max_pairs);
            }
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
            } else if row["status"] != "verified"
                || (face_box_tests.is_some() && row["face_pairs"]["status"] != "complete")
                || (mesh_check.is_some() && row["mesh"]["status"] != "outward")
            {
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
    fn mesh_inspection_distinguishes_an_inverted_block_from_an_open_one() {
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
        let run = |text: &str, max_pairs| {
            let mut rows = Vec::new();
            replay(
                text,
                &BoundaryValidationPolicy::default(),
                Some(MeshCheck {
                    tolerance: 1e-5,
                    max_pairs,
                }),
                Some(max_pairs),
                |row| {
                    rows.push(row);
                },
            );
            assert_eq!(rows.len(), 1);
            rows.pop().unwrap()
        };
        let good = run(&text, 100);
        assert_eq!(good["status"], "verified");
        assert_eq!(good["mesh"]["status"], "outward");
        let search = &good["face_pairs"];
        assert_eq!(search["status"], "complete");
        assert_eq!(search["candidates"], 12);
        let examples = search["examples"].as_array().unwrap();
        assert_eq!(examples.len(), 8);
        for id in examples.iter().flat_map(|pair| pair.as_array().unwrap()) {
            assert!(good["faces"].as_array().unwrap().contains(id));
        }
        assert_eq!(good["euler"], json!([2]));
        assert_eq!(good["faces"].as_array().unwrap().len(), 6);
        let limited = run(&text, 0);
        assert_eq!(limited["status"], "verified");
        assert_eq!(
            limited["face_pairs"],
            json!({"status":"refused","code":"box_budget","examined":0})
        );
        assert_eq!(
            limited["mesh"],
            json!({"status":"refused","code":"pair_budget","examined":0})
        );
        // Reverse every face together. The loops still agree locally.
        let mut inward = text.clone();
        let doc = Document::parse(&text, &Limits::default()).unwrap();
        for c in doc.entities().flat_map(Entity::components) {
            if matches!(c.name(), Some("FACE_OUTER_BOUND" | "ADVANCED_FACE")) {
                let flag = c.children().last().unwrap();
                inward.replace_range(
                    flag.span(),
                    if flag.text() == ".T." { ".F." } else { ".T." },
                );
            }
        }
        let inverted = run(&inward, 100);
        assert_eq!(inverted["status"], "verified");
        assert_eq!(inverted["mesh"]["status"], "inward");
        assert_eq!(inverted["mesh"]["reversed_triangles"], 12);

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
        let damaged = run(&text, 100);
        assert_eq!(damaged["status"], "invalid");
        assert_eq!(damaged["mesh"]["status"], "skipped");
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
