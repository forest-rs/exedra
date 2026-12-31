// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Report candidate edits separately from the original evidence.

use super::*;
pub(super) use exedra_analytic::repair::ArcAdjustment as Mode;
use exedra_analytic::{
    body::{EdgeId, FaceId},
    repair::AdjustmentError,
};

pub(super) fn run(
    source: InspectedBoundary,
    policy: &BoundaryValidationPolicy,
    mode: Mode,
    check: impl FnOnce(&InspectedBoundary) -> Value,
) -> Value {
    let fraction = mode.fraction();
    let faces: Vec<_> = source
        .report
        .face_trims
        .iter()
        .enumerate()
        .filter(|(_, t)| {
            matches!(
                t,
                Some(TrimValidation::Unsupported(
                    UnsupportedTrim::SeparationUnresolved
                ))
            )
        })
        .map(|(i, _)| FaceId(u32::try_from(i).expect("native face ID")))
        .collect();
    let face = |id: FaceId| source.body.faces()[id.index()].role;
    let edge = |id: EdgeId| source.body.edges()[id.index()].role;
    let candidate = match source.body.adjust_planar_returns(&faces, mode, policy) {
        Ok(Some(candidate)) => candidate,
        Ok(None) => return json!({"fraction":fraction,"status":"skipped"}),
        Err(error) => {
            use AdjustmentError::*;
            return match error {
                Conflict(id) => {
                    json!({"fraction":fraction,"status":"refused","code":"conflicting_offsets","face":face(id)})
                }
                Endpoint(id, e) => {
                    json!({"fraction":fraction,"status":"refused","code":"endpoint","face":face(id),"edge":edge(e)})
                }
                Gap(id, e, bound) => {
                    json!({"fraction":fraction,"status":"refused","code":"gap","face":face(id),"edge":edge(e),"bound_m":bound})
                }
                Inspection(error) => {
                    json!({"fraction":fraction,"status":"refused","code":issue_code(&error)})
                }
                InvalidFraction | InvalidFace(_) => {
                    json!({"fraction":fraction,"status":"refused","code":"invalid_input"})
                }
            };
        }
    };
    let edits = candidate.edits.iter().map(|e|{
        let mut edit = json!({"face":face(e.face),"edge":edge(e.edge),"occurrence":e.occurrence,"bound_m":e.edge_gap});
        if e.applied_fraction != fraction {
            edit["applied_fraction"] = json!(e.applied_fraction);
        }
        edit
    }).collect();
    let mut result = check(&InspectedBoundary {
        body: candidate.body,
        report: candidate.report,
        ..source
    });
    result["fraction"] = json!(fraction);
    result["edits"] = Value::Array(edits);
    result
}
