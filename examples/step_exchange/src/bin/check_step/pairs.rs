// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Native broad phase and optional polygon and section checks.

use exedra_analytic::{
    bounds::{FaceIndex, FacePairError},
    geometry::Surface,
    validation::{
        BoundaryValidationPolicy, PolygonContact as Contact, PolygonContactError, PolygonContacts,
        SectionContact, SectionContactError, SectionContacts, TrimValidation,
    },
};
use exedra_step_read::solid::InspectedBoundary;
use serde_json::{Value, json};
use std::collections::{BTreeMap, BinaryHeap};

fn surface_name(surface: &Surface) -> &'static str {
    match surface {
        Surface::Plane(_) => "plane",
        Surface::Cylinder(_) => "cylinder",
        Surface::Cone(_) => "cone",
        Surface::Sphere(_) => "sphere",
        Surface::Torus(_) => "torus",
        Surface::Ruled(_) => "ruled",
        Surface::Spline(_) => "spline",
    }
}

struct Group {
    count: usize,
    example: [u64; 2],
}

// Bounded by surface combinations and two trim states. Keep a real
// source pair in each group independently of index traversal order.
#[derive(Default)]
struct Unresolved {
    groups: BTreeMap<([&'static str; 2], bool), Group>,
}

impl Unresolved {
    fn record(&mut self, mut faces: [(&'static str, u64); 2], certified: bool) {
        faces.sort_unstable();
        let ids = faces.map(|(_, id)| id);
        let key = (faces.map(|(name, _)| name), certified);
        let group = self.groups.entry(key).or_insert(Group {
            count: 0,
            example: ids,
        });
        group.count += 1;
        group.example = ids.min(group.example);
    }

    fn finish(self) -> Value {
        let groups = self
            .groups
            .into_iter()
            .map(|((surfaces, certified), group)| {
                json!({
                    "surfaces": surfaces,
                    "trims_certified": certified,
                    "count": group.count,
                    "example_faces": group.example,
                })
            });
        Value::Array(groups.collect())
    }
}

fn retain<T: Ord>(examples: &mut BinaryHeap<T>, item: T) {
    if examples.len() < 8 {
        examples.push(item);
    } else if let Some(mut largest) = examples.peek_mut()
        && item < *largest
    {
        *largest = item;
    }
}

#[derive(Default)]
struct Summary {
    separated: usize,
    edges: usize,
    rims: usize,
    chains: usize,
    vertices: usize,
    unsupported: usize,
    crossings: usize,
    overlaps: usize,
    touches: usize,
    examples: BinaryHeap<([u64; 2], &'static str)>,
}

impl Summary {
    fn record(
        &mut self,
        ids: [u64; 2],
        outcome: Result<Contact, PolygonContactError>,
    ) -> Result<(), PolygonContactError> {
        match outcome {
            Ok(Contact::Separated) => self.separated += 1,
            Ok(Contact::SharedEdge(_)) => self.edges += 1,
            Ok(Contact::SharedVertex(_)) => self.vertices += 1,
            Ok(Contact::Touching) => {
                self.touches += 1;
                retain(&mut self.examples, (ids, "touching"));
            }
            Ok(Contact::Crossing) => {
                self.crossings += 1;
                retain(&mut self.examples, (ids, "crossing"));
            }
            Ok(Contact::Overlap) => {
                self.overlaps += 1;
                retain(&mut self.examples, (ids, "overlap"));
            }
            Err(PolygonContactError::Unsupported(_)) => self.unsupported += 1,
            Err(e) => return Err(e),
        }
        Ok(())
    }

    fn finish(self, sections: bool) -> Value {
        let status = if !self.examples.is_empty() {
            "contacts"
        } else if self.unsupported > 0 {
            "incomplete"
        } else {
            "clear"
        };
        let examples: Vec<_> = self
            .examples
            .into_sorted_vec()
            .into_iter()
            .map(|(faces, kind)| json!({"faces":faces,"relation":kind}))
            .collect();
        let mut row = json!({"status":status, "separated":self.separated, "shared_edges":self.edges,
            "shared_vertices":self.vertices, "unsupported":self.unsupported, "crossings":self.crossings,
            "overlaps":self.overlaps, "touches":self.touches, "examples":examples});
        if sections {
            row["shared_rims"] = json!(self.rims);
            if self.chains != 0 {
                row["shared_chains"] = json!(self.chains);
            }
        }
        row
    }
}

pub(super) fn check(
    b: &InspectedBoundary,
    policy: &BoundaryValidationPolicy,
    check: super::PairCheck,
) -> Value {
    let index = match FaceIndex::build(&b.body) {
        Ok(index) => index,
        Err(error) => {
            eprintln!("solid #{} {error}", b.solid);
            return json!({"status":"refused", "code":"bounds"});
        }
    };
    let mut examples = BinaryHeap::with_capacity(8);
    let mut query = check.tests.map(|n| PolygonContacts::new(&b.body, n));
    let mut summary = Summary::default();
    let mut unresolved = check.unresolved_pairs.then(Unresolved::default);
    let mut error = None;
    let mut sections = if let Some(n) = check.tests.filter(|_| check.sections) {
        match SectionContacts::prepare_refined(&b.body, policy, n) {
            Ok(q) => Some(q),
            Err(e) => {
                eprintln!("solid #{} {e}", b.solid);
                error = Some("boundary");
                None
            }
        }
    } else {
        None
    };
    let result = index.visit_pairs(policy.max_gap, check.box_tests, |pair| {
        let ids = pair.map(|id| b.body.faces()[id.index()].role);
        retain(&mut examples, ids);
        if let Some(q) = &mut query
            && error.is_none()
        {
            let mut outcome = q.classify(pair);
            if matches!(outcome, Err(PolygonContactError::Unsupported(_)))
                && let Some(s) = &mut sections
            {
                match s.classify(pair) {
                    Ok(SectionContact::SharedChain) => {
                        summary.chains += 1;
                        return;
                    }
                    Ok(SectionContact::SharedRim(_)) => {
                        summary.rims += 1;
                        return;
                    }
                    Ok(SectionContact::MultipleSharedVertices) => {
                        summary.vertices += 1;
                        return;
                    }
                    Ok(SectionContact::SharedVertex(id)) => outcome = Ok(Contact::SharedVertex(id)),
                    Ok(SectionContact::SharedEdge(edge)) => outcome = Ok(Contact::SharedEdge(edge)),
                    Ok(SectionContact::Crossing) => outcome = Ok(Contact::Crossing),
                    Ok(SectionContact::Separated) => outcome = Ok(Contact::Separated),
                    Ok(SectionContact::Unresolved) => {}
                    Err(e) => {
                        error = Some(match e {
                            SectionContactError::WorkLimit => "section_budget",
                            SectionContactError::InvalidPair(_) => "section",
                        });
                        return;
                    }
                }
            }
            if let Some(groups) = &mut unresolved
                && matches!(outcome, Err(PolygonContactError::Unsupported(_)))
            {
                let faces = pair.map(|id| {
                    let face = &b.body.faces()[id.index()];
                    (surface_name(&face.surface), face.role)
                });
                let certified = pair.iter().all(|id| {
                    matches!(
                        b.report.face_trims[id.index()],
                        Some(TrimValidation::Certified(_))
                    )
                });
                groups.record(faces, certified);
            }
            error = summary.record(ids, outcome).err().map(|e| match e {
                PolygonContactError::WorkLimit => "corner_budget",
                _ => "polygon",
            });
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
            let mut row = json!({"status":"complete", "candidates":work.candidates, "examples":examples.into_sorted_vec()});
            if let Some(q) = sections {
                eprintln!(
                    "solid #{} section tests remaining {}",
                    b.solid,
                    q.remaining()
                );
            }
            if let Some(q) = query {
                eprintln!(
                    "solid #{} corner pairs remaining {}",
                    b.solid,
                    q.remaining()
                );
                row[if check.sections {
                    "contacts"
                } else {
                    "polygons"
                }] = match error {
                    None => {
                        let mut verdict = summary.finish(check.sections);
                        if let Some(groups) = unresolved {
                            verdict["unresolved_pairs"] = groups.finish();
                        }
                        verdict
                    }
                    Some(code) => json!({"status":"refused","code":code}),
                };
            }
            row
        }
        Err(FacePairError::SearchLimit(work)) => {
            json!({"status":"refused", "code":"box_budget", "examined":work.box_tests})
        }
        Err(FacePairError::InvalidGap) => json!({"status":"refused", "code":"invalid_gap"}),
    }
}
