// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Native broad phase and optional exact polygon checks.

use exedra_analytic::{
    bounds::{FaceIndex, FacePairError},
    validation::{PolygonContact as Contact, PolygonContactError, PolygonContacts},
};
use exedra_step_read::solid::InspectedBoundary;
use serde_json::{Value, json};
use std::collections::BinaryHeap;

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

    fn finish(self) -> Value {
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
        json!({"status":status, "separated":self.separated, "shared_edges":self.edges,
            "shared_vertices":self.vertices, "unsupported":self.unsupported, "crossings":self.crossings,
            "overlaps":self.overlaps, "touches":self.touches, "examples":examples})
    }
}

pub(super) fn check(
    b: &InspectedBoundary,
    gap: f64,
    limit: usize,
    polygon_tests: Option<usize>,
) -> Value {
    let index = match FaceIndex::build(&b.body) {
        Ok(index) => index,
        Err(error) => {
            eprintln!("solid #{} {error}", b.solid);
            return json!({"status":"refused", "code":"bounds"});
        }
    };
    let mut examples = BinaryHeap::with_capacity(8);
    let mut query = polygon_tests.map(|n| PolygonContacts::new(&b.body, n));
    let mut summary = Summary::default();
    let mut error = None;
    let result = index.visit_pairs(gap, limit, |pair| {
        let ids = pair.map(|id| b.body.faces()[id.index()].role);
        retain(&mut examples, ids);
        if let Some(q) = &mut query
            && error.is_none()
        {
            error = summary.record(ids, q.classify(pair)).err();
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
            if let Some(q) = query {
                eprintln!(
                    "solid #{} corner pairs remaining {}",
                    b.solid,
                    q.remaining()
                );
                row["polygons"] = match error {
                    None => summary.finish(),
                    Some(PolygonContactError::WorkLimit) => {
                        json!({"status":"refused","code":"corner_budget"})
                    }
                    Some(e) => {
                        eprintln!("solid #{} {e}", b.solid);
                        json!({"status":"refused","code":"polygon"})
                    }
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
