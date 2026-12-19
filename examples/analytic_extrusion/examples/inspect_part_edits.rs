// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Follow one mounting hole in two occurrences of a retained native plate.
//! Run with `cargo run -p analytic_extrusion --example inspect_part_edits`.

use exedra::{
    analytic::extrusion::{Boundary, Extrusion, FaceId, FaceRole, Surface, Workplane},
    compile::{
        CompilePolicy, NativeFaceSelection, NativeSelectionError, NativeSource, PartCompiler,
        PartId, PartInput, PartSnapshot, PartSource, PreparedSource, SnapshotBody,
    },
    constructive::{builders, ir::Placement3},
    curves::profile::{LoopRef, ProfilePolicy, SegTag},
};
use serde_json::{Value, json};
use std::{collections::BTreeSet, error::Error, sync::Arc, time::Instant};

type Result<T> = std::result::Result<T, Box<dyn Error>>;
const TAGS: [u32; 4] = [101, 102, 103, 104];
const PROBE: [f64; 2] = [-22.5, -10.];

fn plate(shift: f64, tags: [u32; 4]) -> Result<PreparedSource> {
    let centers = [(-20. + shift, -10.), (20., -10.), (20., 10.), (-20., 10.)];
    let mut holes = Vec::new();
    for (tag, center) in tags.into_iter().zip(centers) {
        holes.push(
            builders::circle(3.)?
                .tagged(SegTag(tag))
                .translated(center)?,
        );
    }
    let profile = builders::rect_centered(60., 40.)?.with_cutouts(holes)?;
    let solid = Workplane::XY.extrude_profile(profile, 6., &ProfilePolicy::new(1e-7))?;
    Ok(PreparedSource::new(PartSource::Native(NativeSource::from(
        solid,
    ))))
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Cylinder {
    center: [f64; 3],
    axis: [f64; 3],
    radius: f64,
}

#[derive(Debug, PartialEq)]
struct Bore {
    tag: u32,
    hole: usize,
    walls: [FaceId; 2],
    support: Cylinder,
}

#[derive(Debug, PartialEq)]
struct Unresolved {
    tag: u32,
    candidate_holes: BTreeSet<usize>,
}

// A circle in this drawing consists of two tagged semicircles. Verify both
// supports and the profile loop before treating a segment tag as a feature.
fn resolve(solid: &Extrusion, tag: u32) -> std::result::Result<Bore, Unresolved> {
    let mut holes = BTreeSet::new();
    let mut walls = Vec::new();
    for (id, face) in solid.faces_tagged(SegTag(tag)) {
        let FaceRole::Wall { segment, .. } = face.role else {
            continue;
        };
        let Boundary::Profile(LoopRef::Hole(hole)) = segment.boundary else {
            continue;
        };
        holes.insert(hole);
        if let Surface::Cylinder(cylinder) = &face.surface {
            let frame = cylinder.frame();
            walls.push((
                id,
                Cylinder {
                    center: frame.transform_point([0.; 3]),
                    axis: frame.transform_vector([0., 0., 1.]),
                    radius: cylinder.radius(),
                },
            ));
        }
    }
    if let Some(&hole) = holes.first()
        && holes.len() == 1
        && let [(a, left), (b, right)] = walls.as_slice()
        && left == right
        && solid.profile().holes()[hole].segments().len() == 2
    {
        return Ok(Bore {
            tag,
            hole,
            walls: [*a, *b],
            support: *left,
        });
    }
    Err(Unresolved {
        tag,
        candidate_holes: holes,
    })
}

#[derive(Clone, Copy)]
struct Occurrence {
    path: &'static str,
    placement: Placement3,
    material: &'static str,
}

struct Inspection {
    revision: &'static str,
    part: PartSnapshot,
    bores: Vec<Bore>,
    picks: Vec<NativeFaceSelection>,
    occurrences: [Occurrence; 2],
}

fn bore_evidence(
    body: &SnapshotBody,
    bores: &[Bore],
    occurrences: [Occurrence; 2],
) -> Result<(Value, Vec<NativeFaceSelection>)> {
    let display = body.native_realization().unwrap();
    let source = body.native().unwrap();
    let solid = source.as_extrusion().unwrap();
    let mut features = Vec::new();
    let mut picks = Vec::new();
    for bore in bores {
        let support = bore.support;
        let triangle = display
            .render_faces()
            .iter()
            .position(|f| bore.walls.contains(f))
            .unwrap();
        let pick = body.native_render_face(triangle).unwrap();
        let wall = source.resolve_face(&pick)?;
        assert_eq!(
            solid.face_tag(wall),
            Some(SegTag(bore.tag)),
            "picked feature"
        );
        picks.push(pick);
        features.push(json!({
            "tag": bore.tag, "profileHole": bore.hole, "wallFaces": bore.walls.map(|f|f.0),
            "renderTriangle": triangle, "pickedFace": wall.0, "center": support.center,
            "axis": support.axis, "radius": support.radius,
            "world": occurrences.map(|o| json!({
                "path": o.path, "center": o.placement.transform_point(support.center),
                "axis": o.placement.transform_vector(support.axis)
            })),
        }));
    }
    Ok((Value::Array(features), picks))
}

fn compare(old: &Inspection, new: &Inspection) -> Value {
    let body = new.part.body(0).unwrap();
    let source = body.native().unwrap();
    let same = source.same_installation(old.part.body(0).unwrap().native().unwrap());
    for pick in &old.picks {
        let expected = if same {
            Ok(pick.native_id())
        } else {
            Err(NativeSelectionError::SourceMismatch)
        };
        assert_eq!(
            source.resolve_face(pick),
            expected,
            "pick must follow installation scope"
        );
    }

    // Both inspections resolved the entire tag registry. Neither a wall ID nor
    // a triangle ordinal establishes feature identity across an installation.
    let mut changed = Vec::new();
    for prior in &old.bores {
        let current = new.bores.iter().find(|b| b.tag == prior.tag).unwrap();
        let (a, b) = (prior.support, current.support);
        if a != b {
            let mut diff = json!({"tag": prior.tag});
            if a.center != b.center {
                diff["center"] = json!({"from": a.center, "to": b.center});
            }
            if a.axis != b.axis {
                diff["axis"] = json!({"from": a.axis, "to": b.axis});
            }
            if a.radius != b.radius {
                diff["radius"] = json!({"from": a.radius, "to": b.radius});
            }
            changed.push(diff);
        }
    }
    let mut placement = Vec::new();
    let mut material = Vec::new();
    for prior in &old.occurrences {
        let current = new
            .occurrences
            .iter()
            .find(|o| o.path == prior.path)
            .unwrap();
        if current.placement != prior.placement {
            placement.push(prior.path);
        }
        if current.material != prior.material {
            material.push(prior.path);
        }
    }
    let (a, b) = (old.part.compiled(), new.part.compiled());
    json!({
        "baseline": old.revision, "changedBores": changed, "material": material, "placement": placement,
        "displayChanged": a.bodies[0].tri != b.bodies[0].tri,
        "buffersReused": Arc::ptr_eq(a, b), "previousPicksValid": same,
    })
}

fn compile(
    compiler: &mut PartCompiler,
    source: &PreparedSource,
    tolerance: f64,
) -> Result<PartSnapshot> {
    let mut policy = CompilePolicy::default();
    policy.native.tolerance = tolerance;
    let input = PartInput::prepared("mounting-plate", source);
    Ok(compiler
        .compile_snapshot(&[input], &policy)?
        .part(PartId(0))
        .unwrap())
}

fn verify(part: &PartSnapshot, clean: &PartSnapshot) {
    let body = part.body(0).unwrap();
    let other = clean.body(0).unwrap();
    let display = body.native_realization().unwrap();
    let fresh = other.native_realization().unwrap();
    assert!(
        display.report.within_tolerance(),
        "display missed tolerance"
    );
    assert!(
        body.native()
            .unwrap()
            .same_installation(other.native().unwrap()),
        "cached geometry must use the requested installation"
    );
    assert_eq!(display.report, fresh.report, "realization evidence");
    assert_eq!(
        display.render_faces(),
        fresh.render_faces(),
        "triangle source mapping"
    );
    assert_eq!(
        part.compiled().fingerprint,
        clean.compiled().fingerprint,
        "part content"
    );
    assert_eq!(
        part.compiled().bodies[0].tri,
        clean.compiled().bodies[0].tri,
        "render buffers"
    );
    assert_eq!(
        part.compiled().bodies[0].regions,
        clean.compiled().bodies[0].regions,
        "draw ranges"
    );
}

fn inspect() -> Result<Vec<Value>> {
    let original = plate(0., TAGS)?;
    let moved = plate(1., TAGS)?;
    let ambiguous = plate(1., [101, 102, 103, 101])?;
    let corrected = plate(1., TAGS)?;
    let left = Occurrence {
        path: "/left",
        placement: Placement3::IDENTITY,
        material: "steel",
    };
    let right = Occurrence {
        path: "/right",
        placement: Placement3::from_axes([0., 1., 0.], [0., 0., 1.], [1., 0., 0.], [100., 0., 0.]),
        ..left
    };
    let painted = Occurrence {
        material: "enamel",
        ..right
    };
    let shifted = Occurrence {
        placement: Placement3::translate(5., 0., 0.) * right.placement,
        ..painted
    };
    let mut compiler = PartCompiler::with_capacity(4);
    let mut previous = None;
    let mut rows = Vec::new();
    for (revision, input, tolerance, right) in [
        ("initial", &original, 0.2, right),
        ("repeat", &original, 0.2, right),
        ("move-bore", &moved, 0.2, right),
        ("refine", &moved, 0.01, right),
        ("paint", &moved, 0.01, painted),
        ("move-occurrence", &moved, 0.01, shifted),
        ("duplicate-tag", &ambiguous, 0.01, shifted),
        ("restore-tags", &corrected, 0.01, shifted),
    ] {
        let before = compiler.counters();
        let start = Instant::now();
        let part = compile(&mut compiler, input, tolerance)?;
        let elapsed = start.elapsed();
        let after = compiler.counters();
        let mut fresh = PartCompiler::new();
        let start = Instant::now();
        let clean = compile(&mut fresh, input, tolerance)?;
        let clean_elapsed = start.elapsed();
        verify(&part, &clean);

        let inspect_start = Instant::now();
        let body = part.body(0).unwrap();
        let source = body.native().unwrap();
        let display = body.native_realization().unwrap();
        let solid = source.as_extrusion().unwrap();
        let mut row = json!({
            "revision": revision,
            "source": format!("{:032x}", source.fingerprint().0),
            "display": {"tolerance": tolerance, "deviation": display.report.max_deviation,
                       "triangles": part.compiled().triangle_count()},
            "work": {"hits": after.cache_hits - before.cache_hits,
                    "compiled": after.parts_compiled - before.parts_compiled,
                    "realizations": after.native_realizations - before.native_realizations,
                    "trianglesEmitted": after.triangles_emitted - before.triangles_emitted,
                    "cachedBoundaryBytes": compiler.native_storage().boundary_payload_bytes,
                    "compileNs": elapsed.as_nanos(), "cleanCompileNs": clean_elapsed.as_nanos()},
            "cleanMatch": true,
        });
        let bores = TAGS
            .into_iter()
            .map(|tag| resolve(solid, tag))
            .collect::<std::result::Result<Vec<_>, _>>();
        let bores = match bores {
            Ok(found) => found,
            Err(issue) => {
                row["unresolved"] =
                    json!({"tag": issue.tag, "candidateHoles": issue.candidate_holes});
                row["work"]["inspectNs"] = json!(inspect_start.elapsed().as_nanos());
                rows.push(row);
                continue; // Leave the last verified comparison baseline intact.
            }
        };
        // The plate has constant section. A profile probe checks the move
        // independently of the cylinder supports and display samples.
        let profile = solid.profile();
        let mut winding = profile.outer().query_point(PROBE)?.winding;
        for hole in profile.holes() {
            let contribution = hole.query_point(PROBE)?.winding;
            winding = winding.zip(contribution).map(|(a, b)| a + b);
        }
        row["probe"] = json!({"point": PROBE, "profileWinding": winding});
        row["geometry"] = json!({"area": source.surface_area()?, "volume": source.volume()?,
            "bounds": solid.local_bounds(), "faces": solid.faces().len()});
        let occurrences = [left, right];
        row["occurrences"] = json!(occurrences.map(|o| json!({
            "path": o.path, "material": o.material, "worldFromPart": o.placement.rows,
        })));
        let (features, picks) = bore_evidence(&body, &bores, occurrences)?;
        row["bores"] = features;
        let current = Inspection {
            revision,
            part,
            bores,
            picks,
            occurrences,
        };
        if let Some(old) = &previous {
            row["comparison"] = compare(old, &current);
        }
        row["work"]["inspectNs"] = json!(inspect_start.elapsed().as_nanos());
        rows.push(row);
        previous = Some(current);
    }
    Ok(rows)
}

fn main() -> Result<()> {
    let report = json!({
        "part": "mounting-plate",
        "units": "mm",
        "support": "native profile-hole cylinders in part coordinates",
        "revisions": inspect()?,
    });
    println!("{}", serde_json::to_string_pretty(&report)?);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_move_reaches_both_occurrences_without_changing_totals() -> Result<()> {
        let rows = inspect()?;
        let [
            initial,
            repeat,
            moved,
            fine,
            paint,
            placed,
            ambiguous,
            restored,
        ] = rows.as_slice()
        else {
            panic!("expected eight revisions");
        };
        assert_eq!(initial["geometry"], moved["geometry"]);
        assert_eq!(
            initial["display"]["triangles"],
            moved["display"]["triangles"]
        );
        assert_ne!(initial["source"], moved["source"]);
        assert_eq!(initial["probe"]["profileWinding"], 0);
        assert_eq!(moved["probe"]["profileWinding"], 1);
        assert_eq!(
            moved["comparison"]["changedBores"],
            json!([{
                "tag": 101, "center": {"from": [-20., -10., 0.], "to": [-19., -10., 0.]}
            }])
        );
        assert_eq!(moved["comparison"]["previousPicksValid"], false);
        let bore = &moved["bores"][0];
        assert_eq!(bore["radius"], 3.);
        assert_eq!(bore["world"][0]["center"], json!([-19., -10., 0.]));
        assert_eq!(bore["world"][1]["center"], json!([100., -19., -10.]));
        assert_eq!(bore["world"][1]["axis"], json!([-1., 0., 0.]));
        assert_eq!(fine["source"], moved["source"]);
        assert_eq!(fine["comparison"]["displayChanged"], true);
        assert_eq!(fine["comparison"]["previousPicksValid"], true);
        assert_eq!(paint["comparison"]["material"], json!(["/right"]));
        assert_eq!(paint["comparison"]["placement"], json!([]));
        assert_eq!(placed["comparison"]["material"], json!([]));
        assert_eq!(placed["comparison"]["placement"], json!(["/right"]));
        assert_eq!(
            placed["bores"][0]["world"][1]["center"],
            json!([105., -19., -10.])
        );

        assert_eq!(
            ambiguous["unresolved"],
            json!({"tag": 101, "candidateHoles": [0, 3]})
        );
        assert!(ambiguous.get("comparison").is_none());
        assert_eq!(restored["comparison"]["baseline"], "move-occurrence");
        assert_eq!(restored["comparison"]["previousPicksValid"], false);
        for row in [repeat, fine, paint, placed, restored] {
            assert_eq!(row["comparison"]["changedBores"], json!([]));
        }
        for row in [repeat, paint, placed, restored] {
            assert_eq!(row["work"]["hits"], 1);
            assert_eq!(row["work"]["realizations"], 0);
            assert_eq!(row["comparison"]["buffersReused"], true);
        }
        for row in [initial, moved, fine, ambiguous] {
            assert_eq!(row["work"]["realizations"], 1);
            assert_eq!(row["work"]["trianglesEmitted"], row["display"]["triangles"]);
        }
        Ok(())
    }
}
