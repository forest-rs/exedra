// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::*;
use exedra_analytic::extrusion::Extrusion;
use exedra_curves::profile::{Loop, Profile, ProfilePolicy, Segment};
use exedra_step::{LengthUnit, StepOptions, export_body};

fn inspection(check: Check) -> Inspection {
    Inspection {
        check,
        policy: BoundaryValidationPolicy::default(),
        adjustment: None,
    }
}

// Wrap the writer's solid with a parent and two equally named uses.
fn pair(holes: Vec<Loop>) -> Result<String> {
    pair_at(holes, Placement3::IDENTITY)
}
fn pair_at(holes: Vec<Loop>, placement: Placement3) -> Result<String> {
    let outline = Loop::new(
        [[10., -8.], [10., 8.], [-10., 8.], [-10., -8.]]
            .map(Segment::line)
            .to_vec(),
    )?;
    let profile = Profile::new(outline, holes, &ProfilePolicy::new(1e-9))?;
    let block = Extrusion::new(profile, Placement3::IDENTITY, 6.)?;
    let options = StepOptions {
        units: LengthUnit::Millimetre,
        ..StepOptions::default()
    };
    let mut text = export_body(block.body(), placement, &options)?.text;
    let doc = Document::parse(&text, &Limits::default())?;
    let leaf = doc.product_graph()?.placements(1)?[0];
    let rep = leaf.representation;
    let child = leaf.occurrence.definition.number();
    let mut args = rep.components().next().unwrap().children().skip(1);
    let items = args.next().unwrap();
    let context = args.next().unwrap().text();
    drop(args);
    let mut data = format!(
        "
#900=PRODUCT_DEFINITION('parent','',$,$);
#901=PRODUCT_DEFINITION_SHAPE('','',#900);
#902=SHAPE_DEFINITION_REPRESENTATION(#901,#903);
#903=SHAPE_REPRESENTATION('',(#904,#905),{context});
#904=AXIS2_PLACEMENT_3D('',#906,#908,#909);
#905=AXIS2_PLACEMENT_3D('',#907,#908,#909);
#906=CARTESIAN_POINT('',(0.,0.,0.));
#907=CARTESIAN_POINT('',(30.,0.,0.));
#908=DIRECTION('',(0.,0.,1.));
#909=DIRECTION('',(1.,0.,0.));"
    );
    for (i, axis) in [(1, 904), (2, 905)] {
        use std::fmt::Write;
        let rep = rep.number();
        writeln!(
            data,
            "
#91{i}=NEXT_ASSEMBLY_USAGE_OCCURRENCE('{i}','Pad','',#900,#{child},$);
#92{i}=PRODUCT_DEFINITION_SHAPE('','',#91{i});
#93{i}=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#94{i},#92{i});
#94{i}=(REPRESENTATION_RELATIONSHIP('','',#{rep},#903)
 REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#95{i}) SHAPE_REPRESENTATION_RELATIONSHIP());
#95{i}=ITEM_DEFINED_TRANSFORMATION('','',#904,#{axis});"
        )?;
    }
    let insert = items.span().start + 1;
    text.insert_str(insert, "#904,");
    text.insert_str(text.rfind("ENDSEC;").unwrap(), &data);
    Ok(text)
}

#[test]
fn repeated_part_keeps_both_paths_and_clearance_faces() -> Result<()> {
    let text = pair(vec![])?;
    let doc = Document::parse(&text, &Limits::default())?;
    let (bytes, report) = convert(&doc, inspection(Check::Convex), Output::Measure)?;
    assert_eq!(report["parts"], 1);
    assert_eq!(report["native_realizations"], 2);
    let gaps = report["within_12mm"].as_array().unwrap();
    assert_eq!(gaps.len(), 1);
    assert!((gaps[0]["distance_mm"].as_f64().unwrap() - 10.).abs() < 1e-5);
    // At a shared corner two occurrences can both select the bottom
    // face of the one definition. The path distinguishes the witnesses.
    for (side, path) in [
        ("first", "root-900/use-911"),
        ("second", "root-900/use-912"),
    ] {
        assert_eq!(gaps[0][side]["path"], path);
        let id = gaps[0][side]["step_face"].as_u64().unwrap();
        let x = gaps[0][side]["point_m"][0].as_f64().unwrap();
        let expected = if side == "first" { 0.010 } else { 0.020 };
        assert!((x - expected).abs() < 1e-8);
        assert_eq!(
            doc.entity(id).unwrap().components().next().unwrap().name(),
            Some("ADVANCED_FACE")
        );
    }
    let glb = GlbDocument::parse(&bytes)?;
    let json = glb.json();
    let nodes = json["nodes"].as_array().unwrap();
    let uses: Vec<_> = nodes.iter().filter(|n| n.get("mesh").is_some()).collect();
    assert_eq!(uses.len(), 2);
    assert_ne!(uses[0]["mesh"], uses[1]["mesh"]);
    assert_ne!(uses[0]["matrix"], uses[1]["matrix"]);
    let meshes = json["meshes"].as_array().unwrap();
    assert_eq!(meshes.len(), 2);
    assert_eq!(meshes[0], meshes[1]);
    assert_eq!(report["glb_triangles"], 24);
    Ok(())
}

#[test]
fn distant_geometry_keeps_local_mesh_precision_and_world_clearance() -> Result<()> {
    // Positions in this STEP file are in millimetres. The definition is
    // 100 m from its native origin before either use is placed.
    let text = pair_at(vec![], Placement3::translate(100_000., 0., 0.))?;
    let doc = Document::parse(&text, &Limits::default())?;
    let (bytes, report) = convert(&doc, inspection(Check::Boundary), Output::Measure)?;
    assert_eq!(report["parts"], 1);
    assert_eq!(report["placed_solids"], 2);
    assert_eq!(report["within_local_tolerance"], true);
    assert!(report["max_local_deviation_mm"].as_f64().unwrap() < 1e-5);
    let hit = &report["within_12mm"][0];
    assert!((hit["distance_mm"].as_f64().unwrap() - 10.).abs() < 1e-5);
    for (side, expected) in [("first", 100.010), ("second", 100.020)] {
        assert!((hit[side]["point_m"][0].as_f64().unwrap() - expected).abs() < 1e-8);
    }
    let glb = GlbDocument::parse(&bytes)?;
    let json = glb.json();
    let meshes = json["meshes"].as_array().unwrap();
    assert_eq!(meshes.len(), 2);
    let pos = usize::try_from(
        meshes[0]["primitives"][0]["attributes"]["POSITION"]
            .as_u64()
            .unwrap(),
    )?;
    let accessor = &json["accessors"][pos];
    assert!((accessor["max"][0].as_f64().unwrap() - 0.010).abs() < 1e-8);
    assert!((accessor["min"][0].as_f64().unwrap() + 0.010).abs() < 1e-8);
    Ok(())
}

#[test]
fn empty_leaf_cannot_disappear_into_a_successful_export() -> Result<()> {
    let mut text = pair(vec![])?;
    let context = Document::parse(&text, &Limits::default())?
        .entity(903)
        .unwrap()
        .components()
        .next()
        .unwrap()
        .children()
        .nth(2)
        .unwrap()
        .reference()
        .unwrap();
    text.insert_str(
        text.rfind("ENDSEC;").unwrap(),
        &format!(
            "
#960=PRODUCT_DEFINITION('empty','',$,$);
#961=PRODUCT_DEFINITION_SHAPE('','',#960);
#962=SHAPE_DEFINITION_REPRESENTATION(#961,#963);
#963=SHAPE_REPRESENTATION('',(#904),#{context});
#964=NEXT_ASSEMBLY_USAGE_OCCURRENCE('3','Pad','',#900,#960,$);
#965=PRODUCT_DEFINITION_SHAPE('','',#964);
#966=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#967,#965);
#967=(REPRESENTATION_RELATIONSHIP('','',#963,#903)
 REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#968) SHAPE_REPRESENTATION_RELATIONSHIP());
#968=ITEM_DEFINED_TRANSFORMATION('','',#904,#905);
"
        ),
    );
    let doc = Document::parse(&text, &Limits::default())?;
    assert_eq!(doc.product_graph()?.placements(4)?.len(), 4);
    assert!(
        convert(&doc, inspection(Check::Convex), Output::Measure)
            .unwrap_err()
            .to_string()
            .contains("leaf definition #960")
    );
    Ok(())
}

#[test]
fn drilled_parts_require_explicit_boundary_checks() -> Result<()> {
    let hole = Loop::new(vec![
        Segment::arc([-2., 0.], 1.),
        Segment::arc([2., 0.], 1.),
    ])?
    .reversed();
    let text = pair(vec![hole])?;
    let doc = Document::parse(&text, &Limits::default())?;
    assert!(convert(&doc, inspection(Check::Convex), Output::Measure).is_err());
    let (_, report) = convert(&doc, inspection(Check::Boundary), Output::Measure)?;
    assert_eq!(report["validation"], "boundary_and_face_trims");
    assert_eq!(report["clearance_tolerance_mm"], 0.1);
    assert_eq!(report["export_tolerance_mm"], 0.01);
    assert_eq!(report["parts"], 1);
    assert_eq!(report["native_realizations"], 2);
    assert!((report["within_12mm"][0]["distance_mm"].as_f64().unwrap() - 10.).abs() < 1e-5);
    Ok(())
}

#[test]
fn an_arc_and_chord_hole_reaches_display_only_with_proven_clearance() -> Result<()> {
    let hole = Loop::new(vec![Segment::arc([-2., 0.], 1.), Segment::line([2., 0.])])?.reversed();
    let text = pair(vec![hole])?;
    let doc = Document::parse(&text, &Limits::default())?;
    let mut check = inspection(Check::Boundary);
    let (_, report) = convert(&doc, check, Output::Measure)?;
    assert_eq!(report["native_realizations"], 2);
    check.policy.chart_separation = 0.0009;
    let err = convert(&doc, check, Output::Measure).unwrap_err();
    assert!(
        err.to_string().contains("unchecked trims on STEP face #"),
        "{err}"
    );
    Ok(())
}

#[test]
fn export_only_keeps_geometry_checks_and_skips_measurement() -> Result<()> {
    let text = pair(vec![])?;
    let doc = Document::parse(&text, &Limits::default())?;
    let (bytes, report) = convert(&doc, inspection(Check::Convex), Output::Export)?;
    assert_eq!(report["native_realizations"], 1);
    assert_eq!(report["within_12mm"], Value::Null);
    assert_eq!(report["clearance_tolerance_mm"], Value::Null);
    assert_eq!(
        report["glb_triangles"],
        GlbDocument::parse(&bytes)?.triangle_count()
    );
    Ok(())
}

// Both items deliberately reuse the same closed shell. Product identity,
// placement and source IDs must survive even for identical geometry.
fn siblings() -> Result<(String, u64)> {
    let text = pair(vec![])?;
    let doc = Document::parse(&text, &Limits::default())?;
    let rep = doc.product_graph()?.placements(3)?[1].representation;
    let solid = rep
        .shape_items()?
        .collect::<std::result::Result<Vec<_>, _>>()?
        .into_iter()
        .find(|item| item.components().next().unwrap().name() == Some("MANIFOLD_SOLID_BREP"))
        .unwrap();
    let shell = solid
        .components()
        .next()
        .unwrap()
        .children()
        .nth(1)
        .unwrap()
        .text();
    let mut result = text.replacen("#904,", "#904,#970,", 1);
    result.insert_str(
        result.rfind("ENDSEC;").unwrap(),
        &format!("#970=MANIFOLD_SOLID_BREP('sibling',{shell});\n"),
    );
    Ok((result, solid.number()))
}

#[test]
fn repeated_occurrences_keep_each_solid_under_the_product_frame() -> Result<()> {
    let (text, original) = siblings()?;
    let doc = Document::parse(&text, &Limits::default())?;
    let (bytes, report) = convert(&doc, inspection(Check::Convex), Output::Export)?;
    assert_eq!(report["parts"], 2);
    assert_eq!(report["placed_solids"], 4);
    assert_eq!(report["nodes"], 7);
    let glb = GlbDocument::parse(&bytes)?;
    for solid in [original, 970] {
        for usage in [911, 912] {
            let path = format!("root-900/use-{usage}/solid-{solid}");
            assert_eq!(
                glb.node_extras(&path).unwrap()["stepSolid"],
                solid.to_string()
            );
        }
    }
    Ok(())
}

#[test]
fn partial_export_preserves_failed_siblings_and_repeated_uses() -> Result<()> {
    let (text, original) = siblings()?;
    let marker = "#970=MANIFOLD_SOLID_BREP('sibling',";
    let start = text.find(marker).unwrap() + marker.len();
    let mut broken = text;
    let end = start + broken[start..].find(')').unwrap();
    broken.replace_range(start..end, "#904");
    let doc = Document::parse(&broken, &Limits::default())?;
    assert!(convert(&doc, inspection(Check::Boundary), Output::Export).is_err());
    let mut request = inspection(Check::Boundary);
    request.policy.max_gap = 1e-8;
    let (bytes, report) = convert(&doc, request, Output::Partial)?;
    assert_eq!(report["gap_m"], 1e-8);
    assert_eq!(report["complete"], false);
    assert_eq!(report["placed_solids"], 2);
    assert_eq!(report["omitted_placements"], 2);
    assert_eq!(report["omissions"].as_array().unwrap().len(), 1);
    let issue = &report["omissions"][0];
    assert_eq!(issue["solid"], 970);
    assert_eq!(issue["stage"], "data");
    assert_eq!(issue["source"], 904);
    assert_eq!(issue["components"], json!(["AXIS2_PLACEMENT_3D"]));
    assert_eq!(report["within_12mm"], Value::Null);
    let glb = GlbDocument::parse(&bytes)?;
    for usage in [911, 912] {
        let path = format!("root-900/use-{usage}/solid-");
        let missing = glb.node_extras(&format!("{path}970")).unwrap();
        assert_eq!(missing["stepOmitted"], "true");
        assert!(missing.get("partKey").is_none());
        let present = glb.node_extras(&format!("{path}{original}")).unwrap();
        assert!(present.get("partKey").is_some());
        assert!(present.get("stepOmitted").is_none());
    }
    let unresolved = broken.replace(&format!("{marker}#904"), &format!("{marker}#999"));
    let doc = Document::parse(&unresolved, &Limits::default())?;
    assert!(convert(&doc, inspection(Check::Boundary), Output::Partial).is_err());
    Ok(())
}

#[test]
fn trim_adjustments_are_opt_in_and_skip_checked_placements() -> Result<()> {
    let text = pair(vec![])?;
    let doc = Document::parse(&text, &Limits::default())?;
    let mut check = inspection(Check::Boundary);
    let (strict, report) = convert(&doc, check, Output::Partial)?;
    assert!(report.get("adjustments").is_none());
    check.adjustment = Some(ArcAdjustment::Offset(0.001));
    for output in [Output::Measure, Output::Export] {
        assert!(convert(&doc, check, output).is_err());
    }
    let (preview, adjusted) = convert(&doc, check, Output::Partial)?;
    assert_eq!(preview, strict);
    assert_eq!(adjusted["adjustments"], json!([]));
    check.check = Check::Convex;
    assert!(convert(&doc, check, Output::Partial).is_err());
    Ok(())
}
