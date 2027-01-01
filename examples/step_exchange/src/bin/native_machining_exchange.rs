// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Native multi-operation machining fixtures for the independent STEP oracle.
use exedra_analytic::{
    extrusion::Extrusion,
    machining::{CylinderTool, MachiningPolicy, subtract_through_cylinders},
};
use exedra_curves::profile::{Loop, Profile, ProfilePolicy, Segment};
use exedra_math::Placement3;
use exedra_step::{StepOptions, export_body};
use serde_json::json;
use std::{error::Error, path::PathBuf};
fn main() -> Result<(), Box<dyn Error>> {
    let output = PathBuf::from(
        std::env::args()
            .nth(1)
            .unwrap_or_else(|| "native-machining-fixtures".into()),
    );
    std::fs::create_dir_all(&output)?;
    let circle = |r: f64| {
        Loop::new(vec![
            Segment::arc([-r, 0.0], 1.0),
            Segment::arc([r, 0.0], 1.0),
        ])
        .unwrap()
    };
    let rectangle = Loop::new(vec![
        Segment::line([30.0, -20.0]),
        Segment::line([30.0, 20.0]),
        Segment::line([-30.0, 20.0]),
        Segment::line([-30.0, -20.0]),
    ])?;
    let pattern = || {
        [-15.0, 0.0, 15.0]
            .map(|x| ([x, 0.0, 0.0], [0.0, 0.0, 1.0]))
            .to_vec()
    };
    let mut fixtures = Vec::new();
    for (name, frame, outer, holes, tools, bounds, witnesses) in [
        (
            "native-hole-pattern",
            Placement3::IDENTITY,
            rectangle.clone(),
            vec![],
            pattern(),
            [[-30.0, -20.0, 0.0], [30.0, 20.0, 10.0]],
            json!([{"point":[0.0,0.0,5.0],"state":"outside"},{"point":[-15.0,0.0,5.0],"state":"outside"},{"point":[0.0,10.0,5.0],"state":"inside"}]),
        ),
        (
            // The same local drills run along world +Y after placement.
            // Bounds and material witnesses are in exported coordinates.
            "native-placed-hole-pattern",
            Placement3::from_axes(
                [1.0, 0.0, 0.0],
                [0.0, 0.0, -1.0],
                [0.0, 1.0, 0.0],
                [50.0, 30.0, 10.0],
            ),
            rectangle.clone(),
            vec![],
            pattern(),
            [[20.0, 30.0, -10.0], [80.0, 40.0, 30.0]],
            json!([
                {"point":[35.0,35.0,10.0],"state":"outside"},
                {"point":[50.0,35.0,10.0],"state":"outside"},
                {"point":[65.0,35.0,10.0],"state":"outside"},
                {"point":[50.0,35.0,0.0],"state":"inside"}
            ]),
        ),
        (
            "native-oblique-passage",
            Placement3::IDENTITY,
            rectangle.clone(),
            vec![],
            vec![([0.0, 0.0, 0.0], [0.3, 0.1, 1.0])],
            [[-30.0, -20.0, 0.0], [30.0, 20.0, 10.0]],
            json!([{"point":[1.5,0.5,5.0],"state":"outside"},{"point":[0.0,10.0,5.0],"state":"inside"}]),
        ),
        (
            "native-reversed-oblique-passage",
            Placement3::IDENTITY,
            rectangle,
            vec![],
            vec![([0.0, 0.0, 0.0], [-0.3, -0.1, -1.0])],
            [[-30.0, -20.0, 0.0], [30.0, 20.0, 10.0]],
            json!([{"point":[1.5,0.5,5.0],"state":"outside"},{"point":[0.0,10.0,5.0],"state":"inside"}]),
        ),
        (
            "native-annular-stock",
            Placement3::IDENTITY,
            circle(30.0),
            vec![circle(10.0).reversed()],
            vec![([20.0, 0.0, 0.0], [0.0, 0.0, 1.0])],
            [[-30.0, -30.0, 0.0], [30.0, 30.0, 10.0]],
            json!([{"point":[20.0,0.0,5.0],"state":"outside"},{"point":[0.0,0.0,5.0],"state":"outside"},{"point":[0.0,20.0,5.0],"state":"inside"}]),
        ),
    ] {
        let source = Extrusion::new(
            Profile::new(outer, holes, &ProfilePolicy::new(1e-9))?,
            frame,
            10.0,
        )?;
        let mut volume = source.volume();
        let mut area = source.surface_area();
        let stock = source.body().clone().map_roles(|_| (), |_| ());
        let tools = tools
            .into_iter()
            .map(|(point, direction)| CylinderTool::new(point, direction, 2.0))
            .collect::<Result<Vec<_>, _>>()?;
        let result = subtract_through_cylinders(&stock, &tools, &MachiningPolicy::default())?;
        for operation in &result.operations {
            volume -= operation.removed_volume;
            area += operation.surface_area_delta;
        }
        let body = result.body;
        let options = StepOptions {
            name,
            ..Default::default()
        };
        let doc = export_body(&body, source.frame(), &options)?;
        let file = format!("{name}.step");
        std::fs::write(output.join(&file), &doc.text)?;
        fixtures.push(json!({"file":file,"product_name":name,"faces":body.faces().len(),"edges":doc.report.counts.edges,"vertices":doc.report.counts.vertices,"metres_per_unit":0.001,"native_volume":volume,"native_area":area,"bounds":bounds,"uncertainty":options.tolerance,"max_deviation":doc.report.max_deviation,"max_native_support_gap":doc.report.max_native_support_gap,"frame_roundoff_bound":doc.report.frame_roundoff_bound,"parameter_roundoff_bound":doc.report.parameter_roundoff_bound,"witnesses":witnesses}));
    }
    std::fs::write(
        output.join("expected.json"),
        serde_json::to_string_pretty(&fixtures)?,
    )?;
    println!("{}", output.display());
    Ok(())
}
