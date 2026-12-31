// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::cell::RefCell;

use super::*;
use crate::{CompilePolicy, PartCompiler};
use exedra_mesh::{Mesh, MeshBuilder, UvSource, op};

// A complete 1x1 PNG; export must preserve these exact encoded bytes.
const PNG: &[u8] = &[
    137, 80, 78, 71, 13, 10, 26, 10, 0, 0, 0, 13, 73, 72, 68, 82, 0, 0, 0, 1, 0, 0, 0, 1, 8, 4, 0,
    0, 0, 181, 28, 12, 2, 0, 0, 0, 11, 73, 68, 65, 84, 120, 218, 99, 100, 248, 15, 0, 1, 5, 1, 1,
    39, 24, 227, 102, 0, 0, 0, 0, 73, 69, 78, 68, 174, 66, 96, 130,
];

struct Resources {
    calls: RefCell<Vec<u32>>,
    sampler: Option<Value>,
    image: &'static [u8],
    mime: &'static str,
}

impl Default for Resources {
    fn default() -> Self {
        Self {
            calls: RefCell::default(),
            sampler: Some(json!({"wrapS":10497,"wrapT":10497})),
            image: PNG,
            mime: "image/png",
        }
    }
}

impl MaterialResolver for Resources {
    fn resolve(&self, key: &str) -> Option<Value> {
        let index = match key {
            "a" => 17,
            "b" => 99,
            "missing" => 500,
            _ => return None,
        };
        Some(
            json!({"pbrMetallicRoughness": {"metallicFactor":0, "baseColorTexture":{"index":index,"texCoord":0}}}),
        )
    }
    fn resolve_texture(&self, index: u32) -> Option<Texture<'_>> {
        self.calls.borrow_mut().push(index);
        (index != 500).then(|| Texture {
            image: self.image,
            mime_type: self.mime,
            sampler: self.sampler.clone(),
        })
    }
}

fn triangle(uv_count: usize, uv: [f32; 2]) -> Mesh {
    let mut builder = MeshBuilder::new();
    for p in [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]] {
        builder.push_vertex(p);
    }
    builder.add_face(&[0, 1, 2]).unwrap();
    let mut mesh = builder.build().unwrap().mesh;
    let corners: Vec<_> = mesh.face_loop(mesh.faces().next().unwrap()).collect();
    let mut edit = mesh.edit();
    for corner in corners.into_iter().take(uv_count) {
        op::set_corner_uv(&mut edit, corner, uv).unwrap();
    }
    let _: () = edit.finish();
    mesh
}

fn assembly(mesh: Mesh) -> Assembly {
    let mut assembly = Assembly::new();
    let part = assembly
        .add_baked_part("sample", mesh, &["surface"])
        .unwrap();
    assembly.set_default_slot(part, "surface").unwrap();
    assembly.set_part_material(part, "surface", "a").unwrap();
    assembly
        .add_instance(None, "first", part, Placement3::IDENTITY)
        .unwrap();
    let second = assembly
        .add_instance(None, "second", part, Placement3::translate(2., 0., 0.))
        .unwrap();
    assembly.bind_material(second, "surface", "b").unwrap();
    assembly
}

#[test]
fn remaps_resources_and_preserves_embedded_bytes_and_shared_geometry() {
    let assembly = assembly(triangle(3, [0., 0.]));
    let mut compiler = PartCompiler::new();
    let compiled = compiler
        .compile_parts(&assembly, &CompilePolicy::default())
        .unwrap();
    let resources = Resources::default();
    let options = GltfExportOptions::default();
    let export = export_glb_with_materials(&assembly, &compiled, &resources, options).unwrap();
    assert_eq!(*resources.calls.borrow(), [17, 99]);
    assert_eq!(
        (
            export.stats.images,
            export.stats.textures,
            export.stats.image_bytes
        ),
        (1, 1, PNG.len() as u64)
    );
    let doc = GlbDocument::parse(&export.bytes).unwrap();
    let j = doc.json();
    assert_eq!(
        j["materials"][0]["pbrMetallicRoughness"]["baseColorTexture"]["index"],
        0
    );
    assert_eq!(
        j["materials"][1]["pbrMetallicRoughness"]["baseColorTexture"]["index"],
        0
    );
    assert_eq!(
        j["meshes"][0]["primitives"][0]["attributes"],
        j["meshes"][1]["primitives"][0]["attributes"]
    );
    let view =
        &j["bufferViews"][usize::try_from(j["images"][0]["bufferView"].as_u64().unwrap()).unwrap()];
    let start = usize::try_from(view["byteOffset"].as_u64().unwrap()).unwrap();
    assert_eq!(start % 4, 0);
    assert!(view.get("target").is_none());
    assert_eq!(view["byteLength"], PNG.len());
    assert_eq!(&doc.bin()[start..start + PNG.len()], PNG);
    let repeat = export_glb_with_materials(&assembly, &compiled, &resources, options).unwrap();
    assert_eq!(repeat.bytes, export.bytes);
    let text = export_gltf_with_materials(&assembly, &compiled, &resources, options).unwrap();
    let text: Value = serde_json::from_str(&text.json).unwrap();
    for field in ["images", "textures", "samplers", "materials", "bufferViews"] {
        assert_eq!(text[field], j[field]);
    }
    assert_eq!(compiler.counters().parts_compiled, 1);
}

#[test]
fn missing_partial_and_nonfinite_uvs_are_rejected_but_authored_zero_is_valid() {
    for (count, uv) in [
        (0, [0., 0.]),
        (2, [0., 0.]),
        (3, [f32::NAN, 0.]),
        (3, [f32::INFINITY, 0.]),
    ] {
        let assembly = assembly(triangle(count, uv));
        let compiled = PartCompiler::new()
            .compile_parts(&assembly, &CompilePolicy::default())
            .unwrap();
        assert!(!compiled.part(PartId(0)).unwrap().bodies[0].regions[0].has_uvs);
        assert!(matches!(
            export_glb_with_materials(
                &assembly,
                &compiled,
                &Resources::default(),
                GltfExportOptions::default()
            ),
            Err(GltfError::MissingTextureCoordinates {
                part: 0,
                body: 0,
                region: 0,
                ..
            }) | Err(GltfError::InvalidInput { .. })
        ));
    }
    let assembly = assembly(triangle(0, [0., 0.]));
    let compiled = PartCompiler::new()
        .compile_parts(&assembly, &CompilePolicy::default())
        .unwrap();
    assert!(
        export_glb(&assembly, &compiled).is_ok(),
        "untextured export needs no UVs"
    );
}

#[test]
fn box_projected_uvs_satisfy_textured_materials_without_authored_uvs() {
    let assembly = assembly(triangle(0, [0., 0.]));
    let mut compiler = PartCompiler::new();
    let custom_only = compiler
        .compile_parts(&assembly, &CompilePolicy::default())
        .unwrap();
    assert!(!custom_only.part(PartId(0)).unwrap().bodies[0].regions[0].has_uvs);
    assert!(matches!(
        export_glb_with_materials(
            &assembly,
            &custom_only,
            &Resources::default(),
            GltfExportOptions::default()
        ),
        Err(GltfError::MissingTextureCoordinates {
            part: 0,
            body: 0,
            region: 0,
            ..
        })
    ));

    let projected = compiler
        .compile_parts(
            &assembly,
            &CompilePolicy {
                uvs: UvSource::CustomOrBoxProjected { scale: 1.0 },
                ..CompilePolicy::default()
            },
        )
        .unwrap();
    assert_eq!(
        compiler.counters().parts_compiled,
        2,
        "the UV policy is a cache key"
    );
    let body = &projected.part(PartId(0)).unwrap().bodies[0];
    assert!(body.regions[0].has_uvs);
    // The triangle lies in z = 0 facing +Z, so the projection is its XY.
    for (position, uv) in body.tri.positions.iter().zip(&body.tri.uvs) {
        assert_eq!(*uv, [position[0], position[1]]);
    }
    let export = export_glb_with_materials(
        &assembly,
        &projected,
        &Resources::default(),
        GltfExportOptions::default(),
    )
    .unwrap();
    let doc = GlbDocument::parse(&export.bytes).unwrap();
    assert!(
        doc.json()["meshes"][0]["primitives"][0]["attributes"]["TEXCOORD_0"].is_number(),
        "textured primitives carry projected texture coordinates"
    );
}

#[test]
fn rejects_missing_resources_invalid_encoding_and_sampler_fields() {
    let mut assembly = assembly(triangle(3, [0., 0.]));
    let compiled = PartCompiler::new()
        .compile_parts(&assembly, &CompilePolicy::default())
        .unwrap();
    let options = GltfExportOptions::default();
    for resources in [
        Resources {
            image: b"invalid",
            ..Resources::default()
        },
        Resources {
            mime: "image/webp",
            ..Resources::default()
        },
        Resources {
            sampler: Some(json!({"wrapS":0})),
            ..Resources::default()
        },
        Resources {
            sampler: Some(json!({"minFilter":9728.5})),
            ..Resources::default()
        },
        Resources {
            sampler: Some(json!({"extensions":{}})),
            ..Resources::default()
        },
    ] {
        assert!(matches!(
            export_glb_with_materials(&assembly, &compiled, &resources, options),
            Err(GltfError::InvalidTexture { .. })
        ));
    }
    assembly
        .set_part_material(PartId(0), "surface", "missing")
        .unwrap();
    assert!(matches!(
        export_glb_with_materials(&assembly, &compiled, &Resources::default(), options),
        Err(GltfError::MissingTexture { index: 500 })
    ));
}

#[test]
fn untextured_regions_do_not_require_uvs_from_their_textured_neighbors() {
    let mut builder = MeshBuilder::new();
    for p in [
        [0., 0., 0.],
        [1., 0., 0.],
        [0., 1., 0.],
        [2., 0., 0.],
        [3., 0., 0.],
        [2., 1., 0.],
    ] {
        builder.push_vertex(p);
    }
    builder.add_face(&[0, 1, 2]).unwrap();
    builder.add_face(&[3, 4, 5]).unwrap();
    let mut mesh = builder.build().unwrap().mesh;
    let faces: Vec<_> = mesh.faces().collect();
    let corners: Vec<_> = mesh.face_loop(faces[0]).collect();
    let mut edit = mesh.edit();
    op::set_face_region(&mut edit, faces[0], 10).unwrap();
    op::set_face_region(&mut edit, faces[1], 20).unwrap();
    for corner in corners {
        op::set_corner_uv(&mut edit, corner, [0., 0.]).unwrap();
    }
    let _: () = edit.finish();
    let mut assembly = Assembly::new();
    let part = assembly
        .add_baked_part("mixed", mesh, &["textured", "plain"])
        .unwrap();
    assembly.bind_region_slot(part, 10, "textured").unwrap();
    assembly.bind_region_slot(part, 20, "plain").unwrap();
    assembly.set_part_material(part, "textured", "a").unwrap();
    assembly
        .add_instance(None, "mixed", part, Placement3::IDENTITY)
        .unwrap();
    let compiled = PartCompiler::new()
        .compile_parts(&assembly, &CompilePolicy::default())
        .unwrap();
    let ranges = &compiled.part(part).unwrap().bodies[0].regions;
    assert_eq!(
        ranges
            .iter()
            .map(|r| (r.region, r.has_uvs))
            .collect::<Vec<_>>(),
        [(10, true), (20, false)]
    );
    let options = GltfExportOptions::default();
    assert!(
        export_glb_with_materials(&assembly, &compiled, &Resources::default(), options).is_ok()
    );
    assembly.set_part_material(part, "plain", "a").unwrap();
    assert!(matches!(
        export_glb_with_materials(&assembly, &compiled, &Resources::default(), options),
        Err(GltfError::MissingTextureCoordinates { region: 20, .. })
    ));
}

#[test]
fn different_samplers_share_the_image_but_keep_distinct_textures() {
    struct Sampling;
    impl MaterialResolver for Sampling {
        fn resolve(&self, key: &str) -> Option<Value> {
            Resources::default().resolve(key)
        }
        fn resolve_texture(&self, index: u32) -> Option<Texture<'_>> {
            Some(Texture {
                image: PNG,
                mime_type: "image/png",
                sampler: Some(json!({"wrapS":if index == 17 {10497} else {33071}})),
            })
        }
    }
    let assembly = assembly(triangle(3, [0., 0.]));
    let compiled = PartCompiler::new()
        .compile_parts(&assembly, &CompilePolicy::default())
        .unwrap();
    let export = export_glb_with_materials(
        &assembly,
        &compiled,
        &Sampling,
        GltfExportOptions::default(),
    )
    .unwrap();
    assert_eq!((export.stats.images, export.stats.textures), (1, 2));
    let doc = GlbDocument::parse(&export.bytes).unwrap();
    assert_eq!(
        doc.json()["textures"][0]["source"],
        doc.json()["textures"][1]["source"]
    );
    assert_ne!(
        doc.json()["textures"][0]["sampler"],
        doc.json()["textures"][1]["sampler"]
    );
}

/// Resolves one material using all four texture references; `normal_set`
/// selects the UV set of the normal and occlusion maps.
struct Layered {
    normal_set: u32,
    calls: RefCell<Vec<u32>>,
}

impl MaterialResolver for Layered {
    fn resolve(&self, _key: &str) -> Option<Value> {
        Some(json!({
            "pbrMetallicRoughness": {
                "baseColorTexture": {"index": 5},
                "metallicRoughnessTexture": {"index": 6}
            },
            "normalTexture": {"index": 7, "texCoord": self.normal_set, "scale": 0.5},
            "occlusionTexture": {"index": 6, "texCoord": self.normal_set, "strength": 0.8}
        }))
    }
    fn resolve_texture(&self, index: u32) -> Option<Texture<'_>> {
        self.calls.borrow_mut().push(index);
        Some(Texture {
            image: PNG,
            mime_type: "image/png",
            sampler: None,
        })
    }
}

fn layered_assembly() -> Assembly {
    layered_assembly_with_primary_uvs(3)
}

/// One textured triangle with `CORNER_UV1` authored on every corner and
/// `primary_uvs` corners of authored `TEXCOORD_0`.
fn layered_assembly_with_primary_uvs(primary_uvs: usize) -> Assembly {
    let mut mesh = triangle(primary_uvs, [0.25, 0.5]);
    let corners: Vec<_> = mesh.face_loop(mesh.faces().next().unwrap()).collect();
    let mut edit = mesh.edit();
    for (k, corner) in corners.into_iter().enumerate() {
        op::set_attribute(
            &mut edit,
            exedra_mesh::attr::CORNER_UV1,
            corner,
            [k as f32, 1.0],
        )
        .unwrap();
    }
    let _: () = edit.finish();
    let mut assembly = Assembly::new();
    let part = assembly.add_baked_part("bark", mesh, &["surface"]).unwrap();
    assembly.set_default_slot(part, "surface").unwrap();
    assembly.set_part_material(part, "surface", "bark").unwrap();
    assembly
        .add_instance(None, "trunk", part, Placement3::IDENTITY)
        .unwrap();
    assembly
}

fn layered_policy(tangents: bool) -> CompilePolicy {
    CompilePolicy {
        attributes: vec![exedra_mesh::ExtractAttribute::new(
            exedra_mesh::attr::CORNER_UV1,
            [0.0, 0.0],
        )],
        tangents: tangents.then_some(exedra_mesh::TangentUv::Attribute(
            exedra_mesh::attr::CORNER_UV1,
        )),
        ..CompilePolicy::default()
    }
}

#[test]
fn material_textures_round_trip_with_their_uv_sets() {
    let assembly = layered_assembly();
    let compiled = PartCompiler::new()
        .compile_parts(&assembly, &layered_policy(true))
        .unwrap();
    let mappings = [GltfAttribute::tex_coord(exedra_mesh::attr::CORNER_UV1, 1)];
    let options = GltfExportOptions::default().with_attributes(&mappings);
    let resources = Layered {
        normal_set: 1,
        calls: RefCell::default(),
    };
    let export = export_glb_with_materials(&assembly, &compiled, &resources, options).unwrap();
    // First use: base color, metallic-roughness, normal; occlusion reuses 6.
    assert_eq!(*resources.calls.borrow(), [5, 6, 7]);
    assert_eq!((export.stats.images, export.stats.textures), (1, 1));
    assert_eq!(export.stats.normal_maps_without_tangents, 0);
    let doc = GlbDocument::parse(&export.bytes).unwrap();
    let material = &doc.json()["materials"][0];
    assert_eq!(
        material["normalTexture"],
        json!({"index": 0, "texCoord": 1, "scale": 0.5})
    );
    assert_eq!(
        material["occlusionTexture"],
        json!({"index": 0, "texCoord": 1, "strength": 0.8})
    );
    assert_eq!(
        material["pbrMetallicRoughness"]["metallicRoughnessTexture"],
        json!({"index": 0})
    );
    let semantics = doc.attribute_semantics();
    for semantic in ["TEXCOORD_0", "TEXCOORD_1", "TANGENT"] {
        assert!(semantics.contains(&semantic), "{semantic} in {semantics:?}");
    }
    let repeat = export_glb_with_materials(&assembly, &compiled, &resources, options).unwrap();
    assert_eq!(repeat.bytes, export.bytes);
}

#[test]
fn textures_on_unexported_uv_sets_are_refused() {
    let assembly = layered_assembly();
    let compiled = PartCompiler::new()
        .compile_parts(&assembly, &layered_policy(true))
        .unwrap();
    let resources = Layered {
        normal_set: 1,
        calls: RefCell::default(),
    };
    // The stream is compiled but not mapped, so no `TEXCOORD_1` exists.
    assert_eq!(
        export_glb_with_materials(
            &assembly,
            &compiled,
            &resources,
            GltfExportOptions::default()
        )
        .unwrap_err(),
        GltfError::MissingTextureCoordinateSet {
            material: "bark".into(),
            texture: "normalTexture",
            set: 1,
            part: 0,
            body: 0,
            region: 0,
        }
    );
}

#[test]
fn normal_maps_without_tangents_are_exported_and_counted() {
    let mut assembly = layered_assembly();
    let part = assembly.part_by_key("bark").unwrap();
    assembly
        .add_instance(None, "second", part, Placement3::translate(2., 0., 0.))
        .unwrap();
    let compiled = PartCompiler::new()
        .compile_parts(&assembly, &layered_policy(false))
        .unwrap();
    let resources = Layered {
        normal_set: 0,
        calls: RefCell::default(),
    };
    let export = export_glb_with_materials(
        &assembly,
        &compiled,
        &resources,
        GltfExportOptions::default(),
    )
    .unwrap();
    assert_eq!(export.stats.normal_maps_without_tangents, 1);
    let doc = GlbDocument::parse(&export.bytes).unwrap();
    assert!(!doc.attribute_semantics().contains(&"TANGENT"));
    assert_eq!(export.stats.meshes, 1);

    let separate = export_glb_with_materials(
        &assembly,
        &compiled,
        &resources,
        GltfExportOptions::default().with_instancing(GltfInstancing::NodesWithUniqueMeshes),
    )
    .unwrap();
    let copy = GlbDocument::parse(&separate.bytes).unwrap();
    assert_eq!(copy.bin(), doc.bin());
    for field in [
        "accessors",
        "bufferViews",
        "materials",
        "textures",
        "images",
    ] {
        assert_eq!(copy.json()[field], doc.json()[field], "{field}");
    }
    assert_eq!(copy.json()["meshes"][0], copy.json()["meshes"][1]);
    assert_eq!(
        separate.stats,
        GltfStats {
            meshes: 2,
            primitives: 2,
            normal_maps_without_tangents: 2,
            ..export.stats
        }
    );
}

/// Samples base color from `TEXCOORD_1` only.
struct SecondaryBaseColor;

impl MaterialResolver for SecondaryBaseColor {
    fn resolve(&self, _key: &str) -> Option<Value> {
        Some(json!({
            "pbrMetallicRoughness": {"baseColorTexture": {"index": 2, "texCoord": 1}}
        }))
    }
    fn resolve_texture(&self, _index: u32) -> Option<Texture<'_>> {
        Some(Texture {
            image: PNG,
            mime_type: "image/png",
            sampler: None,
        })
    }
}

#[test]
fn base_color_can_sample_a_secondary_uv_set() {
    // No authored `TEXCOORD_0`: set 1 alone satisfies a set-1 texture.
    let assembly = layered_assembly_with_primary_uvs(0);
    let compiled = PartCompiler::new()
        .compile_parts(&assembly, &layered_policy(false))
        .unwrap();
    let mappings = [GltfAttribute::tex_coord(exedra_mesh::attr::CORNER_UV1, 1)];
    let options = GltfExportOptions::default().with_attributes(&mappings);
    let export =
        export_glb_with_materials(&assembly, &compiled, &SecondaryBaseColor, options).unwrap();
    let doc = GlbDocument::parse(&export.bytes).unwrap();
    assert_eq!(
        doc.json()["materials"][0]["pbrMetallicRoughness"]["baseColorTexture"],
        json!({"index": 0, "texCoord": 1})
    );
    assert!(doc.attribute_semantics().contains(&"TEXCOORD_1"));
    assert_eq!(
        export_glb_with_materials(
            &assembly,
            &compiled,
            &SecondaryBaseColor,
            GltfExportOptions::default()
        )
        .unwrap_err(),
        GltfError::MissingTextureCoordinateSet {
            material: "bark".into(),
            texture: "pbrMetallicRoughness.baseColorTexture",
            set: 1,
            part: 0,
            body: 0,
            region: 0,
        }
    );
}
