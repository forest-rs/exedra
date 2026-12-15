// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use exedra_compile::{CompilePolicy, PartCompiler};
use exedra_scene::{SceneEvaluator, SceneSnapshot, composition::*, schemas};
use layerstack_io::{SourceVersion, Storage};
use std::{
    collections::{BTreeMap, BTreeSet},
    error::Error,
};

pub(crate) const ROOT_NAME: &str = "scene.usda";
pub(crate) const ROOT_BYTES: &[u8] = br#"#usda 1.0
(
    defaultPrim = "World"
    metersPerUnit = 0.001
    upAxis = "Z"
    subLayers = [@overrides.usda@, @base.usda@, @generated.usda@]
    fallbackPrimTypes = {
        token[] ExampleNativePanel = ["GenerativeProcedural"]
    }
)
"#;

#[derive(Clone, Copy, Debug)]
pub(crate) struct Layers {
    pub(crate) root: LayerId,
    pub(crate) base: LayerId,
    pub(crate) generated: LayerId,
}

pub(crate) type Result<T> = std::result::Result<T, Box<dyn Error>>;

#[derive(Debug)]
pub(crate) struct SourceSummary {
    pub(crate) volume: f64,
    pub(crate) area: f64,
    pub(crate) bounds: [[f64; 3]; 2],
    pub(crate) fingerprint: String,
}

/// Exedra owns geometry and transfer caches; the official binding owns the stage.
#[derive(Debug)]
pub(crate) struct State {
    identity: StoreIdentity,
    placement_root: PathId,
    pub(crate) layers: Layers,
    pub(crate) cursor: ChangeCursor,
    pub(crate) evaluator: SceneEvaluator,
    pub(crate) compiler: PartCompiler,
    pub(crate) policy: CompilePolicy,
    pub(crate) snapshot: Option<SceneSnapshot>,
    pub(crate) placements: Vec<PathId>,
    pub(crate) source_revision: u64,
    pub(crate) source_summary: Option<SourceSummary>,
    pub(crate) last_mesh: Option<[TypedArray; 5]>,
    pub(crate) pending_placements: Vec<PathId>,
    pub(crate) placement_set: BTreeSet<PathId>,
    pub(crate) reset_instances: bool,
    pub(crate) last_transforms: BTreeMap<PathId, [[f64; 4]; 4]>,
    pub(crate) display_abs: [f64; 3],
    pub(crate) verified_instances: Option<(u64, u64)>,
}

pub(crate) fn attribute(
    store: &mut InMemoryStore,
    transaction: &mut Transaction,
    target: &EditTarget,
    prim: PathId,
    name: &str,
    ty: &str,
    value: Value,
) {
    let mut spec = PropertySpec::typed_attribute(PropertyType::parse(ty).expect("known USD type"))
        .with_default(value);
    if name == "xformOpOrder" {
        spec = spec.uniform();
    }
    transaction.create_property(
        target.property(PropertyPath::new(prim, store.tokens().intern(name))),
        spec,
    );
}

impl State {
    pub(crate) fn new(stage: &mut layerstack_wasm::Stage, instances: u32) -> Result<Self> {
        if !(1..=10_000).contains(&instances) {
            return Err("instance count must be between 1 and 10000".into());
        }
        if !stage.document().stage().options().with_provenance {
            return Err(crate::error::refusal(
                "scene.provenance",
                "open the official stage with provenance: true for native correspondence",
            ));
        }
        let document = stage.document_mut();
        // HostStorage releases source bytes after reading a layer, but retains
        // the content version it computed when the host supplied them.
        let root = document.root_layer_id();
        if document.identifier(root) != Some(ROOT_NAME)
            || document.storage().version(ROOT_NAME)? != Some(SourceVersion::of_bytes(ROOT_BYTES))
            || document.is_dirty(root)
            || document.store().layer_count() != 1
        {
            return Err(crate::error::refusal(
                "scene.seed",
                "create the scene on a fresh official stage opened from scene_root()",
            ));
        }
        for name in ["base.usda", "overrides.usda", "generated.usda"] {
            document.storage_mut().supply(name, b"#usda 1.0\n".to_vec());
        }
        document.load_requested_assets()?;
        // Replace this scan with loaded_layer_id(name) once Layerstack exposes it.
        let layer_ids = document.store().layer_ids();
        let find = |name| {
            layer_ids
                .iter()
                .copied()
                .find(|&id| document.identifier(id) == Some(name))
                .ok_or("missing named scene layer")
        };
        let layers = Layers {
            root,
            base: find("base.usda")?,
            generated: find("generated.usda")?,
        };
        let (store, live) = document.parts_mut();
        let world = store.path("/World");
        let asset = store.path("/World/PanelAsset");
        let placement_root = store.path("/World/Placements");
        let base = EditTarget::for_layer(layers.base);
        let root_target = EditTarget::for_layer(layers.root);
        let mut transaction = Transaction::new();
        for path in [world, placement_root] {
            transaction.create_prim(
                if path == world {
                    root_target.prim(path)
                } else {
                    base.prim(path)
                },
                Specifier::Def,
                Some(store.tokens().intern("Xform")),
            );
        }
        transaction.create_prim(
            base.prim(asset),
            Specifier::Def,
            Some(store.tokens().intern(native_scene::PANEL_SCHEMA)),
        );
        let system = store.tokens().intern(native_scene::PANEL_SYSTEM);
        for (name, ty, value) in [
            ("proceduralSystem", "token", Value::Token(system)),
            (native_scene::PANEL_WIDTH, "double", Value::Double(120.0)),
            (native_scene::PANEL_DEPTH, "double", Value::Double(5.0)),
        ] {
            attribute(store, &mut transaction, &base, asset, name, ty, value);
        }
        let translate = store.tokens().intern("xformOp:translate");
        let mut placements = Vec::with_capacity(instances as usize);
        let floor = instances.isqrt();
        let columns = if floor * floor < instances {
            floor + 1
        } else {
            floor
        };
        for index in 0..instances {
            let path = store.path(&format!("/World/Placements/P{index:04}"));
            placements.push(path);
            transaction.create_prim(base.prim(path), Specifier::Def, None);
            transaction.set_instanceable(base.prim(path), true);
            transaction.add_reference(
                base.prim(path),
                // An internal reference names its authoring layer. Composition
                // still resolves the target in the complete stage layer stack.
                Reference::new(layers.base, asset),
                ListPosition::BackOfPrepend,
            );
            attribute(
                store,
                &mut transaction,
                &base,
                path,
                "xformOp:translate",
                "double3",
                Value::Vec3d([
                    160.0 + f64::from(index % columns) * 140.0,
                    f64::from(index / columns) * 100.0,
                    0.0,
                ]),
            );
            attribute(
                store,
                &mut transaction,
                &base,
                path,
                "xformOpOrder",
                "token[]",
                Value::TypedArray(TypedArray::Token(vec![translate].into())),
            );
        }
        live.apply(store, &transaction)?;
        let mut evaluator =
            SceneEvaluator::new(store, world, EditTarget::for_layer(layers.generated));
        native_scene::register_panel_generator(&mut evaluator)?;
        let mut policy = CompilePolicy::default();
        policy.native.tolerance = 0.2;
        Ok(Self {
            identity: store.identity(),
            placement_root,
            layers,
            cursor: live.change_cursor(),
            evaluator,
            compiler: PartCompiler::with_capacity(16),
            policy,
            snapshot: None,
            pending_placements: placements.clone(),
            placement_set: placements.iter().copied().collect(),
            reset_instances: true,
            last_transforms: BTreeMap::new(),
            display_abs: [0.0; 3],
            verified_instances: None,
            placements,
            source_revision: 0,
            source_summary: None,
            last_mesh: None,
        })
    }
}

/// A temporary borrow of the official Stage; no handles or pointers are retained.
#[derive(Debug)]
pub(crate) struct Backend<'a> {
    pub(crate) store: &'a mut InMemoryStore,
    pub(crate) live: &'a mut LiveStage,
    pub(crate) state: &'a mut State,
}

impl State {
    pub(crate) fn borrow<'a>(
        &'a mut self,
        stage: &'a mut layerstack_wasm::Stage,
    ) -> Result<Backend<'a>> {
        if stage.document().store().identity() != self.identity {
            return Err(crate::error::refusal(
                "scene.stage_affinity",
                "this geometry kernel belongs to a different official stage",
            ));
        }
        stage.document_mut().synchronize();
        let (store, live) = stage.document_mut().parts_mut();
        let latest = live.change_cursor();
        match live.changes_since(&mut self.cursor) {
            Ok(changes) => {
                for changed in changes {
                    refresh_placements(
                        self,
                        store,
                        live,
                        changed,
                        !changed.created.is_empty()
                            || !changed.removed.is_empty()
                            || !changed.resynced.is_empty(),
                    );
                }
            }
            Err(_) => {
                self.cursor = latest;
                refresh_placements(self, store, live, &Changes::default(), true);
                self.pending_placements.clone_from(&self.placements);
            }
        }
        Ok(Backend {
            store,
            live,
            state: self,
        })
    }
}

fn refresh_placements(
    b: &mut State,
    store: &InMemoryStore,
    live: &LiveStage,
    changed: &Changes,
    membership: bool,
) {
    if membership {
        // Discover actual native instance roots under the caller's placement namespace.
        let view = live.stage().view(store);
        let placements: Vec<_> = live
            .stage()
            .traverse(b.placement_root)
            .filter(|&path| view.prim(path).is_some_and(|prim| prim.is_instance()))
            .collect();
        if placements != b.placements {
            b.placements = placements;
            b.placement_set = b.placements.iter().copied().collect();
            b.pending_placements.clone_from(&b.placements);
            b.reset_instances = true;
            return;
        }
    }
    // Layerstack reports property edits separately from prim metadata. A new
    // override can resync a property without resyncing its prim.
    let transforms = changed
        .changed_properties
        .iter()
        .map(|change| change.property)
        .chain(changed.resynced_properties.iter().copied())
        .filter(|property| {
            schemas::is_transform_property(store.tokens().resolve(property.property()))
        })
        .map(|property| property.prim_path());
    for path in changed
        .changed_info_only
        .iter()
        .chain(&changed.resynced)
        .chain(&changed.created)
        .chain(&changed.removed)
        .copied()
        .chain(transforms)
    {
        if b.placement_set.contains(&path) {
            if !b.pending_placements.contains(&path) {
                b.pending_placements.push(path);
            }
            continue;
        }
        let paths = store.paths();
        let parent = paths.resolve(path);
        let root = paths.resolve(b.placement_root);
        // An ancestor of the placement root affects every instance.
        let covers_root = parent.is_prefix_of(root);
        if !covers_root && !root.is_prefix_of(parent) {
            continue;
        }
        for &placement in &b.placements {
            if (covers_root || parent.is_prefix_of(paths.resolve(placement)))
                && !b.pending_placements.contains(&placement)
            {
                b.pending_placements.push(placement);
            }
        }
    }
}
