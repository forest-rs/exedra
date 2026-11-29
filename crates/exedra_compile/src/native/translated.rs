// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Recipes built far from the origin build what they build at it.
//!
//! Randomized but deterministic: each case is a small scene of solids,
//! attachments nested through supports and through children, Booleans,
//! plane cuts, pockets, bores, passages and circular cutters, under a turn
//! that is a signed permutation or one that is not, written as an author
//! would: each solid's operations in its own coordinates, and an
//! operation on a Boolean's result moved there and back by the result's
//! own translation. The scene is built at the origin and again moved by
//! large offsets, mixed in sign by axis, which every placement in it can
//! hold exactly. Lowering either builds the same body, in its own
//! coordinates, bit for bit, or refuses both the same way.

use super::NativeSource;
use crate::NativeLoweringPolicy;
use alloc::{boxed::Box, vec::Vec};
use exedra_analytic::End;
use exedra_analytic::body::Body;
use exedra_constructive::tessellate::Feature;
use exedra_constructive::{
    builders,
    ir::{
        BoreEnd, BoreStep, CapMode, CsgOp, ExtrusionEnd, NodeId, NodeKind, Passage, Placement3,
        Plane3, PlaneSide, RecipeBuilder,
    },
    section::CutCap,
    workplane::{SurfaceSelector, WorkplaneAttachment},
};
use exedra_curves::profile::{ProfilePolicy, SegTag};

/// A small deterministic generator, xorshift64*.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }

    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }

    fn pick<T: Copy>(&mut self, items: &[T]) -> T {
        let index = self.below(u64::try_from(items.len()).unwrap());
        items[usize::try_from(index).unwrap()]
    }

    fn chance(&mut self, percent: u64) -> bool {
        self.below(100) < percent
    }
}

/// A solid in its own coordinates.
#[derive(Clone, Debug)]
enum Local {
    /// A box of `size`, centered on `at` in X and Y, standing on its Z,
    /// turned by `turns()[turn]`.
    Block {
        size: [f64; 3],
        at: [f64; 3],
        turn: usize,
    },
    /// A block with a square pocket in its end.
    Pocketed { size: [f64; 3], at: [f64; 3] },
    /// The lower half of a solid, below `z`.
    Cut(Box<Self>, f64),
    /// A block bored through along Z at its centre.
    Bored { size: [f64; 3], at: [f64; 3] },
    /// A block cut through by passages along Z, at these X off its centre.
    Passed {
        size: [f64; 3],
        at: [f64; 3],
        xs: Vec<f64>,
    },
    /// The union of two solids.
    Union(Box<Self>, Box<Self>),
    /// `child` standing on `support`'s end cap.
    On(Box<Self>, Box<Self>),
}

/// A solid of the scene, placed by the scene's turn at a translation.
#[derive(Clone, Debug)]
enum Scene {
    /// `local`, turned further by `turns()[turn]` and placed at `at`,
    /// which the scene's offset moves.
    Solid {
        local: Local,
        at: [f64; 3],
        turn: usize,
    },
    /// A cylinder along Z, of radius `radius` about `centre` in its own
    /// profile, placed at `at`, reaching through the scene.
    Cutter {
        radius: f64,
        centre: [f64; 2],
        at: [f64; 3],
    },
    /// A Boolean of solids.
    Csg(CsgOp, Vec<Self>),
    /// `child` standing on `support`'s end or start cap.
    On(Box<Self>, Local, End),
    /// The lower half of a Boolean's result below `z`, in its first
    /// operand's coordinates.
    Cut(Box<Self>, f64),
}

/// Turns a solid may take: none, exact quarter turns about each axis, the
/// `f64` quarter turn about Z, and turns no signed permutation is, about Z
/// and about X.
fn turns() -> [Placement3; 7] {
    let (c, s) = (0.6, 0.8);
    let float = core::f64::consts::FRAC_PI_2.cos();
    let axes = |u: [f64; 3], v: [f64; 3], n: [f64; 3]| Placement3::from_axes(u, v, n, [0.0; 3]);
    [
        Placement3::IDENTITY,
        axes([1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]),
        axes([0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]),
        axes([0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
        axes([float, 1.0, 0.0], [-1.0, float, 0.0], [0.0, 0.0, 1.0]),
        axes([c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]),
        axes([1.0, 0.0, 0.0], [0.0, c, s], [0.0, -s, c]),
    ]
}

/// Mostly none, sometimes any of [`turns`].
fn turn(rng: &mut Rng) -> usize {
    if rng.chance(65) {
        0
    } else {
        rng.pick(&[1, 2, 3, 4, 5, 6])
    }
}

fn block(rng: &mut Rng) -> ([f64; 3], [f64; 3]) {
    let size = [
        rng.pick(&[2.0, 4.0, 6.0]),
        rng.pick(&[2.0, 4.0, 6.0]),
        rng.pick(&[2.0, 4.0]),
    ];
    // Now and then far off the solid's own origin, as a boss placed a long
    // way across its host's face is.
    let far = 2.0_f64.powi(40);
    let at = [
        rng.pick(&[-1.0, 0.0, 1.5, far, -far]),
        rng.pick(&[-1.0, 0.0, 0.5]),
        0.0,
    ];
    (size, at)
}

/// A solid with planar faces only, which a Boolean takes.
fn planar(rng: &mut Rng, depth: u32) -> Local {
    let (size, at) = block(rng);
    let turn = turn(rng);
    match if depth == 0 { 0 } else { rng.below(5) } {
        0 | 1 => Local::Block { size, at, turn },
        2 => Local::Cut(
            Box::new(Local::Block { size, at, turn }),
            rng.pick(&[0.5, 1.0, 1.5]),
        ),
        3 => Local::Union(
            Box::new(planar(rng, depth - 1)),
            Box::new(planar(rng, depth - 1)),
        ),
        _ => Local::On(
            Box::new(planar(rng, depth - 1)),
            Box::new(planar(rng, depth - 1)),
        ),
    }
}

/// Any solid: a planar one, or one pocketed, bored or passed through.
fn local(rng: &mut Rng, depth: u32) -> Local {
    let (size, at) = block(rng);
    match rng.below(6) {
        0 => Local::Pocketed { size, at },
        1 => Local::Bored { size, at },
        2 => Local::Passed {
            size: [6.0, size[1].max(4.0), size[2]],
            at,
            xs: if rng.chance(50) {
                alloc::vec![0.5]
            } else {
                alloc::vec![-1.5, 1.0]
            },
        },
        3 => Local::On(Box::new(planar(rng, depth)), Box::new(local(rng, 0))),
        _ => planar(rng, depth),
    }
}

/// Even, so that a coordinate 2^53 away holds it too.
fn position(rng: &mut Rng) -> [f64; 3] {
    core::array::from_fn(|_| rng.pick(&[-4.0, -2.0, 0.0, 2.0, 4.0]))
}

fn scene(rng: &mut Rng, depth: u32) -> Scene {
    let solid = |rng: &mut Rng| Scene::Solid {
        local: planar(rng, 2),
        at: position(rng),
        turn: turn(rng).min(3),
    };
    match if depth == 0 { 0 } else { rng.below(7) } {
        0 => solid(rng),
        1 => Scene::Solid {
            local: local(rng, 2),
            at: position(rng),
            turn: turn(rng).min(3),
        },
        2 | 3 => {
            let op = rng.pick(&[CsgOp::Union, CsgOp::Intersection, CsgOp::Difference]);
            let count = if rng.chance(50) { 2 } else { 3 };
            Scene::Csg(op, (0..count).map(|_| scene(rng, depth - 1)).collect())
        }
        4 => Scene::On(
            Box::new(scene(rng, depth - 1)),
            local(rng, 1),
            rng.pick(&[End::End, End::Start]),
        ),
        5 => {
            // A cylinder through a block, near its axis.
            let (size, centre) = ([6.0, 6.0, rng.pick(&[2.0, 4.0])], [0.0; 3]);
            let at = position(rng);
            Scene::Csg(
                CsgOp::Difference,
                alloc::vec![
                    Scene::Solid {
                        local: Local::Block {
                            size,
                            at: centre,
                            turn: 0,
                        },
                        at,
                        turn: 0,
                    },
                    Scene::Cutter {
                        radius: rng.pick(&[0.25, 0.5]),
                        centre: [rng.pick(&[0.0, 0.5, -1.0]), rng.pick(&[0.0, 0.25])],
                        at: [at[0], at[1], at[2] - 8.0],
                    },
                ],
            )
        }
        _ => Scene::Cut(
            Box::new(Scene::Csg(
                rng.pick(&[CsgOp::Intersection, CsgOp::Union]),
                alloc::vec![solid(rng), solid(rng)],
            )),
            rng.pick(&[0.5, 1.0]),
        ),
    }
}

/// Writes scenes and solids into one recipe at one offset under one turn.
struct Writer {
    builder: RecipeBuilder,
    offset: [f64; 3],
    turn: Placement3,
}

/// A recipe of `node` alone, written as `write` writes it.
/// The frame a support written as `write` writes it reports for its cap at
/// `end`, which an author anchors an attachment on, as the authoring
/// bridge does: found by the origin lowering keeps for it, so that a
/// combined or machined support's cap is found as a leaf's is.
fn cap_frame(
    offset: [f64; 3],
    turn: Placement3,
    end: End,
    write: impl FnOnce(&mut Writer) -> NodeId,
) -> Option<Placement3> {
    let mut writer = Writer {
        builder: RecipeBuilder::new(),
        offset,
        turn,
    };
    let root = write(&mut writer);
    let recipe = writer.builder.finish(root).ok()?;
    let lowered = NativeSource::lower_recipe(&recipe, &policy()).ok()?;
    let feature = match end {
        End::Start => Feature::CapStart,
        End::End => Feature::CapEnd,
    };
    let (face, _) = lowered
        .surfaces
        .iter()
        .find(|(_, origin)| origin.feature == feature)?;
    lowered.source.planar_frame(*face).ok()
}

fn policy() -> NativeLoweringPolicy {
    NativeLoweringPolicy::new(ProfilePolicy::new(1e-9))
}

impl Writer {
    fn add(&mut self, kind: NodeKind) -> NodeId {
        self.builder.add_node(kind).unwrap()
    }

    fn extrude(&mut self, size: [f64; 3], at: [f64; 3], turn: usize) -> NodeId {
        let profile = self
            .builder
            .add_profile(builders::rect_centered(size[0], size[1]).unwrap());
        let mut placement = turns()[turn];
        for (row, at) in placement.rows.iter_mut().zip(at) {
            row[3] = at;
        }
        self.add(NodeKind::Extrude {
            profile,
            placement,
            height: size[2],
            caps: CapMode::Both,
        })
    }

    fn halved(&mut self, child: NodeId, z: f64) -> NodeId {
        self.add(NodeKind::PlaneCut {
            child,
            plane: Plane3 {
                normal: [0.0, 0.0, 1.0],
                distance: z,
            },
            side: PlaneSide::Negative,
            cap: CutCap {
                region: 0,
                material: None,
                tag: None,
            },
        })
    }

    /// The attachment on the cap at `end` of `support`, as an author
    /// would anchor it: on the frame the support reports for that cap.
    fn on(
        &mut self,
        support: NodeId,
        frame: Option<Placement3>,
        child: NodeId,
        end: End,
    ) -> NodeId {
        let column = |frame: Placement3, k: usize| frame.rows.map(|row| row[k]);
        let frame = frame.unwrap_or(Placement3::IDENTITY);
        self.add(NodeKind::OnWorkplane {
            support,
            child,
            attachment: WorkplaneAttachment {
                surface: match end {
                    End::Start => SurfaceSelector::StartCap,
                    End::End => SurfaceSelector::EndCap,
                },
                anchor: column(frame, 3),
                projection: column(frame, 2),
                x_direction: column(frame, 0),
            },
        })
    }

    fn local(&mut self, local: &Local) -> NodeId {
        match local {
            Local::Block { size, at, turn } => self.extrude(*size, *at, *turn),
            Local::Pocketed { size, at } => {
                let base = self.extrude(*size, *at, 0);
                let profile = self
                    .builder
                    .add_profile(builders::rect_centered(1.0, 1.0).unwrap());
                self.add(NodeKind::Pocket {
                    base,
                    profile,
                    end: ExtrusionEnd::End,
                    depth: 1.0,
                    tag: None,
                })
            }
            Local::Cut(child, z) => {
                let child = self.local(child);
                self.halved(child, *z)
            }
            Local::Bored { size, at } => {
                let base = self.extrude(*size, *at, 0);
                self.add(NodeKind::Bore {
                    base,
                    entry: [at[0], at[1], size[2]],
                    direction: [0.0, 0.0, -1.0],
                    steps: alloc::vec![BoreStep {
                        radius: 0.5,
                        end: BoreEnd::Through,
                    }],
                    tag: None,
                    clearance: None,
                })
            }
            Local::Passed { size, at, xs } => {
                let base = self.extrude(*size, *at, 0);
                self.add(NodeKind::Passages {
                    base,
                    passages: xs
                        .iter()
                        .map(|x| Passage {
                            point: [at[0] + x, at[1], 0.0],
                            direction: [0.0, 0.0, 1.0],
                            radius: 0.25,
                        })
                        .collect(),
                    tag: None,
                    clearance: None,
                })
            }
            Local::Union(a, b) => {
                let operands = alloc::vec![self.local(a), self.local(b)];
                self.add(NodeKind::Csg {
                    op: CsgOp::Union,
                    operands,
                })
            }
            Local::On(support, child) => {
                let frame = cap_frame(self.offset, self.turn, End::End, |writer| {
                    writer.local(support)
                });
                let support = self.local(support);
                let child = self.local(child);
                self.on(support, frame, child, End::End)
            }
        }
    }

    /// The scene's placement of a solid at `at`: its turn, turned further
    /// by `turns()[turn]`, at `at` moved by the offset.
    fn placed(&self, at: [f64; 3], turn: usize) -> Placement3 {
        let mut placement = self.turn * turns()[turn];
        for (row, (at, offset)) in placement.rows.iter_mut().zip(at.iter().zip(self.offset)) {
            row[3] = at + offset;
        }
        placement
    }

    /// The translation of the scene's first solid, which a Boolean's
    /// result keeps.
    fn origin(scene: &Scene) -> Option<[f64; 3]> {
        match scene {
            Scene::Solid { at, .. } | Scene::Cutter { at, .. } => Some(*at),
            Scene::Csg(_, operands) => Self::origin(operands.first()?),
            Scene::On(..) => None,
            Scene::Cut(base, _) => Self::origin(base),
        }
    }

    fn scene(&mut self, scene: &Scene) -> NodeId {
        match scene {
            Scene::Solid { local, at, turn } => {
                let child = self.local(local);
                let xf = self.placed(*at, *turn);
                self.add(NodeKind::Transform { child, xf })
            }
            Scene::Cutter { radius, centre, at } => {
                let profile = self.builder.add_profile(
                    builders::circle(*radius)
                        .unwrap()
                        .translated((centre[0], centre[1]))
                        .unwrap(),
                );
                let child = self.add(NodeKind::Extrude {
                    profile,
                    placement: Placement3::IDENTITY,
                    height: 16.0,
                    caps: CapMode::Both,
                });
                let xf = self.placed(*at, 0);
                self.add(NodeKind::Transform { child, xf })
            }
            Scene::Csg(op, operands) => {
                let operands = operands.iter().map(|operand| self.scene(operand)).collect();
                self.add(NodeKind::Csg { op: *op, operands })
            }
            Scene::On(support, child, end) => {
                let frame = cap_frame(self.offset, self.turn, *end, |writer| writer.scene(support));
                let support = self.scene(support);
                let child = self.local(child);
                self.on(support, frame, child, *end)
            }
            Scene::Cut(base, z) => {
                // Moved back to the result's first solid's translation, cut
                // in its turned coordinates, and moved out again.
                let at = self.placed(Self::origin(base).unwrap_or([0.0; 3]), 0);
                let [x, y, w] = at.rows.map(|row| row[3]);
                let base = self.scene(base);
                let back = self.add(NodeKind::Transform {
                    child: base,
                    xf: Placement3::translate(-x, -y, -w),
                });
                let cut = self.halved(back, *z);
                self.add(NodeKind::Transform {
                    child: cut,
                    xf: Placement3::translate(x, y, w),
                })
            }
        }
    }
}

/// What lowering a scene gave, in the body's own coordinates: the whole
/// boundary, its geometry and topology, and its volume, bit for bit.
#[derive(Debug, PartialEq)]
enum Built {
    Body(Body<Vec<SegTag>>, Option<u64>),
    Refused(alloc::string::String),
}

fn build(scene: &Scene, offset: [f64; 3], turn: Placement3) -> Built {
    let mut writer = Writer {
        builder: RecipeBuilder::new(),
        offset,
        turn,
    };
    let root = writer.scene(scene);
    let recipe = writer.builder.finish(root).unwrap();
    match NativeSource::from_recipe(&recipe, &policy()) {
        Ok(source) => Built::Body(source.to_body(), source.volume().ok().map(f64::to_bits)),
        Err(error) => Built::Refused(alloc::format!("{error:?}")),
    }
}

/// Offsets every case is moved by: mixed in sign by axis, near and far.
fn offsets() -> [[f64; 3]; 3] {
    let far = 2.0_f64.powi(53);
    let near = 2.0_f64.powi(30);
    [[near, -near, near], [far, -far, far], [-far, near, 0.0]]
}

#[test]
fn chosen_scenes_build_alike_wherever_they_lie() {
    let block = |size: [f64; 3], at: [f64; 3], turn: usize| Local::Block { size, at, turn };
    let unit = || block([1.0; 3], [0.0; 3], 0);
    let host = |at| Scene::Solid {
        local: block([4.0, 4.0, 2.0], [0.0; 3], 0),
        at,
        turn: 0,
    };
    let far = 2.0_f64.powi(40);
    let scenes = [
        // A child attached on a child attached to the host.
        Scene::Csg(
            CsgOp::Union,
            alloc::vec![
                Scene::On(Box::new(host([2.0, 0.0, 0.0])), unit(), End::End),
                Scene::On(
                    Box::new(host([2.0, 0.0, 0.0])),
                    Local::On(Box::new(unit()), Box::new(unit())),
                    End::End,
                ),
            ],
        ),
        // Two squares turned alike, by no signed permutation, apart.
        Scene::Csg(
            CsgOp::Union,
            alloc::vec![
                Scene::On(
                    Box::new(host([0.0; 3])),
                    block([0.5, 0.5, 1.0], [-1.0, 0.0, 0.0], 5),
                    End::End,
                ),
                Scene::On(
                    Box::new(host([0.0; 3])),
                    block([0.5, 0.5, 1.0], [1.0, 0.0, 0.0], 5),
                    End::End,
                ),
            ],
        ),
        // Two blocks a long way across their host's face, a unit apart.
        Scene::Csg(
            CsgOp::Union,
            alloc::vec![
                Scene::On(
                    Box::new(host([0.0; 3])),
                    block([2.0, 2.0, 1.0], [far, 0.0, 0.0], 0),
                    End::End,
                ),
                Scene::On(
                    Box::new(host([0.0; 3])),
                    block([2.0, 2.0, 1.0], [far + 1.0, 0.0, 0.0], 0),
                    End::End,
                ),
            ],
        ),
        // A cylinder off its own axis through a block.
        Scene::Csg(
            CsgOp::Difference,
            alloc::vec![
                Scene::Solid {
                    local: block([6.0, 6.0, 2.0], [0.0; 3], 0),
                    at: [2.0, 0.0, 0.0],
                    turn: 0,
                },
                Scene::Cutter {
                    radius: 0.5,
                    centre: [1.0, 0.0],
                    at: [2.0, 0.0, -8.0],
                },
            ],
        ),
        // Half of an intersection, cut in its first solid's coordinates.
        Scene::Cut(
            Box::new(Scene::Csg(
                CsgOp::Intersection,
                alloc::vec![host([0.0; 3]), host([2.0, 0.0, 0.0])],
            )),
            1.0,
        ),
    ];
    for (case, scene) in scenes.iter().enumerate() {
        for turn in [Placement3::IDENTITY, turns()[3], turns()[5]] {
            let origin = build(scene, [0.0; 3], turn);
            assert!(
                matches!(origin, Built::Body(..)),
                "case {case} under {turn:?}: {origin:?}"
            );
            for offset in offsets() {
                assert_eq!(
                    build(scene, offset, turn),
                    origin,
                    "case {case} at {offset:?}"
                );
            }
        }
    }
}

#[test]
fn scenes_build_alike_wherever_they_lie() {
    let turns = [
        Placement3::IDENTITY,
        // A quarter turn, exactly.
        Placement3::from_axes([0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0; 3]),
        // A turn no signed permutation is.
        Placement3::from_axes([0.6, 0.8, 0.0], [-0.8, 0.6, 0.0], [0.0, 0.0, 1.0], [0.0; 3]),
    ];
    let mut built = 0;
    let cases = 240;
    for case in 0..cases {
        let mut rng = Rng(0x9e37_79b9_7f4a_7c15 ^ (case + 1));
        let scene = scene(&mut rng, 3);
        let turn = turns[(case % 3) as usize];
        let origin = build(&scene, [0.0; 3], turn);
        if matches!(origin, Built::Body(..)) {
            built += 1;
        }
        for offset in offsets() {
            assert_eq!(
                build(&scene, offset, turn),
                origin,
                "case {case} at {offset:?} under {turn:?}: {scene:?}"
            );
        }
    }
    // Enough of them build for the comparison to mean something.
    assert!(built * 3 >= cases, "{built} of {cases} built");
}

#[test]
fn plane_cuts_with_unnormalized_normals_cut_alike_far_away() {
    // 3x + 4y = 16 cuts a block at the origin; moved with the block it is
    // 3x + 4y = 3 * 2^53 + 16, which an `f64` holds exactly, though
    // dividing it by the normal's length would round it.
    let cut = |offset: f64, normal: [f64; 3], distance: f64| {
        let mut builder = RecipeBuilder::new();
        let profile = builder.add_profile(builders::rect_centered(20.0, 20.0).unwrap());
        let block = builder
            .add_node(NodeKind::Extrude {
                profile,
                placement: Placement3::IDENTITY,
                height: 2.0,
                caps: CapMode::Both,
            })
            .unwrap();
        let moved = builder
            .add_node(NodeKind::Transform {
                child: block,
                xf: Placement3::translate(offset, 0.0, 0.0),
            })
            .unwrap();
        let cut = builder
            .add_node(NodeKind::PlaneCut {
                child: moved,
                plane: Plane3 { normal, distance },
                side: PlaneSide::Negative,
                cap: CutCap {
                    region: 0,
                    material: None,
                    tag: None,
                },
            })
            .unwrap();
        NativeSource::from_recipe(&builder.finish(cut).unwrap(), &policy())
            .unwrap()
            .to_body()
    };
    let far = 2.0_f64.powi(53);
    for (normal, distance) in [
        ([3.0, 4.0, 0.0], 16.0),
        ([1.0, 1.0, 0.0], 4.0),
        ([5.0, 12.0, 0.0], 24.0),
    ] {
        assert_eq!(normal[0] * far + distance - normal[0] * far, distance);
        assert_eq!(
            cut(far, normal, normal[0] * far + distance),
            cut(0.0, normal, distance),
            "{normal:?}"
        );
    }
}

#[test]
fn siblings_under_a_shared_placement_are_related_alike_wherever_it_lies() {
    // Two unit-height 2 x 2 blocks under one placement P: one beneath P's
    // rigid inverse Q, the other beneath Q moved 2 along its own X. What the
    // two chains share is P; what differs is Q against Q moved, a step of
    // R(2, 0, 0) = (1.2, 1.6, 0) whatever P's translation is.
    let union = |t: [f64; 3]| {
        let p = Placement3::from_axes([0.6, 0.8, 0.0], [-0.8, 0.6, 0.0], [0.0, 0.0, 1.0], t);
        let q = crate::rigid_inverse(p);
        let mut moved = q;
        moved.rows[0][3] += 2.0;
        assert_eq!(moved.rows[0][3] - q.rows[0][3], 2.0, "the step is exact");
        let mut builder = RecipeBuilder::new();
        let profile = builder.add_profile(builders::rect_centered(2.0, 2.0).unwrap());
        let block = builder
            .add_node(NodeKind::Extrude {
                profile,
                placement: Placement3::IDENTITY,
                height: 1.0,
                caps: CapMode::Both,
            })
            .unwrap();
        let mut under = |inner: Placement3| {
            let child = builder
                .add_node(NodeKind::Transform {
                    child: block,
                    xf: inner,
                })
                .unwrap();
            builder
                .add_node(NodeKind::Transform { child, xf: p })
                .unwrap()
        };
        let operands = alloc::vec![under(q), under(moved)];
        let root = builder
            .add_node(NodeKind::Csg {
                op: CsgOp::Union,
                operands,
            })
            .unwrap();
        NativeSource::from_recipe(&builder.finish(root).unwrap(), &policy())
            .unwrap()
            .volume()
            .unwrap()
    };
    let far = 2.0_f64.powi(53);
    let near = union([0.0; 3]);
    assert!((near - (8.0 - 0.8 * 0.4)).abs() < 1e-12, "{near}");
    for t in [[100.0, 200.0, 300.0], [1e9, -3e9, 7e8], [far, -far, far]] {
        let there = union(t);
        assert!(
            (there - near).abs() < 1e-9,
            "P at {t:?}: volume {there}, at the origin {near}"
        );
    }
}
