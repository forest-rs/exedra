// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{Entity, ExpansionLimit, Occurrence, ProductGraph, Value};
use alloc::{
    collections::{BTreeMap, BTreeSet},
    vec::Vec,
};
use core::fmt;
use exedra_math::{Placement3, cross, normalize, scale};

/// One occurrence positioned in its root product's coordinates.
#[derive(Clone, Copy, Debug)]
pub struct PlacedOccurrence<'a> {
    /// Parent index, source usage and definition in product preorder.
    pub occurrence: Occurrence<'a>,
    /// Shape representation selected for this product.
    pub representation: Entity<'a>,
    /// Multiply raw representation coordinates by this scale before applying `world`.
    pub metres_per_unit: f64,
    /// Rigid placement from local metres to root metres. Roots use identity.
    pub world: Placement3,
}

/// Why the supported placement subset could not be established.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlacementProblem {
    /// A required parameter or component is absent or has the wrong form.
    Expected(&'static str),
    /// A file-local reference has no target.
    Missing(u64),
    /// More than one candidate was found where one is required.
    Ambiguous(&'static str),
    /// Expected one assigned SI length unit in metres or millimetres.
    LengthUnit,
    /// Representation links or frame membership disagree with the usage.
    Relationship,
    /// An axis is invalid or does not determine a stable frame.
    Axes,
    /// A coordinate or computed transform is non-finite.
    NonFinite,
}

/// Failure to position the complete product graph.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlacementError {
    /// Too many occurrences to materialize under the caller's budget.
    Expansion(ExpansionLimit),
    /// The output array cannot be reserved on this host.
    Capacity(usize),
    /// Invalid or unsupported exchange data.
    Data {
        /// File number of the entity being interpreted.
        source: u64,
        /// Failed requirement.
        problem: PlacementProblem,
    },
}

impl fmt::Display for PlacementError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Expansion(e) => e.fmt(f),
            Self::Capacity(n) => write!(f, "cannot reserve {n} STEP placements"),
            Self::Data { source, problem } => write!(f, "STEP placement at #{source}: {problem:?}"),
        }
    }
}
impl core::error::Error for PlacementError {}
type Result<T> = core::result::Result<T, PlacementError>;
use PlacementProblem as Problem;

impl<'a> Entity<'a> {
    fn problem(self, problem: Problem) -> PlacementError {
        PlacementError::Data {
            source: self.number(),
            problem,
        }
    }

    fn find(self, name: &'static str) -> Result<Option<Value<'a>>> {
        let mut parts = self.components().filter(|v| v.name() == Some(name));
        let found = parts.next();
        if parts.next().is_some() {
            return Err(self.problem(Problem::Ambiguous(name)));
        }
        Ok(found)
    }

    fn arg(self, kind: &'static str, index: usize) -> Result<Value<'a>> {
        self.find(kind)?
            .and_then(|v| v.children().nth(index))
            .ok_or_else(|| self.problem(Problem::Expected(kind)))
    }

    fn resolve(self, v: Value<'a>) -> Result<Self> {
        let id = v
            .reference()
            .ok_or_else(|| self.problem(Problem::Expected("reference")))?;
        self.doc
            .entity(id)
            .ok_or_else(|| self.problem(Problem::Missing(id)))
    }

    fn follow(self, kind: &'static str, index: usize) -> Result<Self> {
        self.resolve(self.arg(kind, index)?)
    }

    fn metres_per_unit(self) -> Result<f64> {
        let mut unit = None;
        for v in self.arg("GLOBAL_UNIT_ASSIGNED_CONTEXT", 0)?.children() {
            let e = self.resolve(v)?;
            if e.find("LENGTH_UNIT")?.is_none() {
                continue;
            }
            if unit.is_some() {
                return Err(self.problem(Problem::Ambiguous("LENGTH_UNIT")));
            }
            if e.arg("SI_UNIT", 1)?.text() != ".METRE." {
                return Err(e.problem(Problem::LengthUnit));
            }
            unit = Some(match e.arg("SI_UNIT", 0)?.text() {
                "$" => 1.0,
                ".MILLI." => 0.001,
                _ => return Err(e.problem(Problem::LengthUnit)),
            });
        }
        unit.ok_or_else(|| self.problem(Problem::LengthUnit))
    }

    fn triple(self, kind: &'static str) -> Result<[f64; 3]> {
        let list = self.arg(kind, 1)?;
        if list.kind() != crate::Kind::List || list.children().len() != 3 {
            return Err(self.problem(Problem::Expected(kind)));
        }
        let mut values = [0.; 3];
        for (v, item) in values.iter_mut().zip(list.children()) {
            *v = item
                .text()
                .parse::<f64>()
                .map_err(|_| self.problem(Problem::Expected("number")))?;
            if !v.is_finite() {
                return Err(self.problem(Problem::NonFinite));
            }
        }
        Ok(values)
    }

    fn frame(self, unit: f64) -> Result<Placement3> {
        let kind = "AXIS2_PLACEMENT_3D";
        let origin = scale(self.follow(kind, 1)?.triple("CARTESIAN_POINT")?, unit);
        let axis = |i| {
            normalize(self.follow(kind, i)?.triple("DIRECTION")?)
                .ok_or_else(|| self.problem(Problem::Axes))
        };
        let z = axis(2)?;
        let reference = axis(3)?;
        // Project the reference direction into the plane normal to Z.
        let normal = cross(z, reference);
        if exedra_math::norm(normal) <= 1e-12 {
            return Err(self.problem(Problem::Axes));
        }
        let y = normalize(normal).ok_or_else(|| self.problem(Problem::Axes))?;
        let x = cross(y, z);
        Ok(Placement3::from_axes(x, y, z, origin))
    }
}

#[derive(Clone, Copy)]
struct Shape<'a> {
    representation: Entity<'a>,
    scale: f64,
}

#[derive(Default)]
struct Contexts<'a> {
    shapes: BTreeMap<u64, Shape<'a>>,
    items: BTreeSet<(u64, u64)>,
    relationships: BTreeMap<u64, Entity<'a>>,
}

impl<'a> Contexts<'a> {
    fn read(doc: &'a crate::Document<'a>) -> Result<Self> {
        let mut out = Self::default();
        for entity in doc.entities() {
            const SDR: &str = "SHAPE_DEFINITION_REPRESENTATION";
            const CDSR: &str = "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION";
            if entity.find(SDR)?.is_some() {
                let property = entity.follow(SDR, 0)?;
                if property.find("PRODUCT_DEFINITION_SHAPE")?.is_none() {
                    continue;
                }
                let product = property.follow("PRODUCT_DEFINITION_SHAPE", 2)?;
                // A style can point at a usage through this same chain.
                if !super::is_definition(product) {
                    continue;
                }
                let rep = entity.follow(SDR, 1)?;
                let kind = if rep.find("ADVANCED_BREP_SHAPE_REPRESENTATION")?.is_some() {
                    "ADVANCED_BREP_SHAPE_REPRESENTATION"
                } else {
                    "SHAPE_REPRESENTATION"
                };
                let scale = rep.follow(kind, 2)?.metres_per_unit()?;
                let shape = Shape {
                    representation: rep,
                    scale,
                };
                if out.shapes.insert(product.number(), shape).is_some() {
                    return Err(product.problem(Problem::Ambiguous(SDR)));
                }
                for v in rep.arg(kind, 1)?.children() {
                    out.items.insert((rep.number(), rep.resolve(v)?.number()));
                }
            }
            if entity.find(CDSR)?.is_some() {
                let usage = entity
                    .follow(CDSR, 1)?
                    .follow("PRODUCT_DEFINITION_SHAPE", 2)?;
                if usage.find("NEXT_ASSEMBLY_USAGE_OCCURRENCE")?.is_none() {
                    continue;
                }
                if out
                    .relationships
                    .insert(usage.number(), entity.follow(CDSR, 0)?)
                    .is_some()
                {
                    return Err(usage.problem(Problem::Ambiguous(CDSR)));
                }
            }
        }
        Ok(out)
    }

    fn relative(
        &self,
        usage: Entity<'a>,
        child: Shape<'a>,
        parent: Shape<'a>,
    ) -> Result<Placement3> {
        let r = *self.relationships.get(&usage.number()).ok_or_else(|| {
            usage.problem(Problem::Expected("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION"))
        })?;
        let t = r.follow("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION", 0)?;
        let frame = |index, shape: Shape<'a>| {
            let rep = r.follow("REPRESENTATION_RELATIONSHIP", index)?;
            let axis = t.follow("ITEM_DEFINED_TRANSFORMATION", index)?;
            if rep.number() != shape.representation.number()
                || !self.items.contains(&(rep.number(), axis.number()))
            {
                return Err(r.problem(Problem::Relationship));
            }
            axis.frame(shape.scale)
        };
        let from = frame(2, child)?;
        let to = frame(3, parent)?;
        // For F(p)=R p + t, the inverse maps p to R^T (p - t).
        let inverse = Placement3 {
            rows: core::array::from_fn(|i| {
                let row = from.rows.map(|r| r[i]);
                let offset = -exedra_math::dot(row, from.rows.map(|r| r[3]));
                [row[0], row[1], row[2], offset]
            }),
        };
        let local = to * inverse;
        if !local.is_finite() {
            return Err(t.problem(Problem::NonFinite));
        }
        Ok(local)
    }
}

impl<'a> ProductGraph<'a> {
    /// Place simple product occurrences in root-relative metres.
    ///
    /// Requires one supported shape representation per definition, an SI
    /// length unit in metres or millimetres, and explicit 3D axis placements
    /// ordered child then parent. Rejects axis pairs whose normalized cross
    /// product has length at most 1e-12. Each root uses its own coordinate system.
    ///
    /// # Errors
    /// Fails before expansion if the occurrence count exceeds `limit`.
    /// Missing, ambiguous or unsupported frames return a source diagnosis.
    /// No partial placements or guessed transforms are returned.
    pub fn placements(&self, limit: usize) -> Result<Vec<PlacedOccurrence<'a>>> {
        let mut occurrences = self
            .occurrences(limit)
            .map_err(PlacementError::Expansion)?
            .peekable();
        let Some(first) = occurrences.peek() else {
            return Ok(Vec::new());
        };
        let contexts = Contexts::read(first.definition.doc)?;
        let mut locals = BTreeMap::new();
        let mut placed: Vec<PlacedOccurrence<'a>> = Vec::new();
        placed
            .try_reserve_exact(occurrences.len())
            .map_err(|_| PlacementError::Capacity(occurrences.len()))?;
        for occurrence in occurrences {
            let def = occurrence.definition;
            let shape = *contexts
                .shapes
                .get(&def.number())
                .ok_or_else(|| def.problem(Problem::Expected("SHAPE_DEFINITION_REPRESENTATION")))?;
            let world = if let Some(index) = occurrence.parent {
                let parent = placed[index];
                let usage = occurrence.usage.expect("non-root occurrence");
                let parent_shape = Shape {
                    representation: parent.representation,
                    scale: parent.metres_per_unit,
                };
                let local = match locals.entry(usage.number()) {
                    alloc::collections::btree_map::Entry::Occupied(entry) => *entry.get(),
                    alloc::collections::btree_map::Entry::Vacant(entry) => {
                        *entry.insert(contexts.relative(usage, shape, parent_shape)?)
                    }
                };
                let world = parent.world * local;
                if !world.is_finite() {
                    return Err(usage.problem(Problem::NonFinite));
                }
                world
            } else {
                Placement3::IDENTITY
            };
            placed.push(PlacedOccurrence {
                occurrence,
                representation: shape.representation,
                metres_per_unit: shape.scale,
                world,
            });
        }
        Ok(placed)
    }
}
