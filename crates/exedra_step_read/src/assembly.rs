// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Direct product-definition relationships. A single usage can occur under
//! multiple paths when its parent is itself shared.

mod graph;
mod links;
mod placement;
mod uncertainty;
mod units;
use crate::{Document, Entity, Kind, Value};
use core::ops::Range;
pub use graph::{ExpansionLimit, GraphError, Occurrence, ProductGraph};
pub use links::ShapeLinks;
pub use placement::{PlacedOccurrence, PlacementError, PlacementProblem};
pub use uncertainty::LengthUncertainty;

/// One `NEXT_ASSEMBLY_USAGE_OCCURRENCE` with both definition references resolved.
/// The source instance number distinguishes uses with identical names.
#[derive(Clone, Copy, Debug)]
pub struct AssemblyUse<'a> {
    /// The relationship itself, including any additional source fields.
    pub source: Entity<'a>,
    /// Relationship name without the outer quotes, with STEP escaping preserved.
    pub name: &'a str,
    /// Relating product definition.
    pub parent: Entity<'a>,
    /// Related product definition.
    pub child: Entity<'a>,
}

/// Field that prevented inspection of a direct product relationship.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UseField {
    /// The relationship has a component layout outside the supported subset.
    Layout,
    /// Relationship name.
    Name,
    /// Relating product definition.
    Parent,
    /// Related product definition.
    Child,
}

/// Reason a usage could not be read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UseProblem {
    /// The relationship uses a complex instance.
    Complex,
    /// Missing field or unexpected parameter type.
    Parameter,
    /// The file lacks the referenced definition.
    Missing(u64),
    /// The target is not a simple `PRODUCT_DEFINITION`.
    UnsupportedTarget(u64),
}

/// The first failed check on one relationship. Other usages remain available.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UseError {
    /// File number of the relationship.
    pub source: u64,
    /// Which part of the relationship failed.
    pub field: UseField,
    /// Source byte range of the field or the whole record if the field is absent.
    pub span: Range<usize>,
    /// Structured reason for the failure.
    pub problem: UseProblem,
}

impl Document<'_> {
    /// Walk explicit `NEXT_ASSEMBLY_USAGE_OCCURRENCE` records once in source order.
    ///
    /// Only the name and the two definition links of simple instances are
    /// interpreted. The identity of the link is distinct from both endpoints.
    /// The iterator neither expands paths nor checks cycles, frame relationships
    /// or schema validity. A malformed link yields one error and traversal continues.
    pub fn assembly_uses(&self) -> impl Iterator<Item = Result<AssemblyUse<'_>, UseError>> {
        self.entities().filter_map(|source| {
            let usage = source
                .components()
                .find(|v| v.name() == Some("NEXT_ASSEMBLY_USAGE_OCCURRENCE"))?;
            Some(read_use(source, usage))
        })
    }
}

fn is_definition(entity: Entity<'_>) -> bool {
    let mut parts = entity.components();
    parts.len() == 1 && parts.next().and_then(Value::name) == Some("PRODUCT_DEFINITION")
}

fn read_use<'a>(source: Entity<'a>, usage: Value<'a>) -> Result<AssemblyUse<'a>, UseError> {
    let error = |field, value: Option<Value<'a>>, problem| UseError {
        source: source.number(),
        field,
        span: value.map_or_else(|| source.span(), Value::span),
        problem,
    };
    if source.components().len() != 1 {
        return Err(error(UseField::Layout, None, UseProblem::Complex));
    }
    let parameter = |index, field, kind| {
        let value = usage.children().nth(index);
        value
            .filter(|v| v.kind() == kind)
            .ok_or_else(|| error(field, value, UseProblem::Parameter))
    };
    let definition = |index, field| {
        let value = parameter(index, field, Kind::Reference)?;
        let id = value.reference().expect("checked reference");
        let target = source
            .doc
            .entity(id)
            .ok_or_else(|| error(field, Some(value), UseProblem::Missing(id)))?;
        if !is_definition(target) {
            return Err(error(field, Some(value), UseProblem::UnsupportedTarget(id)));
        }
        Ok(target)
    };
    let name = parameter(1, UseField::Name, Kind::String)?.text();
    Ok(AssemblyUse {
        source,
        name: &name[1..name.len() - 1],
        parent: definition(3, UseField::Parent)?,
        child: definition(4, UseField::Child)?,
    })
}

impl core::fmt::Display for UseError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "STEP usage #{} at byte {} ({:?}): ",
            self.source, self.span.start, self.field
        )?;
        match self.problem {
            UseProblem::Complex => f.write_str("unsupported complex relationship"),
            UseProblem::Parameter => f.write_str("missing or incorrectly typed parameter"),
            UseProblem::Missing(id) => write!(f, "missing definition #{id}"),
            UseProblem::UnsupportedTarget(id) => {
                write!(f, "expected a simple PRODUCT_DEFINITION at #{id}")
            }
        }
    }
}
impl core::error::Error for UseError {}
