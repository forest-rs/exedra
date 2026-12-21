// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{Document, Entity, UseError};
use alloc::{vec, vec::Vec};
use core::{fmt, ops::Range};

/// A checked graph of simple product definitions and explicit assembly uses.
/// Each shared definition and each source link is stored once.
#[derive(Debug)]
pub struct ProductGraph<'a> {
    definitions: Vec<Definition<'a>>,
    links: Vec<Link<'a>>,
    occurrences: Option<usize>,
}

#[derive(Debug)]
struct Definition<'a> {
    entity: Entity<'a>,
    root: bool,
    outgoing: Range<usize>,
}
#[derive(Debug)]
struct Link<'a> {
    source: Entity<'a>,
    parent: usize,
    child: usize,
}

/// One entry in a preorder expansion. A root has neither parent nor usage.
/// Following parent indices recovers the path without copying path prefixes.
#[derive(Clone, Copy, Debug)]
pub struct Occurrence<'a> {
    /// Product definition shared by all uses of this product.
    pub definition: Entity<'a>,
    /// Relationship that placed this occurrence under its parent.
    pub usage: Option<Entity<'a>>,
    /// Earlier zero-based index in this traversal, scoped to this expansion.
    pub parent: Option<usize>,
}

/// Reason a strict product graph cannot be built.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum GraphError {
    /// A broken link could otherwise create a spurious root.
    Use(UseError),
    /// Relationship numbers in traversal order, including the closing link.
    Cycle(Vec<u64>),
}

impl fmt::Display for GraphError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Use(e) => e.fmt(f),
            Self::Cycle(ids) => write!(f, "cycle through STEP assembly uses {ids:?}"),
        }
    }
}
impl core::error::Error for GraphError {}

/// Expansion was refused before yielding any occurrence.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ExpansionLimit {
    /// Maximum allowed occurrences including roots.
    pub limit: usize,
    /// Number required, or `None` if the count overflowed `usize`.
    pub required: Option<usize>,
}
impl fmt::Display for ExpansionLimit {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "STEP occurrence limit {} exceeded", self.limit)
    }
}
impl core::error::Error for ExpansionLimit {}

impl Document<'_> {
    /// Index simple `PRODUCT_DEFINITION` instances and their explicit uses.
    /// Isolated definitions count as roots. Other relationship families are ignored.
    ///
    /// # Errors
    /// Returns the first broken usage or a cycle, including in a disconnected
    /// component with no root. [`Self::assembly_uses`] remains available for
    /// inspecting unaffected links.
    pub fn product_graph(&self) -> Result<ProductGraph<'_>, GraphError> {
        let mut definitions: Vec<_> = self
            .entities()
            .filter(|&entity| super::is_definition(entity))
            .map(|entity| Definition {
                entity,
                root: true,
                outgoing: 0..0,
            })
            .collect();
        let mut links = Vec::new();
        for usage in self.assembly_uses() {
            let u = usage.map_err(GraphError::Use)?;
            let index = |entity: Entity<'_>| {
                definitions
                    .binary_search_by_key(&entity.span().start, |d| d.entity.span().start)
                    .expect("validated product definition")
            };
            let parent = index(u.parent);
            let child = index(u.child);
            definitions[child].root = false;
            links.push(Link {
                source: u.source,
                parent,
                child,
            });
        }
        links.sort_unstable_by_key(|link| (link.parent, link.source.span().start));
        let mut offset = 0;
        for (index, definition) in definitions.iter_mut().enumerate() {
            let end = offset + links[offset..].partition_point(|link| link.parent == index);
            definition.outgoing = offset..end;
            offset = end;
        }
        let occurrences = count(&definitions, &links)?;
        Ok(ProductGraph {
            definitions,
            links,
            occurrences,
        })
    }
}

// Count shared subtrees once in postorder. Each incoming link contributes
// that entire count. Overflow never suppresses a later cycle check.
fn count(defs: &[Definition<'_>], links: &[Link<'_>]) -> Result<Option<usize>, GraphError> {
    #[derive(Clone, Copy)]
    enum State {
        New,
        Active(usize),
        Done(Option<usize>),
    }
    let mut states = vec![State::New; defs.len()];
    let mut path = Vec::new();
    let mut total = Some(0_usize);
    for start in 0..defs.len() {
        if matches!(states[start], State::New) {
            states[start] = State::Active(0);
            path.push((start, defs[start].outgoing.clone()));
        }
        while let Some((id, edges)) = path.last_mut() {
            if let Some(edge) = edges.next() {
                let child = links[edge].child;
                match states[child] {
                    State::New => {
                        states[child] = State::Active(path.len());
                        path.push((child, defs[child].outgoing.clone()));
                    }
                    State::Active(depth) => {
                        // Each frame has consumed the edge leading to the next.
                        return Err(GraphError::Cycle(
                            path[depth..]
                                .iter()
                                .map(|(_, edges)| links[edges.start - 1].source.number())
                                .collect(),
                        ));
                    }
                    State::Done(_) => {}
                }
            } else {
                let id = *id;
                let n = links[defs[id].outgoing.clone()]
                    .iter()
                    .try_fold(1_usize, |sum, edge| {
                        let State::Done(n) = states[edge.child] else {
                            unreachable!("postorder")
                        };
                        sum.checked_add(n?)
                    });
                states[id] = State::Done(n);
                if defs[id].root {
                    total = total.and_then(|t| t.checked_add(n?));
                }
                path.pop();
            }
        }
    }
    Ok(total)
}

impl<'a> ProductGraph<'a> {
    /// Top-level product definitions in file order.
    pub fn roots(&self) -> impl Iterator<Item = Entity<'a>> + '_ {
        self.definitions.iter().filter(|d| d.root).map(|d| d.entity)
    }

    /// Expanded count including roots. Returns `None` on arithmetic overflow.
    #[must_use]
    pub const fn occurrence_count(&self) -> Option<usize> {
        self.occurrences
    }

    /// Visit roots and siblings in source order with stack space proportional
    /// to depth. Each repeated subtree appears under each of its parent paths.
    ///
    /// # Errors
    /// Refuses an over-budget expansion, even if the file has few definitions.
    pub fn occurrences(
        &self,
        limit: usize,
    ) -> Result<impl ExactSizeIterator<Item = Occurrence<'a>> + '_, ExpansionLimit> {
        let n = self
            .occurrences
            .filter(|n| *n <= limit)
            .ok_or(ExpansionLimit {
                limit,
                required: self.occurrences,
            })?;
        let mut roots = self.definitions.iter().enumerate().filter(|(_, d)| d.root);
        let mut stack: Vec<(usize, Range<usize>)> = Vec::new();
        Ok((0..n).map(move |index| {
            let (id, usage, parent) = loop {
                if let Some((parent, edges)) = stack.last_mut() {
                    if let Some(edge) = edges.next() {
                        let link = &self.links[edge];
                        break (link.child, Some(link.source), Some(*parent));
                    }
                    stack.pop();
                } else {
                    break (
                        roots.next().expect("precomputed occurrence count").0,
                        None,
                        None,
                    );
                }
            };
            let d = &self.definitions[id];
            if !d.outgoing.is_empty() {
                stack.push((index, d.outgoing.clone()));
            }
            Occurrence {
                definition: d.entity,
                usage,
                parent,
            }
        }))
    }
}
