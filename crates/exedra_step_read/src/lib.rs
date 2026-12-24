// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

#![doc = include_str!("../README.md")]
#![no_std]

extern crate alloc;

pub mod appearance;
pub mod assembly;
mod data;
pub use data::{DataError, DataProblem};
mod parse;
#[cfg(feature = "analytic")]
pub mod solid;
#[cfg(test)]
mod tests;

use alloc::vec::Vec;
use core::ops::Range;

/// Limits applied independently. A statement includes leading trivia and
/// its final semicolon. Byte limits constrain input, not allocator usage.
#[derive(Clone, Copy, Debug)]
pub struct Limits {
    /// Maximum UTF-8 bytes in the exchange file.
    pub bytes: usize,
    /// Maximum bytes handed to the parser in any one statement.
    pub statement_bytes: usize,
    /// Maximum simultaneous parenthesis depth outside strings and comments.
    pub depth: usize,
    /// Maximum DATA entity definitions.
    pub entities: usize,
    /// Maximum DATA components and parameter values, including aggregates.
    pub values: u32,
}

impl Default for Limits {
    fn default() -> Self {
        Self {
            bytes: 64 * 1024 * 1024,
            statement_bytes: 64 * 1024,
            depth: 128,
            entities: 1_000_000,
            values: 8_000_000,
        }
    }
}

/// Which input budget was exhausted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Limit {
    /// Entire input, also subject to a 32-bit byte-offset ceiling.
    Bytes,
    /// Single statement, including its leading trivia.
    StatementBytes,
    /// Simultaneous parenthesis depth.
    Depth,
    /// DATA definitions.
    Entities,
    /// Indexed components and parameters.
    Values,
}

/// A structural failure. Offsets are zero-based byte positions in the original UTF-8 input.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ReadError {
    /// The input exceeds a configured limit.
    Limit {
        /// Exhausted resource.
        limit: Limit,
        /// First disallowed byte or beginning of the offending item.
        offset: usize,
    },
    /// The statement is malformed or outside the supported syntax.
    Syntax {
        /// Offending range, possibly empty at end of input.
        span: Range<usize>,
    },
    /// A definition or reference number could not fit in a u64.
    NumberOverflow {
        /// Full token, including the leading hash.
        span: Range<usize>,
    },
    /// Two DATA records define the same numeric ID.
    Duplicate {
        /// File-local identifier.
        number: u64,
        /// Byte offset of the first definition.
        first: usize,
        /// Byte offset of the conflicting definition.
        second: usize,
    },
}

impl core::fmt::Display for ReadError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Limit { limit, offset } => {
                write!(f, "STEP {limit:?} limit exceeded at byte {offset}")
            }
            Self::Syntax { span } => write!(
                f,
                "invalid or unsupported STEP syntax at byte {}",
                span.start
            ),
            Self::NumberOverflow { span } => {
                write!(f, "STEP entity number exceeds u64 at byte {}", span.start)
            }
            Self::Duplicate {
                number,
                first,
                second,
            } => write!(f, "STEP #{number} defined at bytes {first} and {second}"),
        }
    }
}

impl core::error::Error for ReadError {}

/// Parameter syntax before interpretation by a schema.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// A named component or typed parameter, such as `LENGTH_MEASURE(1.)`.
    Typed,
    /// A parenthesized list of values.
    List,
    /// A file-local reference beginning with a hash.
    Reference,
    /// A numeric literal, retained in source precision.
    Number,
    /// A quoted string, still in its original escape encoding.
    String,
    /// A dot-delimited enumeration or logical value.
    Enumeration,
    /// The dollar marker.
    Omitted,
    /// The asterisk marker.
    Derived,
}

#[derive(Clone, Debug)]
struct Node {
    kind: Kind,
    span: Range<u32>,
    // Cumulative end in Document::children, even for scalar values.
    children_end: u32,
    has_children: bool,
}

#[derive(Debug)]
struct Record {
    number: u64,
    span: Range<u32>,
    components: Range<u32>,
    nodes: Range<u32>,
}

/// Index borrowing the original STEP source. No host I/O or reference fetching.
pub struct Document<'s> {
    source: &'s str,
    schemas: Vec<&'s str>,
    records: Vec<Record>,
    // Empty when the records themselves are in strictly increasing order.
    by_number: Vec<u32>,
    nodes: Vec<Node>,
    children: Vec<u32>,
}

impl core::fmt::Debug for Document<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Document")
            .field("bytes", &self.source.len())
            .field("entities", &self.records.len())
            .field("values", &self.nodes.len())
            .finish_non_exhaustive()
    }
}

impl<'s> Document<'s> {
    /// Read one unnamed DATA section with the three standard header records.
    ///
    /// # Errors
    /// Returns [`ReadError`] for unsupported syntax, limits, overflowing IDs or
    /// duplicate definitions. A missing target does not hide unrelated entities.
    pub fn parse(source: &'s str, limits: &Limits) -> Result<Self, ReadError> {
        parse::document(source, limits)
    }

    /// Declared schema strings in order, without the outer quotes. Escapes are preserved.
    #[must_use]
    pub fn schemas(&self) -> &[&'s str] {
        &self.schemas
    }

    /// Iterate definitions in file order, including unknown kinds.
    pub fn entities(&self) -> impl ExactSizeIterator<Item = Entity<'_>> {
        self.records
            .iter()
            .map(|record| Entity { doc: self, record })
    }

    /// Look up a file number, regardless of the order of definitions.
    #[must_use]
    pub fn entity(&self, number: u64) -> Option<Entity<'_>> {
        let index = if self.by_number.is_empty() {
            self.records
                .binary_search_by_key(&number, |r| r.number)
                .ok()?
        } else {
            let slot = self
                .by_number
                .binary_search_by_key(&number, |&i| self.records[i as usize].number)
                .ok()?;
            self.by_number[slot] as usize
        };
        Some(Entity {
            doc: self,
            record: &self.records[index],
        })
    }

    /// Each missing reference in file order, paired with the referring entity.
    /// Repeated uses have distinct spans. Scans values lazily without allocating.
    pub fn unresolved(&self) -> impl Iterator<Item = (Entity<'_>, Value<'_>)> {
        self.entities().flat_map(move |entity| {
            entity.record.nodes.clone().filter_map(move |id| {
                let value = Value { doc: self, id };
                let target = value.reference()?;
                self.entity(target).is_none().then_some((entity, value))
            })
        })
    }

    fn values(&self, range: Range<u32>) -> impl ExactSizeIterator<Item = Value<'_>> {
        self.children[range.start as usize..range.end as usize]
            .iter()
            .map(|&id| Value { doc: self, id })
    }
}

/// One numbered definition in its source document.
#[derive(Clone, Copy, Debug)]
pub struct Entity<'a> {
    doc: &'a Document<'a>,
    record: &'a Record,
}
impl<'a> Entity<'a> {
    /// File number following the hash.
    #[must_use]
    pub const fn number(self) -> u64 {
        self.record.number
    }

    /// Half-open byte range from the hash through the terminating semicolon.
    #[must_use]
    pub fn span(self) -> Range<usize> {
        self.record.span.start as usize..self.record.span.end as usize
    }

    /// One typed value for a simple instance, several for a complex instance.
    pub fn components(self) -> impl ExactSizeIterator<Item = Value<'a>> {
        self.doc.values(self.record.components.clone())
    }
}

/// Borrowed view into a flat index. Following a reference is always explicit.
#[derive(Clone, Copy, Debug)]
pub struct Value<'a> {
    doc: &'a Document<'a>,
    id: u32,
}
impl<'a> Value<'a> {
    /// Syntactic category.
    #[must_use]
    pub const fn kind(self) -> Kind {
        self.doc.nodes.as_slice()[self.id as usize].kind
    }

    /// Half-open byte range within the original input.
    #[must_use]
    pub fn span(self) -> Range<usize> {
        let node = &self.doc.nodes[self.id as usize];
        node.span.start as usize..node.span.end as usize
    }

    /// Exact token or value spelling including quotes, markers and internal trivia.
    #[must_use]
    pub fn text(self) -> &'a str {
        &self.doc.source[self.span()]
    }

    /// Name of a typed value or entity component.
    #[must_use]
    pub fn name(self) -> Option<&'a str> {
        (self.kind() == Kind::Typed).then(|| {
            self.text()
                .split(|c: char| !(c.is_ascii_alphanumeric() || c == '_'))
                .next()
                .unwrap_or_default()
        })
    }

    /// File number of a reference, even when its definition is missing.
    #[must_use]
    pub fn reference(self) -> Option<u64> {
        (self.kind() == Kind::Reference).then(|| {
            self.text()[1..]
                .parse()
                .expect("reference was checked while indexing")
        })
    }

    /// Direct parameters of a typed value or entries of a list, in order.
    /// Scalars have no children.
    pub fn children(self) -> impl ExactSizeIterator<Item = Self> {
        let i = self.id as usize;
        let node = &self.doc.nodes[i];
        let end = node.children_end;
        // Postorder puts the last child immediately before its parent.
        // A leaf may follow a record's component list, so never infer a
        // nonempty range from the preceding offset alone.
        let start = if node.has_children {
            self.doc.nodes[i - 1].children_end
        } else {
            end
        };
        self.doc.values(start..end)
    }
}
