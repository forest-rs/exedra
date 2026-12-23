// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use crate::{Entity, Value};
use core::fmt;

/// Why an indexed STEP entity cannot be interpreted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DataProblem {
    /// A required parameter or component is absent or has the wrong form.
    Expected(&'static str),
    /// A file-local reference has no target.
    Missing(u64),
    /// More than one candidate was found where one is required.
    Ambiguous(&'static str),
    /// Expected one length unit with a positive scale resolvable to metres.
    LengthUnit,
    /// Representation links or frame membership disagree with the usage.
    Relationship,
    /// An axis is invalid or does not determine a stable frame.
    Axes,
    /// A coordinate or computed transform is non-finite.
    NonFinite,
}

/// An invalid or unsupported entity in the source file.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DataError {
    /// File number of the entity being interpreted.
    pub source: u64,
    /// Failed requirement.
    pub problem: DataProblem,
}

impl fmt::Display for DataError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "STEP entity #{}: {:?}", self.source, self.problem)
    }
}
impl core::error::Error for DataError {}
pub(crate) type Result<T> = core::result::Result<T, DataError>;
use DataProblem as Problem;

impl<'a> Entity<'a> {
    pub(crate) fn problem(self, problem: Problem) -> DataError {
        DataError {
            source: self.number(),
            problem,
        }
    }

    pub(crate) fn find(self, name: &'static str) -> Result<Option<Value<'a>>> {
        // Components are typed. Most have no trivia before the opening
        // parenthesis. Check that common case without scanning the name
        // again on every argument lookup. Retain exact token boundaries
        // for comments and names that are prefixes of other names.
        let mut parts = self.components().filter(|v| {
            v.text()
                .strip_prefix(name)
                .is_some_and(|tail| tail.starts_with('(') || v.name() == Some(name))
        });
        let found = parts.next();
        if parts.next().is_some() {
            return Err(self.problem(Problem::Ambiguous(name)));
        }
        Ok(found)
    }

    pub(crate) fn arg(self, kind: &'static str, index: usize) -> Result<Value<'a>> {
        self.find(kind)?
            .and_then(|v| v.children().nth(index))
            .ok_or_else(|| self.problem(Problem::Expected(kind)))
    }

    pub(crate) fn resolve(self, v: Value<'a>) -> Result<Self> {
        let id = v
            .reference()
            .ok_or_else(|| self.problem(Problem::Expected("reference")))?;
        self.doc
            .entity(id)
            .ok_or_else(|| self.problem(Problem::Missing(id)))
    }

    pub(crate) fn follow(self, kind: &'static str, index: usize) -> Result<Self> {
        self.resolve(self.arg(kind, index)?)
    }

    pub(crate) fn single(self, kind: &'static str, index: usize) -> Result<Self> {
        let list = self.arg(kind, index)?;
        if list.kind() != crate::Kind::List || list.children().len() != 1 {
            return Err(self.problem(Problem::Expected("one list item")));
        }
        self.resolve(list.children().next().unwrap())
    }
}
