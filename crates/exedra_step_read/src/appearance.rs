// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Direct surface fills and their usage-specific overrides.

use crate::{DataProblem as Problem, Document, Entity, Kind, data::Result};
use alloc::{collections::BTreeMap, vec::Vec};

/// Authored display color. No color-space or physical material conversion is implied.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Color<'a> {
    /// Draughting color name, with STEP escapes retained and outer quotes removed.
    Named(&'a str),
    /// Red, green and blue in the inclusive unit interval.
    Rgb([f64; 3]),
}

/// A single source assignment. All numbers are local to the parsed file.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfaceColor<'a> {
    /// Styled item or overriding styled item.
    pub source: u64,
    /// Representation item, for example a solid or face.
    pub target: u64,
    /// Direct assembly usage for an override, absent for a default.
    pub usage: Option<u64>,
    /// Source color entity.
    pub color_source: u64,
    /// Fill color on both sides of the surface.
    pub color: Color<'a>,
}

/// Indexed fills for one document.
#[derive(Debug)]
pub struct SurfaceColors<'a>(Vec<SurfaceColor<'a>>);

impl<'a> SurfaceColors<'a> {
    /// All source records ordered by target then usage, retaining file order within a group.
    #[must_use]
    pub fn assignments(&self) -> &[SurfaceColor<'a>] {
        &self.0
    }

    /// Find the assignment for this exact item and direct usage, falling back
    /// to its default. Equal duplicates resolve to the first in file order.
    /// Pass the incoming usage of the occurrence, or `None` for a root.
    /// Face and solid lookups are independent.
    #[must_use]
    pub fn get(&self, target: u64, usage: Option<u64>) -> Option<&SurfaceColor<'a>> {
        let find = |usage| {
            let index = self
                .0
                .partition_point(|a| (a.target, a.usage) < (target, usage));
            self.0
                .get(index)
                .filter(|a| (a.target, a.usage) == (target, usage))
        };
        usage.and_then(|id| find(Some(id))).or_else(|| find(None))
    }
}

impl Document<'_> {
    /// Resolve simple styled items and explicit, direct usage overrides.
    ///
    /// Supports a single two-sided surface fill per style. Does not traverse
    /// ancestor paths or apply rendering defaults. Unrelated presentation
    /// mechanisms such as layer styles are outside this projection.
    ///
    /// # Errors
    /// Reports a malformed or unsupported style chain or conflicting colors
    /// at the same scope. Product and placement inspection remain available.
    pub fn surface_colors(&self) -> Result<SurfaceColors<'_>> {
        let mut entries = Vec::new();
        let mut contexts = BTreeMap::new();
        for style in self.entities() {
            let (kind, overrides) = if style.find("OVER_RIDING_STYLED_ITEM")?.is_some() {
                ("OVER_RIDING_STYLED_ITEM", true)
            } else if style.find("STYLED_ITEM")?.is_some() {
                ("STYLED_ITEM", false)
            } else {
                continue;
            };
            let target = style.follow(kind, 2)?.number();
            let assignment = style.single(kind, 1)?;
            let (usage, chain) = if overrides {
                let base = style.follow(kind, 3)?;
                if base.follow("STYLED_ITEM", 2)?.number() != target {
                    return Err(style.problem(Problem::Relationship));
                }
                let context = assignment.follow("PRESENTATION_STYLE_BY_CONTEXT", 1)?;
                context.arg("SHAPE_REPRESENTATION", 1)?;
                contexts.entry(context.number()).or_insert(None);
                (Some(context.number()), "PRESENTATION_STYLE_BY_CONTEXT")
            } else {
                (None, "PRESENTATION_STYLE_ASSIGNMENT")
            };
            let fill = assignment.single(chain, 0)?.fill()?;
            entries.push(SurfaceColor {
                source: style.number(),
                target,
                usage,
                color_source: fill.number(),
                color: fill.color()?,
            });
        }
        if !contexts.is_empty() {
            // Resolve only the reverse links needed by the styles. Never
            // multiply the number of style records by the number of uses.
            const SDR: &str = "SHAPE_DEFINITION_REPRESENTATION";
            for link in self.entities() {
                let Some(id) = link
                    .find(SDR)?
                    .and_then(|v| v.children().nth(1))
                    .and_then(|v| v.reference())
                else {
                    continue;
                };
                let Some(slot) = contexts.get_mut(&id) else {
                    continue;
                };
                let usage = link.follow(SDR, 0)?.follow("PRODUCT_DEFINITION_SHAPE", 2)?;
                usage.arg("NEXT_ASSEMBLY_USAGE_OCCURRENCE", 4)?;
                if slot
                    .replace(usage.number())
                    .is_some_and(|old| old != usage.number())
                {
                    return Err(link.problem(Problem::Ambiguous("style usage")));
                }
            }
            for entry in &mut entries {
                if let Some(id) = entry.usage {
                    entry.usage = Some(contexts[&id].ok_or(crate::DataError {
                        source: id,
                        problem: Problem::Expected("style usage"),
                    })?);
                }
            }
        }
        entries.sort_by_key(|a| (a.target, a.usage));
        for pair in entries.windows(2) {
            let [a, b] = [pair[0], pair[1]];
            if (a.target, a.usage) == (b.target, b.usage) && a.color != b.color {
                return Err(crate::DataError {
                    source: b.source,
                    problem: Problem::Ambiguous("surface color"),
                });
            }
        }
        Ok(SurfaceColors(entries))
    }
}

impl<'a> Entity<'a> {
    fn single(self, kind: &'static str, index: usize) -> Result<Self> {
        let list = self.arg(kind, index)?;
        if list.kind() != Kind::List || list.children().len() != 1 {
            return Err(self.problem(Problem::Expected("one style")));
        }
        self.resolve(list.children().next().unwrap())
    }

    fn fill(self) -> Result<Self> {
        if self.arg("SURFACE_STYLE_USAGE", 0)?.text() != ".BOTH." {
            return Err(self.problem(Problem::Expected("two-sided surface style")));
        }
        self.follow("SURFACE_STYLE_USAGE", 1)?
            .single("SURFACE_SIDE_STYLE", 1)?
            .follow("SURFACE_STYLE_FILL_AREA", 0)?
            .single("FILL_AREA_STYLE", 1)?
            .follow("FILL_AREA_STYLE_COLOUR", 1)
    }

    fn color(self) -> Result<Color<'a>> {
        if self.find("DRAUGHTING_PRE_DEFINED_COLOUR")?.is_some() {
            let name = self.arg("DRAUGHTING_PRE_DEFINED_COLOUR", 0)?;
            if name.kind() != Kind::String {
                return Err(self.problem(Problem::Expected("color name")));
            }
            let s = name.text();
            return Ok(Color::Named(&s[1..s.len() - 1]));
        }
        let mut rgb = [0.; 3];
        for (i, v) in rgb.iter_mut().enumerate() {
            *v = self
                .arg("COLOUR_RGB", i + 1)?
                .text()
                .parse::<f64>()
                .ok()
                .filter(|x| (0.0..=1.0).contains(x))
                .ok_or_else(|| self.problem(Problem::Expected("RGB channel in [0,1]")))?;
        }
        Ok(Color::Rgb(rgb))
    }
}
