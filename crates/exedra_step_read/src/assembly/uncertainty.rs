// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Declared context metadata, independent of geometry validation policy.

use crate::{DataProblem as Problem, Entity, Kind, data::Result};

const ASSIGNMENT: &str = "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT";
const MEASURE: &str = "UNCERTAINTY_MEASURE_WITH_UNIT";

/// A representation's declared length uncertainty and its file-local evidence.
///
/// Inspect the original spelling or descriptive label through
/// [`Entity::components`] on the measure. This declaration supplies no
/// guarantee about actual geometric error.
#[derive(Clone, Copy, Debug)]
pub struct LengthUncertainty<'a> {
    /// Finite positive magnitude converted to metres using the measure's unit.
    pub metres: f64,
    /// Representation context assigning the measure.
    pub context: Entity<'a>,
    /// The `UNCERTAINTY_MEASURE_WITH_UNIT` record.
    pub measure: Entity<'a>,
    /// Length unit referenced directly by the measure.
    pub unit: Entity<'a>,
}

impl<'a> Entity<'a> {
    /// Read the global length uncertainty of a simple shape or advanced B-rep
    /// shape representation. Only this representation's context is consulted.
    /// No geometry or product graph is required and no tolerance is changed.
    ///
    /// Returns `Ok(None)` when there is no assignment or it contains only
    /// other quantities, such as angles. Uses the measure's own SI metre or
    /// millimetre unit independently of the coordinate scale.
    ///
    /// # Errors
    /// Reports missing references, malformed assignments, unsupported units
    /// or nonpositive or nonfinite lengths. Multiple length declarations are
    /// ambiguous even if their numeric values agree.
    pub fn length_uncertainty(self) -> Result<Option<LengthUncertainty<'a>>> {
        if self.components().len() != 1 {
            return Err(self.problem(Problem::Expected("simple shape representation")));
        }
        let context = self.follow(self.shape_kind()?, 2)?;
        let Some(assignment) = context.find(ASSIGNMENT)? else {
            if context.find("REPRESENTATION_CONTEXT")?.is_none()
                && context.find("GEOMETRIC_REPRESENTATION_CONTEXT")?.is_none()
                && context.find("GLOBAL_UNIT_ASSIGNED_CONTEXT")?.is_none()
            {
                return Err(context.problem(Problem::Expected("representation context")));
            }
            return Ok(None);
        };
        // In a simple instance the two inherited context attributes precede
        // the set. In a complex instance they live on REPRESENTATION_CONTEXT.
        let inherited = if context.components().len() == 1 {
            2
        } else {
            0
        };
        let mut args = assignment.children().skip(inherited);
        let set = args
            .next()
            .filter(|v| args.len() == 0 && v.kind() == Kind::List && v.children().len() > 0)
            .ok_or_else(|| context.problem(Problem::Expected("nonempty uncertainty set")))?;
        let mut result = None;
        for reference in set.children() {
            let measure = context.resolve(reference)?;
            let Some((metres, unit)) = measure.uncertainty_length()? else {
                continue;
            };
            if result.is_some() {
                return Err(context.problem(Problem::Ambiguous("length uncertainty")));
            }
            result = Some(LengthUncertainty {
                metres,
                context,
                measure,
                unit,
            });
        }
        Ok(result)
    }

    fn uncertainty_length(self) -> Result<Option<(f64, Self)>> {
        let invalid = || self.problem(Problem::Expected(MEASURE));
        let record = self.find(MEASURE)?.ok_or_else(invalid)?;
        let (fields, offset) = if self.components().len() == 1 {
            (record, 2)
        } else {
            (self.find("MEASURE_WITH_UNIT")?.ok_or_else(invalid)?, 0)
        };
        let mut args = fields.children();
        let mut metadata = record.children().skip(offset);
        if args.len() != 2 + offset
            || metadata.len() != 2
            || metadata.next().map(|v| v.kind()) != Some(Kind::String)
            || !matches!(
                metadata.next().map(|v| v.kind()),
                Some(Kind::String | Kind::Omitted)
            )
        {
            return Err(invalid());
        }
        let value = args
            .next()
            .filter(|v| v.kind() == Kind::Typed && v.children().len() == 1)
            .ok_or_else(invalid)?;
        let unit = self.resolve(args.next().ok_or_else(invalid)?)?;
        let length = matches!(
            value.name(),
            Some("LENGTH_MEASURE" | "POSITIVE_LENGTH_MEASURE" | "NON_NEGATIVE_LENGTH_MEASURE")
        );
        if length != unit.find("LENGTH_UNIT")?.is_some() {
            return Err(self.problem(Problem::LengthUnit));
        }
        if !length {
            return Ok(None);
        }
        let magnitude = value
            .children()
            .next()
            .and_then(|v| v.text().parse::<f64>().ok())
            .ok_or_else(|| self.problem(Problem::Expected("numeric length uncertainty")))?;
        let metres = magnitude * unit.si_length_scale()?;
        if !metres.is_finite() {
            return Err(self.problem(Problem::NonFinite));
        }
        if metres <= 0. {
            return Err(self.problem(Problem::Expected("positive length uncertainty")));
        }
        Ok(Some((metres, unit)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Document, Limits, tests::file};

    const DATA: &str = "
#1=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#99),#2);
#2=(GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#3,#4))
    GLOBAL_UNIT_ASSIGNED_CONTEXT((#5,#6)) REPRESENTATION_CONTEXT('',''));
#3=UNCERTAINTY_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.1),#6,'angle',$);
#4=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.01),#7,'distance','accuracy');
#5=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT($,.METRE.));
#6=(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.));
#7=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
#8=SHAPE_REPRESENTATION('',(),#9);
#9=GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT('','',(#10));
#10=(MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(2.E-7),#5)
     UNCERTAINTY_MEASURE_WITH_UNIT('other',$));";

    #[test]
    fn own_measure_unit_and_source_are_local_to_the_representation() {
        let src = file(DATA);
        let doc = Document::parse(&src, &Limits::default()).unwrap();
        let read = |id| {
            doc.entity(id)
                .unwrap()
                .length_uncertainty()
                .unwrap()
                .unwrap()
        };
        let a = read(1);
        assert_eq!(a.metres, 0.00001);
        assert_eq!(
            [a.context.number(), a.measure.number(), a.unit.number()],
            [2, 4, 7]
        );
        let b = read(8);
        assert_eq!(b.metres, 2e-7);
        assert_eq!(
            [b.context.number(), b.measure.number(), b.unit.number()],
            [9, 10, 5]
        );
    }

    #[test]
    fn absent_or_angular_only_assignments_do_not_inherit_another_context() {
        for assignment in ["", "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#3))"] {
            let src = file(
                &DATA
                    .replace("GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#3,#4))", assignment)
                    .replace("(#10)", "(#999)"),
            );
            let doc = Document::parse(&src, &Limits::default()).unwrap();
            assert!(
                doc.entity(1)
                    .unwrap()
                    .length_uncertainty()
                    .unwrap()
                    .is_none()
            );
            let err = doc.entity(8).unwrap().length_uncertainty().unwrap_err();
            assert_eq!((err.source, err.problem), (9, Problem::Missing(999)));
        }
    }

    #[test]
    fn malformed_and_ambiguous_declarations_are_not_absence() {
        for (old, new, owner) in [
            ("(#3,#4)", "()", 2),
            ("(#3,#4)", "$", 2),
            ("(#3,#4)", "(#4,#10)", 2),
            ("(#3,#4)", "(#4,#4)", 2),
            ("#99),#2", "#99),#7", 7),
            ("#7,'distance'", "#6,'distance'", 4),
            (".MILLI.", ".KILO.", 7),
            ("0.01", "0.", 4),
            ("0.01", "-1.", 4),
            ("0.01", "1.E999", 4),
            ("0.01", "1.E-322", 4),
            ("0.01", "1.,2.", 4),
            ("0.01", "$", 4),
        ] {
            let src = file(&DATA.replace(old, new));
            let doc = Document::parse(&src, &Limits::default()).unwrap();
            let err = doc.entity(1).unwrap().length_uncertainty().unwrap_err();
            assert_eq!(err.source, owner, "{new}");
            if new == "(#4,#10)" || new == "(#4,#4)" {
                assert!(matches!(err.problem, Problem::Ambiguous(_)));
            }
        }
    }
}
