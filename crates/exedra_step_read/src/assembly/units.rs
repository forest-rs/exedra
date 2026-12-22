// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use crate::{DataProblem as Problem, Entity, Kind, Value, data::Result};

impl<'a> Entity<'a> {
    pub(crate) fn metres_per_unit(self) -> Result<f64> {
        let mut unit = None;
        for v in self.arg("GLOBAL_UNIT_ASSIGNED_CONTEXT", 0)?.children() {
            let e = self.resolve(v)?;
            if e.find("LENGTH_UNIT")?.is_none() {
                continue;
            }
            if unit.is_some() {
                return Err(self.problem(Problem::Ambiguous("LENGTH_UNIT")));
            }
            unit = Some(e.length_scale()?);
        }
        unit.ok_or_else(|| self.problem(Problem::LengthUnit))
    }

    // Resolve scale without recursive descent or a per-query visited set.
    pub(super) fn length_scale(mut self) -> Result<f64> {
        let mut scale = 1.;
        let mut remaining = 16;
        loop {
            let invalid = || self.problem(Problem::LengthUnit);
            match (self.find("SI_UNIT")?, self.find("CONVERSION_BASED_UNIT")?) {
                (Some(si), None)
                    if si.children().len() == 2 && self.arg("SI_UNIT", 1)?.text() == ".METRE." =>
                {
                    let metres = match self.arg("SI_UNIT", 0)?.text() {
                        "$" => scale,
                        ".MILLI." => scale * 0.001,
                        _ => return Err(invalid()),
                    };
                    return (metres > 0.).then_some(metres).ok_or_else(invalid);
                }
                (None, Some(unit)) if remaining > 0 && unit.children().len() == 2 => {
                    remaining -= 1;
                    if self.arg("CONVERSION_BASED_UNIT", 0)?.kind() != Kind::String {
                        return Err(invalid());
                    }
                    let dims = self.follow("NAMED_UNIT", 0)?;
                    let powers = dims.find("DIMENSIONAL_EXPONENTS")?.ok_or_else(invalid)?;
                    if powers.children().len() != 7
                        || powers.children().enumerate().any(|(i, x)| {
                            x.text().parse::<f64>().ok() != Some(if i == 0 { 1. } else { 0. })
                        })
                    {
                        return Err(dims.problem(Problem::LengthUnit));
                    }
                    let factor = self.follow("CONVERSION_BASED_UNIT", 1)?;
                    let (magnitude, base) = factor.conversion_factor()?;
                    scale *= magnitude;
                    if !scale.is_finite() || scale <= 0. {
                        return Err(factor.problem(Problem::LengthUnit));
                    }
                    self = base;
                }
                _ => return Err(invalid()),
            }
        }
    }

    fn conversion_factor(self) -> Result<(f64, Self)> {
        let invalid = || self.problem(Problem::LengthUnit);
        let fields = match (
            self.find("MEASURE_WITH_UNIT")?,
            self.find("LENGTH_MEASURE_WITH_UNIT")?,
        ) {
            (Some(fields), None) | (None, Some(fields)) if self.components().len() == 1 => fields,
            (Some(fields), Some(length)) if length.children().len() == 0 => fields,
            _ => return Err(invalid()),
        };
        let mut args = fields.children();
        if args.len() != 2 {
            return Err(invalid());
        }
        self.length_measure(args.next().unwrap(), args.next().unwrap())?
            .ok_or_else(invalid)
    }

    // Other quantities can be present in the same uncertainty assignment.
    pub(super) fn length_measure(
        self,
        value: Value<'a>,
        reference: Value<'a>,
    ) -> Result<Option<(f64, Self)>> {
        if value.kind() != Kind::Typed || value.children().len() != 1 {
            return Err(self.problem(Problem::Expected("typed measure")));
        }
        let unit = self.resolve(reference)?;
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
            .unwrap()
            .text()
            .parse::<f64>()
            .map_err(|_| self.problem(Problem::Expected("numeric length")))?;
        Ok(Some((magnitude, unit)))
    }
}

#[cfg(test)]
mod tests {
    use crate::{Document, Limits, tests::file};

    const UNITS: &str = "
#1=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
#2=DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);
#3=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#1);
#4=(CONVERSION_BASED_UNIT('custom',#3) LENGTH_UNIT() NAMED_UNIT(#2));
#5=(LENGTH_MEASURE_WITH_UNIT() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(12.),#4));
#6=(CONVERSION_BASED_UNIT('foot',#5) LENGTH_UNIT() NAMED_UNIT(#2));
#7=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.01),#4,'gap',$);
#8=(GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#7)) GLOBAL_UNIT_ASSIGNED_CONTEXT((#6)) REPRESENTATION_CONTEXT('',''));
#9=SHAPE_REPRESENTATION('',(),#8);";

    #[test]
    fn resolve_each_length_from_its_own_definition() {
        let src = file(UNITS);
        let doc = Document::parse(&src, &Limits::default()).unwrap();
        let scale = doc.entity(8).unwrap().metres_per_unit().unwrap();
        assert!((scale - 0.3048).abs() < 1e-15);
        let gap = doc
            .entity(9)
            .unwrap()
            .length_uncertainty()
            .unwrap()
            .unwrap();
        assert_eq!(gap.unit.number(), 4);
        assert!((gap.metres - 0.000254).abs() < 1e-18);
    }

    #[test]
    fn invalid_definitions_do_not_fall_back_to_the_name() {
        for (from, to, source) in [
            ("25.4", "0.", 3),
            ("25.4", "-25.4", 3),
            ("25.4", "1.E999", 3),
            ("25.4", "1.E308", 3),
            ("25.4", "5.E-324", 1),
            ("LENGTH_MEASURE(25.4)", "PLANE_ANGLE_MEASURE(1.)", 3),
            ("EXPONENTS(1.,0.", "EXPONENTS(1.,1.", 2),
            ("25.4),#1", "25.4),#6", 6),
            ("25.4),#1", "25.4),#99", 3),
            ("'foot',#5", "'foot',#7", 7),
            ("'foot',#5)", "'foot',#5) SI_UNIT($,.METRE.)", 6),
        ] {
            let src = file(&UNITS.replace(from, to));
            let doc = Document::parse(&src, &Limits::default()).unwrap();
            let err = doc.entity(8).unwrap().metres_per_unit().unwrap_err();
            assert_eq!(err.source, source, "{to}");
        }
    }
}
