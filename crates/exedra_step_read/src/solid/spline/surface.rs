// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Tensor-product control nets, independently of face bounds and placements.

use super::{Entity, Kind, Problem, Result, Value, Vec, is_knot_type};
use exedra_analytic::geometry::NurbsSurface;

const BASE: &str = "B_SPLINE_SURFACE";
const KNOTS: &str = "B_SPLINE_SURFACE_WITH_KNOTS";
const RATIONAL: &str = "RATIONAL_B_SPLINE_SURFACE";

impl Entity<'_> {
    /// Read a polynomial or rational tensor-product B-spline with explicit knots.
    ///
    /// The returned net retains file coordinates and knot units. The outer
    /// list runs along U, each inner row along V. No topology is required.
    /// The form and closure flags are descriptive. They do not establish
    /// that the surface is regular, periodic or bounded by any particular loop.
    ///
    /// # Errors
    /// Reports invalid components, unresolved control references, ragged
    /// points or weights, malformed knot runs or unrepresentable numbers.
    pub fn spline_surface(self) -> Result<NurbsSurface> {
        self.read_spline_surface(1., None)
    }

    pub(in crate::solid) fn is_spline_surface(self) -> Result<bool> {
        Ok(self.find(KNOTS)?.is_some())
    }

    pub(in crate::solid) fn read_spline_surface(
        self,
        unit: f64,
        work: Option<&mut usize>,
    ) -> Result<NurbsSurface> {
        let invalid = |why| self.problem(Problem::Expected(why));
        let knots = self.find(KNOTS)?.ok_or_else(|| invalid(KNOTS))?;
        let (base, start, k, weights) = if self.components().len() == 1 {
            if knots.children().len() != 13 || self.arg(KNOTS, 0)?.kind() != Kind::String {
                return Err(invalid("named B-spline surface with explicit knots"));
            }
            (KNOTS, 1, 8, None)
        } else {
            let weights = self.find(RATIONAL)?;
            if self.components().len() != 6 + usize::from(weights.is_some())
                || knots.children().len() != 5
                || self.find(BASE)?.is_none_or(|v| v.children().len() != 7)
                || self
                    .find("REPRESENTATION_ITEM")?
                    .is_none_or(|v| v.children().len() != 1)
                || self.arg("REPRESENTATION_ITEM", 0)?.kind() != Kind::String
                || weights.is_some_and(|v| v.children().len() != 1)
            {
                return Err(invalid("complete B-spline surface components"));
            }
            for name in [
                "BOUNDED_SURFACE",
                "SURFACE",
                "GEOMETRIC_REPRESENTATION_ITEM",
            ] {
                if self.find(name)?.is_none_or(|v| v.children().len() != 0) {
                    return Err(invalid(name));
                }
            }
            (BASE, 0, 0, weights.map(|v| v.children().next().unwrap()))
        };
        let orders = [
            self.spline_order(self.arg(base, start)?)?,
            self.spline_order(self.arg(base, start + 1)?)?,
        ];
        if !matches!(
            self.arg(base, start + 3)?.text(),
            ".UNSPECIFIED."
                | ".PLANE_SURF."
                | ".CYLINDRICAL_SURF."
                | ".CONICAL_SURF."
                | ".SPHERICAL_SURF."
                | ".TOROIDAL_SURF."
                | ".SURF_OF_REVOLUTION."
                | ".RULED_SURF."
                | ".GENERALISED_CONE."
                | ".QUADRIC_SURF."
                | ".SURF_OF_LINEAR_EXTRUSION."
        ) || !is_knot_type(self.arg(KNOTS, k + 4)?)
        {
            return Err(invalid("surface form and knot type"));
        }
        for i in 4..=6 {
            if !matches!(self.arg(base, start + i)?.text(), ".T." | ".F." | ".U.") {
                return Err(invalid("logical surface flags"));
            }
        }
        // Check all row lengths before reserving the product. A broad
        // first row followed by many empty rows must not amplify memory.
        let grid = self.arg(base, start + 2)?;
        let dims = self.grid_size(grid)?;
        if dims[0] < orders[0] as usize || dims[1] < orders[1] as usize {
            return Err(invalid("enough controls for both spline orders"));
        }
        if let Some(w) = weights
            && self.grid_size(w)? != dims
        {
            return Err(invalid("weight net matching the control net"));
        }
        let axis = |i: usize| {
            self.expanded_knots(
                self.arg(KNOTS, k + i)?,
                self.arg(KNOTS, k + i + 2)?,
                dims[i],
                orders[i],
            )
        };
        let count = dims[0]
            .checked_mul(dims[1])
            .ok_or_else(|| invalid("bounded control net"))?;
        if let Some(work) = work {
            for order in orders {
                super::charge(self, work, count, order)?;
            }
        }
        let knots = [axis(0)?, axis(1)?];
        let mut points = Vec::with_capacity(count);
        for row in grid.children() {
            for reference in row.children() {
                points.push(
                    self.resolve(reference)?
                        .coordinates("CARTESIAN_POINT")?
                        .map(|x| x * unit),
                );
            }
        }
        let weights = if let Some(values) = weights {
            let mut net = Vec::with_capacity(count);
            for row in values.children() {
                for w in row.children() {
                    net.push(self.spline_number(w)?);
                }
            }
            Some(net)
        } else {
            None
        };
        NurbsSurface::new(orders, knots, points, weights).map_err(|_| {
            invalid("representable spline surface with positive weights and nonempty domains")
        })
    }

    // Only a clamped rectangle can pass the natural boundary check.
    // Read its four extreme controls without expanding knots or weights.
    pub(in crate::solid) fn spline_corners(self) -> Result<[[f64; 3]; 4]> {
        let grid = if self.components().len() == 1 {
            self.arg(KNOTS, 3)?
        } else {
            self.arg(BASE, 2)?
        };
        let [rows, columns] = self.grid_size(grid)?;
        let corner = |i, j| {
            let reference = grid
                .children()
                .nth(i)
                .and_then(|row| row.children().nth(j))
                .ok_or_else(|| self.problem(Problem::Expected("spline corner")))?;
            self.resolve(reference)?.coordinates("CARTESIAN_POINT")
        };
        Ok([
            corner(0, 0)?,
            corner(0, columns - 1)?,
            corner(rows - 1, 0)?,
            corner(rows - 1, columns - 1)?,
        ])
    }

    fn grid_size(self, grid: Value<'_>) -> Result<[usize; 2]> {
        self.spline_list(grid)?;
        let rows = grid.children().len();
        let columns = grid.children().next().map_or(0, |v| v.children().len());
        if columns == 0
            || grid
                .children()
                .any(|row| row.kind() != Kind::List || row.children().len() != columns)
        {
            return Err(self.problem(Problem::Expected("nonempty rectangular spline grid")));
        }
        Ok([rows, columns])
    }
}

#[cfg(test)]
mod tests {
    use crate::{Document, Limits, tests::file};

    const DATA: &str = "
#1=CARTESIAN_POINT('',(0.,0.,0.)); #2=CARTESIAN_POINT('',(0.,2.,0.));
#3=CARTESIAN_POINT('',(1.,0.,0.)); #4=CARTESIAN_POINT('',(1.,2.,1.));
#5=CARTESIAN_POINT('',(2.,0.,0.)); #6=CARTESIAN_POINT('',(2.,2.,0.));
#7=B_SPLINE_SURFACE_WITH_KNOTS('',2,1,((#1,#2),(#3,#4),(#5,#6)),.UNSPECIFIED.,
    .F.,.F.,.U.,(3,3),(2,2),(-1.,1.),(1.,3.),.UNSPECIFIED.);
#8=(BOUNDED_SURFACE()
    B_SPLINE_SURFACE(2,1,((#1,#2),(#3,#4),(#5,#6)),.UNSPECIFIED.,.F.,.F.,.U.)
    B_SPLINE_SURFACE_WITH_KNOTS((3,3),(2,2),(-1.,1.),(1.,3.),.UNSPECIFIED.)
    GEOMETRIC_REPRESENTATION_ITEM()
    RATIONAL_B_SPLINE_SURFACE(((1.,1.),(2.,2.),(1.,1.)))
    REPRESENTATION_ITEM('') SURFACE());";

    #[test]
    fn preserve_parameter_units_control_order_and_weights() {
        let src = file(DATA);
        let doc = Document::parse(&src, &Limits::default()).unwrap();
        let a = doc.entity(7).unwrap().spline_surface().unwrap();
        let b = doc.entity(8).unwrap().spline_surface().unwrap();
        assert_eq!(a.domain(), [[-1., 1.], [1., 3.]]);
        assert_eq!(a.orders(), [3, 2]);
        assert_eq!(a.dimensions(), [3, 2]);
        assert_eq!(a.knots(), b.knots());
        assert_eq!(a.points(), b.points());
        assert_eq!(a.points()[3], [1., 2., 1.]);
        assert_eq!(a.weights(), None);
        assert_eq!(b.weights().unwrap(), [1., 1., 2., 2., 1., 1.]);
        assert_eq!(a.evaluate([0., 3.]), Some([1., 2., 0.5]));
        assert_eq!(b.evaluate([0., 3.]), Some([1., 2., 2. / 3.]));
    }

    #[test]
    fn reject_malformed_grids_before_using_their_dimensions() {
        for (old, new, source) in [
            ("(#3,#4)", "(#3)", 8),
            ("(#3,#4)", "(#3,#99)", 8),
            ("(2.,2.),(1.,1.)", "(2.),(1.,1.)", 8),
            ("(2.,2.),(1.,1.)", "(2.,-1.),(1.,1.)", 8),
            ("(1.,2.,1.)", "(1.,2.)", 4),
            ("(3,3)", "(4294967295,3)", 8),
            ("(1.,3.)", "(1.,1.)", 8),
            ("RATIONAL_B_SPLINE_SURFACE", "OTHER_COMPONENT", 8),
            (".F.,.F.,.U.", ".F.,.F.,$", 8),
        ] {
            let src = file(&DATA.replace(old, new));
            let doc = Document::parse(&src, &Limits::default()).unwrap();
            let error = doc.entity(8).unwrap().spline_surface().unwrap_err();
            assert_eq!(error.source, source, "{new}");
        }
    }
}
