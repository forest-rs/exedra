// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Local inspection before a spline face can participate in a shell.

use super::*;
use exedra_analytic::{
    geometry::NurbsSurface,
    validation::{SplineBoundary, SplineBoundaryError, validate_spline_boundary},
};

/// One spline face in original file units, with a checked natural boundary.
/// Edge and vertex IDs are local to this face.
#[derive(Debug)]
pub struct SplineFace {
    /// Original control net and knots.
    pub surface: NurbsSurface,
    /// Orientation relative to U cross V.
    pub sense: Sense,
    /// The four sides, including any implicit seam and pole.
    pub boundary: SplineBoundary,
    /// Edge geometry in canonical edge order. Roles are STEP `EDGE_CURVE` numbers.
    pub edges: Vec<Edge<u64>>,
    /// Original vertex locations in local index order.
    pub vertices: Vec<[f64; 3]>,
    /// STEP `VERTEX_POINT` numbers in the same order as `vertices`.
    pub vertex_sources: Vec<u64>,
}

/// Why an individual spline face could not be inspected.
#[derive(Debug)]
pub enum SplineFaceError {
    /// Invalid or unsupported STEP records.
    Data(DataError),
    /// Failure of the proposed natural boundary.
    Boundary {
        /// File-local edge number if known, otherwise the face number.
        source: u64,
        /// Native correspondence or incidence failure.
        error: SplineBoundaryError,
    },
}
impl From<DataError> for SplineFaceError {
    fn from(e: DataError) -> Self {
        Self::Data(e)
    }
}
impl core::fmt::Display for SplineFaceError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Data(e) => e.fmt(f),
            Self::Boundary { source, error } => write!(f, "STEP entity #{source}: {error}"),
        }
    }
}
impl core::error::Error for SplineFaceError {}

// A split loop must visit all four corners. Eliminate impossible loops
// before decoding the complete net and edge geometry. A box hit never
// establishes a match: the native check still verifies order and distance.
fn visits_corners(
    support: Entity<'_>,
    chain: Entity<'_>,
    list: crate::Value<'_>,
    tol: f64,
) -> Result<bool> {
    let corners = support.spline_corners()?;
    let mut seen = [false; 4];
    for v in list.children() {
        let item = chain.resolve(v)?;
        let edge = item.follow("ORIENTED_EDGE", 3)?;
        let start = if item.flag("ORIENTED_EDGE", 4)? { 1 } else { 2 };
        let point: [f64; 3] = edge
            .follow("EDGE_CURVE", start)?
            .follow("VERTEX_POINT", 1)?
            .coordinates("CARTESIAN_POINT")?;
        for (hit, corner) in seen.iter_mut().zip(corners) {
            *hit |= (0..3).all(|k| (point[k] - corner[k]).abs() <= tol);
        }
        if seen == [true; 4] {
            return Ok(true);
        }
    }
    Ok(false)
}

impl Entity<'_> {
    /// Inspect a spline-supported `ADVANCED_FACE` in source coordinates.
    /// Supply `policy.max_gap` in file length units. No representation
    /// context, scale conversion or shell is required.
    ///
    /// Checks one loop of at least three edges or one or two closed rims
    /// against the entire clamped knot rectangle. A three-edge loop
    /// requires an exactly collapsed side. Only direct 3D edge geometry is
    /// accepted. Each spline edge uses its full domain. An edge's sense,
    /// oriented use, bound orientation and face orientation are independent.
    /// See [the native check](validate_spline_boundary) for geometric limits.
    ///
    /// # Errors
    /// Reports invalid data, unsupported trims, failed correspondence or
    /// exhausted work. Success establishes no interior or solid validity.
    pub fn spline_face(
        self,
        policy: &BoundaryValidationPolicy,
    ) -> core::result::Result<SplineFace, SplineFaceError> {
        use SplineBoundaryError as Error;
        let support = self.follow("ADVANCED_FACE", 2)?;
        let sense = if self.flag("ADVANCED_FACE", 3)? {
            Sense::Forward
        } else {
            Sense::Reverse
        };
        let bounds = self.arg("ADVANCED_FACE", 1)?;
        if bounds.kind() != Kind::List || !(1..=2).contains(&bounds.children().len()) {
            return Err(self
                .problem(Problem::Expected("one or two spline face bounds"))
                .into());
        }
        let mut reader = Reader {
            unit: 1.,
            remaining: policy.max_coedges,
            spline_work: policy.max_pair_tests,
            ..Reader::default()
        };
        let mut outer = false;
        for v in bounds.children() {
            let bound = self.resolve(v)?;
            if bound.find("FACE_OUTER_BOUND")?.is_some() {
                if outer {
                    return Err(bound.problem(Problem::Ambiguous("outer bound")).into());
                }
                outer = true;
            }
            let (forward, chain) = bound.bound_loop()?;
            let list = reader.edge_list(chain)?;
            let n = list.children().len();
            if n != 1 && !(n >= 3 && bounds.children().len() == 1) {
                return Err(SplineFaceError::Boundary {
                    source: chain.number(),
                    error: Error::Layout,
                });
            }
            if n > 4 {
                if n > policy.max_pair_tests / 4 {
                    return Err(SplineFaceError::Boundary {
                        source: chain.number(),
                        error: Error::Limit,
                    });
                }
                if !visits_corners(support, chain, list, policy.max_gap)? {
                    return Err(SplineFaceError::Boundary {
                        source: chain.number(),
                        error: Error::Layout,
                    });
                }
                reader.parts.edges.reserve_exact(n);
                reader.parts.vertices.reserve_exact(n);
                reader.vertex_sources.reserve_exact(n);
            }
            let mut coedges = Vec::with_capacity(n);
            for v in list.children() {
                let item = chain.resolve(v)?;
                let (co, _, chart, _) = reader.edge_use(item, support, forward)?;
                if !matches!(chart, Chart::Projected) {
                    return Err(item
                        .problem(Problem::Expected("direct spline face edge geometry"))
                        .into());
                }
                coedges.push(co);
            }
            if !forward {
                coedges.reverse();
            }
            reader.parts.loops.push(BoundaryLoop { coedges });
        }
        let surface = support.spline_surface()?;
        let parts = reader.parts;
        let boundary = validate_spline_boundary(
            &surface,
            sense,
            &parts.vertices,
            &parts.edges,
            &parts.loops,
            policy,
        )
        .map_err(|error| {
            let source = match error {
                Error::Edge(id) | Error::Corners(id) | Error::Correspondence(id) => {
                    parts.edges[id.index()].role
                }
                _ => self.number(),
            };
            SplineFaceError::Boundary { source, error }
        })?;
        Ok(SplineFace {
            surface,
            sense,
            boundary,
            vertices: parts.vertices,
            edges: parts.edges,
            vertex_sources: reader.vertex_sources,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Document, Limits, tests::file};
    use exedra_analytic::validation::SplineSide;

    // The first edge in the list is the right side. The top edge has
    // reversed geometry, and the left edge is traversed backwards.
    const DATA: &str = "
#1=CARTESIAN_POINT('',(0.,0.,0.)); #2=CARTESIAN_POINT('',(2.,0.,0.));
#3=CARTESIAN_POINT('',(2.,1.,0.)); #4=CARTESIAN_POINT('',(0.,1.,0.));
#5=CARTESIAN_POINT('',(1.,0.,0.)); #6=CARTESIAN_POINT('',(1.,1.,0.));
#7=B_SPLINE_SURFACE_WITH_KNOTS('',2,1,((#1,#4),(#5,#6),(#2,#3)),.UNSPECIFIED.,
 .F.,.F.,.F.,(3,3),(2,2),(-1.,4.),(2.,6.),.UNSPECIFIED.);
#8=DIRECTION('',(0.,1.,0.)); #9=VECTOR('',#8,1.);
#11=VERTEX_POINT('',#1); #12=VERTEX_POINT('',#2);
#13=VERTEX_POINT('',#3); #14=VERTEX_POINT('',#4);
#21=B_SPLINE_CURVE_WITH_KNOTS('',1,(#1,#2),.UNSPECIFIED.,.F.,.F.,(2,2),(0.,1.),.UNSPECIFIED.);
#22=LINE('',#2,#9);
#23=B_SPLINE_CURVE_WITH_KNOTS('',1,(#4,#3),.UNSPECIFIED.,.F.,.F.,(2,2),(0.,1.),.UNSPECIFIED.);
#24=LINE('',#1,#9);
#31=EDGE_CURVE('',#11,#12,#21,.T.); #32=EDGE_CURVE('',#12,#13,#22,.T.);
#33=EDGE_CURVE('',#13,#14,#23,.F.); #34=EDGE_CURVE('',#11,#14,#24,.T.);
#41=ORIENTED_EDGE('',*,*,#31,.T.); #42=ORIENTED_EDGE('',*,*,#32,.T.);
#43=ORIENTED_EDGE('',*,*,#33,.T.); #44=ORIENTED_EDGE('',*,*,#34,.F.);
#51=EDGE_LOOP('',(#42,#43,#44,#41)); #52=FACE_OUTER_BOUND('',#51,.T.);
#53=ADVANCED_FACE('',(#52),#7,.T.);";
    fn read(data: &str) -> core::result::Result<SplineFace, SplineFaceError> {
        let text = file(data);
        Document::parse(&text, &Limits::default())
            .unwrap()
            .entity(53)
            .unwrap()
            .spline_face(&BoundaryValidationPolicy::default())
    }
    #[test]
    fn source_ids_survive_loop_rotation_and_bound_reversal() {
        for reversed in [false, true] {
            let data = if reversed {
                DATA.replace("#51,.T.", "#51,.F.")
                    .replace("#7,.T.", "#7,.F.")
            } else {
                DATA.into()
            };
            let face = read(&data).unwrap();
            assert_eq!(face.surface.domain(), [[-1., 4.], [2., 6.]]);
            assert_eq!(face.vertex_sources, [12, 13, 14, 11]);
            let sides = face.boundary.sides.map(|side| {
                let SplineSide::Edge(co) = side else {
                    panic!("expected input edge")
                };
                (face.edges[co.edge.index()].role, co.reversed != reversed)
            });
            assert_eq!(sides, [(31, false), (32, false), (33, false), (34, true)]);
        }
    }

    fn split_loop() -> alloc::string::String {
        // Start halfway along the bottom edge. The second piece has
        // reversed geometry, and the knot domain is [-1, 4].
        DATA.replace("#11,#12,#21", "#11,#15,#21")
            .replace("(#1,#2)", "(#1,#5)")
            .replace("(#42,#43,#44,#41)", "(#45,#42,#43,#44,#41)")
            + "
#15=VERTEX_POINT('',#5);
#25=B_SPLINE_CURVE_WITH_KNOTS('',1,(#2,#5),.UNSPECIFIED.,.F.,.F.,(2,2),(0.,1.),.UNSPECIFIED.);
#35=EDGE_CURVE('',#12,#15,#25,.T.);
#45=ORIENTED_EDGE('',*,*,#35,.F.);"
    }

    #[test]
    fn split_side_preserves_original_uses_and_directed_knot_ranges() {
        let data = split_loop();
        let reversed = data
            .replace("#51,.T.", "#51,.F.")
            .replace("#7,.T.", "#7,.F.");
        for (text, ids, cuts) in [
            (&data, [31, 35], [-1., 1.5, 4.]),
            (&reversed, [35, 31], [4., 1.5, -1.]),
        ] {
            let face = read(text).unwrap();
            let SplineSide::Split(parts) = &face.boundary.sides[0] else {
                panic!()
            };
            assert_eq!(parts.len(), 2);
            for (i, part) in parts.iter().enumerate() {
                assert_eq!(face.edges[part.coedge.edge.index()].role, ids[i]);
                assert_eq!(part.coedge.reversed, i == 1);
                assert_eq!(part.parameters, [cuts[i], cuts[i + 1]]);
            }
        }
        // An excursion inside the second piece keeps both ends intact.
        let bowed = data.replace("1,(#2,#5)", "2,(#2,#6,#5)").replace(
            "(2,2),(0.,1.),.UNSPECIFIED.);\n#35",
            "(3,3),(0.,1.),.UNSPECIFIED.);\n#35",
        );
        assert!(matches!(
            read(&bowed),
            Err(SplineFaceError::Boundary {
                source: 35,
                error: SplineBoundaryError::Correspondence(_)
            })
        ));
    }

    #[test]
    fn split_loop_screen_only_rejects_impossible_corner_matches() {
        let moved = split_loop().replace("#11=VERTEX_POINT('',#1)", "#11=VERTEX_POINT('',#99)")
            + "#99=CARTESIAN_POINT('',(8.E-10,8.E-10,0.));";
        // Both coordinates fit the screen but the Euclidean gap is too large.
        assert!(matches!(
            read(&moved),
            Err(SplineFaceError::Boundary {
                source: 53,
                error: SplineBoundaryError::Layout
            })
        ));
        // A missing corner can be detected before following the edge curves.
        let absent = moved
            .replace("8.E-10", "0.25")
            .replace("#12,#15,#25", "#12,#15,#999");
        assert!(matches!(
            read(&absent),
            Err(SplineFaceError::Boundary {
                source: 51,
                error: SplineBoundaryError::Layout
            })
        ));
    }

    #[test]
    fn three_edges_meet_at_a_pole_without_a_synthetic_edge() {
        let data = DATA
            .replace("(#5,#6),(#2,#3)", "(#5,#4),(#2,#4)")
            .replace("#22=LINE('',#2,#9)", "#22=B_SPLINE_CURVE_WITH_KNOTS('',1,(#2,#4),.UNSPECIFIED.,.F.,.F.,(2,2),(0.,1.),.UNSPECIFIED.)")
            .replace("#12,#13,#22", "#12,#14,#22")
            .replace("#42,#43,#44", "#42,#44");
        let reversed = data
            .replace("#51,.T.", "#51,.F.")
            .replace("#7,.T.", "#7,.F.");
        for text in [&data, &reversed] {
            let face = read(text).unwrap();
            assert_eq!(face.edges.len(), 3);
            assert_eq!(face.vertex_sources.len(), 3);
            assert_eq!(face.boundary.sides[2], SplineSide::Pole);
            let roles = face.boundary.sides.map(|side| match side {
                SplineSide::Edge(co) => Some(face.edges[co.edge.index()].role),
                _ => None,
            });
            assert_eq!(roles, [Some(31), Some(32), None, Some(34)]);
        }
        // Coincident endpoints still allow an excursion between them.
        let bowed = data
            .replace("(#5,#4)", "(#5,#6)")
            .replace("(1.,1.,0.)", "(1.E-12,1.,0.)");
        assert!(matches!(
            read(&bowed),
            Err(SplineFaceError::Boundary {
                source: 53,
                error: SplineBoundaryError::Closure,
            })
        ));
    }

    #[test]
    fn disconnected_vertex_ids_are_not_welded_and_a_bent_side_is_not_a_line() {
        let split = DATA.replace(
            "#31=EDGE_CURVE('',#11",
            "#15=VERTEX_POINT('',#1); #31=EDGE_CURVE('',#15",
        );
        assert!(matches!(
            read(&split),
            Err(SplineFaceError::Boundary {
                source: 34,
                error: SplineBoundaryError::Edge(_)
            })
        ));
        let bent = DATA.replace("(1.,0.,0.)", "(1.,0.,0.1)");
        assert!(matches!(
            read(&bent),
            Err(SplineFaceError::Boundary {
                source: 31,
                error: SplineBoundaryError::Correspondence(_)
            })
        ));
        assert!(read(&DATA.replace("#7,.T.", "#7,.F.")).is_err());
        assert!(read(&DATA.replace("#23,.F.", "#23,.T.")).is_err());
    }
}
