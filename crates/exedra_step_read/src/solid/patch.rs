// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Local inspection before a spline face can participate in a shell.

use super::*;
use exedra_analytic::{
    geometry::NurbsSurface,
    validation::{SplineBoundary, validate_spline_boundary},
};

/// One spline face in original file units, with a checked spline boundary.
/// Edge and vertex IDs are local to this face.
#[derive(Debug)]
pub struct SplineFace {
    /// Clamped patch in the original knot coordinates. For the uncut
    /// control net, call [`Entity::spline_surface`] on the supporting surface.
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
    /// Failure of the proposed rectangular boundary.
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

mod window;

impl Reader {
    fn spline_patch(
        &mut self,
        source: Entity<'_>,
        support: Entity<'_>,
    ) -> core::result::Result<NurbsSurface, SplineFaceError> {
        use SplineBoundaryError as Error;
        let bounds = source.arg("ADVANCED_FACE", 1)?;
        if bounds.kind() != Kind::List
            || bounds.children().len() == 0
            || bounds.children().len() > self.remaining
        {
            return Err(source
                .problem(Problem::Expected(
                    "spline face bounds within the coedge budget",
                ))
                .into());
        }
        let start = self.parts.loops.len();
        let mut outer = None;
        let revolution = support.find("SURFACE_OF_REVOLUTION")?.is_some();
        let mut patch = None;
        for v in bounds.children() {
            let bound = source.resolve(v)?;
            if bound.find("FACE_OUTER_BOUND")?.is_some()
                && outer.replace(self.parts.loops.len()).is_some()
            {
                return Err(bound.problem(Problem::Ambiguous("outer bound")).into());
            }
            let (forward, chain) = bound.bound_loop()?;
            let list = self.edge_list(chain)?;
            let n = list.children().len();
            if n == 2 && bounds.children().len() == 1 {
                return Err(SplineFaceError::Boundary {
                    source: chain.number(),
                    error: Error::Layout,
                });
            }
            if !revolution && n >= 4 && bounds.children().len() == 1 {
                if n > self.spline_work / 4 {
                    return Err(SplineFaceError::Boundary {
                        source: chain.number(),
                        error: Error::Limit,
                    });
                }
                patch = Some(window::propose(self, support, chain, list)?);
                if self.parts.loops.is_empty() {
                    self.parts.edges.reserve_exact(n);
                    self.parts.vertices.reserve_exact(n);
                    self.vertex_sources.reserve_exact(n);
                }
            }
            let mut coedges = Vec::with_capacity(n);
            for v in list.children() {
                let item = chain.resolve(v)?;
                let (co, _, chart, _) = self.edge_use(item, support, forward)?;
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
            self.loop_sources.push(source.number());
            self.parts.loops.push(BoundaryLoop { coedges });
        }
        // STEP lists bounds as a set. The kernel takes the exterior first.
        // Keep the original order of two single-edge rims on a closed strip.
        if bounds.children().len() > 1
            && self.parts.loops[start..]
                .iter()
                .any(|l| l.coedges.len() != 1)
        {
            let first = outer
                .ok_or_else(|| source.problem(Problem::Expected("explicit outer spline bound")))?;
            self.parts.loops[start..=first].rotate_right(1);
        }
        match patch {
            Some(net) => Ok(net),
            None if revolution => Ok(support.revolution(self.unit, &mut self.spline_work)?),
            None => Ok(support.read_spline_surface(self.unit, Some(&mut self.spline_work))?),
        }
    }

    pub(super) fn spline_solid_face(
        &mut self,
        source: Entity<'_>,
        support: Entity<'_>,
        sense: Sense,
    ) -> Result<()> {
        let start = self.parts.loops.len();
        let net = self.spline_patch(source, support).map_err(|e| match e {
            SplineFaceError::Data(e) => e,
            SplineFaceError::Boundary { source, error } => DataError {
                source,
                problem: Problem::Expected(match error {
                    SplineBoundaryError::Limit => "spline work within budget",
                    _ => "rectangular spline boundary",
                }),
            },
        })?;
        let loops = (start..self.parts.loops.len())
            .map(|i| index(source, i).map(LoopId))
            .collect::<Result<Vec<_>>>()?;
        let interval = |[lo, hi]: [f64; 2]| {
            ParameterRange::new(lo, hi)
                .map_err(|_| support.problem(Problem::Expected("finite spline domain")))
        };
        let [u, v] = net.domain();
        let domain = ParameterDomain {
            u: interval(u)?,
            v: interval(v)?,
        };
        self.parts.faces.push(Face {
            surface: Surface::spline(net),
            domain,
            sense,
            loops,
            role: source.number(),
        });
        Ok(())
    }
}

impl Entity<'_> {
    /// Inspect a spline-supported `ADVANCED_FACE` in source coordinates.
    /// A full `SURFACE_OF_REVOLUTION` of a spline profile is represented
    /// by a rational surface with the profile along V. Its U coordinate
    /// is proportional to angle only at the quarter-turn knots.
    /// Supply `policy.max_gap` in file length units. No representation
    /// context, scale conversion or shell is required.
    ///
    /// Checks one loop of at least three edges or one or two closed rims
    /// against a clamped rectangle or strip. With four or more edges the reader
    /// can restrict an extended support to an interior rectangle. It projects
    /// nearby loop vertices from the four corners, then checks each side
    /// against the full edge geometry. Ambiguous or distant corners can
    /// prevent recovery. When a rectangle does not fit, the original support
    /// can still admit a strip with transverse cuts. Its directed paths
    /// reference the original edges. For projected interior loops and holes
    /// use [solid reconstruction](Self::boundary) instead.
    ///
    /// A three-edge loop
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
        let mut reader = Reader {
            unit: 1.,
            max_gap: policy.max_gap,
            remaining: policy.max_coedges,
            spline_work: policy.max_pair_tests,
            ..Reader::default()
        };
        let surface = reader.spline_patch(self, support)?;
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

    #[test]
    fn spline_hole_listed_first_retains_the_closed_source_edge() {
        use exedra_analytic::validation::{TrimProof, TrimValidation};
        let data = DATA.replace("(#52),#7", "(#69,#52),#7")
            + "
#60=CARTESIAN_POINT('',(1.,0.5,0.)); #61=CARTESIAN_POINT('',(1.25,0.5,0.));
#62=DIRECTION('',(0.,0.,1.)); #63=DIRECTION('',(1.,0.,0.));
#64=AXIS2_PLACEMENT_3D('',#60,#62,#63); #65=CIRCLE('',#64,0.25);
#66=VERTEX_POINT('',#61); #67=EDGE_CURVE('',#66,#66,#65,.T.);
#68=ORIENTED_EDGE('',*,*,#67,.F.); #69=FACE_BOUND('',#70,.T.);
#70=EDGE_LOOP('',(#68));";
        let text = file(&data);
        let doc = Document::parse(&text, &Limits::default()).unwrap();
        let policy = BoundaryValidationPolicy {
            max_gap: 0.001,
            ..Default::default()
        };
        let mut reader = Reader {
            unit: 1.,
            max_gap: policy.max_gap,
            remaining: policy.max_coedges,
            spline_work: policy.max_pair_tests,
            ..Reader::default()
        };
        reader.face(doc.entity(53).unwrap()).unwrap();
        let body = Body::try_from_parts(
            reader.parts,
            &ValidationPolicy {
                max_gap: policy.max_gap,
            },
        )
        .unwrap();
        assert_eq!(body.loops()[0].coedges.len(), 4);
        let hole = &body.loops()[1].coedges;
        assert_eq!(hole.len(), 1);
        assert_eq!(body.edges()[hole[0].edge.index()].role, 67);
        assert!(hole[0].reversed);
        let report = body.inspect_boundary(&policy).unwrap();
        assert_eq!(
            report.face_trims,
            [Some(TrimValidation::Certified(TrimProof::Polygon))]
        );
        assert!(report.pair_test_bound > 64);
        assert!(matches!(
            body.inspect_boundary(&BoundaryValidationPolicy {
                max_pair_tests: 64,
                ..policy
            }),
            Err(BoundaryValidationError::WorkLimit { .. })
        ));
        let mesh = body
            .realize(
                exedra_math::Placement3::IDENTITY,
                &exedra_analytic::realize::RealizationPolicy {
                    geometry_gap: policy.max_gap,
                    ..Default::default()
                },
            )
            .unwrap();
        assert_eq!(mesh.mesh.boundary_loops().unwrap().len(), 2);
        assert!(mesh.report.within_tolerance());
    }

    // A bowed patch and its flat back use the same four edges.
    fn shell() -> alloc::string::String {
        let data = DATA
            .replace(
                "2,1,((#1,#4),(#5,#6),(#2,#3))",
                "2,2,((#1,#61,#4),(#5,#62,#6),(#2,#63,#3))",
            )
            .replace("(3,3),(2,2)", "(3,3),(3,3)")
            + "
#61=CARTESIAN_POINT('',(0.,0.5,0.)); #62=CARTESIAN_POINT('',(1.,0.5,1.));
#63=CARTESIAN_POINT('',(2.,0.5,0.));
#64=DIRECTION('',(0.,0.,1.)); #65=DIRECTION('',(1.,0.,0.));
#66=AXIS2_PLACEMENT_3D('',#1,#64,#65); #67=PLANE('',#66);
#68=FACE_OUTER_BOUND('',#51,.F.); #69=ADVANCED_FACE('',(#68),#67,.F.);
#70=CLOSED_SHELL('',(#53,#69)); #71=MANIFOLD_SOLID_BREP('',#70);
#72=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
#73=(GLOBAL_UNIT_ASSIGNED_CONTEXT((#72)) REPRESENTATION_CONTEXT('',''));
#74=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#71),#73);";
        file(&data)
    }

    #[test]
    fn solid_scales_only_coordinates_and_shares_edges_in_either_face_order() {
        use exedra_analytic::validation::{TrimProof, TrimValidation};
        for text in [shell(), shell().replace("#53,#69", "#69,#53")] {
            let doc = Document::parse(&text, &Limits::default()).unwrap();
            let rep = doc.entity(74).unwrap();
            let policy = BoundaryValidationPolicy::default();
            let b = rep.boundary(71, &policy).unwrap();
            assert_eq!(b.body.edges().len(), 4);
            assert_eq!(b.body.vertices().len(), 4);
            assert_eq!(b.body.trims().len(), 1);
            assert_eq!(b.report.coedges, 8);
            assert!(b.report.all_trims_checked());
            let i = b.body.faces().iter().position(|f| f.role == 53).unwrap();
            assert_eq!(
                b.report.face_trims[i],
                TrimValidation::Certified(TrimProof::SplineRectangle)
            );
            let Surface::Spline(net) = &b.body.faces()[i].surface else {
                panic!()
            };
            assert_eq!(net.domain(), [[-1., 4.], [2., 6.]]);
            assert_eq!(net.points()[4], [0.001, 0.0005, 0.001]);
            assert!(b.body.mass_properties(&policy).is_err());
            let mesh = b
                .body
                .realize(
                    exedra_math::Placement3::IDENTITY,
                    &exedra_analytic::realize::RealizationPolicy {
                        tolerance: 1e-5,
                        ..Default::default()
                    },
                )
                .unwrap();
            assert!(mesh.report.within_tolerance(), "{:?}", mesh.report);
            assert!(mesh.mesh.boundary_loops().unwrap().is_empty());
            assert_eq!(mesh.edge_chains.len(), 4);
            for source in [53, 69] {
                assert!(
                    mesh.mesh_faces
                        .iter()
                        .any(|&(_, id)| b.body.faces()[id.index()].role == source)
                );
            }
        }
    }

    // A cubic-by-quadratic cap with height 3u(1-u)(v-u/4)(1-v)
    // in normalized coordinates. The oblique zero set is shared by
    // the cap and its flat back. The surface continues below the edge.
    #[test]
    fn transverse_cut_preserves_a_closed_shell_and_the_original_net() {
        use exedra_analytic::validation::{TrimProof, TrimValidation};
        let text = shell()
            .replace("(2.,0.,0.)", "(2.,0.25,0.)")
            .replace(
                "2,2,((#1,#61,#4),(#5,#62,#6),(#2,#63,#3))",
                "3,2,((#1,#61,#4),(#81,#82,#83),(#84,#85,#86),(#87,#63,#3))",
            )
            .replace("(3,3),(3,3)", "(4,4),(3,3)")
            .replace(
                "#7=B_SPLINE",
                "
#81=CARTESIAN_POINT('',(0.6666666666666666,0.,0.));
#82=CARTESIAN_POINT('',(0.6666666666666666,0.5,0.5));
#83=CARTESIAN_POINT('',(0.6666666666666666,1.,0.));
#84=CARTESIAN_POINT('',(1.3333333333333333,0.,-0.25));
#85=CARTESIAN_POINT('',(1.3333333333333333,0.5,0.375));
#86=CARTESIAN_POINT('',(1.3333333333333333,1.,0.));
#87=CARTESIAN_POINT('',(2.,0.,0.));
#7=B_SPLINE",
            );
        for text in [
            text.clone(),
            text.replace("#51,.T.", "#51,.X.")
                .replace("#51,.F.", "#51,.T.")
                .replace("#51,.X.", "#51,.F.")
                .replace("#7,.T.", "#7,.F.")
                .replace("#67,.F.", "#67,.T."),
        ] {
            let doc = Document::parse(&text, &Limits::default()).unwrap();
            let policy = BoundaryValidationPolicy::default();
            let face = doc.entity(53).unwrap().spline_face(&policy).unwrap();
            assert_eq!(face.surface.domain(), [[-1., 4.], [2., 6.]]);
            let SplineSide::Graph(cut) = &face.boundary.sides[0] else {
                panic!()
            };
            assert_eq!(face.edges[cut[0].coedge.edge.index()].role, 31);
            assert_eq!(cut[0].samples.len(), 2);
            let b = doc.entity(74).unwrap().boundary(71, &policy).unwrap();
            assert_eq!(
                b.report.face_trims[0],
                TrimValidation::Certified(TrimProof::SplineStrip)
            );
            let mesh = b
                .body
                .realize(
                    exedra_math::Placement3::IDENTITY,
                    &exedra_analytic::realize::RealizationPolicy {
                        tolerance: 1e-5,
                        ..Default::default()
                    },
                )
                .unwrap();
            assert!(mesh.report.within_tolerance(), "{:?}", mesh.report);
            assert!(mesh.mesh.boundary_loops().unwrap().is_empty());
            assert_eq!(mesh.edge_chains.len(), 4);
        }
    }

    #[test]
    fn extended_bowed_patch_keeps_its_shared_edges_in_metres() {
        // Continue the quadratic in U beyond both ends of the flat back.
        let text = shell()
            .replace(
                "#7=B_SPLINE",
                "
#81=CARTESIAN_POINT('',(-1.,0.,0.)); #82=CARTESIAN_POINT('',(-1.,1.,0.));
#83=CARTESIAN_POINT('',(3.,0.,0.)); #84=CARTESIAN_POINT('',(3.,1.,0.));
#7=B_SPLINE",
            )
            .replace("#1,#61,#4", "#81,#61,#82")
            .replace("#2,#63,#3", "#83,#63,#84")
            .replace("(0.,0.5,0.)", "(-1.,0.5,-1.5)")
            .replace("(1.,0.5,1.)", "(1.,0.5,2.5)")
            .replace("(2.,0.5,0.)", "(3.,0.5,-1.5)");
        let doc = Document::parse(&text, &Limits::default()).unwrap();
        let b = doc
            .entity(74)
            .unwrap()
            .boundary(71, &BoundaryValidationPolicy::default())
            .unwrap();
        assert!(b.report.all_trims_checked());
        assert_eq!(b.body.edges().len(), 4);
        let Surface::Spline(net) = &b.body.faces()[0].surface else {
            panic!()
        };
        let [u, v] = net.domain();
        assert!((u[0] - 0.25).abs() < 1e-14 && (u[1] - 2.75).abs() < 1e-14);
        assert_eq!(v, [2., 6.]);
        assert!((net.points()[4][2] - 0.001).abs() < 1e-17);
        let realized = b
            .body
            .realize(
                exedra_math::Placement3::IDENTITY,
                &exedra_analytic::realize::RealizationPolicy {
                    tolerance: 1e-5,
                    ..Default::default()
                },
            )
            .unwrap();
        assert!(realized.report.within_tolerance());
        assert!(realized.mesh.boundary_loops().unwrap().is_empty());
        assert_eq!(realized.edge_chains.len(), 4);
    }

    #[test]
    fn spline_body_refusals_keep_source_ids() {
        let text = shell();
        let doc = Document::parse(&text, &Limits::default()).unwrap();
        let no_work = BoundaryValidationPolicy {
            max_source_work: 0,
            ..Default::default()
        };
        assert!(matches!(
            doc.entity(74).unwrap().boundary(71, &no_work),
            Err(SolidError::Geometry {
                source: 53,
                error: BodyError::SourceBudget {
                    resource: "source proof work",
                    maximum: 0,
                    ..
                },
            })
        ));
        let text = shell().replace("#7,.T.", "#7,.F.");
        let doc = Document::parse(&text, &Limits::default()).unwrap();
        assert!(matches!(
            doc.entity(74)
                .unwrap()
                .boundary(71, &BoundaryValidationPolicy::default()),
            Err(SolidError::Geometry {
                source: 31..=34 | 53,
                error: BodyError::SplineBoundary { .. }
            })
        ));
        let text = shell();
        let doc = Document::parse(&text, &Limits::default()).unwrap();
        assert!(matches!(
            doc.entity(74).unwrap().boundary(
                71,
                &BoundaryValidationPolicy {
                    max_pair_tests: 128,
                    ..Default::default()
                }
            ),
            Err(SolidError::Data(DataError { source: 7, .. }))
        ));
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

    fn extended(data: &str) -> alloc::string::String {
        data.replace(
            "((#1,#4),(#5,#6),(#2,#3))",
            "((#81,#82),(#83,#84),(#85,#86))",
        ) + "
#81=CARTESIAN_POINT('',(-1.,-0.5,0.)); #82=CARTESIAN_POINT('',(-1.,1.5,0.));
#83=CARTESIAN_POINT('',(1.,-0.5,0.)); #84=CARTESIAN_POINT('',(1.,1.5,0.));
#85=CARTESIAN_POINT('',(3.,-0.5,0.)); #86=CARTESIAN_POINT('',(3.,1.5,0.));"
    }

    #[test]
    fn restriction_preserves_source_parameters_and_split_orientation() {
        let text = file(&extended(DATA));
        let doc = Document::parse(&text, &Limits::default()).unwrap();
        let source = doc.entity(7).unwrap().spline_surface().unwrap();
        assert_eq!(source.domain(), [[-1., 4.], [2., 6.]]);
        let face = doc.entity(53).unwrap();
        let domain = face
            .spline_face(&BoundaryValidationPolicy::default())
            .unwrap()
            .surface
            .domain();
        assert!((domain[0][0] - 0.25).abs() < 1e-14);
        assert!((domain[0][1] - 2.75).abs() < 1e-14);
        assert_eq!(domain[1], [3., 5.]);
        assert!(matches!(
            face.spline_face(&BoundaryValidationPolicy {
                max_pair_tests: 128,
                ..Default::default()
            }),
            Err(SplineFaceError::Data(DataError { source: 7, .. }))
        ));
        let reversed = extended(&split_loop())
            .replace("#51,.T.", "#51,.F.")
            .replace("#7,.T.", "#7,.F.");
        let cut = read(&reversed).unwrap();
        assert_eq!(cut.surface.domain(), domain);
        assert_eq!(cut.vertex_sources, [12, 15, 13, 14, 11]);
        let SplineSide::Split(parts) = &cut.boundary.sides[0] else {
            panic!()
        };
        assert_eq!(parts.len(), 2);
        assert_eq!(cut.edges[parts[0].coedge.edge.index()].role, 35);
        assert_eq!(parts[0].parameters[0], domain[0][1]);
        assert!((parts[0].parameters[1] - 1.5).abs() < 1e-14);
        assert_eq!(parts[1].parameters, [parts[0].parameters[1], domain[0][0]]);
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
        for data in [&bowed, &extended(&bowed)] {
            assert!(matches!(
                read(data),
                Err(SplineFaceError::Boundary {
                    source: 35,
                    error: SplineBoundaryError::Correspondence(_)
                })
            ));
        }
    }

    #[test]
    fn cut_can_leave_a_natural_side_part_way_along_a_split_loop() {
        let data = split_loop()
            .replace("(2.,0.,0.)", "(2.,0.25,0.)")
            .replace("(#2,#3))", "(#99,#3))")
            + "#99=CARTESIAN_POINT('',(2.,0.,0.));";
        let face = read(&data).unwrap();
        let SplineSide::Graph(traces) = &face.boundary.sides[0] else {
            panic!()
        };
        assert_eq!(traces.len(), 2);
        let [first, second] = [&traces[0], &traces[1]];
        assert_eq!(face.edges[first.coedge.edge.index()].role, 31);
        assert_eq!(face.edges[second.coedge.edge.index()].role, 35);
        assert!(second.coedge.reversed);
        assert_eq!(first.samples.last().unwrap().uv, second.samples[0].uv);
        assert_eq!(second.samples.last().unwrap().uv, [4., 3.]);
        let SplineSide::Split(rail) = &face.boundary.sides[1] else {
            panic!()
        };
        assert_eq!(rail.len(), 1);
        assert_eq!(rail[0].parameters, [3., 6.]);
    }

    #[test]
    fn ambiguous_rail_junctions_and_missing_edge_sources_are_refused() {
        let moved = split_loop().replace("#11=VERTEX_POINT('',#1)", "#11=VERTEX_POINT('',#99)")
            + "#99=CARTESIAN_POINT('',(8.E-10,8.E-10,0.));";
        // Both adjacent sides fit, but the Euclidean corner gap is too large.
        assert!(matches!(
            read(&moved),
            Err(SplineFaceError::Boundary {
                source: 53,
                error: SplineBoundaryError::Layout
            })
        ));
        // A missing corner can indicate a cut. Read the edge before deciding.
        let absent = moved
            .replace("8.E-10", "0.25")
            .replace("#12,#15,#25", "#12,#15,#999");
        assert!(matches!(
            read(&absent),
            Err(SplineFaceError::Data(DataError {
                source: 35,
                problem: Problem::Missing(999)
            }))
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
