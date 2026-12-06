use super::{
    AngleDrive, Endpoints, FreedomReport, MateReport, SolveOptions, Solver, initial_placements,
};
use crate::geometry::{cross, norm, unit};
use crate::spin::{AngleChart, Geometry, registered_direction};
use crate::{
    BodyId, InconclusiveReason, MateId, MixedAssembly, Placements, ReferenceId, ValidationError,
};
use std::error::Error;
use std::f64::consts::PI;
use std::fmt;

/// The two hard mates and body-local directions that define zero spin.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, module = "assur"))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShaftSpinSpec {
    pub concentric_mate: MateId,
    pub shoulder_mate: MateId,
    /// A direction on the grounded bore body.
    pub bore_direction: [f64; 3],
    /// A direction on the free shaft body.
    pub shaft_direction: [f64; 3],
}

/// Accepted shaft pose, hard-mate measurements and active equality freedom.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, get_all, module = "assur"))]
#[derive(Clone, Debug, PartialEq)]
pub struct ShaftSpinReport {
    pub placements: Placements,
    /// Measurements in ascending authored mate ID order.
    pub mates: Vec<MateReport>,
    pub freedom: FreedomReport,
    /// Measured principal angle about the grounded bore, in radians.
    pub phase: f64,
    /// Active principal target in radians, if the drive is engaged.
    pub target: Option<f64>,
    /// Measured angle minus target in the accepted step's local chart, in radians.
    pub angular_error: Option<f64>,
}

/// Why a well-formed drive request did not advance the session.
#[cfg_attr(feature = "python", pyo3::pyclass(eq, frozen, module = "assur"))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ShaftSpinRejection {
    BranchAmbiguity,
    IterationLimit,
    Stalled,
}

/// Invalid input or a rejected drive. Every error leaves an existing session intact.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ShaftSpinError {
    InvalidAssembly(ValidationError),
    MissingMate {
        mate: MateId,
    },
    ExpectedConcentricMate {
        mate: MateId,
    },
    ExpectedShoulderMate {
        mate: MateId,
    },
    UnsupportedBodyCount {
        count: usize,
    },
    UnsupportedMateCount {
        count: usize,
    },
    InvalidGrounding {
        bodies: [BodyId; 2],
    },
    InvalidMateTopology {
        mate: MateId,
        bodies: [BodyId; 2],
    },
    NonparallelShoulder {
        bore: ReferenceId,
        plane: ReferenceId,
    },
    InvalidRegistration {
        body: BodyId,
        reference: ReferenceId,
    },
    UnsatisfiedStart {
        mate: MateId,
    },
    IrregularStart {
        rank: usize,
    },
    InvalidTarget,
    Rejected(ShaftSpinRejection),
}

impl fmt::Display for ShaftSpinError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::InvalidAssembly(error) => error.fmt(formatter),
            Self::MissingMate { mate } => write!(formatter, "missing spin session mate {mate}"),
            Self::ExpectedConcentricMate { mate } => {
                write!(formatter, "mate {mate} must be concentric")
            }
            Self::ExpectedShoulderMate { mate } => {
                write!(formatter, "mate {mate} must be point-to-plane")
            }
            Self::UnsupportedBodyCount { count } => {
                write!(formatter, "spin session requires two bodies, found {count}")
            }
            Self::UnsupportedMateCount { count } => write!(
                formatter,
                "spin session requires two hard mates, found {count}"
            ),
            Self::InvalidGrounding { bodies: [a, b] } => write!(
                formatter,
                "exactly one of bodies {a} and {b} must be grounded"
            ),
            Self::InvalidMateTopology {
                mate,
                bodies: [a, b],
            } => write!(
                formatter,
                "mate {mate} has unsupported spin session endpoints on bodies {a} and {b}"
            ),
            Self::NonparallelShoulder { bore, plane } => write!(
                formatter,
                "shoulder plane {plane} must have normal parallel to bore axis {bore}"
            ),
            Self::InvalidRegistration { body, reference } => write!(
                formatter,
                "invalid spin registration on body {body} about axis {reference}"
            ),
            Self::UnsatisfiedStart { mate } => {
                write!(formatter, "starting pose does not satisfy mate {mate}")
            }
            Self::IrregularStart { rank } => write!(
                formatter,
                "expected hard-mate rank five at the starting pose, found {rank}"
            ),
            Self::InvalidTarget => formatter.write_str("spin target must be finite and in [-π, π]"),
            Self::Rejected(ShaftSpinRejection::BranchAmbiguity) => {
                formatter.write_str("spin target is an ambiguous half turn from the accepted pose")
            }
            Self::Rejected(ShaftSpinRejection::IterationLimit) => {
                formatter.write_str("spin drive exhausted its trial budget")
            }
            Self::Rejected(ShaftSpinRejection::Stalled) => {
                formatter.write_str("spin drive could not find a finite, improving update")
            }
        }
    }
}

impl Error for ShaftSpinError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::InvalidAssembly(error) => Some(error),
            _ => None,
        }
    }
}

/// Drive a seated shaft about the bore of its grounded housing.
#[derive(Debug)]
pub struct ShaftSpinSession {
    solver: Solver,
    shaft: BodyId,
    geometry: Geometry,
    report: ShaftSpinReport,
}

impl ShaftSpinSession {
    /// Start at the authored placements of a seated assembly.
    ///
    /// The shaft and bore directions set angular zero after projection normal
    /// to their axes. Use a seated placement from [`crate::solve_mixed`] if needed.
    ///
    /// # Errors
    ///
    /// Returns a typed error for invalid records, unsupported topology, invalid
    /// registration or an unsatisfied or rank-deficient starting pose.
    pub fn new(assembly: &MixedAssembly, spec: ShaftSpinSpec) -> Result<Self, ShaftSpinError> {
        use ShaftSpinError::*;

        assembly.validate().map_err(InvalidAssembly)?;
        let solver = Solver::new(
            &assembly.bodies,
            assembly.references.iter().copied(),
            assembly.mates.iter().copied(),
            assembly.tolerances,
        )
        .map_err(InvalidAssembly)?;
        let endpoints = |id| {
            solver
                .mates
                .iter()
                .find(|mate| mate.id == id)
                .map(|mate| mate.endpoints)
                .ok_or(MissingMate { mate: id })
        };
        let concentric = spec.concentric_mate;
        let shoulder = spec.shoulder_mate;
        let Endpoints::Concentric(axis_a, axis_b) = endpoints(concentric)? else {
            return Err(ExpectedConcentricMate { mate: concentric });
        };
        let Endpoints::Shoulder(plane, point, _) = endpoints(shoulder)? else {
            return Err(ExpectedShoulderMate { mate: shoulder });
        };
        if solver.mates.len() != 2 {
            return Err(UnsupportedMateCount {
                count: solver.mates.len(),
            });
        }
        let [a, b] = assembly.bodies.as_slice() else {
            return Err(UnsupportedBodyCount {
                count: assembly.bodies.len(),
            });
        };
        let (housing, shaft) = match (a.grounded, b.grounded) {
            (true, false) => (a, b),
            (false, true) => (b, a),
            _ => {
                let mut bodies = [a.id, b.id];
                bodies.sort_unstable();
                return Err(InvalidGrounding { bodies });
            }
        };
        let (bore_axis, shaft_axis) = match (axis_a.body, axis_b.body) {
            (a, b) if a == housing.id && b == shaft.id => (axis_a, axis_b),
            (a, b) if a == shaft.id && b == housing.id => (axis_b, axis_a),
            (a, b) => {
                return Err(InvalidMateTopology {
                    mate: concentric,
                    bodies: [a, b],
                });
            }
        };
        if plane.body != housing.id || point.body != shaft.id {
            return Err(InvalidMateTopology {
                mate: shoulder,
                bodies: [plane.body, point.body],
            });
        }
        // Both directions are housing-local. Allow for rounding in normalization.
        if norm(cross(unit(bore_axis.direction), unit(plane.normal))) > 8.0 * f64::EPSILON {
            return Err(NonparallelShoulder {
                bore: bore_axis.id,
                plane: plane.id,
            });
        }
        let bore_error = InvalidRegistration {
            body: housing.id,
            reference: bore_axis.id,
        };
        let shaft_error = InvalidRegistration {
            body: shaft.id,
            reference: shaft_axis.id,
        };
        let bore_direction =
            registered_direction(bore_axis.direction, spec.bore_direction).ok_or(bore_error)?;
        let shaft_direction =
            registered_direction(shaft_axis.direction, spec.shaft_direction).ok_or(shaft_error)?;
        let geometry = Geometry::new(
            housing.pose,
            bore_axis.direction,
            bore_direction,
            shaft_direction,
        )
        .ok_or(bore_error)?;
        let placements = initial_placements(&assembly.bodies);
        let evaluations = solver.evaluate_hard(&placements);
        let mates = solver.mate_reports(&evaluations.hard);
        if let Some(report) = mates.iter().find(|report| !report.satisfied) {
            return Err(UnsatisfiedStart { mate: report.mate });
        }
        let freedom = solver.freedom(&placements, &evaluations);
        if freedom.rank != 5 {
            return Err(IrregularStart { rank: freedom.rank });
        }
        let phase = geometry.evaluate(shaft.pose).ok_or(shaft_error)?.phase;
        Ok(Self {
            solver,
            shaft: shaft.id,
            geometry,
            report: ShaftSpinReport {
                placements,
                mates,
                freedom,
                phase,
                target: None,
                angular_error: None,
            },
        })
    }

    /// The last accepted state, including the active target if engaged.
    pub fn report(&self) -> &ShaftSpinReport {
        &self.report
    }

    /// Follow the nearest arc to a principal target in radians.
    ///
    /// # Errors
    ///
    /// Returns an error for an invalid target or rejected request. The accepted
    /// state remains available through [`Self::report`] for a retry.
    pub fn drive_to(
        &mut self,
        angle: f64,
        options: SolveOptions,
    ) -> Result<&ShaftSpinReport, ShaftSpinError> {
        use ShaftSpinError::Rejected;
        use ShaftSpinRejection::{BranchAmbiguity, IterationLimit, Stalled};

        if !(-PI..=PI).contains(&angle) {
            return Err(ShaftSpinError::InvalidTarget);
        }
        let drive = AngleDrive {
            geometry: &self.geometry,
            body: self.shaft,
            chart: AngleChart::new(self.report.phase, angle).ok_or(Rejected(BranchAmbiguity))?,
        };
        let placements = self.report.placements.clone();
        let evaluations = self
            .solver
            .evaluate_trial(&placements, Some(&drive))
            .ok_or(Rejected(Stalled))?;
        let result = self
            .solver
            .iterate(placements, evaluations, Some(&drive), options);
        let freedom = result.outcome.map_err(|reason| {
            Rejected(match reason {
                InconclusiveReason::IterationLimit => IterationLimit,
                InconclusiveReason::Stalled => Stalled,
            })
        })?;
        let spin = result.evaluations.drive.ok_or(Rejected(Stalled))?;
        self.report = ShaftSpinReport {
            placements: result.placements,
            mates: self.solver.mate_reports(&result.evaluations.hard),
            freedom,
            phase: spin.value,
            target: Some(angle),
            angular_error: Some(spin.error),
        };
        Ok(&self.report)
    }

    /// Remove the drive and measure hard-mate freedom at the accepted pose.
    pub fn release(&mut self) -> &ShaftSpinReport {
        let evaluations = self.solver.evaluate_hard(&self.report.placements);
        self.report.freedom = self.solver.freedom(&self.report.placements, &evaluations);
        self.report.target = None;
        self.report.angular_error = None;
        &self.report
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fixture::concentric_fixture;
    use crate::{
        Mate, PlaneReference, PointReference, Pose, Reference, SignedPointPlaneDistanceMate,
    };
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

    const SEAT: [f64; 3] = [5.0, 0.0, 2.0];
    const SPEC: ShaftSpinSpec = ShaftSpinSpec {
        concentric_mate: 100,
        shoulder_mate: 101,
        bore_direction: [1.0, 0.0, 0.0],
        shaft_direction: [1.0, 0.0, 0.0],
    };

    fn assembly() -> MixedAssembly {
        let (concentric, _) = concentric_fixture();
        let mut references: Vec<_> = concentric
            .references
            .into_iter()
            .map(Reference::Axis)
            .collect();
        references.extend([
            Reference::Plane(PlaneReference {
                id: 12,
                body: 10,
                origin: SEAT,
                normal: [0.0, 0.0, 1.0],
            }),
            Reference::Point(PointReference {
                id: 22,
                body: 20,
                point: [0.0; 3],
            }),
        ]);
        let mut mates: Vec<_> = concentric.mates.into_iter().map(Mate::Concentric).collect();
        mates.push(Mate::SignedPointPlaneDistance(
            SignedPointPlaneDistanceMate {
                id: 101,
                plane: 12,
                point: 22,
                distance: 0.0,
            },
        ));
        MixedAssembly {
            bodies: concentric.bodies,
            references,
            mates,
            tolerances: concentric.tolerances,
        }
    }

    fn seated_assembly() -> MixedAssembly {
        let mut assembly = assembly();
        assembly.bodies[1].pose = Pose {
            translation: SEAT,
            ..Pose::IDENTITY
        };
        assembly
    }

    #[test]
    fn spin_session_rejects_without_committing_and_releases_at_the_accepted_pose() {
        use ShaftSpinError::Rejected;
        use ShaftSpinRejection::{BranchAmbiguity, IterationLimit};

        let assembly = seated_assembly();
        let options = SolveOptions::default();
        let mut session = ShaftSpinSession::new(&assembly, SPEC).unwrap();
        let seated = session.report().clone();
        assert_eq!(seated.freedom.rank, 5);
        assert_eq!(seated.freedom.body_dof, [(10, 0), (20, 1)].into());
        assert_eq!(seated.freedom.mechanism_dof, 1);
        for angle in [PI, -PI] {
            assert_eq!(
                session.drive_to(angle, options),
                Err(Rejected(BranchAmbiguity))
            );
            assert_eq!(session.report(), &seated);
        }

        let accepted = session.drive_to(FRAC_PI_4, options).unwrap().clone();
        assert_eq!(accepted.freedom.rank, 6);
        assert_eq!(accepted.freedom.body_dof, [(10, 0), (20, 0)].into());
        assert_eq!(accepted.freedom.mechanism_dof, 0);
        assert_eq!(accepted.target, Some(FRAC_PI_4));
        assert!(accepted.angular_error.unwrap().abs() <= assembly.tolerances.angular);
        assert!(accepted.mates.iter().all(|mate| mate.satisfied));
        assert_eq!(accepted.placements[&10], seated.placements[&10]);
        for angle in [f64::NAN, f64::INFINITY, PI + 0.1] {
            assert_eq!(
                session.drive_to(angle, options),
                Err(ShaftSpinError::InvalidTarget)
            );
            assert_eq!(session.report(), &accepted);
        }
        // One trial improves this step but cannot reach its angular tolerance.
        for max_iterations in [0, 1] {
            assert_eq!(
                session.drive_to(FRAC_PI_2, SolveOptions { max_iterations }),
                Err(Rejected(IterationLimit)),
            );
            assert_eq!(session.report(), &accepted);
        }

        let driven = session.drive_to(FRAC_PI_2, options).unwrap().clone();
        assert!((driven.phase - FRAC_PI_2).abs() <= assembly.tolerances.angular);
        assert_eq!(driven.freedom.rank, 6);
        let released = session.release();
        assert_eq!(released.placements, driven.placements);
        assert_eq!(released.phase, driven.phase);
        assert_eq!(released.mates, driven.mates);
        assert_eq!(released.target, None);
        assert_eq!(released.angular_error, None);
        assert_eq!(released.freedom, seated.freedom);
    }

    #[test]
    fn spin_session_validates_ids_registration_topology_and_starting_pose() {
        use ShaftSpinError::*;

        let starting = assembly();
        assert_eq!(
            ShaftSpinSession::new(&starting, SPEC).err(),
            Some(UnsatisfiedStart { mate: 100 })
        );
        let seated = seated_assembly();
        assert_eq!(
            ShaftSpinSession::new(
                &seated,
                ShaftSpinSpec {
                    concentric_mate: 999,
                    ..SPEC
                }
            )
            .err(),
            Some(MissingMate { mate: 999 }),
        );
        assert_eq!(
            ShaftSpinSession::new(
                &seated,
                ShaftSpinSpec {
                    shoulder_mate: 100,
                    ..SPEC
                }
            )
            .err(),
            Some(ExpectedShoulderMate { mate: 100 }),
        );
        assert_eq!(
            ShaftSpinSession::new(
                &seated,
                ShaftSpinSpec {
                    shaft_direction: [0.0, 0.0, 1.0],
                    ..SPEC
                }
            )
            .err(),
            Some(InvalidRegistration {
                body: 20,
                reference: 21
            }),
        );

        let mut unsupported = seated.clone();
        unsupported.bodies[1].grounded = true;
        assert_eq!(
            ShaftSpinSession::new(&unsupported, SPEC).err(),
            Some(InvalidGrounding { bodies: [10, 20] }),
        );
        let mut unsupported = seated.clone();
        let Reference::Plane(plane) = &mut unsupported.references[2] else {
            panic!("expected shoulder plane");
        };
        plane.normal = [0.125, 0.0, 1.0];
        assert_eq!(
            ShaftSpinSession::new(&unsupported, SPEC).err(),
            Some(NonparallelShoulder {
                bore: 11,
                plane: 12
            }),
        );

        let mut malformed = seated;
        let Mate::SignedPointPlaneDistance(mate) = &mut malformed.mates[1] else {
            panic!("expected shoulder mate");
        };
        mate.point = 999;
        assert_eq!(
            ShaftSpinSession::new(&malformed, SPEC).err(),
            Some(InvalidAssembly(ValidationError::MissingReference {
                mate: 101,
                reference: 999
            })),
        );
    }

    #[test]
    fn spin_session_starts_from_batch_seating_with_reversed_endpoints_and_normal() {
        let mut assembly = assembly();
        let Mate::Concentric(mate) = &mut assembly.mates[0] else {
            panic!("expected concentric mate");
        };
        std::mem::swap(&mut mate.reference_a, &mut mate.reference_b);
        let Reference::Plane(plane) = &mut assembly.references[2] else {
            panic!("expected shoulder plane");
        };
        plane.normal = [0.0, 0.0, -2.0];
        let options = SolveOptions::default();
        let report = crate::solve_mixed(&assembly, options).unwrap();
        assert_eq!(report.outcome, crate::SolveOutcome::Satisfied);
        for body in &mut assembly.bodies {
            body.pose = report.placements[&body.id];
        }
        let mut session = ShaftSpinSession::new(&assembly, SPEC).unwrap();
        assert_eq!(session.report().freedom.rank, 5);
        let driven = session.drive_to(FRAC_PI_2, options).unwrap();
        assert!((driven.phase - FRAC_PI_2).abs() <= assembly.tolerances.angular);
        assert_eq!(driven.freedom.rank, 6);
    }
}
