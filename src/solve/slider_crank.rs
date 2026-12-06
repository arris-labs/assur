use super::{
    AngleDrive, Drive, DriveEvaluation, Endpoints, Evaluations, FreedomReport, MateReport,
    ResolvedMate, SolveOptions, Solver, initial_placements,
};
use crate::concentric::{eliminate_jacobian, jacobian_scale};
use crate::geometry::{TANGENT_DIMENSION, add, cross, dot, norm, rotate, scaled_difference, unit};
use crate::spin::{AngleChart, Geometry, registered_direction};
use crate::{
    AxisReference, BodyId, FrameReference, InconclusiveReason, MateId, MixedAssembly, Placements,
    ReferenceId, Tolerances, ValidationError, joint,
};
use std::error::Error;
use std::f64::consts::{FRAC_PI_4, PI};
use std::fmt;

const CRANK_CHECKPOINT_SPAN: f64 = FRAC_PI_4;
const PLANAR_ROUNDOFF: f64 = 64.0 * f64::EPSILON;
const HARD_RANK: usize = 17;
const COLUMNS: usize = HARD_RANK + 1;

/// The grounded joints and body-local directions that register zero crank angle.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, module = "assur"))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SliderCrankSpec {
    pub crank_mate: MateId,
    pub slider_mate: MateId,
    /// A direction on the grounded body.
    pub ground_direction: [f64; 3],
    /// A direction on the crank body.
    pub crank_direction: [f64; 3],
}

/// The coordinate prescribed by a temporary drive.
#[cfg_attr(feature = "python", pyo3::pyclass(eq, frozen, module = "assur"))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SliderCrankCoordinate {
    CrankAngle,
    SliderPosition,
}

/// The active target and signed measured-minus-target error, in the coordinate's units.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, get_all, module = "assur"))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SliderCrankDrive {
    pub coordinate: SliderCrankCoordinate,
    pub mate: MateId,
    pub target: f64,
    pub error: f64,
}

/// The last accepted linkage pose and its active equality freedom.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, get_all, module = "assur"))]
#[derive(Clone, Debug, PartialEq)]
pub struct SliderCrankReport {
    pub placements: Placements,
    /// Hard-joint measurements in ascending authored mate ID order.
    pub mates: Vec<MateReport>,
    pub freedom: FreedomReport,
    /// Measured principal angle about the grounded crank axis, in radians.
    pub crank_phase: f64,
    /// Signed travel from the grounded slider attachment, in caller length units.
    pub slider_position: f64,
    pub active_drive: Option<SliderCrankDrive>,
}

/// Why a well-formed drive request did not advance the session.
#[cfg_attr(feature = "python", pyo3::pyclass(eq, frozen, module = "assur"))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SliderCrankRejection {
    /// The slider target's tolerance band reaches dead centre.
    Singularity,
    /// The crank has two possible departures from a fold, or a crank target is a half turn away.
    BranchAmbiguity,
    IterationLimit,
    Stalled,
}

/// Invalid input or a rejected drive. Every error leaves an existing session intact.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SliderCrankError {
    InvalidAssembly(ValidationError),
    MissingMate {
        mate: MateId,
    },
    ExpectedRevoluteMate {
        mate: MateId,
    },
    ExpectedSliderMate {
        mate: MateId,
    },
    UnsupportedBodyCount {
        count: usize,
    },
    UnsupportedMateCount {
        count: usize,
    },
    InvalidGrounding {
        count: usize,
    },
    InvalidMateTopology {
        mate: MateId,
        bodies: [BodyId; 2],
    },
    UnsupportedJointGeometry {
        mate: MateId,
        references: [ReferenceId; 2],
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
    UnresolvedStartBranch {
        mate: MateId,
    },
    InvalidTarget,
    Rejected(SliderCrankRejection),
}

impl fmt::Display for SliderCrankError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::InvalidAssembly(error) => error.fmt(formatter),
            Self::MissingMate { mate } => write!(formatter, "missing slider-crank mate {mate}"),
            Self::ExpectedRevoluteMate { mate } => {
                write!(formatter, "mate {mate} must be revolute")
            }
            Self::ExpectedSliderMate { mate } => write!(formatter, "mate {mate} must be a slider"),
            Self::UnsupportedBodyCount { count } => {
                write!(
                    formatter,
                    "slider-crank requires four bodies, found {count}"
                )
            }
            Self::UnsupportedMateCount { count } => {
                write!(
                    formatter,
                    "slider-crank requires four hard mates, found {count}"
                )
            }
            Self::InvalidGrounding { count } => {
                write!(
                    formatter,
                    "slider-crank requires one grounded body, found {count}"
                )
            }
            Self::InvalidMateTopology {
                mate,
                bodies: [a, b],
            } => write!(
                formatter,
                "mate {mate} has unsupported slider-crank endpoints on bodies {a} and {b}"
            ),
            Self::UnsupportedJointGeometry {
                mate,
                references: [a, b],
            } => write!(
                formatter,
                "mate {mate} and references {a} and {b} do not form a supported inline planar linkage"
            ),
            Self::InvalidRegistration { body, reference } => write!(
                formatter,
                "invalid crank registration on body {body} about axis {reference}"
            ),
            Self::UnsatisfiedStart { mate } => {
                write!(formatter, "starting pose does not satisfy mate {mate}")
            }
            Self::IrregularStart { rank } => write!(
                formatter,
                "expected hard-joint rank {HARD_RANK} at the starting pose, found {rank}"
            ),
            Self::UnresolvedStartBranch { mate } => {
                write!(
                    formatter,
                    "starting pose has no measurable branch at mate {mate}"
                )
            }
            Self::InvalidTarget => formatter
                .write_str("drive target must be finite and crank targets must be in [-π, π]"),
            Self::Rejected(SliderCrankRejection::Singularity) => {
                formatter.write_str("slider target reaches a dead centre within tolerance")
            }
            Self::Rejected(SliderCrankRejection::BranchAmbiguity) => formatter
                .write_str("drive target has two possible directions from the accepted pose"),
            Self::Rejected(SliderCrankRejection::IterationLimit) => {
                formatter.write_str("slider-crank drive exhausted its trial budget")
            }
            Self::Rejected(SliderCrankRejection::Stalled) => {
                formatter.write_str("slider-crank drive could not find a finite, improving update")
            }
        }
    }
}

impl Error for SliderCrankError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::InvalidAssembly(error) => Some(error),
            _ => None,
        }
    }
}

impl From<InconclusiveReason> for SliderCrankError {
    fn from(reason: InconclusiveReason) -> Self {
        Self::Rejected(match reason {
            InconclusiveReason::IterationLimit => SliderCrankRejection::IterationLimit,
            InconclusiveReason::Stalled => SliderCrankRejection::Stalled,
        })
    }
}

/// Drive an inline planar linkage with a grounded crank and slider.
#[derive(Debug)]
pub struct SliderCrankSession {
    solver: Solver,
    crank_mate: MateId,
    slider_mate: MateId,
    crank: BodyId,
    crank_geometry: Geometry,
    slider: [FrameReference; 2],
    rod: RodBranch,
    folds: SliderFolds,
    report: SliderCrankReport,
}

impl SliderCrankSession {
    /// Start at the authored placements of a fitted linkage.
    ///
    /// The linkage has one grounded body, three free bodies, three revolutes
    /// and one slider. The rod must be longer than the crank radius. The
    /// grounded and crank registrations are projected normal to their axes.
    ///
    /// # Errors
    ///
    /// Returns a typed error for invalid records, unsupported linkage geometry,
    /// invalid registration or an unsatisfied or rank-deficient starting pose.
    pub fn new(assembly: &MixedAssembly, spec: SliderCrankSpec) -> Result<Self, SliderCrankError> {
        use SliderCrankError::*;

        assembly.validate().map_err(InvalidAssembly)?;
        let solver = Solver::new(
            &assembly.bodies,
            assembly.references.iter().copied(),
            assembly.mates.iter().copied(),
            assembly.tolerances,
        )
        .map_err(InvalidAssembly)?;
        let linkage = Linkage::resolve(&solver, assembly, spec)?;
        let placements = initial_placements(&assembly.bodies);
        let evaluations = solver.evaluate_hard(&placements);
        let mates = solver.mate_reports(&evaluations.hard);
        if let Some(report) = mates.iter().find(|report| !report.satisfied) {
            return Err(UnsatisfiedStart { mate: report.mate });
        }
        let freedom = solver.freedom(&placements, &evaluations);
        let (rod, folds) =
            linkage.branch_geometry(&placements, solver.length, solver.tolerances)?;
        if freedom.rank != HARD_RANK {
            return Err(IrregularStart { rank: freedom.rank });
        }

        let [pivot, crank] = linkage.pivot;
        let ground_pose = placements[&pivot.body];
        let ground_error = InvalidRegistration {
            body: pivot.body,
            reference: pivot.id,
        };
        let crank_error = InvalidRegistration {
            body: crank.body,
            reference: crank.id,
        };
        let ground_direction =
            registered_direction(pivot.direction, spec.ground_direction).ok_or(ground_error)?;
        let crank_direction =
            registered_direction(crank.direction, spec.crank_direction).ok_or(crank_error)?;
        let crank_geometry = Geometry::new(
            ground_pose,
            pivot.direction,
            ground_direction,
            crank_direction,
        )
        .ok_or(ground_error)?;
        let crank_phase = crank_geometry
            .evaluate(placements[&crank.body])
            .ok_or(crank_error)?
            .phase;
        let slider_position = slider_position(linkage.slider, &placements, solver.length).ok_or(
            UnsatisfiedStart {
                mate: spec.slider_mate,
            },
        )?;
        Ok(Self {
            solver,
            crank_mate: spec.crank_mate,
            slider_mate: spec.slider_mate,
            crank: crank.body,
            crank_geometry,
            slider: linkage.slider,
            rod,
            folds,
            report: SliderCrankReport {
                placements,
                mates,
                freedom,
                crank_phase,
                slider_position,
                active_drive: None,
            },
        })
    }

    /// The last accepted state.
    pub fn report(&self) -> &SliderCrankReport {
        &self.report
    }

    /// Follow the nearest arc to a principal crank target in radians.
    ///
    /// # Errors
    ///
    /// Returns an error for an invalid target or rejected request, leaving the
    /// accepted report intact.
    pub fn drive_crank_to(
        &mut self,
        angle: f64,
        mut options: SolveOptions,
    ) -> Result<&SliderCrankReport, SliderCrankError> {
        use SliderCrankError::{InvalidTarget, Rejected};
        use SliderCrankRejection::{BranchAmbiguity, Stalled};

        if !(-PI..=PI).contains(&angle) {
            return Err(InvalidTarget);
        }
        let stalled = Rejected(Stalled);
        let anchor = self.report.crank_phase;
        let request_chart = AngleChart::new(anchor, angle).ok_or(Rejected(BranchAmbiguity))?;
        let checkpoints = (request_chart.span() / CRANK_CHECKPOINT_SPAN)
            .ceil()
            .max(1.0) as u32;
        let mut checkpoint_offset = 0.0;
        let mut placements = self.report.placements.clone();
        for index in 1..=checkpoints {
            let target = if index == checkpoints {
                angle
            } else {
                request_chart.interpolate(f64::from(index) / f64::from(checkpoints))
            };
            let drive = CrankTrial {
                angle: AngleDrive {
                    geometry: &self.crank_geometry,
                    body: self.crank,
                    chart: AngleChart::new(anchor, target).ok_or(stalled)?,
                },
                checkpoint_offset,
                rod: &self.rod,
            };
            let evaluations = self
                .solver
                .evaluate_trial(&placements, Some(&drive))
                .ok_or(stalled)?;
            let result = self
                .solver
                .iterate(placements, evaluations, Some(&drive), options);
            let freedom = result.outcome?;
            options.max_iterations -= result.trials;
            let crank = result.evaluations.drive.ok_or(stalled)?;
            checkpoint_offset = request_chart.offset(crank.value).ok_or(stalled)?;
            placements = result.placements;
            if index == checkpoints {
                let slider_position =
                    slider_position(self.slider, &placements, self.solver.length).ok_or(stalled)?;
                self.report = SliderCrankReport {
                    placements,
                    mates: self.solver.mate_reports(&result.evaluations.hard),
                    freedom,
                    crank_phase: crank.value,
                    slider_position,
                    active_drive: Some(SliderCrankDrive {
                        coordinate: SliderCrankCoordinate::CrankAngle,
                        mate: self.crank_mate,
                        target: angle,
                        error: crank.error,
                    }),
                };
                return Ok(&self.report);
            }
        }
        Err(stalled)
    }

    /// Drive the slider to a signed position in caller length units, staying
    /// in the regular interval containing the last accepted pose.
    ///
    /// # Errors
    ///
    /// Returns an error for a non-finite target, a target within tolerance of a
    /// fold, an ambiguous departure from dead centre or a numerical rejection.
    /// Every error preserves the accepted report.
    pub fn drive_slider_to(
        &mut self,
        position: f64,
        options: SolveOptions,
    ) -> Result<&SliderCrankReport, SliderCrankError> {
        use SliderCrankError::{InvalidTarget, Rejected};
        use SliderCrankRejection::Stalled;

        if !position.is_finite() {
            return Err(InvalidTarget);
        }
        let stalled = Rejected(Stalled);
        let side = self.folds.interval(
            &self.report.placements,
            self.report.slider_position / self.solver.length,
            position / self.solver.length,
        )?;
        let drive = SliderTrial {
            folds: &self.folds,
            rod: &self.rod,
            crank: &self.crank_geometry,
            side,
            slider: self.slider,
            target: position,
            length: self.solver.length,
        };
        let placements = self.report.placements.clone();
        let evaluations = self
            .solver
            .evaluate_trial(&placements, Some(&drive))
            .ok_or(stalled)?;
        let result = self
            .solver
            .iterate(placements, evaluations, Some(&drive), options);
        let freedom = result.outcome?;
        let slide = result.evaluations.drive.ok_or(stalled)?;
        let crank_phase = self
            .crank_geometry
            .evaluate(result.placements[&self.crank])
            .ok_or(stalled)?
            .phase;
        self.report = SliderCrankReport {
            placements: result.placements,
            mates: self.solver.mate_reports(&result.evaluations.hard),
            freedom,
            crank_phase,
            slider_position: slide.value,
            active_drive: Some(SliderCrankDrive {
                coordinate: SliderCrankCoordinate::SliderPosition,
                mate: self.slider_mate,
                target: position,
                error: slide.error,
            }),
        };
        Ok(&self.report)
    }

    /// Remove the drive and measure hard-joint freedom at the accepted pose.
    pub fn release(&mut self) -> &SliderCrankReport {
        let evaluations = self.solver.evaluate_hard(&self.report.placements);
        self.report.freedom = self.solver.freedom(&self.report.placements, &evaluations);
        self.report.active_drive = None;
        &self.report
    }
}

struct CrankTrial<'a> {
    angle: AngleDrive<'a>,
    checkpoint_offset: f64,
    rod: &'a RodBranch,
}

impl Drive for CrankTrial<'_> {
    fn evaluate(&self, placements: &Placements, tolerances: Tolerances) -> Option<DriveEvaluation> {
        let evaluation = self.angle.evaluate(placements, tolerances)?;
        // Keep each correction near its checkpoint start and within the
        // request's nearest-arc chart, even when crossing the principal wrap.
        let offset = self.angle.chart.offset(evaluation.value)? - self.checkpoint_offset;
        let local = offset.abs() <= 2.0 * CRANK_CHECKPOINT_SPAN;
        (local && self.rod.contains(placements)).then_some(evaluation)
    }
}

#[derive(Debug)]
struct RodBranch {
    body: BodyId,
    direction: [f64; 3],
    travel: [f64; 3],
    sign: f64,
}

impl RodBranch {
    fn contains(&self, placements: &Placements) -> bool {
        self.projection(placements) > 0.0
    }

    fn projection(&self, placements: &Placements) -> f64 {
        self.sign
            * dot(
                rotate(unit(placements[&self.body].rotation), self.direction),
                self.travel,
            )
    }
}

#[derive(Debug)]
struct SliderFolds {
    crank: BodyId,
    arm: [f64; 3],
    travel: [f64; 3],
    transverse: [f64; 3],
    min: f64,
    max: f64,
    position_margin: f64,
    phase_margin: f64,
    start_margin: f64,
    target_margin: f64,
}

impl SliderFolds {
    fn projection(&self, placements: &Placements) -> [f64; 2] {
        let arm = rotate(unit(placements[&self.crank].rotation), self.arm);
        [dot(arm, self.travel), dot(arm, self.transverse)]
    }

    fn interval(
        &self,
        placements: &Placements,
        position: f64,
        target: f64,
    ) -> Result<f64, SliderCrankError> {
        use SliderCrankError::Rejected;
        use SliderCrankRejection::{BranchAmbiguity, Singularity, Stalled};

        let interior = (self.min + self.target_margin)..(self.max - self.target_margin);
        if interior.is_empty() || self.phase_margin >= 0.25 {
            return Err(Rejected(Stalled));
        }
        let overlaps_fold =
            |fold| ((fold - self.target_margin)..=(fold + self.target_margin)).contains(&target);
        if overlaps_fold(self.min) || overlaps_fold(self.max) {
            return Err(Rejected(Singularity));
        }
        if !interior.contains(&target) {
            return Err(Rejected(Stalled));
        }
        let [axial, lateral] = self.projection(placements);
        if lateral.abs() <= self.phase_margin {
            let fold = if axial < 0.0 { self.min } else { self.max };
            if (position - fold).abs() <= self.position_margin + self.start_margin {
                return Err(Rejected(BranchAmbiguity));
            }
            return Err(Rejected(Stalled));
        }
        Ok(lateral.signum())
    }
}

struct SliderTrial<'a> {
    folds: &'a SliderFolds,
    rod: &'a RodBranch,
    crank: &'a Geometry,
    side: f64,
    slider: [FrameReference; 2],
    target: f64,
    length: f64,
}

impl Drive for SliderTrial<'_> {
    fn evaluate(&self, placements: &Placements, tolerances: Tolerances) -> Option<DriveEvaluation> {
        let [ground, moving] = self.slider.map(|frame| (frame, placements[&frame.body]));
        let (value, jacobian) = joint::slider_coordinate(ground, moving, self.length)?;
        let error = value - self.target;
        let residual = error / self.length;
        residual.is_finite().then_some(DriveEvaluation {
            body: moving.0.body,
            value,
            error,
            residual,
            satisfied: error.abs() <= tolerances.linear,
            jacobian,
        })
    }

    fn contains_step(
        &self,
        from: &Placements,
        to: &Placements,
        free_bodies: &[BodyId],
        step: &[f64],
    ) -> bool {
        let crank = angular_step(free_bodies, step, self.folds.crank);
        let from_crank = self.side * self.folds.projection(from)[1];
        let to_crank = self.side * self.folds.projection(to)[1];
        // Along the retraction's rotation arc a unit projection has
        // second derivative no larger than the squared arc angle.
        // The rotation angle is bounded by the tangent increment norm.
        from_crank.min(to_crank) - crank * crank / 8.0 > self.folds.phase_margin
            && self.rod.projection(from).min(self.rod.projection(to))
                - angular_step(free_bodies, step, self.rod.body).powi(2) / 8.0
                > PLANAR_ROUNDOFF
    }

    fn certifies(
        &self,
        solver: &Solver,
        placements: &Placements,
        evaluations: &Evaluations,
    ) -> bool {
        if self.rod.projection(placements) <= PLANAR_ROUNDOFF {
            return false;
        }
        let Some(crank) = self.crank.evaluate(placements[&self.folds.crank]) else {
            return false;
        };
        let mut jacobian = solver.jacobian(evaluations);
        let Some(slider_row) = jacobian.pop() else {
            return false;
        };
        let Some(null) = hard_null_direction(jacobian) else {
            return false;
        };
        let Ok(crank_index) = solver.free_bodies.binary_search(&self.folds.crank) else {
            return false;
        };
        let crank_offset = crank_index * TANGENT_DIMENSION;
        let crank_rate: f64 = crank
            .jacobian
            .iter()
            .zip(&null[crank_offset..crank_offset + TANGENT_DIMENSION])
            .map(|(entry, velocity)| entry * velocity)
            .sum();
        let slide_rate: f64 = slider_row
            .iter()
            .zip(null)
            .map(|(entry, velocity)| entry * velocity)
            .sum();
        let slope = slide_rate / crank_rate;
        slope.is_finite() && self.side * slope < 0.0
    }
}

fn angular_step(free_bodies: &[BodyId], step: &[f64], body: BodyId) -> f64 {
    let Ok(index) = free_bodies.binary_search(&body) else {
        return f64::INFINITY;
    };
    let start = index * TANGENT_DIMENSION + 3;
    norm([step[start], step[start + 1], step[start + 2]])
}

fn hard_null_direction(mut matrix: Vec<Vec<f64>>) -> Option<[f64; COLUMNS]> {
    let scale = jacobian_scale(&matrix);
    for value in matrix.iter_mut().flatten() {
        *value /= scale;
    }
    let mut columns: [usize; COLUMNS] = std::array::from_fn(|column| column);
    let rank = eliminate_jacobian(&mut matrix, |diagonal, column, _| {
        if let Some(column) = column {
            columns.swap(diagonal, column);
        }
    });
    if rank != HARD_RANK {
        return None;
    }
    let mut permuted = [0.0; COLUMNS];
    permuted[HARD_RANK] = 1.0;
    for i in (0..rank).rev() {
        let row = &matrix[i];
        let contribution: f64 = row[i + 1..]
            .iter()
            .zip(&permuted[i + 1..])
            .map(|(entry, velocity)| entry * velocity)
            .sum();
        permuted[i] = -contribution / row[i];
    }
    let mut null = [0.0; COLUMNS];
    for (column, velocity) in columns.into_iter().zip(unit(permuted)) {
        null[column] = velocity;
    }
    Some(null)
}

struct Linkage {
    pivot: [AxisReference; 2],
    slider: [FrameReference; 2],
    crank_pin: [AxisReference; 2],
    rod_pin: [AxisReference; 2],
    crank_pin_mate: MateId,
    rod_pin_mate: MateId,
    slider_mate: MateId,
}

impl Linkage {
    fn resolve(
        solver: &Solver,
        assembly: &MixedAssembly,
        spec: SliderCrankSpec,
    ) -> Result<Self, SliderCrankError> {
        use SliderCrankError::*;

        let mate = |id| {
            solver
                .mates
                .iter()
                .find(|mate| mate.id == id)
                .ok_or(MissingMate { mate: id })
        };
        let crank = mate(spec.crank_mate)?;
        let slider = mate(spec.slider_mate)?;
        let Endpoints::Slider(slider_a, slider_b) = slider.endpoints else {
            return Err(ExpectedSliderMate { mate: slider.id });
        };
        if assembly.bodies.len() != 4 {
            return Err(UnsupportedBodyCount {
                count: assembly.bodies.len(),
            });
        }
        if solver.mates.len() != 4 {
            return Err(UnsupportedMateCount {
                count: solver.mates.len(),
            });
        }
        let grounded: Vec<_> = assembly
            .bodies
            .iter()
            .filter(|body| body.grounded)
            .collect();
        let [ground] = grounded.as_slice() else {
            return Err(InvalidGrounding {
                count: grounded.len(),
            });
        };
        let pivot = revolute_from(crank, ground.id)?;
        let slider_frames = match (slider_a.body, slider_b.body) {
            (a, b) if a == ground.id && b != ground.id => [slider_a, slider_b],
            (a, b) if b == ground.id && a != ground.id => [slider_b, slider_a],
            _ => return Err(topology_error(slider)),
        };
        let crank_body = pivot[1].body;
        let slider_body = slider_frames[1].body;
        if crank_body == slider_body {
            return Err(topology_error(slider));
        }

        let mut pins = solver
            .mates
            .iter()
            .filter(|mate| mate.id != crank.id && mate.id != slider.id);
        let (Some(first), Some(second)) = (pins.next(), pins.next()) else {
            return Err(UnsupportedMateCount {
                count: solver.mates.len(),
            });
        };
        let (crank_pin_mate, rod_pin_mate) = if first
            .endpoints
            .ids()
            .iter()
            .any(|&(_, body)| body == crank_body)
        {
            (first, second)
        } else {
            (second, first)
        };
        let crank_pin = revolute_from(crank_pin_mate, crank_body)?;
        let rod_pin = revolute_from(rod_pin_mate, crank_pin[1].body)?;
        if crank_pin[1].body == ground.id || crank_pin[1].body == slider_body {
            return Err(topology_error(crank_pin_mate));
        }
        if rod_pin[1].body != slider_body {
            return Err(topology_error(rod_pin_mate));
        }
        Ok(Self {
            pivot,
            slider: slider_frames,
            crank_pin,
            rod_pin,
            crank_pin_mate: crank_pin_mate.id,
            rod_pin_mate: rod_pin_mate.id,
            slider_mate: slider.id,
        })
    }

    fn branch_geometry(
        &self,
        placements: &Placements,
        length: f64,
        tolerances: Tolerances,
    ) -> Result<(RodBranch, SliderFolds), SliderCrankError> {
        let [ground_pivot, crank_pivot] = self.pivot;
        let [crank_end, rod_start] = self.crank_pin;
        let [rod_end, slider_pin] = self.rod_pin;
        let [ground_frame, slider_frame] = self.slider;
        let crank_arm = planar_arm(crank_pivot, crank_end, self.crank_pin_mate, length)?;
        let rod_arm = planar_arm(rod_start, rod_end, self.rod_pin_mate, length)?;
        let crank_length = norm(crank_arm);
        let rod_length = norm(rod_arm);
        if rod_length <= crank_length {
            return Err(SliderCrankError::UnsupportedJointGeometry {
                mate: self.rod_pin_mate,
                references: [rod_start.id, rod_end.id],
            });
        }

        // Express the moving pin's trajectory in ground-local coordinates.
        // The slider frame fixes its orientation relative to ground throughout travel.
        let ground_rotation = unit(ground_frame.rotation);
        let [w, x, y, z] = unit(slider_frame.rotation);
        let inverse_slider_rotation = [w, -x, -y, -z];
        let slider_offset = scaled_difference(slider_pin.origin, slider_frame.origin, length);
        let pin_offset = rotate(
            ground_rotation,
            rotate(inverse_slider_rotation, slider_offset),
        );
        let frame_offset = scaled_difference(ground_frame.origin, ground_pivot.origin, length);
        let travel = rotate(ground_rotation, [1.0, 0.0, 0.0]);
        let pivot_axis = unit(ground_pivot.direction);
        let pin_axis = rotate(
            ground_rotation,
            rotate(inverse_slider_rotation, unit(slider_pin.direction)),
        );
        let offset_scale = norm(pin_offset).max(norm(frame_offset)).max(rod_length);
        if dot(travel, pivot_axis).abs() > PLANAR_ROUNDOFF
            || norm(cross(pin_axis, pivot_axis)) > PLANAR_ROUNDOFF
            || norm(cross(add(frame_offset, pin_offset), travel)) > PLANAR_ROUNDOFF * offset_scale
        {
            return Err(SliderCrankError::UnsupportedJointGeometry {
                mate: self.slider_mate,
                references: [ground_pivot.id, slider_pin.id],
            });
        }

        let ground = placements[&ground_pivot.body];
        let ground_world = unit(ground.rotation);
        let inline_offset = add(frame_offset, pin_offset);
        let zero = -dot(inline_offset, travel);
        let travel = unit(rotate(ground_world, travel));
        let transverse = unit(cross(rotate(ground_world, pivot_axis), travel));
        let direction = unit(rod_arm);
        let rod = placements[&rod_start.body];
        let projection = dot(rotate(unit(rod.rotation), direction), travel);
        if projection == 0.0 || !projection.is_finite() {
            return Err(SliderCrankError::UnresolvedStartBranch {
                mate: self.rod_pin_mate,
            });
        }
        let rod = RodBranch {
            body: rod_start.body,
            direction,
            travel,
            sign: projection.signum(),
        };
        let centre = zero + rod.sign * rod_length;
        let linear = tolerances.linear / length;
        let angular = tolerances.angular;
        let reach =
            crank_length + rod_length + 3.0 * linear + norm(frame_offset) + norm(pin_offset);
        let phase_margin = 4.0 * (angular + PLANAR_ROUNDOFF);
        let roundoff = 8.0 * PLANAR_ROUNDOFF * (1.0 + reach);
        // Three pin gaps, lateral slider error, tilt of the crank arm,
        // slider pin offset and the endpoint order of the hard slider row.
        let closure = 4.0 * linear + angular * (crank_length + norm(pin_offset) + reach) + roundoff;
        let axial_min = ((rod_length - crank_length) * (rod_length + crank_length)).sqrt();
        // Bound the change in the rod's squared transverse projection and
        // divide by a lower bound for the sum of the two axial magnitudes.
        let position_margin = closure + closure * (2.0 * crank_length + closure) / axial_min;
        let folds = SliderFolds {
            crank: crank_pivot.body,
            arm: unit(crank_arm),
            travel,
            transverse,
            min: centre - crank_length,
            max: centre + crank_length,
            position_margin,
            phase_margin,
            // Widen for the normalization of the crank arm's planar projection.
            start_margin: 2.0
                * (crank_length + crank_length * crank_length / rod_length)
                * phase_margin
                * phase_margin,
            target_margin: position_margin + linear,
        };
        Ok((rod, folds))
    }
}

fn revolute_from(
    mate: &ResolvedMate,
    body: BodyId,
) -> Result<[AxisReference; 2], SliderCrankError> {
    let Endpoints::Revolute(a, b) = mate.endpoints else {
        return Err(SliderCrankError::ExpectedRevoluteMate { mate: mate.id });
    };
    match (a.body, b.body) {
        (first, second) if first == body && second != body => Ok([a, b]),
        (first, second) if second == body && first != body => Ok([b, a]),
        _ => Err(topology_error(mate)),
    }
}

fn topology_error(mate: &ResolvedMate) -> SliderCrankError {
    SliderCrankError::InvalidMateTopology {
        mate: mate.id,
        bodies: mate.endpoints.ids().map(|(_, body)| body),
    }
}

fn planar_arm(
    start: AxisReference,
    end: AxisReference,
    mate: MateId,
    length: f64,
) -> Result<[f64; 3], SliderCrankError> {
    let axis = unit(start.direction);
    let arm = scaled_difference(end.origin, start.origin, length);
    if arm == [0.0; 3]
        || norm(cross(axis, unit(end.direction))) > PLANAR_ROUNDOFF
        || dot(axis, unit(arm)).abs() > PLANAR_ROUNDOFF
    {
        return Err(SliderCrankError::UnsupportedJointGeometry {
            mate,
            references: [start.id, end.id],
        });
    }
    Ok(arm)
}

fn slider_position(
    slider: [FrameReference; 2],
    placements: &Placements,
    length: f64,
) -> Option<f64> {
    let [ground, moving] = slider.map(|frame| (frame, placements[&frame.body]));
    joint::slider_position(ground, moving, length)
}
