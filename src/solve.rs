use crate::concentric;
use crate::geometry::{TANGENT_DIMENSION, Tangent, apply_increment, norm, subtract};
use crate::{
    Assembly, AxisReference, Body, BodyId, FrameReference, Mate, MateId, MixedAssembly, Placements,
    PlaneReference, PointReference, Reference, ReferenceId, ReferenceKind, Tolerances,
    ValidationError,
};
use crate::{joint, shoulder, spin};
use std::collections::BTreeMap;

mod freedom;
mod revolute_chain;
mod shaft_spin;
mod slider_crank;
#[cfg(test)]
#[path = "../tests/fixtures/slider_crank.rs"]
mod slider_crank_fixture;
#[cfg(test)]
mod slider_crank_probe;

use freedom::report_freedom;
pub use freedom::{FloatingComponentFreedom, FreedomReport};

pub use revolute_chain::{
    RevoluteChainBound, RevoluteChainDrive, RevoluteChainError, RevoluteChainJoint,
    RevoluteChainLimits, RevoluteChainReport, RevoluteChainRequest, RevoluteChainSession,
    RevoluteChainStop, RevoluteChainTravel, evaluate_revolute_chain,
};
pub use shaft_spin::{
    ShaftSpinError, ShaftSpinRejection, ShaftSpinReport, ShaftSpinSession, ShaftSpinSpec,
};
pub use slider_crank::{
    SliderCrankCoordinate, SliderCrankDrive, SliderCrankError, SliderCrankRejection,
    SliderCrankReport, SliderCrankSession, SliderCrankSpec,
};

const INITIAL_DAMPING: f64 = 1e-3;
const MIN_DAMPING: f64 = 1e-12;
const MAX_DAMPING: f64 = 1e12;
const DAMPING_FACTOR: f64 = 10.0;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct SolveOptions {
    /// Maximum number of trial updates, including rejected trials.
    pub max_iterations: usize,
}

impl Default for SolveOptions {
    fn default() -> Self {
        Self { max_iterations: 64 }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SolveOutcome {
    Satisfied,
    /// A pair of mates with incompatible acceptance bands, in ascending ID order.
    Conflict([MateId; 2]),
    Inconclusive(InconclusiveReason),
}

#[cfg_attr(feature = "python", pyo3::pyclass(eq, frozen, module = "assur"))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum InconclusiveReason {
    /// The trial budget elapsed with at least one unconverged mate.
    IterationLimit,
    /// The iteration could not find a finite, improving update.
    Stalled,
}

#[derive(Clone, Debug, PartialEq)]
pub struct SolveReport {
    pub outcome: SolveOutcome,
    /// Last accepted placement for each body, preserving grounded input poses.
    pub placements: Placements,
    /// Measurements in ascending mate ID order.
    pub mates: Vec<MateReport>,
    /// Local equality freedom, available at a satisfied pose.
    pub freedom: Option<FreedomReport>,
    /// Duplicate shoulder mate IDs mapped to the first identical mate.
    pub redundant_mates: BTreeMap<MateId, MateId>,
}

#[cfg_attr(feature = "python", pyo3::pyclass(frozen, get_all, module = "assur"))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MateReport {
    pub mate: MateId,
    pub reference_a: ReferenceId,
    pub reference_b: ReferenceId,
    pub body_a: BodyId,
    pub body_b: BodyId,
    /// Distance from axis B's origin to axis A's line for concentric mates.
    /// Signed point-to-plane distance minus the target for point-to-plane mates.
    /// Origin separation for revolutes and lateral separation from frame A's
    /// +X axis for sliders. All values are in assembly units.
    /// Absent if evaluation failed or the value is out of floating-point range.
    pub linear_deviation: Option<f64>,
    /// Angle between directed axes for concentric mates and revolutes, or the
    /// relative orientation angle for sliders, in radians.
    /// Absent for point-to-plane mates or if evaluation failed.
    pub angular_deviation: Option<f64>,
    pub satisfied: bool,
}

/// Solve the assembly's same-sense concentric mates from its authored poses.
///
/// The returned placement map can be passed to the independent checker.
/// A zero trial budget measures the authored poses and returns them directly.
///
/// # Errors
///
/// Returns a typed validation error for malformed assembly records.
pub fn solve(assembly: &Assembly, options: SolveOptions) -> Result<SolveReport, ValidationError> {
    assembly.validate()?;
    solve_batch(
        &assembly.bodies,
        assembly.references.iter().copied().map(Reference::Axis),
        assembly.mates.iter().copied().map(Mate::Concentric),
        assembly.tolerances,
        options,
    )
}

/// Solve an assembly of concentric, signed point-to-plane, revolute and slider mates.
///
/// A zero trial budget measures the authored poses and returns them directly.
///
/// # Errors
///
/// Returns a typed validation error for malformed assembly records.
pub fn solve_mixed(
    assembly: &MixedAssembly,
    options: SolveOptions,
) -> Result<SolveReport, ValidationError> {
    assembly.validate()?;
    solve_batch(
        &assembly.bodies,
        assembly.references.iter().copied(),
        assembly.mates.iter().copied(),
        assembly.tolerances,
        options,
    )
}

fn solve_batch(
    bodies: &[Body],
    references: impl Iterator<Item = Reference>,
    mates: impl Iterator<Item = Mate>,
    tolerances: Tolerances,
    options: SolveOptions,
) -> Result<SolveReport, ValidationError> {
    let solver = Solver::new(bodies, references, mates, tolerances)?;
    let placements = initial_placements(bodies);
    let evaluations = solver.evaluate_hard(&placements);
    let shoulders = solver.shoulder_groups();
    if let Some(pair) = shoulder_conflict(&shoulders, tolerances.linear) {
        return Ok(SolveReport {
            outcome: SolveOutcome::Conflict(pair),
            placements,
            mates: solver.mate_reports(&evaluations.hard),
            freedom: None,
            redundant_mates: BTreeMap::new(),
        });
    }
    let result = solver.iterate(placements, evaluations, None, options);
    let (outcome, freedom) = match result.outcome {
        Ok(freedom) => (SolveOutcome::Satisfied, Some(freedom)),
        Err(reason) => (SolveOutcome::Inconclusive(reason), None),
    };
    Ok(SolveReport {
        outcome,
        placements: result.placements,
        mates: solver.mate_reports(&result.evaluations.hard),
        freedom,
        redundant_mates: if outcome == SolveOutcome::Satisfied {
            redundant_shoulders(&shoulders)
        } else {
            BTreeMap::new()
        },
    })
}

type ShoulderGroups = BTreeMap<(ReferenceId, ReferenceId), Vec<(MateId, f64)>>;

fn shoulder_conflict(groups: &ShoulderGroups, tolerance: f64) -> Option<[MateId; 2]> {
    // Widen for rounding in the measured deviation, including subnormal
    // rounding in the power-of-two overflow recovery calculation.
    let recovery_margin = 32.0 * f64::from_bits(1);
    let next_up = |positive: f64| {
        if positive.is_finite() {
            f64::from_bits(positive.to_bits() + 1)
        } else {
            positive
        }
    };
    let bound = 2.0 * next_up(next_up(tolerance) + recovery_margin);
    if !bound.is_finite() {
        return None;
    }
    let separated = |a: f64, b: f64| (a - b).abs() > bound;
    groups
        .values()
        .filter_map(|mates| {
            let (min, max) = mates.iter().fold(
                (f64::INFINITY, f64::NEG_INFINITY),
                |(min, max), &(_, target)| (min.min(target), max.max(target)),
            );
            // If a target has any incompatible partner, a group extremum
            // is incompatible. The first such target's partners follow it.
            let index = mates
                .iter()
                .position(|&(_, target)| separated(target, min) || separated(target, max))?;
            let (first, target) = mates[index];
            mates[index + 1..]
                .iter()
                .find_map(|&(second, other)| separated(target, other).then_some([first, second]))
        })
        .min()
}

fn redundant_shoulders(groups: &ShoulderGroups) -> BTreeMap<MateId, MateId> {
    let mut redundant = BTreeMap::new();
    for mates in groups.values() {
        let mut originals = BTreeMap::new();
        for &(id, target) in mates {
            let key = if target == 0.0 { 0 } else { target.to_bits() };
            let original = *originals.entry(key).or_insert(id);
            if id != original {
                redundant.insert(id, original);
            }
        }
    }
    redundant
}

fn initial_placements(bodies: &[Body]) -> Placements {
    bodies.iter().map(|body| (body.id, body.pose)).collect()
}

#[derive(Debug)]
struct Solver {
    mates: Vec<ResolvedMate>,
    free_bodies: Vec<BodyId>,
    length: f64,
    tolerances: Tolerances,
}

struct Iteration {
    placements: Placements,
    evaluations: Evaluations,
    outcome: Result<FreedomReport, InconclusiveReason>,
    trials: usize,
}

impl Solver {
    fn new(
        bodies: &[Body],
        references: impl Iterator<Item = Reference>,
        mates: impl Iterator<Item = Mate>,
        tolerances: Tolerances,
    ) -> Result<Self, ValidationError> {
        let references: BTreeMap<_, _> = references
            .map(|reference| (reference.id(), reference))
            .collect();
        let mut mates: Vec<_> = mates.collect();
        mates.sort_unstable_by_key(Mate::id);
        let length = length_scale(
            bodies,
            references.values().copied(),
            mates.iter().copied(),
            tolerances.linear,
        );
        let mates = resolve_mates(&references, &mates)?;
        let mut free_bodies: Vec<_> = bodies
            .iter()
            .filter(|body| !body.grounded)
            .map(|body| body.id)
            .collect();
        free_bodies.sort_unstable();
        Ok(Self {
            mates,
            free_bodies,
            length,
            tolerances,
        })
    }

    fn shoulder_groups(&self) -> ShoulderGroups {
        let mut groups = ShoulderGroups::new();
        for mate in &self.mates {
            if let Endpoints::Shoulder(plane, point, target) = &mate.endpoints {
                groups
                    .entry((plane.id, point.id))
                    .or_default()
                    .push((mate.id, *target));
            }
        }
        groups
    }

    fn evaluate_hard(&self, placements: &Placements) -> Evaluations {
        Evaluations {
            hard: evaluate_mates(&self.mates, placements, self.length),
            drive: None,
        }
    }

    fn evaluate_trial(
        &self,
        placements: &Placements,
        drive: Option<&dyn Drive>,
    ) -> Option<Evaluations> {
        let drive = match drive {
            Some(drive) => Some(drive.evaluate(placements, self.tolerances)?),
            None => None,
        };
        Some(Evaluations {
            drive,
            ..self.evaluate_hard(placements)
        })
    }

    fn jacobian(&self, evaluations: &Evaluations) -> Vec<Vec<f64>> {
        let mut jacobian = assemble_jacobian(&self.mates, &evaluations.hard, &self.free_bodies);
        if let Some(drive) = &evaluations.drive {
            let mut row = vec![0.0; self.free_bodies.len() * TANGENT_DIMENSION];
            if let Ok(index) = self.free_bodies.binary_search(&drive.body) {
                let start = index * TANGENT_DIMENSION;
                row[start..start + TANGENT_DIMENSION].copy_from_slice(&drive.jacobian);
            }
            jacobian.push(row);
        }
        jacobian
    }

    fn freedom(&self, placements: &Placements, evaluations: &Evaluations) -> FreedomReport {
        report_freedom(
            &self.jacobian(evaluations),
            placements,
            &self.free_bodies,
            &self.mates,
        )
    }

    fn accepted_freedom(
        &self,
        placements: &Placements,
        evaluations: &Evaluations,
        drive: Option<&dyn Drive>,
    ) -> Option<FreedomReport> {
        if !evaluations.is_satisfied(self.tolerances) {
            return None;
        }
        let freedom = self.freedom(placements, evaluations);
        if drive.is_none_or(|drive| {
            freedom.rank == self.free_bodies.len() * TANGENT_DIMENSION
                && drive.certifies(self, placements, evaluations)
        }) {
            Some(freedom)
        } else {
            None
        }
    }

    fn iterate(
        &self,
        mut placements: Placements,
        mut evaluations: Evaluations,
        drive: Option<&dyn Drive>,
        options: SolveOptions,
    ) -> Iteration {
        if let Some(freedom) = self.accepted_freedom(&placements, &evaluations, drive) {
            return Iteration {
                placements,
                evaluations,
                outcome: Ok(freedom),
                trials: 0,
            };
        }
        let mut damping = INITIAL_DAMPING;
        let mut reason = InconclusiveReason::IterationLimit;
        let mut trials = 0;
        for _ in 0..options.max_iterations {
            if self.free_bodies.is_empty() {
                reason = InconclusiveReason::Stalled;
                break;
            }
            let Some(cost) = evaluations.squared_cost() else {
                reason = InconclusiveReason::Stalled;
                break;
            };
            let jacobian = self.jacobian(&evaluations);
            let residual = evaluations.residual();
            trials += 1;
            let trial = damped_step(&jacobian, &residual, damping)
                .and_then(|step| {
                    let trial =
                        trial_placements(&placements, &self.free_bodies, &step, self.length)?;
                    drive
                        .is_none_or(|drive| {
                            drive.contains_step(&placements, &trial, &self.free_bodies, &step)
                        })
                        .then_some(trial)
                })
                .and_then(|trial| {
                    let evaluations = self.evaluate_trial(&trial, drive)?;
                    Some((trial, evaluations))
                });
            if let Some((trial, trial_evaluations)) = trial {
                if let Some(freedom) = self.accepted_freedom(&trial, &trial_evaluations, drive) {
                    return Iteration {
                        placements: trial,
                        evaluations: trial_evaluations,
                        outcome: Ok(freedom),
                        trials,
                    };
                }
                if trial_evaluations
                    .squared_cost()
                    .is_some_and(|trial_cost| trial_cost < cost)
                {
                    placements = trial;
                    evaluations = trial_evaluations;
                    damping = (damping / DAMPING_FACTOR).max(MIN_DAMPING);
                    continue;
                }
            }
            if damping >= MAX_DAMPING {
                reason = InconclusiveReason::Stalled;
                break;
            }
            damping = (damping * DAMPING_FACTOR).min(MAX_DAMPING);
        }
        Iteration {
            placements,
            evaluations,
            outcome: Err(reason),
            trials,
        }
    }

    fn mate_reports(&self, evaluations: &[Option<Evaluation>]) -> Vec<MateReport> {
        self.mates
            .iter()
            .zip(evaluations)
            .map(|(mate, evaluation)| {
                let [(reference_a, body_a), (reference_b, body_b)] = mate.endpoints.ids();
                let deviations = evaluation.as_ref().map(Evaluation::deviations);
                MateReport {
                    mate: mate.id,
                    reference_a,
                    reference_b,
                    body_a,
                    body_b,
                    linear_deviation: deviations
                        .map(|(linear, _)| linear)
                        .filter(|value| value.is_finite()),
                    angular_deviation: deviations.and_then(|(_, angular)| angular),
                    satisfied: evaluation
                        .as_ref()
                        .is_some_and(|value| value.is_satisfied(self.tolerances)),
                }
            })
            .collect()
    }
}

trait Drive {
    fn evaluate(&self, placements: &Placements, tolerances: Tolerances) -> Option<DriveEvaluation>;

    fn contains_step(
        &self,
        _from: &Placements,
        _to: &Placements,
        _free_bodies: &[BodyId],
        _step: &[f64],
    ) -> bool {
        true
    }

    fn certifies(
        &self,
        _solver: &Solver,
        _placements: &Placements,
        _evaluations: &Evaluations,
    ) -> bool {
        true
    }
}

struct AngleDrive<'a> {
    geometry: &'a spin::Geometry,
    body: BodyId,
    chart: spin::AngleChart,
}

impl Drive for AngleDrive<'_> {
    fn evaluate(&self, placements: &Placements, tolerances: Tolerances) -> Option<DriveEvaluation> {
        let evaluation = self.geometry.evaluate(*placements.get(&self.body)?)?;
        let error = self.chart.residual(evaluation.phase)?;
        Some(DriveEvaluation {
            body: self.body,
            value: evaluation.phase,
            error,
            residual: error,
            satisfied: error.abs() <= tolerances.angular,
            jacobian: evaluation.jacobian,
        })
    }
}

struct DriveEvaluation {
    body: BodyId,
    value: f64,
    error: f64,
    residual: f64,
    satisfied: bool,
    jacobian: Tangent,
}

struct Evaluations {
    hard: Vec<Option<Evaluation>>,
    drive: Option<DriveEvaluation>,
}

impl Evaluations {
    fn is_satisfied(&self, tolerances: Tolerances) -> bool {
        self.hard.iter().all(|evaluation| {
            evaluation
                .as_ref()
                .is_some_and(|value| value.is_satisfied(tolerances))
        }) && self.drive.as_ref().is_none_or(|drive| drive.satisfied)
    }

    fn residual(&self) -> Vec<f64> {
        self.hard
            .iter()
            .flatten()
            .flat_map(|evaluation| evaluation.rows().residual.iter().copied())
            .chain(self.drive.iter().map(|drive| drive.residual))
            .collect()
    }

    fn squared_cost(&self) -> Option<f64> {
        let mut cost = 0.0;
        for evaluation in &self.hard {
            let residual = evaluation.as_ref()?.rows().residual;
            cost += dot(residual, residual);
        }
        if let Some(drive) = &self.drive {
            cost += drive.residual * drive.residual;
        }
        cost.is_finite().then_some(cost)
    }
}

/// Fix the length scale from the validated authored assembly, before any updates.
pub(super) fn length_scale(
    bodies: &[Body],
    references: impl IntoIterator<Item = Reference>,
    mates: impl IntoIterator<Item = Mate>,
    linear_tolerance: f64,
) -> f64 {
    let mut scale = linear_tolerance;
    if let Some(anchor) = bodies.iter().min_by_key(|body| body.id) {
        for body in bodies {
            scale = scale.max(norm(subtract(
                body.pose.translation,
                anchor.pose.translation,
            )));
        }
    }
    for reference in references {
        let coordinates = match reference {
            Reference::Axis(axis) => axis.origin,
            Reference::Plane(plane) => plane.origin,
            Reference::Point(point) => point.point,
            Reference::Frame(frame) => frame.origin,
        };
        scale = scale.max(norm(coordinates));
    }
    for mate in mates {
        if let Mate::SignedPointPlaneDistance(shoulder) = mate {
            scale = scale.max(shoulder.distance.abs());
        }
    }
    scale.min(f64::MAX)
}

#[derive(Debug)]
struct ResolvedMate {
    id: MateId,
    endpoints: Endpoints,
}

#[derive(Clone, Copy, Debug)]
enum Endpoints {
    Concentric(AxisReference, AxisReference),
    Shoulder(PlaneReference, PointReference, f64),
    Revolute(AxisReference, AxisReference),
    Slider(FrameReference, FrameReference),
}

impl Endpoints {
    fn ids(&self) -> [(ReferenceId, BodyId); 2] {
        match self {
            Self::Concentric(a, b) | Self::Revolute(a, b) => [(a.id, a.body), (b.id, b.body)],
            Self::Shoulder(a, b, _) => [(a.id, a.body), (b.id, b.body)],
            Self::Slider(a, b) => [(a.id, a.body), (b.id, b.body)],
        }
    }
}

fn resolve_mates(
    references: &BTreeMap<ReferenceId, Reference>,
    mates: &[Mate],
) -> Result<Vec<ResolvedMate>, ValidationError> {
    mates
        .iter()
        .map(|mate| {
            let id = mate.id();
            let reference = |reference| {
                references
                    .get(&reference)
                    .ok_or(ValidationError::MissingReference {
                        mate: id,
                        reference,
                    })
            };
            let wrong_kind =
                |reference: &Reference, expected| ValidationError::WrongReferenceKind {
                    mate: id,
                    reference: reference.id(),
                    expected,
                    actual: reference.kind(),
                };
            let axis = |id| match reference(id)? {
                Reference::Axis(axis) => Ok(*axis),
                other => Err(wrong_kind(other, ReferenceKind::Axis)),
            };
            let frame = |id| match reference(id)? {
                Reference::Frame(frame) => Ok(*frame),
                other => Err(wrong_kind(other, ReferenceKind::Frame)),
            };
            let endpoints = match mate {
                Mate::Concentric(mate) => {
                    Endpoints::Concentric(axis(mate.reference_a)?, axis(mate.reference_b)?)
                }
                Mate::SignedPointPlaneDistance(mate) => {
                    let plane = match reference(mate.plane)? {
                        Reference::Plane(plane) => *plane,
                        other => return Err(wrong_kind(other, ReferenceKind::Plane)),
                    };
                    let point = match reference(mate.point)? {
                        Reference::Point(point) => *point,
                        other => return Err(wrong_kind(other, ReferenceKind::Point)),
                    };
                    Endpoints::Shoulder(plane, point, mate.distance)
                }
                Mate::Revolute(mate) => {
                    Endpoints::Revolute(axis(mate.reference_a)?, axis(mate.reference_b)?)
                }
                Mate::Slider(mate) => {
                    Endpoints::Slider(frame(mate.reference_a)?, frame(mate.reference_b)?)
                }
            };
            Ok(ResolvedMate { id, endpoints })
        })
        .collect()
}

// Keep fixed-size kernel results inline to avoid allocating for each evaluated mate.
#[allow(clippy::large_enum_variant)]
enum Evaluation {
    Concentric(concentric::Evaluation),
    Shoulder(shoulder::Evaluation),
    Revolute(joint::Evaluation<6>),
    Slider(joint::Evaluation<9>),
}

struct Rows<'a> {
    residual: &'a [f64],
    jacobians: [&'a [Tangent]; 2],
}

impl<'a, const N: usize> From<&'a joint::Evaluation<N>> for Rows<'a> {
    fn from(value: &'a joint::Evaluation<N>) -> Self {
        Self {
            residual: &value.residual,
            jacobians: [&value.jacobians[0], &value.jacobians[1]],
        }
    }
}

impl Evaluation {
    fn rows(&self) -> Rows<'_> {
        match self {
            Self::Concentric(value) => Rows {
                residual: &value.residual,
                jacobians: [&value.jacobian_a, &value.jacobian_b],
            },
            Self::Shoulder(value) => Rows {
                residual: std::slice::from_ref(&value.residual),
                jacobians: [
                    std::slice::from_ref(&value.jacobian_a),
                    std::slice::from_ref(&value.jacobian_b),
                ],
            },
            Self::Revolute(value) => value.into(),
            Self::Slider(value) => value.into(),
        }
    }

    fn deviations(&self) -> (f64, Option<f64>) {
        match self {
            Self::Concentric(value) => (value.linear_deviation, Some(value.angular_deviation)),
            Self::Shoulder(value) => (value.linear_deviation, None),
            Self::Revolute(value) => (value.linear_deviation, Some(value.angular_deviation)),
            Self::Slider(value) => (value.linear_deviation, Some(value.angular_deviation)),
        }
    }

    fn is_satisfied(&self, tolerances: Tolerances) -> bool {
        match self {
            Self::Concentric(value) => value.is_satisfied(tolerances),
            Self::Shoulder(value) => value.linear_deviation.abs() <= tolerances.linear,
            Self::Revolute(value) => value.is_satisfied(tolerances),
            Self::Slider(value) => value.is_satisfied(tolerances),
        }
    }
}

fn evaluate_mates(
    mates: &[ResolvedMate],
    placements: &Placements,
    length: f64,
) -> Vec<Option<Evaluation>> {
    mates
        .iter()
        .map(|mate| match &mate.endpoints {
            Endpoints::Concentric(a, b) => {
                let pose_a = *placements.get(&a.body)?;
                let pose_b = *placements.get(&b.body)?;
                concentric::evaluate((a, pose_a), (b, pose_b), length).map(Evaluation::Concentric)
            }
            Endpoints::Shoulder(a, b, distance) if a.body == b.body => Some(Evaluation::Shoulder(
                shoulder::evaluate_local(a.origin, a.normal, b.point, *distance, length),
            )),
            Endpoints::Shoulder(a, b, distance) => {
                let pose_a = *placements.get(&a.body)?;
                let pose_b = *placements.get(&b.body)?;
                shoulder::evaluate(
                    (pose_a, a.origin, a.normal),
                    (pose_b, b.point),
                    *distance,
                    length,
                )
                .map(Evaluation::Shoulder)
            }
            Endpoints::Revolute(a, b) => {
                let pose_a = *placements.get(&a.body)?;
                let pose_b = *placements.get(&b.body)?;
                joint::revolute((a, pose_a), (b, pose_b), length).map(Evaluation::Revolute)
            }
            Endpoints::Slider(a, b) => {
                let pose_a = *placements.get(&a.body)?;
                let pose_b = *placements.get(&b.body)?;
                joint::slider((a, pose_a), (b, pose_b), length).map(Evaluation::Slider)
            }
        })
        .collect()
}

fn assemble_jacobian(
    mates: &[ResolvedMate],
    evaluations: &[Option<Evaluation>],
    free_bodies: &[BodyId],
) -> Vec<Vec<f64>> {
    let mut jacobian = Vec::new();
    for (mate, evaluation) in mates.iter().zip(evaluations) {
        let Some(evaluation) = evaluation else {
            continue;
        };
        let evaluation = evaluation.rows();
        let mut rows =
            vec![vec![0.0; free_bodies.len() * TANGENT_DIMENSION]; evaluation.residual.len()];
        for ((_, body), block) in mate.endpoints.ids().into_iter().zip(evaluation.jacobians) {
            if let Ok(index) = free_bodies.binary_search(&body) {
                let offset = index * TANGENT_DIMENSION;
                for (row, entries) in rows.iter_mut().zip(block) {
                    for (value, entry) in row[offset..offset + TANGENT_DIMENSION]
                        .iter_mut()
                        .zip(entries)
                    {
                        *value += entry;
                    }
                }
            }
        }
        jacobian.extend(rows);
    }
    jacobian
}

/// Solve (J Jᵀ + damping I) weights = -r by Cholesky, then form Jᵀ weights.
fn damped_step(jacobian: &[Vec<f64>], residual: &[f64], damping: f64) -> Option<Vec<f64>> {
    let rows = jacobian.len();
    let columns = jacobian.first()?.len();
    let mut lower = vec![vec![0.0; rows]; rows];
    for row in 0..rows {
        for column in 0..=row {
            let product = dot(&jacobian[row], &jacobian[column]);
            let prior = dot(&lower[row][..column], &lower[column][..column]);
            if row == column {
                let diagonal = (product + damping - prior).sqrt();
                if !diagonal.is_finite() || diagonal == 0.0 {
                    return None;
                }
                lower[row][column] = diagonal;
            } else {
                lower[row][column] = (product - prior) / lower[column][column];
            }
        }
    }

    let mut weights = vec![0.0; rows];
    for (row, entries) in lower.iter().enumerate() {
        weights[row] = (-residual[row] - dot(&entries[..row], &weights[..row])) / entries[row];
    }
    for row in (0..rows).rev() {
        let prior = lower[row + 1..]
            .iter()
            .zip(&weights[row + 1..])
            .map(|(entries, weight)| entries[row] * weight)
            .sum::<f64>();
        weights[row] = (weights[row] - prior) / lower[row][row];
    }
    let mut increment = vec![0.0; columns];
    for (row, weight) in jacobian.iter().zip(weights) {
        for (value, entry) in increment.iter_mut().zip(row) {
            *value += entry * weight;
        }
    }
    increment
        .iter()
        .all(|value| value.is_finite())
        .then_some(increment)
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(left, right)| left * right).sum()
}

fn trial_placements(
    placements: &Placements,
    free_bodies: &[BodyId],
    increment: &[f64],
    length: f64,
) -> Option<Placements> {
    let mut trial = placements.clone();
    for (body, block) in free_bodies
        .iter()
        .zip(increment.chunks_exact(TANGENT_DIMENSION))
    {
        if block.iter().any(|&value| value != 0.0) {
            let pose = trial.get_mut(body)?;
            *pose = apply_increment(*pose, block.try_into().ok()?, length)?;
        }
    }
    Some(trial)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Pose, SignedPointPlaneDistanceMate};

    #[test]
    fn slider_frame_origin_contributes_to_length_scale() {
        let frame = Reference::Frame(FrameReference {
            id: 12,
            body: 10,
            origin: [0.0, 3.0, 4.0],
            rotation: Pose::IDENTITY.rotation,
        });
        assert_eq!(length_scale(&[], [frame], [], 1.0), 5.0);
    }

    #[test]
    fn shoulder_geometry_and_signed_target_contribute_to_length_scale() {
        for scale in [1.0, 1000.0] {
            let plane = Reference::Plane(PlaneReference {
                id: 12,
                body: 10,
                origin: [0.0, 3.0 * scale, 4.0 * scale],
                normal: [0.0, 0.0, 1.0],
            });
            let point = Reference::Point(PointReference {
                id: 22,
                body: 20,
                point: [0.0, 0.0, -6.0 * scale],
            });
            let shoulder = Mate::SignedPointPlaneDistance(SignedPointPlaneDistanceMate {
                id: 101,
                plane: 12,
                point: 22,
                distance: -7.0 * scale,
            });
            assert_eq!(length_scale(&[], [plane], [], scale), 5.0 * scale);
            assert_eq!(length_scale(&[], [plane, point], [], scale), 6.0 * scale);
            assert_eq!(
                length_scale(&[], [plane, point], [shoulder], scale),
                7.0 * scale
            );
        }
    }
}
