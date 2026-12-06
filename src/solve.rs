use crate::concentric::{self, jacobian_scale, numerical_rank};
use crate::geometry::{TANGENT_DIMENSION, Tangent, apply_increment, norm, subtract};
use crate::shoulder;
use crate::{
    Assembly, AxisReference, Body, BodyId, Mate, MateId, MixedAssembly, Placements, PlaneReference,
    PointReference, Reference, ReferenceId, ReferenceKind, Tolerances, ValidationError,
};
use std::collections::BTreeMap;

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
    /// Both values are in assembly units.
    /// Absent if evaluation failed or the value is out of floating-point range.
    pub linear_deviation: Option<f64>,
    /// Angle between the directed axes, in radians.
    /// Absent for point-to-plane mates or if evaluation failed.
    pub angular_deviation: Option<f64>,
    pub satisfied: bool,
}

#[cfg_attr(feature = "python", pyo3::pyclass(frozen, get_all, module = "assur"))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct FreedomReport {
    /// Numerical rank of the scaled equality Jacobian.
    pub rank: usize,
    /// Instantaneous nullity of the scaled equality Jacobian.
    pub mechanism_dof: usize,
    /// Dimension of the projection of the mechanism nullspace onto each body.
    pub body_dof: BTreeMap<BodyId, usize>,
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

/// Solve an assembly of concentric and signed point-to-plane mates.
///
/// The returned placement map can be passed to the independent mixed checker.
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
    let mut placements: Placements = bodies.iter().map(|body| (body.id, body.pose)).collect();
    let mut free_bodies: Vec<_> = bodies
        .iter()
        .filter(|body| !body.grounded)
        .map(|body| body.id)
        .collect();
    free_bodies.sort_unstable();
    let evaluate_poses = |placements: &Placements| evaluate_mates(&mates, placements, length);
    let mut evaluations = evaluate_poses(&placements);
    let mut damping = INITIAL_DAMPING;
    let mut outcome = SolveOutcome::Inconclusive(InconclusiveReason::IterationLimit);
    for _ in 0..options.max_iterations {
        if is_satisfied(&evaluations, tolerances) {
            break;
        }
        if free_bodies.is_empty() {
            outcome = SolveOutcome::Inconclusive(InconclusiveReason::Stalled);
            break;
        }
        let Some(cost) = squared_cost(&evaluations) else {
            outcome = SolveOutcome::Inconclusive(InconclusiveReason::Stalled);
            break;
        };
        let jacobian = assemble_jacobian(&mates, &evaluations, &free_bodies);
        let residual: Vec<_> = evaluations
            .iter()
            .flatten()
            .flat_map(|evaluation| evaluation.rows().residual.iter().copied())
            .collect();
        let trial = damped_step(&jacobian, &residual, damping)
            .and_then(|step| trial_placements(&placements, &free_bodies, &step, length));
        if let Some(trial) = trial {
            let trial_evaluations = evaluate_poses(&trial);
            if is_satisfied(&trial_evaluations, tolerances)
                || squared_cost(&trial_evaluations).is_some_and(|trial_cost| trial_cost < cost)
            {
                placements = trial;
                evaluations = trial_evaluations;
                damping = (damping / DAMPING_FACTOR).max(MIN_DAMPING);
                continue;
            }
        }
        if damping >= MAX_DAMPING {
            outcome = SolveOutcome::Inconclusive(InconclusiveReason::Stalled);
            break;
        }
        damping = (damping * DAMPING_FACTOR).min(MAX_DAMPING);
    }

    let freedom = if is_satisfied(&evaluations, tolerances) {
        outcome = SolveOutcome::Satisfied;
        let jacobian = assemble_jacobian(&mates, &evaluations, &free_bodies);
        Some(report_freedom(&jacobian, &placements, &free_bodies))
    } else {
        None
    };
    let mates = mates
        .into_iter()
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
                satisfied: evaluation.is_some_and(|value| value.is_satisfied(tolerances)),
            }
        })
        .collect();
    Ok(SolveReport {
        outcome,
        placements,
        mates,
        freedom,
    })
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

struct ResolvedMate<'a> {
    id: MateId,
    endpoints: Endpoints<'a>,
}

enum Endpoints<'a> {
    Concentric(&'a AxisReference, &'a AxisReference),
    Shoulder(&'a PlaneReference, &'a PointReference, f64),
}

impl Endpoints<'_> {
    fn ids(&self) -> [(ReferenceId, BodyId); 2] {
        match self {
            Self::Concentric(a, b) => [(a.id, a.body), (b.id, b.body)],
            Self::Shoulder(a, b, _) => [(a.id, a.body), (b.id, b.body)],
        }
    }
}

fn resolve_mates<'a>(
    references: &'a BTreeMap<ReferenceId, Reference>,
    mates: &[Mate],
) -> Result<Vec<ResolvedMate<'a>>, ValidationError> {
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
                Reference::Axis(axis) => Ok(axis),
                other => Err(wrong_kind(other, ReferenceKind::Axis)),
            };
            let endpoints = match mate {
                Mate::Concentric(mate) => {
                    Endpoints::Concentric(axis(mate.reference_a)?, axis(mate.reference_b)?)
                }
                Mate::SignedPointPlaneDistance(mate) => {
                    let plane = match reference(mate.plane)? {
                        Reference::Plane(plane) => plane,
                        other => return Err(wrong_kind(other, ReferenceKind::Plane)),
                    };
                    let point = match reference(mate.point)? {
                        Reference::Point(point) => point,
                        other => return Err(wrong_kind(other, ReferenceKind::Point)),
                    };
                    Endpoints::Shoulder(plane, point, mate.distance)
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
}

struct Rows<'a> {
    residual: &'a [f64],
    jacobians: [&'a [Tangent]; 2],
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
        }
    }

    fn deviations(&self) -> (f64, Option<f64>) {
        match self {
            Self::Concentric(value) => (value.linear_deviation, Some(value.angular_deviation)),
            Self::Shoulder(value) => (value.linear_deviation, None),
        }
    }

    fn is_satisfied(&self, tolerances: Tolerances) -> bool {
        match self {
            Self::Concentric(value) => value.is_satisfied(tolerances),
            Self::Shoulder(value) => value.linear_deviation.abs() <= tolerances.linear,
        }
    }
}

fn evaluate_mates(
    mates: &[ResolvedMate<'_>],
    placements: &Placements,
    length: f64,
) -> Vec<Option<Evaluation>> {
    mates
        .iter()
        .map(|mate| match mate.endpoints {
            Endpoints::Concentric(a, b) => {
                let pose_a = *placements.get(&a.body)?;
                let pose_b = *placements.get(&b.body)?;
                concentric::evaluate((a, pose_a), (b, pose_b), length).map(Evaluation::Concentric)
            }
            Endpoints::Shoulder(a, b, distance) if a.body == b.body => Some(Evaluation::Shoulder(
                shoulder::evaluate_local(a.origin, a.normal, b.point, distance, length),
            )),
            Endpoints::Shoulder(a, b, distance) => {
                let pose_a = *placements.get(&a.body)?;
                let pose_b = *placements.get(&b.body)?;
                shoulder::evaluate(
                    (pose_a, a.origin, a.normal),
                    (pose_b, b.point),
                    distance,
                    length,
                )
                .map(Evaluation::Shoulder)
            }
        })
        .collect()
}

fn is_satisfied(evaluations: &[Option<Evaluation>], tolerances: Tolerances) -> bool {
    evaluations.iter().all(|evaluation| {
        evaluation
            .as_ref()
            .is_some_and(|value| value.is_satisfied(tolerances))
    })
}

fn squared_cost(evaluations: &[Option<Evaluation>]) -> Option<f64> {
    let mut cost = 0.0;
    for evaluation in evaluations {
        let residual = evaluation.as_ref()?.rows().residual;
        cost += dot(residual, residual);
    }
    cost.is_finite().then_some(cost)
}

fn assemble_jacobian(
    mates: &[ResolvedMate<'_>],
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

fn report_freedom(
    jacobian: &[Vec<f64>],
    placements: &Placements,
    free_bodies: &[BodyId],
) -> FreedomReport {
    let scale = jacobian_scale(jacobian);
    let rank = numerical_rank(jacobian, scale, None);
    let mut body_dof: BTreeMap<_, _> = placements.keys().map(|&id| (id, 0)).collect();
    for (index, &id) in free_bodies.iter().enumerate() {
        // The rank lost when deleting this block counts the constraints on
        // the body's motion that the other bodies cannot absorb.
        let rank_without_body = numerical_rank(jacobian, scale, Some(index));
        let constrained = rank.saturating_sub(rank_without_body);
        body_dof.insert(id, TANGENT_DIMENSION.saturating_sub(constrained));
    }
    FreedomReport {
        rank,
        mechanism_dof: free_bodies.len() * TANGENT_DIMENSION - rank,
        body_dof,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::SignedPointPlaneDistanceMate;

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
