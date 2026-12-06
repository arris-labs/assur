use crate::concentric::{Evaluation, evaluate, jacobian_scale, length_scale, numerical_rank};
use crate::geometry::{TANGENT_DIMENSION, apply_increment};
use crate::{
    Assembly, AxisReference, BodyId, MateId, Placements, ReferenceId, Tolerances, ValidationError,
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
    /// Distance from the second axis origin to the first axis line, in assembly units.
    /// Absent if evaluation failed or the distance is out of floating-point range.
    pub linear_deviation: Option<f64>,
    /// Angle between the directed axes, in radians. Absent if evaluation failed.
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
    let length = length_scale(assembly);
    let tolerances = assembly.tolerances;
    let mut placements: Placements = assembly.bodies.iter().map(|b| (b.id, b.pose)).collect();
    let mut free_bodies: Vec<_> = assembly
        .bodies
        .iter()
        .filter(|body| !body.grounded)
        .map(|body| body.id)
        .collect();
    free_bodies.sort_unstable();
    let mates = resolve_mates(assembly)?;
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
            .flat_map(|evaluation| evaluation.residual)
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
        .map(|(mate, evaluation)| MateReport {
            mate: mate.id,
            reference_a: mate.a.id,
            reference_b: mate.b.id,
            body_a: mate.a.body,
            body_b: mate.b.body,
            linear_deviation: evaluation
                .as_ref()
                .map(|value| value.linear_deviation)
                .filter(|value| value.is_finite()),
            angular_deviation: evaluation.as_ref().map(|value| value.angular_deviation),
            satisfied: evaluation.is_some_and(|value| value.is_satisfied(tolerances)),
        })
        .collect();
    Ok(SolveReport {
        outcome,
        placements,
        mates,
        freedom,
    })
}

struct ResolvedMate<'a> {
    id: MateId,
    a: &'a AxisReference,
    b: &'a AxisReference,
}

fn resolve_mates(assembly: &Assembly) -> Result<Vec<ResolvedMate<'_>>, ValidationError> {
    let references: BTreeMap<_, _> = assembly.references.iter().map(|a| (a.id, a)).collect();
    let mut mates: Vec<_> = assembly.mates.iter().collect();
    mates.sort_unstable_by_key(|mate| mate.id);
    mates
        .into_iter()
        .map(|mate| {
            let axis = |reference| {
                references
                    .get(&reference)
                    .copied()
                    .ok_or(ValidationError::MissingReference {
                        mate: mate.id,
                        reference,
                    })
            };
            Ok(ResolvedMate {
                id: mate.id,
                a: axis(mate.reference_a)?,
                b: axis(mate.reference_b)?,
            })
        })
        .collect()
}

fn evaluate_mates(
    mates: &[ResolvedMate<'_>],
    placements: &Placements,
    length: f64,
) -> Vec<Option<Evaluation>> {
    mates
        .iter()
        .map(|mate| {
            let a = *placements.get(&mate.a.body)?;
            let b = *placements.get(&mate.b.body)?;
            evaluate((mate.a, a), (mate.b, b), length)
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
        let residual = &evaluation.as_ref()?.residual;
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
        let mut rows = vec![vec![0.0; free_bodies.len() * TANGENT_DIMENSION]; TANGENT_DIMENSION];
        for (reference, block) in [
            (mate.a, &evaluation.jacobian_a),
            (mate.b, &evaluation.jacobian_b),
        ] {
            if let Ok(index) = free_bodies.binary_search(&reference.body) {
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
