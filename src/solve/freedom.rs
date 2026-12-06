use super::ResolvedMate;
use crate::concentric::{jacobian_scale, numerical_rank};
use crate::geometry::TANGENT_DIMENSION;
use crate::{BodyId, Placements};
use std::collections::{BTreeMap, BTreeSet};

#[cfg_attr(feature = "python", pyo3::pyclass(frozen, get_all, module = "assur"))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct FreedomReport {
    /// Numerical rank of the scaled equality Jacobian.
    pub rank: usize,
    /// Instantaneous nullity of the scaled equality Jacobian.
    pub mechanism_dof: usize,
    /// Dimension of the projection of the mechanism nullspace onto each body.
    pub body_dof: BTreeMap<BodyId, usize>,
    /// Ungrounded connected components keyed by their lowest body ID.
    pub floating_components: BTreeMap<BodyId, FloatingComponentFreedom>,
}

#[cfg_attr(feature = "python", pyo3::pyclass(frozen, get_all, module = "assur"))]
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct FloatingComponentFreedom {
    /// Body IDs in ascending order.
    pub bodies: Vec<BodyId>,
    /// Common translations and rotations of all component members.
    pub rigid_dof: usize,
    /// Instantaneous freedom with the common rigid motion factored out.
    pub internal_dof: usize,
}

pub(super) fn report_freedom(
    jacobian: &[Vec<f64>],
    placements: &Placements,
    free_bodies: &[BodyId],
    mates: &[ResolvedMate],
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
        floating_components: floating_components(jacobian, scale, free_bodies, mates),
    }
}

fn floating_components(
    jacobian: &[Vec<f64>],
    scale: f64,
    free_bodies: &[BodyId],
    mates: &[ResolvedMate],
) -> BTreeMap<BodyId, FloatingComponentFreedom> {
    let mut neighbours: BTreeMap<BodyId, Vec<BodyId>> = BTreeMap::new();
    for mate in mates {
        let [(_, a), (_, b)] = mate.endpoints.ids();
        neighbours.entry(a).or_default().push(b);
        neighbours.entry(b).or_default().push(a);
    }

    let free_indices: BTreeMap<_, _> = free_bodies
        .iter()
        .enumerate()
        .map(|(index, &body)| (body, index))
        .collect();
    let mut visited = BTreeSet::new();
    let mut floating = BTreeMap::new();
    for &first in free_bodies {
        if !visited.insert(first) {
            continue;
        }
        let mut pending = vec![first];
        let mut bodies = Vec::new();
        let mut grounded = false;
        while let Some(body) = pending.pop() {
            bodies.push(body);
            grounded |= !free_indices.contains_key(&body);
            if let Some(adjacent) = neighbours.get(&body) {
                pending.extend(adjacent.iter().copied().filter(|id| visited.insert(*id)));
            }
        }
        if grounded {
            continue;
        }

        bodies.sort_unstable();
        // Hold the lowest-ID member fixed when measuring internal motion.
        // This removes the common rigid modes even at a tolerance-limited pose.
        let columns: Vec<_> = bodies[1..]
            .iter()
            .flat_map(|id| {
                let start = free_indices[id] * TANGENT_DIMENSION;
                start..start + TANGENT_DIMENSION
            })
            .collect();
        let internal_rows: Vec<_> = jacobian
            .iter()
            .filter(|row| columns.iter().any(|&column| row[column] != 0.0))
            .map(|row| columns.iter().map(|&column| row[column]).collect())
            .collect();
        let internal_rank = if internal_rows.is_empty() {
            0
        } else {
            numerical_rank(&internal_rows, scale, None)
        };
        floating.insert(
            first,
            FloatingComponentFreedom {
                bodies,
                rigid_dof: TANGENT_DIMENSION,
                internal_dof: columns.len() - internal_rank,
            },
        );
    }
    floating
}
