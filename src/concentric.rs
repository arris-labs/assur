use crate::{Assembly, AxisReference, Pose, Tolerances};
use std::array::from_fn;

pub(super) const TANGENT_DIMENSION: usize = 6;
const RANK_RELATIVE_THRESHOLD: f64 = 1e-10;
const BASIS: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

pub(super) type Tangent = [f64; TANGENT_DIMENSION];
pub(super) type JacobianBlock = [Tangent; TANGENT_DIMENSION];

pub(super) struct Evaluation {
    pub residual: [f64; 6],
    pub jacobian_a: JacobianBlock,
    pub jacobian_b: JacobianBlock,
    pub linear_deviation: f64,
    pub angular_deviation: f64,
}

impl Evaluation {
    pub(super) fn is_satisfied(&self, tolerances: Tolerances) -> bool {
        self.linear_deviation <= tolerances.linear && self.angular_deviation <= tolerances.angular
    }
}

/// Fix the length scale from the validated authored assembly, before any updates.
pub(super) fn length_scale(assembly: &Assembly) -> f64 {
    let mut scale = assembly.tolerances.linear;
    if let Some(anchor) = assembly.bodies.iter().min_by_key(|body| body.id) {
        for body in &assembly.bodies {
            scale = scale.max(norm(subtract(
                body.pose.translation,
                anchor.pose.translation,
            )));
        }
    }
    for axis in &assembly.references {
        scale = scale.max(norm(axis.origin));
    }
    scale.min(f64::MAX)
}

/// Apply a scaled translation and a left rotation about the body origin.
pub(super) fn apply_increment(pose: Pose, increment: Tangent, length: f64) -> Option<Pose> {
    let [ux, uy, uz, wx, wy, wz] = increment;
    let delta = unit([1.0, 0.5 * wx, 0.5 * wy, 0.5 * wz]);
    let rotation = unit(quaternion_product(delta, pose.rotation));
    let translation = add(pose.translation, [ux, uy, uz].map(|value| length * value));
    let updated = Pose {
        rotation,
        translation,
    };
    updated.validate().ok()?;
    Some(updated)
}

/// Evaluate both endpoint blocks before assembly into free-body columns.
pub(super) fn evaluate(
    a: (&AxisReference, Pose),
    b: (&AxisReference, Pose),
    length: f64,
) -> Option<Evaluation> {
    let (reference_a, pose_a) = a;
    let (reference_b, pose_b) = b;
    let a = world_axis(reference_a, pose_a, length);
    let b = world_axis(reference_b, pose_b, length);
    let translation_difference = from_fn(|i| {
        let difference = pose_b.translation[i] - pose_a.translation[i];
        if difference.is_finite() {
            difference / length
        } else {
            pose_b.translation[i] / length - pose_a.translation[i] / length
        }
    });
    let separation = add(translation_difference, subtract(b.offset, a.offset));
    let linear = cross(separation, a.direction);
    let angular = subtract(b.direction, a.direction);
    let linear_deviation = length * norm(linear);
    let angular_deviation = 2.0 * libm::atan2(norm(angular), norm(add(b.direction, a.direction)));
    let [lx, ly, lz] = linear;
    let [ax, ay, az] = angular;
    let residual = [lx, ly, lz, ax, ay, az];

    let mut jacobian_a = [[0.0; 6]; 6];
    let mut jacobian_b = [[0.0; 6]; 6];
    for (column, axis) in BASIS.into_iter().enumerate() {
        let direction_change_a = cross(axis, a.direction);
        let direction_change_b = cross(axis, b.direction);
        let linear_rotation_a = subtract(
            cross(separation, direction_change_a),
            cross(cross(axis, a.offset), a.direction),
        );
        let linear_rotation_b = cross(cross(axis, b.offset), a.direction);
        for row in 0..3 {
            jacobian_a[row][column] = -direction_change_a[row];
            jacobian_b[row][column] = direction_change_a[row];
            jacobian_a[row][column + 3] = linear_rotation_a[row];
            jacobian_b[row][column + 3] = linear_rotation_b[row];
            jacobian_a[row + 3][column + 3] = -direction_change_a[row];
            jacobian_b[row + 3][column + 3] = direction_change_b[row];
        }
    }

    if !residual
        .into_iter()
        .chain(jacobian_a.into_iter().flatten())
        .chain(jacobian_b.into_iter().flatten())
        .chain([angular_deviation])
        .all(f64::is_finite)
    {
        return None;
    }
    Some(Evaluation {
        residual,
        jacobian_a,
        jacobian_b,
        linear_deviation,
        angular_deviation,
    })
}

/// Maximum absolute entry of a finite Jacobian.
pub(super) fn jacobian_scale(jacobian: &[Vec<f64>]) -> f64 {
    jacobian
        .iter()
        .flatten()
        .map(|value| value.abs())
        .fold(0.0, f64::max)
}

/// Numerical rank with an optional body block omitted, at the full matrix's cutoff.
pub(super) fn numerical_rank(
    jacobian: &[Vec<f64>],
    scale: f64,
    omitted_body: Option<usize>,
) -> usize {
    if scale == 0.0 {
        return 0;
    }
    let mut matrix: Vec<Vec<f64>> = jacobian
        .iter()
        .map(|row| {
            row.iter()
                .enumerate()
                .filter(|(column, _)| Some(column / TANGENT_DIMENSION) != omitted_body)
                .map(|(_, value)| value / scale)
                .collect()
        })
        .collect();
    let columns = matrix[0].len();
    for diagonal in 0..matrix.len().min(columns) {
        let (mut pivot_row, mut pivot_column) = (diagonal, diagonal);
        let mut largest = 0.0;
        for (row, entries) in matrix.iter().enumerate().skip(diagonal) {
            for (column, value) in entries.iter().enumerate().skip(diagonal) {
                if value.abs() > largest {
                    largest = value.abs();
                    (pivot_row, pivot_column) = (row, column);
                }
            }
        }
        if largest <= RANK_RELATIVE_THRESHOLD {
            return diagonal;
        }
        matrix.swap(diagonal, pivot_row);
        for row in &mut matrix {
            row.swap(diagonal, pivot_column);
        }
        let (processed, remaining) = matrix.split_at_mut(diagonal + 1);
        let pivot = &processed[diagonal];
        for row in remaining {
            let factor = row[diagonal] / pivot[diagonal];
            for (value, pivot_value) in row[diagonal + 1..].iter_mut().zip(&pivot[diagonal + 1..]) {
                *value -= factor * pivot_value;
            }
        }
    }
    matrix.len().min(columns)
}

struct WorldAxis {
    /// Rotated local origin divided by the characteristic length.
    offset: [f64; 3],
    direction: [f64; 3],
}

fn world_axis(axis: &AxisReference, pose: Pose, length: f64) -> WorldAxis {
    let rotation = unit(pose.rotation);
    WorldAxis {
        offset: rotate(rotation, axis.origin.map(|value| value / length)),
        direction: rotate(rotation, unit(axis.direction)),
    }
}

fn quaternion_product([aw, ax, ay, az]: [f64; 4], [bw, bx, by, bz]: [f64; 4]) -> [f64; 4] {
    let a = [ax, ay, az];
    let b = [bx, by, bz];
    let product = cross(a, b);
    let [x, y, z] = from_fn(|i| (aw * b[i] + bw * a[i]) + product[i]);
    [aw * bw - dot(a, b), x, y, z]
}

fn rotate([w, x, y, z]: [f64; 4], vector: [f64; 3]) -> [f64; 3] {
    let quaternion_vector = [x, y, z];
    let twice_cross = cross(quaternion_vector, vector).map(|value| 2.0 * value);
    let double_cross = cross(quaternion_vector, twice_cross);
    from_fn(|i| vector[i] + (w * twice_cross[i] + double_cross[i]))
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    from_fn(|i| a[i] + b[i])
}

fn subtract(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    from_fn(|i| a[i] - b[i])
}

fn dot([ax, ay, az]: [f64; 3], [bx, by, bz]: [f64; 3]) -> f64 {
    ax * bx + ay * by + az * bz
}

fn cross([ax, ay, az]: [f64; 3], [bx, by, bz]: [f64; 3]) -> [f64; 3] {
    [ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx]
}

fn norm(vector: [f64; 3]) -> f64 {
    let largest = largest_component(vector);
    if largest == 0.0 || !largest.is_finite() {
        return largest;
    }
    let scaled = vector.map(|value| value / largest);
    largest * dot(scaled, scaled).sqrt()
}

fn unit<const N: usize>(vector: [f64; N]) -> [f64; N] {
    let largest = largest_component(vector);
    let scaled = vector.map(|value| value / largest);
    let norm = scaled
        .into_iter()
        .map(|value| value * value)
        .sum::<f64>()
        .sqrt();
    scaled.map(|value| value / norm)
}

fn largest_component<const N: usize>(vector: [f64; N]) -> f64 {
    vector.into_iter().map(f64::abs).fold(0.0, f64::max)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fixture::concentric_fixture;
    use std::f64::consts::PI;

    fn scale_pose(pose: Pose, units_per_metre: f64) -> Pose {
        Pose {
            translation: pose.translation.map(|value| value * units_per_metre),
            ..pose
        }
    }

    fn scale_assembly(assembly: &mut Assembly, units_per_metre: f64) {
        for body in &mut assembly.bodies {
            body.pose = scale_pose(body.pose, units_per_metre);
        }
        for reference in &mut assembly.references {
            reference.origin = reference.origin.map(|value| value * units_per_metre);
        }
        assembly.tolerances.linear *= units_per_metre;
    }

    #[test]
    fn measures_concentric_candidates_and_aligned_rank_in_both_units() {
        for units_per_metre in [1.0, 1000.0] {
            let (mut assembly, candidates) = concentric_fixture();
            scale_assembly(&mut assembly, units_per_metre);
            let length = length_scale(&assembly);
            assert!((length / units_per_metre - 29.0_f64.sqrt()).abs() < 1e-14);
            let [a, b] = assembly.references.as_slice() else {
                panic!("expected two axis references");
            };
            let fixed = (a, assembly.bodies[0].pose);
            let initial = evaluate(fixed, (b, assembly.bodies[1].pose), length).unwrap();
            assert!((initial.linear_deviation / units_per_metre - 5.0_f64.sqrt()).abs() < 1e-14);
            assert!((initial.angular_deviation - PI / 6.0).abs() < 1e-14);
            assert!(!initial.is_satisfied(assembly.tolerances));

            for candidate in candidates {
                let pose = scale_pose(candidate.shaft_pose.into(), units_per_metre);
                let evaluation = evaluate(fixed, (b, pose), length).unwrap();
                let linear = evaluation.linear_deviation / units_per_metre;
                let angular = evaluation.angular_deviation;
                assert!(
                    (linear - candidate.linear_deviation).abs() < 1e-14,
                    "{}",
                    candidate.name
                );
                assert!(
                    (angular - candidate.angular_deviation).abs() < 1e-14,
                    "{}",
                    candidate.name
                );
                assert_eq!(
                    evaluation.is_satisfied(assembly.tolerances),
                    candidate.satisfied,
                    "{}",
                    candidate.name,
                );
                if candidate.name == "aligned" {
                    let rows = evaluation.jacobian_b.map(|row| row.to_vec());
                    assert_eq!(numerical_rank(&rows, jacobian_scale(&rows), None), 4);
                    assert!(rows.iter().all(|row| row[2] == 0.0 && row[5] == 0.0));
                }
            }
        }
    }

    #[test]
    fn concentric_endpoint_jacobians_match_pose_finite_differences_in_both_units() {
        const STEP: f64 = 1e-5;
        const MAX_ERROR: f64 = 1e-9;

        for units_per_metre in [1.0, 1000.0] {
            let (mut assembly, _) = concentric_fixture();
            scale_assembly(&mut assembly, units_per_metre);
            let length = length_scale(&assembly);
            let [a, b] = assembly.references.as_slice() else {
                panic!("expected two axis references");
            };
            let pose_a = assembly.bodies[0].pose;
            let pose_b = assembly.bodies[1].pose;
            // Also rotate the first reference and give the shaft axis a lever arm.
            let tilted_a = apply_increment(pose_a, [0.0, 0.0, 0.0, 0.2, 0.0, 0.1], length).unwrap();
            let offset_b = AxisReference {
                origin: [0.5, 0.75, -1.0].map(|value| value * units_per_metre),
                ..*b
            };
            for (name, a, b) in [
                ("authored", (a, pose_a), (b, pose_b)),
                ("offset", (a, tilted_a), (&offset_b, pose_b)),
            ] {
                let analytic = evaluate(a, b, length).unwrap();
                let mut largest_error: f64 = 0.0;
                for (first_endpoint, block) in
                    [(true, analytic.jacobian_a), (false, analytic.jacobian_b)]
                {
                    let (axis, pose) = if first_endpoint { a } else { b };
                    for column in 0..TANGENT_DIMENSION {
                        let residual_at = |step| {
                            let mut increment = [0.0; TANGENT_DIMENSION];
                            increment[column] = step;
                            let updated = (axis, apply_increment(pose, increment, length).unwrap());
                            let (a, b) = if first_endpoint {
                                (updated, b)
                            } else {
                                (a, updated)
                            };
                            evaluate(a, b, length).unwrap().residual
                        };
                        let plus = residual_at(STEP);
                        let minus = residual_at(-STEP);
                        for (row, entries) in block.iter().enumerate() {
                            let numerical = (plus[row] - minus[row]) / (2.0 * STEP);
                            let error = (numerical - entries[column]).abs();
                            assert!(
                                error <= MAX_ERROR,
                                "{name}, units {units_per_metre}, endpoint {axis:?}, row {row}, column {column}: analytic {}, numerical {numerical}",
                                entries[column],
                            );
                            largest_error = largest_error.max(error);
                        }
                    }
                }
                eprintln!("{name}, {units_per_metre} units per metre: max error {largest_error:e}");
            }
        }
    }

    #[test]
    fn concentric_rank_threshold_counts_independent_pivots() {
        for units in [1.0, 1000.0] {
            let near_dependent =
                |delta| vec![vec![units, units], vec![units, units * (1.0 + delta)]];
            let rank = |delta| {
                let rows = near_dependent(delta);
                numerical_rank(&rows, jacobian_scale(&rows), None)
            };
            assert_eq!(rank(1e-9), 2);
            assert_eq!(rank(1e-11), 1);
        }
        assert_eq!(numerical_rank(&[vec![0.0; 6]; 1], 0.0, None), 0);
    }
}
