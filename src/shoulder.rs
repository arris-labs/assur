use crate::Pose;
use crate::geometry::{
    TANGENT_DIMENSION, Tangent, add, cross, dot, rotate, scaled_difference, subtract, unit,
};

pub(super) struct Evaluation {
    pub residual: f64,
    pub jacobian_a: Tangent,
    pub jacobian_b: Tangent,
    pub linear_deviation: f64,
}

/// Evaluate a rigidly invariant distance in the endpoints' common local frame.
pub(super) fn evaluate_local(
    origin: [f64; 3],
    normal: [f64; 3],
    point: [f64; 3],
    distance: f64,
    length: f64,
) -> Evaluation {
    let normal = unit(normal);
    let residual_at_length =
        |length| dot(normal, scaled_difference(point, origin, length)) - distance / length;
    Evaluation {
        residual: residual_at_length(length),
        jacobian_a: [0.0; TANGENT_DIMENSION],
        jacobian_b: [0.0; TANGENT_DIMENSION],
        linear_deviation: linear_deviation(residual_at_length),
    }
}

/// Evaluate the signed point-to-plane row for two independently moving endpoints.
pub(super) fn evaluate(
    plane: (Pose, [f64; 3], [f64; 3]),
    point: (Pose, [f64; 3]),
    distance: f64,
    length: f64,
) -> Option<Evaluation> {
    let (pose_a, origin, normal) = plane;
    let (pose_b, point) = point;
    let rotation_a = unit(pose_a.rotation);
    let rotation_b = unit(pose_b.rotation);
    let normal = rotate(rotation_a, unit(normal));
    let geometry_at_length = |length| {
        let offset_a = rotate(rotation_a, origin.map(|value| value / length));
        let offset_b = rotate(rotation_b, point.map(|value| value / length));
        let translation_difference =
            scaled_difference(pose_b.translation, pose_a.translation, length);
        let separation = add(translation_difference, subtract(offset_b, offset_a));
        (separation, offset_a, offset_b)
    };
    let (separation, offset_a, offset_b) = geometry_at_length(length);
    let residual = dot(normal, separation) - distance / length;

    // The plane's rotation changes both its origin and the projection direction.
    let angular_a = subtract(cross(normal, separation), cross(offset_a, normal));
    let angular_b = cross(offset_b, normal);
    let [nx, ny, nz] = normal;
    let [ax, ay, az] = angular_a;
    let [bx, by, bz] = angular_b;
    let jacobian_a = [-nx, -ny, -nz, ax, ay, az];
    let jacobian_b = [nx, ny, nz, bx, by, bz];

    if ![residual]
        .into_iter()
        .chain(jacobian_a)
        .chain(jacobian_b)
        .all(f64::is_finite)
    {
        return None;
    }
    let report_normal = unit(normal);
    Some(Evaluation {
        residual,
        jacobian_a,
        jacobian_b,
        linear_deviation: linear_deviation(|length| {
            dot(report_normal, geometry_at_length(length).0) - distance / length
        }),
    })
}

fn linear_deviation(residual_at_length: impl Fn(f64) -> f64) -> f64 {
    // Measure in caller units so the optimization scale cannot move a
    // reported deviation across the inclusive tolerance.
    let deviation = residual_at_length(1.0);
    if deviation.is_finite() {
        return deviation;
    }

    // Reduce intermediate magnitudes by a power of two if they overflow.
    const RECOVERY_LENGTH: f64 = 16.0;
    RECOVERY_LENGTH * residual_at_length(RECOVERY_LENGTH)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::apply_increment;

    #[test]
    fn shoulder_endpoint_jacobians_match_pose_finite_differences_in_both_units() {
        const STEP: f64 = 1e-5;
        const MAX_ERROR: f64 = 1e-9;

        for units_per_metre in [1.0, 1000.0] {
            let scale = |coordinates: [f64; 3]| coordinates.map(|value| value * units_per_metre);
            let length = 5.0 * units_per_metre;
            let distance = -0.75 * units_per_metre;
            let pose_a = Pose {
                translation: scale([2.0, -0.5, 1.0]),
                ..Pose::IDENTITY
            };
            let pose_b = Pose {
                translation: scale([-0.5, 1.5, 4.0]),
                ..Pose::IDENTITY
            };
            let pose_a = apply_increment(pose_a, [0.0, 0.0, 0.0, 0.3, -0.2, 0.1], length).unwrap();
            let pose_b = apply_increment(pose_b, [0.0, 0.0, 0.0, -0.2, 0.4, 0.3], length).unwrap();
            let plane = (pose_a, scale([1.0, 0.5, -0.25]), [1.0, -2.0, 3.0]);
            let point = (pose_b, scale([-0.5, 0.75, 1.0]));
            let analytic = evaluate(plane, point, distance, length).unwrap();
            let mut largest_error: f64 = 0.0;
            for (is_plane, pose, block) in [
                (true, pose_a, analytic.jacobian_a),
                (false, pose_b, analytic.jacobian_b),
            ] {
                let endpoint = if is_plane { "plane" } else { "point" };
                for (column, entry) in block.into_iter().enumerate() {
                    let residual_at = |step| {
                        let mut increment = [0.0; TANGENT_DIMENSION];
                        increment[column] = step;
                        let updated = apply_increment(pose, increment, length).unwrap();
                        let (mut plane, mut point) = (plane, point);
                        if is_plane {
                            plane.0 = updated;
                        } else {
                            point.0 = updated;
                        }
                        evaluate(plane, point, distance, length).unwrap().residual
                    };
                    let numerical = (residual_at(STEP) - residual_at(-STEP)) / (2.0 * STEP);
                    let error = (numerical - entry).abs();
                    assert!(
                        error <= MAX_ERROR,
                        "{units_per_metre} units per metre, {endpoint} column {column}: analytic {entry}, numerical {numerical}",
                    );
                    largest_error = largest_error.max(error);
                }
            }
            eprintln!("{units_per_metre} units per metre: max error {largest_error:e}");
        }
    }

    #[test]
    fn shoulder_preserves_local_offsets_at_large_common_translation() {
        let pose = Pose {
            translation: [0.0, 0.0, 2.0_f64.powi(53)],
            ..Pose::IDENTITY
        };
        let evaluation = evaluate(
            (pose, [0.0; 3], [0.0, 0.0, 1.0]),
            (pose, [0.0, 0.0, 1.0]),
            0.0,
            1.0,
        )
        .unwrap();
        assert_eq!(evaluation.residual, 1.0);
        assert_eq!(evaluation.linear_deviation, 1.0);
    }
}
