use crate::Pose;
use crate::geometry::{Tangent, cross, dot, rotate, subtract, unit};
use std::f64::consts::{PI, TAU};

const MIN_PROJECTION_SQUARED: f64 = 0.25;
const CHART_RADIUS: f64 = PI - 1e-12;

/// Normalize a body-local registration and check its projection onto the axis plane.
/// The axis comes from a validated reference.
pub(super) fn registered_direction(axis: [f64; 3], direction: [f64; 3]) -> Option<[f64; 3]> {
    if !direction.into_iter().all(f64::is_finite) || direction == [0.0; 3] {
        return None;
    }
    let direction = unit(direction);
    project(unit(axis), direction)?;
    Some(direction)
}

#[derive(Debug)]
pub(super) struct Geometry {
    axis: [f64; 3],
    bore_projection: [f64; 3],
    shaft_direction: [f64; 3],
}

pub(super) struct Evaluation {
    pub phase: f64,
    pub jacobian: Tangent,
}

impl Geometry {
    /// Fix the world bore axis and angular zero from the validated grounded pose
    /// and normalized local registrations.
    pub(super) fn new(
        bore_pose: Pose,
        bore_axis: [f64; 3],
        bore_direction: [f64; 3],
        shaft_direction: [f64; 3],
    ) -> Option<Self> {
        let rotation = unit(bore_pose.rotation);
        let axis = unit(rotate(rotation, unit(bore_axis)));
        let (bore_projection, _) = project(axis, rotate(rotation, bore_direction))?;
        Some(Self {
            axis,
            bore_projection,
            shaft_direction,
        })
    }

    /// Measure the principal phase and its free-shaft tangent row in world coordinates.
    pub(super) fn evaluate(&self, shaft_pose: Pose) -> Option<Evaluation> {
        let direction = rotate(unit(shaft_pose.rotation), self.shaft_direction);
        let (projection, squared_length) = project(self.axis, direction)?;
        let sine = dot(self.axis, cross(self.bore_projection, projection));
        let cosine = dot(self.bore_projection, projection);
        // Canonicalize signed zero so an exact half turn measures as +π.
        let phase = libm::atan2(sine + 0.0, cosine);

        // Rewrite n · (p × (ω × d)) as ω · (d × (n × p)) for the three columns.
        let angular = cross(direction, cross(self.axis, projection));
        let [x, y, z] = angular.map(|value| value / squared_length);
        Some(Evaluation {
            phase,
            jacobian: [0.0, 0.0, 0.0, x, y, z],
        })
    }
}

fn project(axis: [f64; 3], direction: [f64; 3]) -> Option<([f64; 3], f64)> {
    let axial_component = dot(axis, direction);
    let projection = subtract(direction, axis.map(|value| axial_component * value));
    let squared_length = dot(projection, projection);
    (squared_length >= MIN_PROJECTION_SQUARED).then_some((projection, squared_length))
}

/// Keep the target and trials in the same open chart about the accepted phase.
pub(super) struct AngleChart {
    anchor: f64,
    target_offset: f64,
}

impl AngleChart {
    /// The caller validates that the target and the measured anchor are principal angles.
    pub(super) fn new(anchor: f64, target: f64) -> Option<Self> {
        Some(Self {
            anchor,
            target_offset: chart_offset(anchor, target)?,
        })
    }

    pub(super) fn residual(&self, phase: f64) -> Option<f64> {
        Some(self.offset(phase)? - self.target_offset)
    }

    pub(super) fn offset(&self, phase: f64) -> Option<f64> {
        chart_offset(self.anchor, phase)
    }

    pub(super) fn span(&self) -> f64 {
        self.target_offset.abs()
    }

    pub(super) fn interpolate(&self, fraction: f64) -> f64 {
        principal(self.anchor + fraction * self.target_offset)
    }
}

/// Signed nearest-arc offset between principal angles, excluding the half-turn guard band.
pub(super) fn chart_offset(anchor: f64, phase: f64) -> Option<f64> {
    let offset = principal(phase - anchor);
    (offset.abs() < CHART_RADIUS).then_some(offset)
}

/// Reduce an angle in [-2π, 2π] into [-π, π].
pub(super) fn principal(angle: f64) -> f64 {
    if angle > PI {
        angle - TAU
    } else if angle < -PI {
        angle + TAU
    } else {
        angle
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Reference;
    use crate::fixture::{concentric_fixture, scale_assembly_lengths};
    use crate::geometry::{TANGENT_DIMENSION, apply_increment};
    use crate::solve::length_scale;

    const X: [f64; 3] = [1.0, 0.0, 0.0];
    const Z: [f64; 3] = [0.0, 0.0, 1.0];

    #[test]
    fn spin_jacobian_matches_world_pose_finite_differences_in_both_units() {
        const STEP: f64 = 1e-5;
        const MAX_ERROR: f64 = 1e-9;

        for units_per_metre in [1.0, 1000.0] {
            let (mut assembly, _) = concentric_fixture();
            scale_assembly_lengths(&mut assembly, units_per_metre);
            let length = length_scale(
                &assembly.bodies,
                assembly.references.iter().copied().map(Reference::Axis),
                [],
                assembly.tolerances.linear,
            );
            let [bore, shaft] = assembly.references.as_slice() else {
                panic!("expected bore and shaft axes");
            };
            let housing = assembly.bodies[0].pose;
            let seated = Pose {
                translation: bore.origin,
                ..Pose::IDENTITY
            };
            let tilted_housing =
                apply_increment(housing, [0.0, 0.0, 0.0, 0.2, -0.3, 0.15], length).unwrap();
            let tilted_shaft = assembly.bodies[1].pose;
            for (name, housing, shaft_pose, shaft_radial) in [
                ("seated", housing, seated, X),
                ("tilted", tilted_housing, tilted_shaft, [2.0, -0.5, 0.75]),
            ] {
                let bore_direction = registered_direction(bore.direction, X).unwrap();
                let shaft_direction = registered_direction(shaft.direction, shaft_radial).unwrap();
                let geometry =
                    Geometry::new(housing, bore.direction, bore_direction, shaft_direction)
                        .unwrap();
                let evaluation = geometry.evaluate(shaft_pose).unwrap();
                let chart = AngleChart::new(evaluation.phase, PI / 8.0).unwrap();
                let mut largest_error: f64 = 0.0;
                for (column, entry) in evaluation.jacobian.into_iter().enumerate() {
                    let residual_at = |step| {
                        let mut increment = [0.0; TANGENT_DIMENSION];
                        increment[column] = step;
                        let updated = apply_increment(shaft_pose, increment, length).unwrap();
                        let phase = geometry.evaluate(updated).unwrap().phase;
                        chart.residual(phase).unwrap()
                    };
                    let numerical = (residual_at(STEP) - residual_at(-STEP)) / (2.0 * STEP);
                    let error = (entry - numerical).abs();
                    assert!(
                        error <= MAX_ERROR,
                        "{name}, {units_per_metre} units per metre, column {column}: analytic {entry}, numerical {numerical}",
                    );
                    largest_error = largest_error.max(error);
                }
                eprintln!("{name}, {units_per_metre} units per metre: max error {largest_error:e}");
            }
        }
    }

    #[test]
    fn spin_registration_and_world_projection_enforce_conditioning() {
        let smallest = f64::from_bits(1);
        for magnitude in [smallest, 1.0, f64::MAX] {
            assert_eq!(registered_direction(Z, [magnitude, 0.0, 0.0]), Some(X));
        }
        for invalid in [
            [0.0; 3],
            [f64::INFINITY, 0.0, 0.0],
            [1.0, f64::NAN, 0.0],
            Z,
            [1.0, 0.0, 2.0],
        ] {
            assert!(registered_direction(Z, invalid).is_none());
        }
        assert!(project(Z, [0.5, 0.0, 0.75_f64.sqrt()]).is_some());

        let geometry = Geometry::new(Pose::IDENTITY, Z, X, X).unwrap();
        let near_axial_rotation =
            apply_increment(Pose::IDENTITY, [0.0, 0.0, 0.0, 0.0, 2.0, 0.0], 1.0).unwrap();
        assert!(geometry.evaluate(near_axial_rotation).is_none());
    }

    #[test]
    fn spin_chart_crosses_principal_wrap_and_guards_half_turns() {
        let geometry = Geometry::new(Pose::IDENTITY, Z, X, X).unwrap();
        for sense in [-1.0, 1.0] {
            let quarter_turn = Pose {
                rotation: [1.0, 0.0, 0.0, sense]
                    .map(|value| value * std::f64::consts::FRAC_1_SQRT_2),
                ..Pose::IDENTITY
            };
            let phase = geometry.evaluate(quarter_turn).unwrap().phase;
            assert!((phase - sense * PI / 2.0).abs() <= 1e-14);
        }
        let half_turn = Pose {
            rotation: [0.0, 0.0, 0.0, 1.0],
            ..Pose::IDENTITY
        };
        assert_eq!(geometry.evaluate(half_turn).unwrap().phase, PI);
        let before_wrap = 7.0 * PI / 8.0;
        let after_wrap = -before_wrap;
        let forward = AngleChart::new(before_wrap, after_wrap).unwrap();
        let reverse = AngleChart::new(after_wrap, before_wrap).unwrap();
        assert!((forward.residual(before_wrap).unwrap() + PI / 4.0).abs() <= 1e-14);
        assert!((reverse.residual(after_wrap).unwrap() - PI / 4.0).abs() <= 1e-14);

        let step = 1e-5;
        let phase_at = |step| {
            let pose = apply_increment(half_turn, [0.0, 0.0, 0.0, 0.0, 0.0, step], 1.0).unwrap();
            geometry.evaluate(pose).unwrap().phase
        };
        let (plus, minus) = (phase_at(step), phase_at(-step));
        assert!(plus < 0.0 && minus > 0.0);
        let derivative =
            (forward.residual(plus).unwrap() - forward.residual(minus).unwrap()) / (2.0 * step);
        assert!((derivative - geometry.evaluate(half_turn).unwrap().jacobian[5]).abs() <= 1e-9);

        let zero = AngleChart::new(0.0, 0.0).unwrap();
        for angle in [PI, -PI, PI - 0.5e-12, -PI + 0.5e-12] {
            assert!(AngleChart::new(0.0, angle).is_none());
            assert!(zero.residual(angle).is_none());
        }
        assert!(AngleChart::new(0.0, PI - 2e-12).is_some());
        assert_eq!(AngleChart::new(PI, -PI).unwrap().residual(PI), Some(0.0));
    }
}
