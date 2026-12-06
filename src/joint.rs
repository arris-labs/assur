use crate::geometry::{Tangent, add, cross, dot, norm, rotate, scaled_difference, subtract, unit};
use crate::{AxisReference, FrameReference, Pose, Tolerances};

const X: [f64; 3] = [1.0, 0.0, 0.0];
const Y: [f64; 3] = [0.0, 1.0, 0.0];
const Z: [f64; 3] = [0.0, 0.0, 1.0];
const BASIS: [[f64; 3]; 3] = [X, Y, Z];

pub(super) struct Evaluation<const N: usize> {
    pub residual: [f64; N],
    pub jacobians: [[Tangent; N]; 2],
    pub linear_deviation: f64,
    pub angular_deviation: f64,
}

impl<const N: usize> Evaluation<N> {
    pub(super) fn is_satisfied(&self, tolerances: Tolerances) -> bool {
        self.linear_deviation <= tolerances.linear && self.angular_deviation <= tolerances.angular
    }

    fn finite(self) -> Option<Self> {
        let finite = self
            .residual
            .iter()
            .chain(self.jacobians.iter().flatten().flatten())
            .chain([&self.angular_deviation])
            .all(|value| value.is_finite());
        finite.then_some(self)
    }
}

/// Evaluate the origin gap and the same-sense axis chord of a revolute.
pub(super) fn revolute(
    a: (&AxisReference, Pose),
    b: (&AxisReference, Pose),
    length: f64,
) -> Option<Evaluation<6>> {
    let ((a, pose_a), (b, pose_b)) = (a, b);
    let origins = Origins::new((pose_a, a.origin), (pose_b, b.origin), length);
    let axis_a = rotate(unit(pose_a.rotation), unit(a.direction));
    let axis_b = rotate(unit(pose_b.rotation), unit(b.direction));
    let [lx, ly, lz] = origins.separation;
    let angular = subtract(axis_b, axis_a);
    let [ax, ay, az] = angular;
    let mut jacobians = [[[0.0; 6]; 6]; 2];
    for (column, axis) in BASIS.into_iter().enumerate() {
        let arm_a = cross(axis, origins.offset_a);
        let arm_b = cross(axis, origins.offset_b);
        let direction_a = cross(axis, axis_a);
        let direction_b = cross(axis, axis_b);
        for row in 0..3 {
            jacobians[0][row][column] = -axis[row];
            jacobians[1][row][column] = axis[row];
            jacobians[0][row][column + 3] = -arm_a[row];
            jacobians[1][row][column + 3] = arm_b[row];
            jacobians[0][row + 3][column + 3] = -direction_a[row];
            jacobians[1][row + 3][column + 3] = direction_b[row];
        }
    }
    Evaluation {
        residual: [lx, ly, lz, ax, ay, az],
        jacobians,
        linear_deviation: length * norm(origins.separation),
        angular_deviation: 2.0 * libm::atan2(norm(angular), norm(add(axis_b, axis_a))),
    }
    .finite()
}

/// Evaluate the lateral gap and the chords between frame +X and +Z.
pub(super) fn slider(
    a: (&FrameReference, Pose),
    b: (&FrameReference, Pose),
    length: f64,
) -> Option<Evaluation<9>> {
    let ((a, pose_a), (b, pose_b)) = (a, b);
    let origins = Origins::new((pose_a, a.origin), (pose_b, b.origin), length);
    let [travel_a, clock_a] = frame_axes(pose_a, a.rotation);
    let [travel_b, clock_b] = frame_axes(pose_b, b.rotation);
    let linear = cross(origins.separation, travel_a);
    let [lx, ly, lz] = linear;
    let [tx, ty, tz] = subtract(travel_b, travel_a);
    let [cx, cy, cz] = subtract(clock_b, clock_a);
    let mut jacobians = [[[0.0; 6]; 9]; 2];
    for (column, axis) in BASIS.into_iter().enumerate() {
        let direction_a = cross(axis, travel_a);
        let direction_b = cross(axis, travel_b);
        let linear_rotation_a = subtract(
            cross(origins.separation, direction_a),
            cross(cross(axis, origins.offset_a), travel_a),
        );
        let linear_rotation_b = cross(cross(axis, origins.offset_b), travel_a);
        let clock_change_a = cross(axis, clock_a);
        let clock_change_b = cross(axis, clock_b);
        for row in 0..3 {
            jacobians[0][row][column] = -direction_a[row];
            jacobians[1][row][column] = direction_a[row];
            jacobians[0][row][column + 3] = linear_rotation_a[row];
            jacobians[1][row][column + 3] = linear_rotation_b[row];
            jacobians[0][row + 3][column + 3] = -direction_a[row];
            jacobians[1][row + 3][column + 3] = direction_b[row];
            jacobians[0][row + 6][column + 3] = -clock_change_a[row];
            jacobians[1][row + 6][column + 3] = clock_change_b[row];
        }
    }
    Evaluation {
        residual: [lx, ly, lz, tx, ty, tz, cx, cy, cz],
        jacobians,
        linear_deviation: length * norm(linear),
        angular_deviation: frame_angle([travel_a, clock_a], [travel_b, clock_b]),
    }
    .finite()
}

pub(super) fn frame_axes(pose: Pose, local_rotation: [f64; 4]) -> [[f64; 3]; 2] {
    let body_rotation = unit(pose.rotation);
    let local_rotation = unit(local_rotation);
    [X, Z].map(|axis| rotate(body_rotation, rotate(local_rotation, axis)))
}

/// Measure signed travel from the ground attachment along its directed +X axis.
pub(super) fn slider_position(
    ground: (FrameReference, Pose),
    moving: (FrameReference, Pose),
    length: f64,
) -> Option<f64> {
    slider_coordinate(ground, moving, length).map(|(position, _)| position)
}

/// Evaluate slider travel and its scaled row for the moving endpoint.
pub(super) fn slider_coordinate(
    ground: (FrameReference, Pose),
    moving: (FrameReference, Pose),
    length: f64,
) -> Option<(f64, Tangent)> {
    let ((ground, ground_pose), (moving, moving_pose)) = (ground, moving);
    let origins = Origins::new(
        (ground_pose, ground.origin),
        (moving_pose, moving.origin),
        length,
    );
    let [travel, _] = frame_axes(ground_pose, ground.rotation);
    let position = length * dot(origins.separation, travel);
    let [tx, ty, tz] = travel;
    let [rx, ry, rz] = cross(origins.offset_b, travel);
    position
        .is_finite()
        .then_some((position, [tx, ty, tz, rx, ry, rz]))
}

fn frame_angle([x_a, z_a]: [[f64; 3]; 2], [x_b, z_b]: [[f64; 3]; 2]) -> f64 {
    let y_a = cross(z_a, x_a);
    let y_b = cross(z_b, x_b);
    // The skew part of the relative rotation gives 2 sin(angle) times its axis.
    let skew = add(add(cross(x_a, x_b), cross(y_a, y_b)), cross(z_a, z_b));
    let trace = dot(x_a, x_b) + dot(y_a, y_b) + dot(z_a, z_b);
    libm::atan2(norm(skew), trace - 1.0)
}

struct Origins {
    offset_a: [f64; 3],
    offset_b: [f64; 3],
    separation: [f64; 3],
}

impl Origins {
    fn new((a, origin_a): (Pose, [f64; 3]), (b, origin_b): (Pose, [f64; 3]), length: f64) -> Self {
        let offset_a = rotate(unit(a.rotation), origin_a.map(|value| value / length));
        let offset_b = rotate(unit(b.rotation), origin_b.map(|value| value / length));
        let translation = scaled_difference(b.translation, a.translation, length);
        let separation = add(translation, subtract(offset_b, offset_a));
        Self {
            offset_a,
            offset_b,
            separation,
        }
    }
}
