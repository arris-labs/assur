use crate::Pose;
use std::array::from_fn;

pub(super) const TANGENT_DIMENSION: usize = 6;
pub(super) type Tangent = [f64; TANGENT_DIMENSION];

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

pub(super) fn quaternion_product(
    [aw, ax, ay, az]: [f64; 4],
    [bw, bx, by, bz]: [f64; 4],
) -> [f64; 4] {
    let a = [ax, ay, az];
    let b = [bx, by, bz];
    let product = cross(a, b);
    let [x, y, z] = from_fn(|i| (aw * b[i] + bw * a[i]) + product[i]);
    [aw * bw - dot(a, b), x, y, z]
}

pub(super) fn rotate([w, x, y, z]: [f64; 4], vector: [f64; 3]) -> [f64; 3] {
    let quaternion_vector = [x, y, z];
    let twice_cross = cross(quaternion_vector, vector).map(|value| 2.0 * value);
    let double_cross = cross(quaternion_vector, twice_cross);
    from_fn(|i| vector[i] + (w * twice_cross[i] + double_cross[i]))
}

pub(super) fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    from_fn(|i| a[i] + b[i])
}

pub(super) fn subtract(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    from_fn(|i| a[i] - b[i])
}

/// Subtract before scaling to retain small differences between large coordinates.
pub(super) fn scaled_difference(a: [f64; 3], b: [f64; 3], length: f64) -> [f64; 3] {
    from_fn(|i| {
        let difference = a[i] - b[i];
        if difference.is_finite() {
            difference / length
        } else {
            a[i] / length - b[i] / length
        }
    })
}

pub(super) fn dot([ax, ay, az]: [f64; 3], [bx, by, bz]: [f64; 3]) -> f64 {
    ax * bx + ay * by + az * bz
}

pub(super) fn cross([ax, ay, az]: [f64; 3], [bx, by, bz]: [f64; 3]) -> [f64; 3] {
    [ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx]
}

pub(super) fn norm(vector: [f64; 3]) -> f64 {
    let largest = largest_component(vector);
    if largest == 0.0 || !largest.is_finite() {
        return largest;
    }
    let scaled = vector.map(|value| value / largest);
    largest * dot(scaled, scaled).sqrt()
}

pub(super) fn unit<const N: usize>(vector: [f64; N]) -> [f64; N] {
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
