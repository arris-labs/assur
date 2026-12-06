//! Independently measure an assembly at caller-supplied placements.

#![forbid(unsafe_code)]

use assur::{
    Assembly, AxisReference, BodyId, MateId, Placements, Pose, PoseError, ReferenceId,
    ValidationError,
};
use std::{collections::BTreeMap, error::Error, fmt};

#[derive(Clone, Debug, PartialEq)]
pub struct CheckReport {
    /// Grounded bodies whose candidate placement differs, ordered by body ID.
    pub grounded_violations: Vec<BodyId>,
    /// Measurements ordered by mate ID.
    pub mates: Vec<MateMeasurement>,
}

impl CheckReport {
    pub fn is_satisfied(&self) -> bool {
        self.grounded_violations.is_empty() && self.mates.iter().all(|mate| mate.satisfied)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MateMeasurement {
    pub mate: MateId,
    pub reference_a: ReferenceId,
    pub reference_b: ReferenceId,
    pub body_a: BodyId,
    pub body_b: BodyId,
    /// Distance from the second axis origin to the first axis line, in assembly units.
    pub linear_deviation: f64,
    /// Angle between the directed axes, in radians in `[0, π]`.
    pub angular_deviation: f64,
    pub satisfied: bool,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CheckError {
    InvalidAssembly(ValidationError),
    MissingPlacement { body: BodyId },
    UnknownPlacement { body: BodyId },
    InvalidPlacement { body: BodyId, error: PoseError },
    NonFiniteMeasurement { mate: MateId },
}

impl fmt::Display for CheckError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::InvalidAssembly(error) => error.fmt(formatter),
            Self::MissingPlacement { body } => {
                write!(formatter, "missing placement for body {body}")
            }
            Self::UnknownPlacement { body } => {
                write!(formatter, "placement for unknown body {body}")
            }
            Self::InvalidPlacement { body, error } => write!(
                formatter,
                "invalid candidate placement for body {body}: {error}"
            ),
            Self::NonFiniteMeasurement { mate } => {
                write!(formatter, "measurement for mate {mate} is out of range")
            }
        }
    }
}

impl Error for CheckError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::InvalidAssembly(error) => Some(error),
            Self::InvalidPlacement { error, .. } => Some(error),
            _ => None,
        }
    }
}

/// Verify candidate placements and measure the authored mates directly.
pub fn check(assembly: &Assembly, placements: &Placements) -> Result<CheckReport, CheckError> {
    assembly.validate().map_err(CheckError::InvalidAssembly)?;

    let bodies: BTreeMap<_, _> = assembly.bodies.iter().map(|body| (body.id, body)).collect();
    let mut grounded_violations = Vec::new();
    for (&id, body) in &bodies {
        let candidate = placement(placements, id)?;
        candidate
            .validate()
            .map_err(|error| CheckError::InvalidPlacement { body: id, error })?;
        if body.grounded && !same_placement(candidate, body.pose) {
            grounded_violations.push(id);
        }
    }
    for &body in placements.keys() {
        if !bodies.contains_key(&body) {
            return Err(CheckError::UnknownPlacement { body });
        }
    }

    let axes: BTreeMap<_, _> = assembly
        .references
        .iter()
        .map(|axis| (axis.id, axis))
        .collect();
    let mut mates: Vec<_> = assembly.mates.iter().collect();
    mates.sort_unstable_by_key(|mate| mate.id);
    let mut measurements = Vec::with_capacity(mates.len());
    for mate in mates {
        let [a, b] = [mate.reference_a, mate.reference_b].map(|reference| {
            axes.get(&reference)
                .copied()
                .ok_or(CheckError::InvalidAssembly(
                    ValidationError::MissingReference {
                        mate: mate.id,
                        reference,
                    },
                ))
        });
        let (a, b) = (a?, b?);
        let pose_a = placement(placements, a.body)?;
        let pose_b = placement(placements, b.body)?;
        let (offset_a, direction_a) = rotated_axis(a, pose_a);
        let (offset_b, direction_b) = rotated_axis(b, pose_b);
        let separation = std::array::from_fn(|i| {
            let ta = pose_a.translation[i];
            let tb = pose_b.translation[i];
            // Cancel common translations before adding the rotated local offsets.
            let relative = (tb - ta) + (offset_b[i] - offset_a[i]);
            if relative.is_finite() {
                relative
            } else {
                // Individual world origins can be finite when a relative term overflows.
                (tb + offset_b[i]) - (ta + offset_a[i])
            }
        });
        let linear_deviation = norm(cross(separation, direction_a));
        let angular_deviation = libm::atan2(
            norm(cross(direction_a, direction_b)),
            dot(direction_a, direction_b),
        );
        if !linear_deviation.is_finite() || !angular_deviation.is_finite() {
            return Err(CheckError::NonFiniteMeasurement { mate: mate.id });
        }
        measurements.push(MateMeasurement {
            mate: mate.id,
            reference_a: a.id,
            reference_b: b.id,
            body_a: a.body,
            body_b: b.body,
            linear_deviation,
            angular_deviation,
            satisfied: linear_deviation <= assembly.tolerances.linear
                && angular_deviation <= assembly.tolerances.angular,
        });
    }

    Ok(CheckReport {
        grounded_violations,
        mates: measurements,
    })
}

fn placement(placements: &Placements, body: BodyId) -> Result<Pose, CheckError> {
    placements
        .get(&body)
        .copied()
        .ok_or(CheckError::MissingPlacement { body })
}

fn same_placement(candidate: Pose, authored: Pose) -> bool {
    candidate.translation == authored.translation
        && (candidate.rotation == authored.rotation
            || candidate.rotation == authored.rotation.map(|component| -component))
}

fn rotated_axis(axis: &AxisReference, pose: Pose) -> ([f64; 3], [f64; 3]) {
    let [w, x, y, z] = pose.rotation;
    let inverse_norm = (w * w + x * x + y * y + z * z).sqrt().recip();
    let rotation = pose.rotation.map(|component| component * inverse_norm);
    let offset = rotate(rotation, axis.origin);
    let direction = unit(rotate(rotation, unit(axis.direction)));
    (offset, direction)
}

fn rotate([w, x, y, z]: [f64; 4], vector: [f64; 3]) -> [f64; 3] {
    let quaternion_vector = [x, y, z];
    let twice_cross = cross(quaternion_vector, vector).map(|component| 2.0 * component);
    let double_cross = cross(quaternion_vector, twice_cross);
    std::array::from_fn(|i| vector[i] + (w * twice_cross[i] + double_cross[i]))
}

fn dot([ax, ay, az]: [f64; 3], [bx, by, bz]: [f64; 3]) -> f64 {
    ax * bx + ay * by + az * bz
}

fn cross([ax, ay, az]: [f64; 3], [bx, by, bz]: [f64; 3]) -> [f64; 3] {
    [ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx]
}

fn unit(vector: [f64; 3]) -> [f64; 3] {
    let scale = vector.into_iter().map(f64::abs).fold(0.0, f64::max);
    let scaled = vector.map(|component| component / scale);
    let length = dot(scaled, scaled).sqrt();
    scaled.map(|component| component / length)
}

fn norm(vector: [f64; 3]) -> f64 {
    if !vector.into_iter().all(f64::is_finite) {
        return f64::NAN;
    }
    let scale = vector.into_iter().map(f64::abs).fold(0.0, f64::max);
    if scale == 0.0 {
        return 0.0;
    }
    let scaled = vector.map(|component| component / scale);
    scale * dot(scaled, scaled).sqrt()
}
