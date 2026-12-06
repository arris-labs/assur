//! Independently measure an assembly at caller-supplied placements.

#![forbid(unsafe_code)]

use assur::{
    Assembly, AxisReference, Body, BodyId, Mate, MateId, MixedAssembly, Placements, PlaneReference,
    PointReference, Pose, PoseError, Reference, ReferenceId, ReferenceKind, Tolerances,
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

#[derive(Clone, Debug, PartialEq)]
pub struct MixedCheckReport {
    /// Grounded bodies whose candidate placement differs, ordered by body ID.
    pub grounded_violations: Vec<BodyId>,
    /// Measurements ordered by mate ID.
    pub mates: Vec<MixedMateMeasurement>,
}

impl MixedCheckReport {
    pub fn is_satisfied(&self) -> bool {
        self.grounded_violations.is_empty() && self.mates.iter().all(|mate| mate.satisfied)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MixedMateMeasurement {
    pub mate: MateId,
    pub reference_a: ReferenceId,
    pub reference_b: ReferenceId,
    pub body_a: BodyId,
    pub body_b: BodyId,
    /// Axis line distance for concentric mates or signed error from the target
    /// for point-to-plane mates, in assembly units.
    pub linear_deviation: f64,
    /// Angle between directed axes in radians, present for concentric mates.
    pub angular_deviation: Option<f64>,
    pub satisfied: bool,
}

impl From<MateMeasurement> for MixedMateMeasurement {
    fn from(measurement: MateMeasurement) -> Self {
        Self {
            mate: measurement.mate,
            reference_a: measurement.reference_a,
            reference_b: measurement.reference_b,
            body_a: measurement.body_a,
            body_b: measurement.body_b,
            linear_deviation: measurement.linear_deviation,
            angular_deviation: Some(measurement.angular_deviation),
            satisfied: measurement.satisfied,
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CheckError {
    InvalidAssembly(ValidationError),
    MissingPlacement { body: BodyId },
    UnknownPlacement { body: BodyId },
    InvalidPlacement { body: BodyId, error: PoseError },
    NonFiniteMeasurement { mate: MateId },
    UnsupportedMate { mate: MateId },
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
            Self::UnsupportedMate { mate } => {
                write!(formatter, "checker does not support mate {mate}")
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

    let grounded_violations = validate_placements(&assembly.bodies, placements)?;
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
        measurements.push(measure_concentric(
            mate.id,
            a,
            b,
            placements,
            assembly.tolerances,
        )?);
    }

    Ok(CheckReport {
        grounded_violations,
        mates: measurements,
    })
}

/// Verify candidate placements and measure a mixed assembly's authored mates.
pub fn check_mixed(
    assembly: &MixedAssembly,
    placements: &Placements,
) -> Result<MixedCheckReport, CheckError> {
    assembly.validate().map_err(CheckError::InvalidAssembly)?;
    let grounded_violations = validate_placements(&assembly.bodies, placements)?;
    let references: BTreeMap<_, _> = assembly
        .references
        .iter()
        .map(|reference| (reference.id(), reference))
        .collect();
    let mut mates: Vec<_> = assembly.mates.iter().collect();
    mates.sort_unstable_by_key(|mate| mate.id());
    let mut measurements = Vec::with_capacity(mates.len());
    for mate in mates {
        let reference = |id| {
            references.get(&id).copied().ok_or_else(|| {
                CheckError::InvalidAssembly(ValidationError::MissingReference {
                    mate: mate.id(),
                    reference: id,
                })
            })
        };
        let wrong_kind = |reference: &Reference, expected| {
            CheckError::InvalidAssembly(ValidationError::WrongReferenceKind {
                mate: mate.id(),
                reference: reference.id(),
                expected,
                actual: reference.kind(),
            })
        };
        let axis = |id| match reference(id)? {
            Reference::Axis(axis) => Ok(axis),
            other => Err(wrong_kind(other, ReferenceKind::Axis)),
        };
        let measurement = match mate {
            Mate::Concentric(mate) => measure_concentric(
                mate.id,
                axis(mate.reference_a)?,
                axis(mate.reference_b)?,
                placements,
                assembly.tolerances,
            )?
            .into(),
            Mate::SignedPointPlaneDistance(mate) => {
                let plane = match reference(mate.plane)? {
                    Reference::Plane(plane) => plane,
                    other => return Err(wrong_kind(other, ReferenceKind::Plane)),
                };
                let point = match reference(mate.point)? {
                    Reference::Point(point) => point,
                    other => return Err(wrong_kind(other, ReferenceKind::Point)),
                };
                let linear_deviation =
                    signed_point_plane_distance(plane, point, placements, mate.distance)?;
                if !linear_deviation.is_finite() {
                    return Err(CheckError::NonFiniteMeasurement { mate: mate.id });
                }
                MixedMateMeasurement {
                    mate: mate.id,
                    reference_a: plane.id,
                    reference_b: point.id,
                    body_a: plane.body,
                    body_b: point.body,
                    linear_deviation,
                    angular_deviation: None,
                    satisfied: linear_deviation.abs() <= assembly.tolerances.linear,
                }
            }
            Mate::Revolute(_) | Mate::Slider(_) => {
                return Err(CheckError::UnsupportedMate { mate: mate.id() });
            }
        };
        measurements.push(measurement);
    }

    Ok(MixedCheckReport {
        grounded_violations,
        mates: measurements,
    })
}

fn validate_placements(
    bodies: &[Body],
    placements: &Placements,
) -> Result<Vec<BodyId>, CheckError> {
    let bodies: BTreeMap<_, _> = bodies.iter().map(|body| (body.id, body)).collect();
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

    Ok(grounded_violations)
}

fn measure_concentric(
    mate: MateId,
    a: &AxisReference,
    b: &AxisReference,
    placements: &Placements,
    tolerances: Tolerances,
) -> Result<MateMeasurement, CheckError> {
    let pose_a = placement(placements, a.body)?;
    let pose_b = placement(placements, b.body)?;
    let (offset_a, direction_a) = rotated_axis(a, pose_a);
    let (offset_b, direction_b) = rotated_axis(b, pose_b);
    let separation =
        relative_separation(pose_a.translation, pose_b.translation, offset_a, offset_b);
    let linear_deviation = norm(cross(separation, direction_a));
    let angular_deviation = libm::atan2(
        norm(cross(direction_a, direction_b)),
        dot(direction_a, direction_b),
    );
    if !linear_deviation.is_finite() || !angular_deviation.is_finite() {
        return Err(CheckError::NonFiniteMeasurement { mate });
    }
    Ok(MateMeasurement {
        mate,
        reference_a: a.id,
        reference_b: b.id,
        body_a: a.body,
        body_b: b.body,
        linear_deviation,
        angular_deviation,
        satisfied: linear_deviation <= tolerances.linear && angular_deviation <= tolerances.angular,
    })
}

fn signed_point_plane_distance(
    plane: &PlaneReference,
    point: &PointReference,
    placements: &Placements,
    distance: f64,
) -> Result<f64, CheckError> {
    let normal = unit(plane.normal);
    if plane.body == point.body {
        return Ok(signed_error(|scale| {
            let separation =
                std::array::from_fn(|i| point.point[i] * scale - plane.origin[i] * scale);
            dot(normal, separation) - distance * scale
        }));
    }

    // Transform directions and local offsets separately to retain offsets at
    // large world translations.
    let pose_a = placement(placements, plane.body)?;
    let pose_b = placement(placements, point.body)?;
    let rotation_a = normalized_rotation(pose_a);
    let rotation_b = normalized_rotation(pose_b);
    let normal = unit(rotate(rotation_a, normal));
    Ok(signed_error(|scale| {
        let offset_a = rotate(rotation_a, plane.origin.map(|component| component * scale));
        let offset_b = rotate(rotation_b, point.point.map(|component| component * scale));
        let translation_a = pose_a.translation.map(|component| component * scale);
        let translation_b = pose_b.translation.map(|component| component * scale);
        let separation = relative_separation(translation_a, translation_b, offset_a, offset_b);
        dot(normal, separation) - distance * scale
    }))
}

fn signed_error(error_at_scale: impl Fn(f64) -> f64) -> f64 {
    let error = error_at_scale(1.0);
    if error.is_finite() {
        return error;
    }
    // A scaled projection can recover a finite error after intermediate overflow.
    const SCALE: f64 = 1.0 / 16.0;
    error_at_scale(SCALE) / SCALE
}

fn relative_separation(
    translation_a: [f64; 3],
    translation_b: [f64; 3],
    offset_a: [f64; 3],
    offset_b: [f64; 3],
) -> [f64; 3] {
    std::array::from_fn(|i| {
        let ta = translation_a[i];
        let tb = translation_b[i];
        // Cancel common translations before adding the rotated local offsets.
        let relative = (tb - ta) + (offset_b[i] - offset_a[i]);
        if relative.is_finite() {
            relative
        } else {
            // Individual world origins can be finite when a relative term overflows.
            (tb + offset_b[i]) - (ta + offset_a[i])
        }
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
    let rotation = normalized_rotation(pose);
    let offset = rotate(rotation, axis.origin);
    let direction = unit(rotate(rotation, unit(axis.direction)));
    (offset, direction)
}

fn normalized_rotation(pose: Pose) -> [f64; 4] {
    let [w, x, y, z] = pose.rotation;
    let inverse_norm = (w * w + x * x + y * y + z * z).sqrt().recip();
    pose.rotation.map(|component| component * inverse_norm)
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
