//! Independently measure an assembly at caller-supplied placements.

#![forbid(unsafe_code)]

use assur::{
    Assembly, AxisReference, Body, BodyId, FrameReference, Mate, MateId, MixedAssembly, Placements,
    PlaneReference, PointReference, Pose, PoseError, Reference, ReferenceId, ReferenceKind,
    Tolerances, ValidationError,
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
    /// Axis line distance for concentric mates, signed target error for
    /// point-to-plane mates, origin gap for revolutes or lateral gap from
    /// frame A's +X for sliders, in assembly units.
    pub linear_deviation: f64,
    /// Directed axis angle for concentric mates and revolutes, or full
    /// relative orientation angle for sliders, in radians in `[0, π]`.
    /// Point-to-plane mates have no angular deviation.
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
        measurements.push(measure_axis_mate(
            mate.id,
            a,
            b,
            placements,
            assembly.tolerances,
            AxisFit::Concentric,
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
        let frame = |id| match reference(id)? {
            Reference::Frame(frame) => Ok(frame),
            other => Err(wrong_kind(other, ReferenceKind::Frame)),
        };
        let measurement = match mate {
            Mate::Concentric(mate) => measure_axis_mate(
                mate.id,
                axis(mate.reference_a)?,
                axis(mate.reference_b)?,
                placements,
                assembly.tolerances,
                AxisFit::Concentric,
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
            Mate::Revolute(mate) => measure_axis_mate(
                mate.id,
                axis(mate.reference_a)?,
                axis(mate.reference_b)?,
                placements,
                assembly.tolerances,
                AxisFit::Revolute,
            )?
            .into(),
            Mate::Slider(mate) => measure_slider(
                mate.id,
                frame(mate.reference_a)?,
                frame(mate.reference_b)?,
                placements,
                assembly.tolerances,
            )?
            .into(),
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

enum AxisFit {
    Concentric,
    Revolute,
}

fn measure_axis_mate(
    mate: MateId,
    a: &AxisReference,
    b: &AxisReference,
    placements: &Placements,
    tolerances: Tolerances,
    fit: AxisFit,
) -> Result<MateMeasurement, CheckError> {
    let pose_a = placement(placements, a.body)?;
    let pose_b = placement(placements, b.body)?;
    let rotation_a = normalized_rotation(pose_a.rotation);
    let rotation_b = normalized_rotation(pose_b.rotation);
    let direction_a = unit(rotate(rotation_a, unit(a.direction)));
    let direction_b = unit(rotate(rotation_b, unit(b.direction)));
    let linear_deviation = measure_at_scale(|scale| {
        let offset_a = rotate(rotation_a, a.origin.map(|value| value * scale));
        let offset_b = rotate(rotation_b, b.origin.map(|value| value * scale));
        let translation_a = pose_a.translation.map(|value| value * scale);
        let translation_b = pose_b.translation.map(|value| value * scale);
        let separation = relative_separation(translation_a, translation_b, offset_a, offset_b);
        match fit {
            AxisFit::Concentric => norm(cross(separation, direction_a)),
            AxisFit::Revolute => norm(separation),
        }
    });
    let angular_deviation = libm::atan2(
        norm(cross(direction_a, direction_b)),
        dot(direction_a, direction_b),
    );
    joint_measurement(
        mate,
        (a.id, a.body),
        (b.id, b.body),
        linear_deviation,
        angular_deviation,
        tolerances,
    )
}

fn measure_slider(
    mate: MateId,
    a: &FrameReference,
    b: &FrameReference,
    placements: &Placements,
    tolerances: Tolerances,
) -> Result<MateMeasurement, CheckError> {
    let pose_a = placement(placements, a.body)?;
    let pose_b = placement(placements, b.body)?;
    let rotation_a = normalized_rotation(pose_a.rotation);
    let rotation_b = normalized_rotation(pose_b.rotation);
    let frame_a = compose_rotation(rotation_a, normalized_rotation(a.rotation));
    let frame_b = compose_rotation(rotation_b, normalized_rotation(b.rotation));
    let travel = unit(rotate(frame_a, [1.0, 0.0, 0.0]));
    let linear_deviation = measure_at_scale(|scale| {
        let offset_a = rotate(rotation_a, a.origin.map(|value| value * scale));
        let offset_b = rotate(rotation_b, b.origin.map(|value| value * scale));
        let translation_a = pose_a.translation.map(|value| value * scale);
        let translation_b = pose_b.translation.map(|value| value * scale);
        let separation = relative_separation(translation_a, translation_b, offset_a, offset_b);
        norm(cross(separation, travel))
    });

    // Both quaternion signs represent the same orientation. The absolute
    // scalar part selects the shortest rotation between the two frames.
    let [w, x, y, z] = frame_a;
    let [scalar, dx, dy, dz] = compose_rotation([w, -x, -y, -z], frame_b);
    let angular_deviation = 2.0 * libm::atan2(norm([dx, dy, dz]), scalar.abs());
    joint_measurement(
        mate,
        (a.id, a.body),
        (b.id, b.body),
        linear_deviation,
        angular_deviation,
        tolerances,
    )
}

fn joint_measurement(
    mate: MateId,
    (reference_a, body_a): (ReferenceId, BodyId),
    (reference_b, body_b): (ReferenceId, BodyId),
    linear_deviation: f64,
    angular_deviation: f64,
    tolerances: Tolerances,
) -> Result<MateMeasurement, CheckError> {
    if !linear_deviation.is_finite() || !angular_deviation.is_finite() {
        return Err(CheckError::NonFiniteMeasurement { mate });
    }
    Ok(MateMeasurement {
        mate,
        reference_a,
        reference_b,
        body_a,
        body_b,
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
        return Ok(measure_at_scale(|scale| {
            let separation =
                std::array::from_fn(|i| point.point[i] * scale - plane.origin[i] * scale);
            dot(normal, separation) - distance * scale
        }));
    }

    // Transform directions and local offsets separately to retain offsets at
    // large world translations.
    let pose_a = placement(placements, plane.body)?;
    let pose_b = placement(placements, point.body)?;
    let rotation_a = normalized_rotation(pose_a.rotation);
    let rotation_b = normalized_rotation(pose_b.rotation);
    let normal = unit(rotate(rotation_a, normal));
    Ok(measure_at_scale(|scale| {
        let offset_a = rotate(rotation_a, plane.origin.map(|component| component * scale));
        let offset_b = rotate(rotation_b, point.point.map(|component| component * scale));
        let translation_a = pose_a.translation.map(|component| component * scale);
        let translation_b = pose_b.translation.map(|component| component * scale);
        let separation = relative_separation(translation_a, translation_b, offset_a, offset_b);
        dot(normal, separation) - distance * scale
    }))
}

fn measure_at_scale(measure: impl Fn(f64) -> f64) -> f64 {
    let deviation = measure(1.0);
    if deviation.is_finite() {
        return deviation;
    }
    // A scaled calculation can recover a finite deviation after intermediate overflow.
    const SCALE: f64 = 1.0 / 16.0;
    measure(SCALE) / SCALE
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

fn normalized_rotation(rotation: [f64; 4]) -> [f64; 4] {
    let [w, x, y, z] = rotation;
    let inverse_norm = (w * w + x * x + y * y + z * z).sqrt().recip();
    rotation.map(|component| component * inverse_norm)
}

fn compose_rotation([w_a, x_a, y_a, z_a]: [f64; 4], [w_b, x_b, y_b, z_b]: [f64; 4]) -> [f64; 4] {
    let a = [x_a, y_a, z_a];
    let b = [x_b, y_b, z_b];
    let cross = cross(a, b);
    [
        w_a * w_b - dot(a, b),
        w_a * x_b + w_b * x_a + cross[0],
        w_a * y_b + w_b * y_a + cross[1],
        w_a * z_b + w_b * z_a + cross[2],
    ]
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
