use std::collections::{BTreeMap, BTreeSet};
use std::{error::Error, fmt};

pub type BodyId = u64;
pub type ReferenceId = u64;
pub type MateId = u64;

/// Candidate local-to-world placements keyed by body ID.
pub type Placements = BTreeMap<BodyId, Pose>;

/// A local-to-world rigid placement, `R p + t`.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, module = "assur"))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    /// Translation in the assembly's length units.
    pub translation: [f64; 3],
    /// Unit quaternion in scalar-first `[w, x, y, z]` order.
    pub rotation: [f64; 4],
}

impl Pose {
    pub const IDENTITY: Self = Self {
        translation: [0.0; 3],
        rotation: [1.0, 0.0, 0.0, 0.0],
    };

    /// Check that the translation is finite and the rotation is a unit quaternion.
    pub fn validate(self) -> Result<(), PoseError> {
        if !self.translation.into_iter().all(f64::is_finite) {
            return Err(PoseError::NonFiniteTranslation);
        }
        if !self.rotation.into_iter().all(f64::is_finite) {
            return Err(PoseError::NonFiniteRotation);
        }
        let [w, x, y, z] = self.rotation;
        let squared_norm = w * w + x * x + y * y + z * z;
        if (squared_norm - 1.0).abs() > 1e-12 {
            return Err(PoseError::NonUnitRotation);
        }
        Ok(())
    }

    /// Encode a valid pose as seven little-endian `f64`s, translation first.
    /// The first nonzero quaternion component is positive and all zeros are positive.
    pub fn canonical_bytes(self) -> Result<[u8; 56], PoseError> {
        self.validate()?;
        let [tx, ty, tz] = self.translation;
        let [w, x, y, z] = self.rotation;
        let negate = self
            .rotation
            .into_iter()
            .find(|&component| component != 0.0)
            .is_some_and(f64::is_sign_negative);
        let rotation_sign = if negate { -1.0 } else { 1.0 };
        let components = [
            tx,
            ty,
            tz,
            rotation_sign * w,
            rotation_sign * x,
            rotation_sign * y,
            rotation_sign * z,
        ];
        let mut bytes = [0; 56];
        for (component, target) in components.into_iter().zip(bytes.chunks_exact_mut(8)) {
            let component = if component == 0.0 { 0.0 } else { component };
            target.copy_from_slice(&component.to_le_bytes());
        }
        Ok(bytes)
    }
}

#[cfg_attr(feature = "python", pyo3::pyclass(eq, frozen, module = "assur"))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PoseError {
    NonFiniteTranslation,
    NonFiniteRotation,
    NonUnitRotation,
}

impl fmt::Display for PoseError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(match self {
            Self::NonFiniteTranslation => "translation coordinates must be finite",
            Self::NonFiniteRotation => "quaternion coordinates must be finite",
            Self::NonUnitRotation => "rotation must be a unit quaternion",
        })
    }
}

impl Error for PoseError {}

#[cfg_attr(feature = "python", pyo3::pyclass(frozen, get_all, module = "assur"))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Body {
    pub id: BodyId,
    pub pose: Pose,
    pub grounded: bool,
}

/// A directed line in its owning body's coordinate frame.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, module = "assur"))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxisReference {
    pub id: ReferenceId,
    pub body: BodyId,
    pub origin: [f64; 3],
    /// A finite, nonzero direction. Its magnitude is ignored.
    pub direction: [f64; 3],
}

/// Require two directed axes to lie on the same line and point the same way.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, get_all, module = "assur"))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ConcentricMate {
    pub id: MateId,
    pub reference_a: ReferenceId,
    pub reference_b: ReferenceId,
}

#[cfg_attr(feature = "python", pyo3::pyclass(frozen, get_all, module = "assur"))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tolerances {
    /// Positive, finite distance in the assembly's length units.
    pub linear: f64,
    /// Positive, finite angle in radians.
    pub angular: f64,
}

#[cfg_attr(feature = "python", pyo3::pyclass(frozen, get_all, module = "assur"))]
#[derive(Clone, Debug, PartialEq)]
pub struct Assembly {
    pub bodies: Vec<Body>,
    pub references: Vec<AxisReference>,
    pub mates: Vec<ConcentricMate>,
    pub tolerances: Tolerances,
}

impl Assembly {
    /// Validate the authored records before computing geometry.
    pub fn validate(&self) -> Result<(), ValidationError> {
        if !self.tolerances.linear.is_finite() || self.tolerances.linear <= 0.0 {
            return Err(ValidationError::InvalidLinearTolerance);
        }
        if !self.tolerances.angular.is_finite() || self.tolerances.angular <= 0.0 {
            return Err(ValidationError::InvalidAngularTolerance);
        }

        let mut body_ids = BTreeSet::new();
        for body in &self.bodies {
            if !body_ids.insert(body.id) {
                return Err(ValidationError::DuplicateBody { body: body.id });
            }
            body.pose
                .validate()
                .map_err(|error| ValidationError::InvalidPose {
                    body: body.id,
                    error,
                })?;
        }

        let mut reference_ids = BTreeSet::new();
        for axis in &self.references {
            if !reference_ids.insert(axis.id) {
                return Err(ValidationError::DuplicateReference { reference: axis.id });
            }
            if !body_ids.contains(&axis.body) {
                return Err(ValidationError::MissingBody {
                    reference: axis.id,
                    body: axis.body,
                });
            }
            if !axis.origin.into_iter().all(f64::is_finite) {
                return Err(ValidationError::NonFiniteAxisOrigin { reference: axis.id });
            }
            if !axis.direction.into_iter().all(f64::is_finite) {
                return Err(ValidationError::NonFiniteAxisDirection { reference: axis.id });
            }
            if axis.direction == [0.0; 3] {
                return Err(ValidationError::ZeroAxisDirection { reference: axis.id });
            }
        }

        let mut mate_ids = BTreeSet::new();
        for mate in &self.mates {
            if !mate_ids.insert(mate.id) {
                return Err(ValidationError::DuplicateMate { mate: mate.id });
            }
            for reference in [mate.reference_a, mate.reference_b] {
                if !reference_ids.contains(&reference) {
                    return Err(ValidationError::MissingReference {
                        mate: mate.id,
                        reference,
                    });
                }
            }
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ValidationError {
    InvalidLinearTolerance,
    InvalidAngularTolerance,
    DuplicateBody {
        body: BodyId,
    },
    InvalidPose {
        body: BodyId,
        error: PoseError,
    },
    DuplicateReference {
        reference: ReferenceId,
    },
    MissingBody {
        reference: ReferenceId,
        body: BodyId,
    },
    NonFiniteAxisOrigin {
        reference: ReferenceId,
    },
    NonFiniteAxisDirection {
        reference: ReferenceId,
    },
    ZeroAxisDirection {
        reference: ReferenceId,
    },
    DuplicateMate {
        mate: MateId,
    },
    MissingReference {
        mate: MateId,
        reference: ReferenceId,
    },
}

impl fmt::Display for ValidationError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::InvalidLinearTolerance => {
                formatter.write_str("linear tolerance must be positive and finite")
            }
            Self::InvalidAngularTolerance => {
                formatter.write_str("angular tolerance must be positive and finite")
            }
            Self::DuplicateBody { body } => write!(formatter, "duplicate body {body}"),
            Self::InvalidPose { body, error } => {
                write!(formatter, "invalid pose for body {body}: {error}")
            }
            Self::DuplicateReference { reference } => {
                write!(formatter, "duplicate reference {reference}")
            }
            Self::MissingBody { reference, body } => {
                write!(formatter, "reference {reference} names missing body {body}")
            }
            Self::NonFiniteAxisOrigin { reference } => write!(
                formatter,
                "axis origin for reference {reference} must be finite"
            ),
            Self::NonFiniteAxisDirection { reference } => write!(
                formatter,
                "axis direction for reference {reference} must be finite"
            ),
            Self::ZeroAxisDirection { reference } => write!(
                formatter,
                "axis direction for reference {reference} must be nonzero"
            ),
            Self::DuplicateMate { mate } => write!(formatter, "duplicate mate {mate}"),
            Self::MissingReference { mate, reference } => {
                write!(formatter, "mate {mate} names missing reference {reference}")
            }
        }
    }
}

impl Error for ValidationError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::InvalidPose { error, .. } => Some(error),
            _ => None,
        }
    }
}
