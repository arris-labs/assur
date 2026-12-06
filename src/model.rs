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
        validate_rotation(self.rotation)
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

fn validate_rotation(rotation: [f64; 4]) -> Result<(), PoseError> {
    if !rotation.into_iter().all(f64::is_finite) {
        return Err(PoseError::NonFiniteRotation);
    }
    let [w, x, y, z] = rotation;
    let squared_norm = w * w + x * x + y * y + z * z;
    if (squared_norm - 1.0).abs() > 1e-12 {
        return Err(PoseError::NonUnitRotation);
    }
    Ok(())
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

/// A point in its owning body's coordinate frame.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, module = "assur"))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointReference {
    pub id: ReferenceId,
    pub body: BodyId,
    pub point: [f64; 3],
}

/// A directed plane in its owning body's coordinate frame.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, module = "assur"))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaneReference {
    pub id: ReferenceId,
    pub body: BodyId,
    pub origin: [f64; 3],
    /// A finite, nonzero normal. Its magnitude is ignored.
    pub normal: [f64; 3],
}

/// An oriented attachment in its owning body's coordinate frame.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, module = "assur"))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrameReference {
    pub id: ReferenceId,
    pub body: BodyId,
    pub origin: [f64; 3],
    /// Local unit quaternion in scalar-first `[w, x, y, z]` order.
    /// Local frame +X defines slider travel and +Z fixes its twist.
    pub rotation: [f64; 4],
}

#[cfg_attr(feature = "python", derive(pyo3::FromPyObject, pyo3::IntoPyObject))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Reference {
    Axis(AxisReference),
    Plane(PlaneReference),
    Point(PointReference),
    Frame(FrameReference),
}

impl Reference {
    pub fn id(&self) -> ReferenceId {
        match self {
            Self::Axis(axis) => axis.id,
            Self::Plane(plane) => plane.id,
            Self::Point(point) => point.id,
            Self::Frame(frame) => frame.id,
        }
    }

    pub fn body(&self) -> BodyId {
        match self {
            Self::Axis(axis) => axis.body,
            Self::Plane(plane) => plane.body,
            Self::Point(point) => point.body,
            Self::Frame(frame) => frame.body,
        }
    }

    pub fn kind(&self) -> ReferenceKind {
        match self {
            Self::Axis(_) => ReferenceKind::Axis,
            Self::Plane(_) => ReferenceKind::Plane,
            Self::Point(_) => ReferenceKind::Point,
            Self::Frame(_) => ReferenceKind::Frame,
        }
    }

    fn validate_geometry(self) -> Result<(), ValidationError> {
        use ValidationError::*;
        match self {
            Self::Axis(axis) => {
                let reference = axis.id;
                if !axis.origin.into_iter().all(f64::is_finite) {
                    return Err(NonFiniteAxisOrigin { reference });
                }
                if !axis.direction.into_iter().all(f64::is_finite) {
                    return Err(NonFiniteAxisDirection { reference });
                }
                if axis.direction == [0.0; 3] {
                    return Err(ZeroAxisDirection { reference });
                }
            }
            Self::Plane(plane) => {
                let reference = plane.id;
                if !plane.origin.into_iter().all(f64::is_finite) {
                    return Err(NonFinitePlaneOrigin { reference });
                }
                if !plane.normal.into_iter().all(f64::is_finite) {
                    return Err(NonFinitePlaneNormal { reference });
                }
                if plane.normal == [0.0; 3] {
                    return Err(ZeroPlaneNormal { reference });
                }
            }
            Self::Point(point) => {
                if !point.point.into_iter().all(f64::is_finite) {
                    return Err(NonFinitePoint {
                        reference: point.id,
                    });
                }
            }
            Self::Frame(frame) => {
                let reference = frame.id;
                if !frame.origin.into_iter().all(f64::is_finite) {
                    return Err(NonFiniteFrameOrigin { reference });
                }
                validate_rotation(frame.rotation)
                    .map_err(|error| InvalidFrameRotation { reference, error })?;
            }
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ReferenceKind {
    Axis,
    Plane,
    Point,
    Frame,
}

impl fmt::Display for ReferenceKind {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(match self {
            Self::Axis => "axis",
            Self::Plane => "plane",
            Self::Point => "point",
            Self::Frame => "frame",
        })
    }
}

/// Require two directed axes to lie on the same line and point the same way.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, get_all, module = "assur"))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ConcentricMate {
    pub id: MateId,
    pub reference_a: ReferenceId,
    pub reference_b: ReferenceId,
}

/// Set a point's signed distance from a plane with a directed normal.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, get_all, module = "assur"))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SignedPointPlaneDistanceMate {
    pub id: MateId,
    pub plane: ReferenceId,
    pub point: ReferenceId,
    /// Finite target in the assembly's length units, positive along the normal.
    pub distance: f64,
}

/// Join two axis origins with same-sense directions, permitting rotation about the axis.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, get_all, module = "assur"))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct RevoluteMate {
    pub id: MateId,
    pub reference_a: ReferenceId,
    pub reference_b: ReferenceId,
}

/// Align two frames, permitting their origins to separate along frame A's +X axis.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, get_all, module = "assur"))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct SliderMate {
    pub id: MateId,
    pub reference_a: ReferenceId,
    pub reference_b: ReferenceId,
}

#[cfg_attr(feature = "python", derive(pyo3::FromPyObject, pyo3::IntoPyObject))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Mate {
    Concentric(ConcentricMate),
    SignedPointPlaneDistance(SignedPointPlaneDistanceMate),
    Revolute(RevoluteMate),
    Slider(SliderMate),
}

impl Mate {
    pub fn id(&self) -> MateId {
        match self {
            Self::Concentric(mate) => mate.id,
            Self::SignedPointPlaneDistance(mate) => mate.id,
            Self::Revolute(mate) => mate.id,
            Self::Slider(mate) => mate.id,
        }
    }

    fn endpoints(self) -> [(ReferenceId, ReferenceKind); 2] {
        use ReferenceKind::*;
        match self {
            Self::Concentric(mate) => [(mate.reference_a, Axis), (mate.reference_b, Axis)],
            Self::SignedPointPlaneDistance(mate) => [(mate.plane, Plane), (mate.point, Point)],
            Self::Revolute(mate) => [(mate.reference_a, Axis), (mate.reference_b, Axis)],
            Self::Slider(mate) => [(mate.reference_a, Frame), (mate.reference_b, Frame)],
        }
    }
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
        validate_assembly(
            &self.bodies,
            self.references.iter().copied().map(Reference::Axis),
            self.mates.iter().copied().map(Mate::Concentric),
            self.tolerances,
        )
    }
}

/// An assembly with a shared ID namespace across reference kinds and across mate kinds.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, get_all, module = "assur"))]
#[derive(Clone, Debug, PartialEq)]
pub struct MixedAssembly {
    pub bodies: Vec<Body>,
    pub references: Vec<Reference>,
    pub mates: Vec<Mate>,
    pub tolerances: Tolerances,
}

impl MixedAssembly {
    /// Validate the authored records and each mate's endpoint kinds.
    pub fn validate(&self) -> Result<(), ValidationError> {
        validate_assembly(
            &self.bodies,
            self.references.iter().copied(),
            self.mates.iter().copied(),
            self.tolerances,
        )
    }
}

fn validate_assembly(
    bodies: &[Body],
    references: impl Iterator<Item = Reference>,
    mates: impl Iterator<Item = Mate>,
    tolerances: Tolerances,
) -> Result<(), ValidationError> {
    use ValidationError::*;
    if !tolerances.linear.is_finite() || tolerances.linear <= 0.0 {
        return Err(InvalidLinearTolerance);
    }
    if !tolerances.angular.is_finite() || tolerances.angular <= 0.0 {
        return Err(InvalidAngularTolerance);
    }

    let mut body_ids = BTreeSet::new();
    for body in bodies {
        if !body_ids.insert(body.id) {
            return Err(DuplicateBody { body: body.id });
        }
        body.pose.validate().map_err(|error| InvalidPose {
            body: body.id,
            error,
        })?;
    }

    let mut kinds = BTreeMap::new();
    for reference in references {
        let id = reference.id();
        if kinds.insert(id, reference.kind()).is_some() {
            return Err(DuplicateReference { reference: id });
        }
        let body = reference.body();
        if !body_ids.contains(&body) {
            return Err(MissingBody {
                reference: id,
                body,
            });
        }
        reference.validate_geometry()?;
    }

    let mut mate_ids = BTreeSet::new();
    for mate in mates {
        let id = mate.id();
        if !mate_ids.insert(id) {
            return Err(DuplicateMate { mate: id });
        }
        for (reference, expected) in mate.endpoints() {
            let actual = *kinds.get(&reference).ok_or(MissingReference {
                mate: id,
                reference,
            })?;
            if actual != expected {
                return Err(WrongReferenceKind {
                    mate: id,
                    reference,
                    expected,
                    actual,
                });
            }
        }
        if let Mate::SignedPointPlaneDistance(shoulder) = mate {
            if !shoulder.distance.is_finite() {
                return Err(NonFiniteDistance { mate: id });
            }
        }
    }
    Ok(())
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
    NonFinitePoint {
        reference: ReferenceId,
    },
    NonFinitePlaneOrigin {
        reference: ReferenceId,
    },
    NonFinitePlaneNormal {
        reference: ReferenceId,
    },
    ZeroPlaneNormal {
        reference: ReferenceId,
    },
    NonFiniteFrameOrigin {
        reference: ReferenceId,
    },
    InvalidFrameRotation {
        reference: ReferenceId,
        error: PoseError,
    },
    NonFiniteDistance {
        mate: MateId,
    },
    DuplicateMate {
        mate: MateId,
    },
    MissingReference {
        mate: MateId,
        reference: ReferenceId,
    },
    WrongReferenceKind {
        mate: MateId,
        reference: ReferenceId,
        expected: ReferenceKind,
        actual: ReferenceKind,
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
            Self::NonFinitePoint { reference } => {
                write!(
                    formatter,
                    "point coordinates for reference {reference} must be finite"
                )
            }
            Self::NonFinitePlaneOrigin { reference } => {
                write!(
                    formatter,
                    "plane origin for reference {reference} must be finite"
                )
            }
            Self::NonFinitePlaneNormal { reference } => {
                write!(
                    formatter,
                    "plane normal for reference {reference} must be finite"
                )
            }
            Self::ZeroPlaneNormal { reference } => {
                write!(
                    formatter,
                    "plane normal for reference {reference} must be nonzero"
                )
            }
            Self::NonFiniteFrameOrigin { reference } => write!(
                formatter,
                "frame origin for reference {reference} must be finite"
            ),
            Self::InvalidFrameRotation { reference, error } => {
                write!(
                    formatter,
                    "invalid frame rotation for reference {reference}: {error}"
                )
            }
            Self::NonFiniteDistance { mate } => {
                write!(formatter, "distance for mate {mate} must be finite")
            }
            Self::WrongReferenceKind {
                mate,
                reference,
                expected,
                actual,
            } => write!(
                formatter,
                "mate {mate} expects {expected} reference {reference}, which is {actual}"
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
            Self::InvalidPose { error, .. } | Self::InvalidFrameRotation { error, .. } => {
                Some(error)
            }
            _ => None,
        }
    }
}
