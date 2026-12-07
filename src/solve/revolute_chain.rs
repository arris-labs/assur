use super::{Endpoints, FreedomReport, MateReport, Solver};
use crate::geometry::{
    TANGENT_DIMENSION, add, cross, dot, norm, quaternion_product, rotate, subtract, unit,
};
use crate::spin::{chart_offset, principal, registered_direction};
use crate::{
    AxisReference, BodyId, MateId, MixedAssembly, Placements, Pose, PoseError, ReferenceId,
    ValidationError,
};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;
use std::{error::Error, fmt};

/// Body-local directions that register zero twist at a revolute joint.
///
/// The directions are projected onto their respective joint axis planes.
/// After normalization, each direction must project to a length of at least 0.5.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, module = "assur"))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RevoluteChainJoint {
    /// Registration on the body of the mate's first endpoint.
    pub parent_direction: [f64; 3],
    /// Registration on the body of the mate's second endpoint.
    pub child_direction: [f64; 3],
    /// Optional finite coordinate interval strictly inside (-π, π).
    pub limits: Option<RevoluteChainLimits>,
}

/// Inclusive travel limits in radians, with -π < lower < upper < π.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, get_all, module = "assur"))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RevoluteChainLimits {
    pub lower: f64,
    pub upper: f64,
}

/// One endpoint of a joint's travel interval.
#[cfg_attr(feature = "python", pyo3::pyclass(eq, frozen, module = "assur"))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RevoluteChainBound {
    Lower,
    Upper,
}

/// Direction of allowed travel from an active stop.
#[cfg_attr(feature = "python", pyo3::pyclass(eq, frozen, module = "assur"))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RevoluteChainTravel {
    Increasing,
    Decreasing,
}

/// An exact endpoint occupied by the accepted coordinate.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, get_all, module = "assur"))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct RevoluteChainStop {
    pub bound: RevoluteChainBound,
    pub inward: RevoluteChainTravel,
}

/// A temporary target for one joint in a revolute chain.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, get_all, module = "assur"))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RevoluteChainRequest {
    pub mate: MateId,
    /// Requested angle in radians. An unbounded joint requires a principal angle in [-π, π].
    pub target: f64,
    /// Whether a bounded joint may apply its nearest endpoint for a target outside the interval.
    pub clamp: bool,
}

/// The request and applied motion for the active drive.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, get_all, module = "assur"))]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RevoluteChainDrive {
    pub mate: MateId,
    pub requested: f64,
    pub applied: f64,
    pub clamped: bool,
    /// Signed travel in radians, from the last accepted coordinate for a bounded
    /// joint or along the nearest arc from the last measured twist for an unbounded joint.
    pub delta: f64,
}

/// Evaluated placements, equality freedom and travel stops of a grounded revolute chain.
#[cfg_attr(feature = "python", pyo3::pyclass(frozen, get_all, module = "assur"))]
#[derive(Clone, Debug, PartialEq)]
pub struct RevoluteChainReport {
    /// Local-to-world placements, with grounded poses copied exactly.
    pub placements: Placements,
    /// Accepted coordinates in radians, keyed by mate ID.
    pub coordinates: BTreeMap<MateId, f64>,
    /// Principal twists measured from the returned placements, keyed by mate ID.
    pub measured_twists: BTreeMap<MateId, f64>,
    /// Hard-mate measurements in ascending mate ID order.
    pub mates: Vec<MateReport>,
    /// Equality freedom, including any active drive and held coordinates.
    pub freedom: FreedomReport,
    /// The active drive, if engaged.
    pub active_drive: Option<RevoluteChainDrive>,
    /// Stops at exact accepted endpoints, keyed by mate ID.
    pub stops: BTreeMap<MateId, RevoluteChainStop>,
}

/// Why evaluation or a drive request failed.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RevoluteChainError {
    InvalidAssembly(ValidationError),
    EmptyChain,
    ExpectedRevoluteMate {
        mate: MateId,
    },
    /// The directed edge has a grounded child, forms a branch or loop, or is
    /// outside the single chain rooted at a grounded body.
    InvalidMateTopology {
        mate: MateId,
        parent: BodyId,
        child: BodyId,
    },
    DisconnectedFreeBody {
        body: BodyId,
    },
    MissingJoint {
        mate: MateId,
    },
    ExtraJoint {
        mate: MateId,
    },
    MissingCoordinate {
        mate: MateId,
    },
    ExtraCoordinate {
        mate: MateId,
    },
    NonFiniteCoordinate {
        mate: MateId,
    },
    InvalidLimits {
        mate: MateId,
    },
    CoordinateOutOfBounds {
        mate: MateId,
        bound: RevoluteChainBound,
    },
    UnknownDriveMate {
        mate: MateId,
    },
    InvalidTarget {
        mate: MateId,
    },
    TargetOutOfBounds {
        mate: MateId,
        bound: RevoluteChainBound,
    },
    AmbiguousHalfTurn {
        mate: MateId,
    },
    InvalidRegistration {
        mate: MateId,
        reference: ReferenceId,
        body: BodyId,
    },
    InvalidPlacement {
        mate: MateId,
        body: BodyId,
        error: PoseError,
    },
    UnsatisfiedMate {
        mate: MateId,
    },
    UnsatisfiedTwist {
        mate: MateId,
    },
}

impl fmt::Display for RevoluteChainBound {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(match self {
            Self::Lower => "lower",
            Self::Upper => "upper",
        })
    }
}

impl fmt::Display for RevoluteChainError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::InvalidAssembly(error) => error.fmt(formatter),
            Self::EmptyChain => formatter.write_str("a revolute chain requires at least one joint"),
            Self::ExpectedRevoluteMate { mate } => {
                write!(formatter, "mate {mate} must be a revolute")
            }
            Self::InvalidMateTopology {
                mate,
                parent,
                child,
            } => write!(
                formatter,
                "mate {mate} from body {parent} to body {child} does not fit the grounded serial chain"
            ),
            Self::DisconnectedFreeBody { body } => {
                write!(formatter, "free body {body} is outside the chain")
            }
            Self::MissingJoint { mate } => {
                write!(formatter, "mate {mate} needs a joint registration")
            }
            Self::ExtraJoint { mate } => {
                write!(formatter, "unexpected joint registration for mate {mate}")
            }
            Self::MissingCoordinate { mate } => write!(formatter, "mate {mate} needs a coordinate"),
            Self::ExtraCoordinate { mate } => {
                write!(formatter, "unexpected coordinate for mate {mate}")
            }
            Self::NonFiniteCoordinate { mate } => {
                write!(formatter, "coordinate for mate {mate} must be finite")
            }
            Self::InvalidLimits { mate } => {
                write!(
                    formatter,
                    "limits for mate {mate} must satisfy -π < lower < upper < π"
                )
            }
            Self::CoordinateOutOfBounds { mate, bound } => {
                write!(
                    formatter,
                    "coordinate for mate {mate} is outside its {bound} bound"
                )
            }
            Self::UnknownDriveMate { mate } => write!(formatter, "no chain joint for mate {mate}"),
            Self::InvalidTarget { mate } => write!(
                formatter,
                "target for mate {mate} must be finite and in [-π, π] if the joint is unbounded"
            ),
            Self::TargetOutOfBounds { mate, bound } => {
                write!(
                    formatter,
                    "target for mate {mate} is outside its {bound} bound"
                )
            }
            Self::AmbiguousHalfTurn { mate } => {
                write!(
                    formatter,
                    "target for mate {mate} is an ambiguous half turn"
                )
            }
            Self::InvalidRegistration {
                mate,
                reference,
                body,
            } => write!(
                formatter,
                "invalid registration for mate {mate} on body {body} at reference {reference}"
            ),
            Self::InvalidPlacement { mate, body, error } => write!(
                formatter,
                "invalid placement of body {body} at mate {mate}: {error}"
            ),
            Self::UnsatisfiedMate { mate } => write!(
                formatter,
                "evaluated placement does not satisfy mate {mate}"
            ),
            Self::UnsatisfiedTwist { mate } => write!(
                formatter,
                "measured twist for mate {mate} does not match the coordinate"
            ),
        }
    }
}

impl Error for RevoluteChainError {
    fn source(&self) -> Option<&(dyn Error + 'static)> {
        match self {
            Self::InvalidAssembly(error) => Some(error),
            Self::InvalidPlacement { error, .. } => Some(error),
            _ => None,
        }
    }
}

/// Evaluate a grounded, directed serial chain from explicit angles in radians.
///
/// The first endpoint of each revolute is its parent and the second is its
/// child. Supply a registration and a finite angle for every mate. Each angle
/// rotates the child's projected registration about the parent's directed
/// axis with the right-hand rule. Bounded joints require angles in their
/// inclusive intervals. Free input placements are validated, then
/// recomputed from the grounded root and the local attachments. Additional
/// isolated grounded bodies keep their authored placements.
///
/// # Errors
///
/// Returns a typed error for malformed input, unsupported topology, invalid
/// registrations or coordinates, or a candidate outside the hard-mate or twist tolerances.
pub fn evaluate_revolute_chain(
    assembly: &MixedAssembly,
    joints: &BTreeMap<MateId, RevoluteChainJoint>,
    coordinates: &BTreeMap<MateId, f64>,
) -> Result<RevoluteChainReport, RevoluteChainError> {
    ResolvedChain::new(assembly, joints)?.evaluate(coordinates)
}

/// Drive one joint at a time in a grounded, directed serial revolute chain.
#[derive(Debug)]
pub struct RevoluteChainSession {
    chain: ResolvedChain,
    joints: BTreeMap<MateId, RevoluteChainJoint>,
    accepted: RevoluteChainReport,
    released_freedom: Option<FreedomReport>,
}

impl RevoluteChainSession {
    /// Evaluate the chain at its initial coordinates with no active drive.
    ///
    /// # Errors
    ///
    /// Returns the same errors as [`evaluate_revolute_chain`].
    pub fn new(
        assembly: &MixedAssembly,
        joints: &BTreeMap<MateId, RevoluteChainJoint>,
        coordinates: &BTreeMap<MateId, f64>,
    ) -> Result<Self, RevoluteChainError> {
        let chain = ResolvedChain::new(assembly, joints)?;
        let accepted = chain.evaluate(coordinates)?;
        Ok(Self {
            chain,
            joints: joints.clone(),
            accepted,
            released_freedom: None,
        })
    }

    /// The last accepted report, including any active drive.
    pub fn accepted(&self) -> &RevoluteChainReport {
        &self.accepted
    }

    /// Drive the selected joint while holding all other accepted coordinates.
    ///
    /// # Errors
    ///
    /// Returns a typed error for an invalid target or an invalid candidate.
    /// A rejected request leaves the accepted report intact.
    pub fn drive(
        &mut self,
        request: RevoluteChainRequest,
    ) -> Result<&RevoluteChainReport, RevoluteChainError> {
        let drive = self.accepted.resolve_request(&self.joints, request)?;
        let mut coordinates = self.accepted.coordinates.clone();
        coordinates.insert(drive.mate, drive.applied);
        let mut candidate = self.chain.evaluate(&coordinates)?;

        // Given all joint angles, each child has a unique pose relative to
        // its parent. With the root grounded, no free-body motion remains.
        let driven_freedom = FreedomReport {
            rank: self.chain.solver.free_bodies.len() * TANGENT_DIMENSION,
            mechanism_dof: 0,
            body_dof: candidate.placements.keys().map(|&id| (id, 0)).collect(),
            floating_components: BTreeMap::new(),
        };
        self.released_freedom = Some(std::mem::replace(&mut candidate.freedom, driven_freedom));
        candidate.active_drive = Some(drive);
        self.accepted = candidate;
        Ok(&self.accepted)
    }

    /// Clear the active drive and restore hard-mate freedom at the accepted pose.
    pub fn release(&mut self) -> &RevoluteChainReport {
        if let Some(freedom) = self.released_freedom.take() {
            self.accepted.freedom = freedom;
        }
        self.accepted.active_drive = None;
        &self.accepted
    }
}

#[derive(Debug)]
struct ResolvedChain {
    solver: Solver,
    grounded: Placements,
    edges: Vec<ChainEdge>,
}

#[derive(Debug)]
struct ChainEdge {
    mate: MateId,
    parent: BodyId,
    child: BodyId,
    parent_attachment: Attachment,
    child_attachment: Attachment,
    limits: Option<RevoluteChainLimits>,
}

impl ResolvedChain {
    fn new(
        assembly: &MixedAssembly,
        joints: &BTreeMap<MateId, RevoluteChainJoint>,
    ) -> Result<Self, RevoluteChainError> {
        use RevoluteChainError::*;

        assembly.validate().map_err(InvalidAssembly)?;
        let mut solver = Solver::new(
            &assembly.bodies,
            assembly.references.iter().copied(),
            assembly.mates.iter().copied(),
            assembly.tolerances,
        )
        .map_err(InvalidAssembly)?;
        let grounded = assembly
            .bodies
            .iter()
            .filter(|body| body.grounded)
            .map(|body| (body.id, body.pose))
            .collect();
        let chain = ordered_chain(&solver, &grounded)?;
        if let Some(&mate) = joints.keys().find(|id| !Self::has_mate(&solver, id)) {
            return Err(ExtraJoint { mate });
        }

        let mut edges = Vec::with_capacity(chain.len());
        let mut length = assembly.tolerances.linear;
        for (mate, parent, child) in chain {
            let joint = joints.get(&mate).ok_or(MissingJoint { mate })?;
            if let Some(limits) = joint.limits {
                if !(-PI < limits.lower && limits.lower < limits.upper && limits.upper < PI) {
                    return Err(InvalidLimits { mate });
                }
            }
            let attachment = |axis: AxisReference, direction| {
                Attachment::new(axis.origin, axis.direction, direction).ok_or(InvalidRegistration {
                    mate,
                    reference: axis.id,
                    body: axis.body,
                })
            };
            let parent_attachment = attachment(parent, joint.parent_direction)?;
            let child_attachment = attachment(child, joint.child_direction)?;
            length = length
                .max(norm(parent_attachment.origin))
                .max(norm(child_attachment.origin));
            edges.push(ChainEdge {
                mate,
                parent: parent.body,
                child: child.body,
                parent_attachment,
                child_attachment,
                limits: joint.limits,
            });
        }

        // Scale rank by the connected joint geometry. Old free placements
        // and isolated bodies contribute no joint rows.
        solver.length = length.min(f64::MAX);
        Ok(Self {
            solver,
            grounded,
            edges,
        })
    }

    fn has_mate(solver: &Solver, id: &MateId) -> bool {
        solver
            .mates
            .binary_search_by_key(id, |mate| mate.id)
            .is_ok()
    }

    fn evaluate(
        &self,
        coordinates: &BTreeMap<MateId, f64>,
    ) -> Result<RevoluteChainReport, RevoluteChainError> {
        use RevoluteChainError::*;

        if let Some(&mate) = coordinates
            .keys()
            .find(|id| !Self::has_mate(&self.solver, id))
        {
            return Err(ExtraCoordinate { mate });
        }
        let mut placements = self.grounded.clone();
        let mut measured_twists = BTreeMap::new();
        let mut stops = BTreeMap::new();
        for edge in &self.edges {
            let mate = edge.mate;
            let &angle = coordinates.get(&mate).ok_or(MissingCoordinate { mate })?;
            if !angle.is_finite() {
                return Err(NonFiniteCoordinate { mate });
            }
            if let Some(limits) = edge.limits {
                if let Some(bound) = limits.outside(angle) {
                    return Err(CoordinateOutOfBounds { mate, bound });
                }
                if let Some(stop) = limits.stop(angle) {
                    stops.insert(mate, stop);
                }
            }
            let a = &edge.parent_attachment;
            let b = &edge.child_attachment;
            let parent_pose = placements[&edge.parent];
            let pose = child_pose(parent_pose, a, b, angle).map_err(|error| InvalidPlacement {
                mate,
                body: edge.child,
                error,
            })?;
            let twist = measured_twist(parent_pose, a, pose, b);
            check_twist(mate, angle, twist, self.solver.tolerances.angular)?;
            measured_twists.insert(mate, twist);
            placements.insert(edge.child, pose);
        }

        let evaluations = self.solver.evaluate_hard(&placements);
        let mates = self.solver.mate_reports(&evaluations.hard);
        if let Some(mate) = mates.iter().find(|mate| !mate.satisfied) {
            return Err(UnsatisfiedMate { mate: mate.mate });
        }
        let freedom = self.solver.freedom(&placements, &evaluations);
        Ok(RevoluteChainReport {
            placements,
            coordinates: coordinates.clone(),
            measured_twists,
            mates,
            freedom,
            active_drive: None,
            stops,
        })
    }
}

impl RevoluteChainLimits {
    fn outside(self, angle: f64) -> Option<RevoluteChainBound> {
        if angle < self.lower {
            Some(RevoluteChainBound::Lower)
        } else if angle > self.upper {
            Some(RevoluteChainBound::Upper)
        } else {
            None
        }
    }

    fn stop(self, angle: f64) -> Option<RevoluteChainStop> {
        let (bound, inward) = if angle == self.lower {
            (RevoluteChainBound::Lower, RevoluteChainTravel::Increasing)
        } else if angle == self.upper {
            (RevoluteChainBound::Upper, RevoluteChainTravel::Decreasing)
        } else {
            return None;
        };
        Some(RevoluteChainStop { bound, inward })
    }
}

impl RevoluteChainReport {
    fn resolve_request(
        &self,
        joints: &BTreeMap<MateId, RevoluteChainJoint>,
        request: RevoluteChainRequest,
    ) -> Result<RevoluteChainDrive, RevoluteChainError> {
        use RevoluteChainError::*;

        let RevoluteChainRequest {
            mate,
            target,
            clamp,
        } = request;
        let joint = joints.get(&mate).ok_or(UnknownDriveMate { mate })?;
        if !target.is_finite() {
            return Err(InvalidTarget { mate });
        }
        let (applied, delta) = if let Some(limits) = joint.limits {
            let applied = match limits.outside(target) {
                Some(bound) if !clamp => return Err(TargetOutOfBounds { mate, bound }),
                Some(RevoluteChainBound::Lower) => limits.lower,
                Some(RevoluteChainBound::Upper) => limits.upper,
                None => target,
            };
            let accepted = self
                .coordinates
                .get(&mate)
                .ok_or(UnknownDriveMate { mate })?;
            (applied, applied - accepted)
        } else {
            if !(-PI..=PI).contains(&target) {
                return Err(InvalidTarget { mate });
            }
            let &phase = self
                .measured_twists
                .get(&mate)
                .ok_or(UnknownDriveMate { mate })?;
            let delta = chart_offset(phase, target).ok_or(AmbiguousHalfTurn { mate })?;
            (target, delta)
        };
        Ok(RevoluteChainDrive {
            mate,
            requested: target,
            applied,
            clamped: applied != target,
            delta,
        })
    }
}

fn check_twist(
    mate: MateId,
    coordinate: f64,
    measured: f64,
    tolerance: f64,
) -> Result<(), RevoluteChainError> {
    let expected = if (-PI..=PI).contains(&coordinate) {
        coordinate
    } else {
        libm::atan2(libm::sin(coordinate), libm::cos(coordinate))
    };
    if principal(measured - expected).abs() <= tolerance {
        Ok(())
    } else {
        Err(RevoluteChainError::UnsatisfiedTwist { mate })
    }
}

fn ordered_chain(
    solver: &Solver,
    grounded: &Placements,
) -> Result<Vec<(MateId, AxisReference, AxisReference)>, RevoluteChainError> {
    use RevoluteChainError::*;

    let mut outgoing = BTreeMap::new();
    let mut children = BTreeSet::new();
    for mate in &solver.mates {
        let Endpoints::Revolute(parent, child) = mate.endpoints else {
            return Err(ExpectedRevoluteMate { mate: mate.id });
        };
        if grounded.contains_key(&child.body)
            || !children.insert(child.body)
            || outgoing
                .insert(parent.body, (mate.id, parent, child))
                .is_some()
        {
            return Err(InvalidMateTopology {
                mate: mate.id,
                parent: parent.body,
                child: child.body,
            });
        }
    }

    let mut chain = Vec::with_capacity(outgoing.len());
    if let Some(&root) = grounded.keys().find(|id| outgoing.contains_key(id)) {
        let mut current = root;
        while let Some(edge) = outgoing.remove(&current) {
            current = edge.2.body;
            chain.push(edge);
        }
    }
    if let Some(&(mate, parent, child)) = outgoing.values().next() {
        return Err(InvalidMateTopology {
            mate,
            parent: parent.body,
            child: child.body,
        });
    }
    if let Some(&body) = solver.free_bodies.iter().find(|id| !children.contains(id)) {
        return Err(DisconnectedFreeBody { body });
    }
    if chain.is_empty() {
        return Err(EmptyChain);
    }
    Ok(chain)
}

fn measured_twist(parent: Pose, a: &Attachment, child: Pose, b: &Attachment) -> f64 {
    let parent_frame = quaternion_product(unit(parent.rotation), a.rotation);
    let child_frame = quaternion_product(unit(child.rotation), b.rotation);
    let parent_x = rotate(parent_frame, [1.0, 0.0, 0.0]);
    let parent_y = rotate(parent_frame, [0.0, 1.0, 0.0]);
    let child_x = rotate(child_frame, [1.0, 0.0, 0.0]);
    libm::atan2(dot(parent_y, child_x) + 0.0, dot(parent_x, child_x))
}

#[derive(Debug)]
struct Attachment {
    origin: [f64; 3],
    rotation: [f64; 4],
}

impl Attachment {
    // The origin and directed axis come from a validated revolute reference.
    fn new(origin: [f64; 3], axis: [f64; 3], registration: [f64; 3]) -> Option<Self> {
        let registration = registered_direction(axis, registration)?;
        let z = unit(axis);
        let y = unit(cross(z, registration));
        let x = cross(y, z);
        Some(Self {
            origin,
            rotation: rotation_from_columns([x, y, z]),
        })
    }
}

fn rotation_from_columns([[xx, xy, xz], [yx, yy, yz], [zx, zy, zz]]: [[f64; 3]; 3]) -> [f64; 4] {
    // Use the trace when positive and the largest diagonal near half turns.
    let trace = xx + yy + zz;
    let components = if trace > 0.0 {
        [1.0 + trace, yz - zy, zx - xz, xy - yx]
    } else if xx >= yy && xx >= zz {
        [yz - zy, 1.0 + xx - yy - zz, xy + yx, xz + zx]
    } else if yy >= zz {
        [zx - xz, xy + yx, 1.0 + yy - zz - xx, yz + zy]
    } else {
        [xy - yx, xz + zx, yz + zy, 1.0 + zz - xx - yy]
    };
    unit(components)
}

fn child_pose(parent: Pose, a: &Attachment, b: &Attachment, angle: f64) -> Result<Pose, PoseError> {
    let parent_rotation = unit(parent.rotation);
    let half_angle = 0.5 * angle;
    let motion = [libm::cos(half_angle), 0.0, 0.0, libm::sin(half_angle)];
    let [w, x, y, z] = b.rotation;
    let parent_attachment = quaternion_product(parent_rotation, a.rotation);
    let child_attachment = quaternion_product(parent_attachment, motion);
    let rotation = unit(quaternion_product(child_attachment, [w, -x, -y, -z]));

    // Equate the two world pin origins after resolving the child's rotation.
    let pin = add(parent.translation, rotate(parent_rotation, a.origin));
    let pose = Pose {
        translation: subtract(pin, rotate(rotation, b.origin)),
        rotation,
    };
    pose.validate()?;
    Ok(pose)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::norm;
    use crate::{
        Body, ConcentricMate, Mate, Reference, RevoluteMate, Tolerances, evaluate_revolute_chain,
    };
    use serde::Deserialize;
    use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, FRAC_PI_4, FRAC_PI_6, SQRT_2};

    const TRACE: &str = include_str!("../../tests/fixtures/cycle-2-consumer-trace.json");
    const TOLERANCE: f64 = 1e-8;
    const X: [f64; 3] = [1.0, 0.0, 0.0];
    const Y: [f64; 3] = [0.0, 1.0, 0.0];
    const Z: [f64; 3] = [0.0, 0.0, 1.0];
    const NEG_X: [f64; 3] = [-1.0, 0.0, 0.0];
    const NEG_Z: [f64; 3] = [0.0, 0.0, -1.0];

    #[test]
    fn composes_arm_preview_and_edited_attachments_from_authored_angles() {
        let capture: Capture = serde_json::from_str(TRACE).unwrap();
        let grounded: Placements = capture
            .body_map
            .iter()
            .filter(|body| body.grounded)
            .map(|body| {
                let frame = capture
                    .initial
                    .poses
                    .iter()
                    .find(|pose| pose.body_id == body.body_id)
                    .unwrap()
                    .pose;
                (
                    body.body_id,
                    Pose {
                        translation: frame.origin,
                        rotation: rotation_from_columns(frame.rotation_columns),
                    },
                )
            })
            .collect();
        assert_eq!(
            grounded.keys().copied().collect::<Vec<_>>(),
            [10, 40, 50, 60]
        );

        let [_, preview, _, _, release, _, edit] = capture.operations;
        assert_eq!(preview.operation, "preview");
        let requested_hinge_rad = preview.requested_hinge_rad.unwrap();
        assert_eq!(requested_hinge_rad, FRAC_PI_4);
        let [initial_hinge, initial_horn] = capture.initial.coordinates_rad;
        assert_eq!(initial_hinge, 0.0);
        assert!((initial_horn - FRAC_PI_6).abs() <= TOLERANCE);
        let placements = evaluate_arm(
            &grounded,
            &capture.initial.mates,
            [requested_hinge_rad, initial_horn],
        );
        assert_poses(&grounded, &placements, &preview.poses);

        assert_eq!(release.operation, "release");
        let applied_coordinates_rad = release.applied_coordinates_rad;
        assert_eq!(applied_coordinates_rad, [FRAC_PI_2, initial_horn]);
        let released = evaluate_arm(&grounded, &capture.initial.mates, applied_coordinates_rad);
        assert_poses(&grounded, &released, &release.poses);

        assert_eq!(edit.operation, "edit_width_and_evaluate");
        assert_eq!(edit.edited_reference_id, Some(2000));
        let edited = evaluate_arm(&grounded, &edit.mates.unwrap(), applied_coordinates_rad);
        assert_poses(&grounded, &edited, &edit.poses);
        for id in [20, 30] {
            let mut expected = Frame::from_pose(released[&id]);
            expected.origin[0] += 0.010;
            assert_pose(edited[&id], expected);
        }
    }

    #[test]
    fn evaluates_nonparallel_offset_pins_through_the_facade() {
        let (assembly, joints, coordinates) = offset_chain();
        let report = evaluate_revolute_chain(&assembly, &joints, &coordinates).unwrap();
        assert_eq!(report.placements[&1], assembly.bodies[0].pose);
        assert_eq!(report.coordinates, coordinates);
        for (&mate, &angle) in &coordinates {
            assert!((report.measured_twists[&mate] - angle).abs() <= TOLERANCE);
        }
        assert_eq!(
            report
                .mates
                .iter()
                .map(|mate| mate.mate)
                .collect::<Vec<_>>(),
            [150, 200]
        );
        assert_eq!(report.freedom.rank, 10);
        assert_eq!(report.freedom.mechanism_dof, 2);
        assert_eq!(
            report.freedom.body_dof,
            BTreeMap::from([(1, 0), (2, 1), (3, 2)])
        );
        // The root maps local X to world Y, local Y to world -X and preserves Z.
        // The first world pin is [1, -3, 4], directed along -X. The positive
        // quarter turn sends the parent registration +Y to -Z at the child.
        assert_pose(
            report.placements[&2],
            Frame {
                origin: [3.0, -3.0, 3.0],
                rotation_columns: [Y, NEG_Z, NEG_X],
            },
        );

        // The second world pin is [2, -5, 2], directed along +Y. The negative
        // quarter turn sends the parent registration -X to -Z at the child.
        assert_pose(
            report.placements[&3],
            Frame {
                origin: [3.0, -7.0, 3.0],
                rotation_columns: [NEG_Z, Y, X],
            },
        );
    }

    #[test]
    fn resolves_both_bounds_in_exact_coordinate_space() {
        use RevoluteChainBound::{Lower, Upper};
        use RevoluteChainError::{CoordinateOutOfBounds, TargetOutOfBounds};
        use RevoluteChainTravel::{Decreasing, Increasing};

        let (assembly, mut joints, mut coordinates) = offset_chain();
        let limits = RevoluteChainLimits {
            lower: -FRAC_PI_2,
            upper: FRAC_PI_2,
        };
        joints.get_mut(&200).unwrap().limits = Some(limits);
        coordinates.insert(200, 0.0);
        let start = evaluate_revolute_chain(&assembly, &joints, &coordinates).unwrap();
        assert!(start.stops.is_empty());
        assert_eq!(start.active_drive, None);
        let resolve = |target, clamp| {
            start.resolve_request(
                &joints,
                RevoluteChainRequest {
                    mate: 200,
                    target,
                    clamp,
                },
            )
        };

        for (sign, bound, inward) in [(-1.0, Lower, Increasing), (1.0, Upper, Decreasing)] {
            let endpoint = sign * FRAC_PI_2;
            let inside = sign * f64::from_bits(FRAC_PI_2.to_bits() - 1);
            let outside = sign * f64::from_bits(FRAC_PI_2.to_bits() + 1);
            let stop = RevoluteChainStop { bound, inward };
            for clamp in [false, true] {
                for (target, expected_stop) in [(inside, None), (endpoint, Some(&stop))] {
                    let drive = resolve(target, clamp).unwrap();
                    assert_eq!(
                        drive,
                        RevoluteChainDrive {
                            mate: 200,
                            requested: target,
                            applied: target,
                            clamped: false,
                            delta: target,
                        }
                    );
                    coordinates.insert(200, drive.applied);
                    let report = evaluate_revolute_chain(&assembly, &joints, &coordinates).unwrap();
                    assert_eq!(report.coordinates[&200], target);
                    assert_eq!(report.stops.get(&200), expected_stop);
                    assert_eq!(report.stops.len(), usize::from(expected_stop.is_some()));
                    assert!((report.measured_twists[&200] - target).abs() <= TOLERANCE);
                    assert_eq!(report.freedom, start.freedom);
                }
            }
            coordinates.insert(200, outside);
            assert_eq!(
                evaluate_revolute_chain(&assembly, &joints, &coordinates),
                Err(CoordinateOutOfBounds { mate: 200, bound })
            );
            for target in [outside, sign * (2.0 * PI / 3.0), sign * f64::MAX] {
                assert_eq!(
                    resolve(target, false),
                    Err(TargetOutOfBounds { mate: 200, bound })
                );
                let drive = resolve(target, true).unwrap();
                assert_eq!(drive.applied, endpoint);
                assert_eq!(drive.requested, target);
                assert!(drive.clamped);
                assert_eq!(drive.delta, endpoint);
            }
        }
    }

    #[test]
    fn validates_limits_and_uses_the_bounded_interval_for_long_travel() {
        let (assembly, mut joints, mut coordinates) = offset_chain();
        for (lower, upper) in [
            (-PI, FRAC_PI_2),
            (-FRAC_PI_2, PI),
            (-0.0, 0.0),
            (FRAC_PI_2, -FRAC_PI_2),
            (f64::NEG_INFINITY, FRAC_PI_2),
            (-FRAC_PI_2, f64::INFINITY),
            (f64::NAN, FRAC_PI_2),
            (-FRAC_PI_2, f64::NAN),
        ] {
            joints.get_mut(&200).unwrap().limits = Some(RevoluteChainLimits { lower, upper });
            assert_eq!(
                evaluate_revolute_chain(&assembly, &joints, &coordinates),
                Err(RevoluteChainError::InvalidLimits { mate: 200 })
            );
        }
        let edge = f64::from_bits(PI.to_bits() - 1);
        joints.get_mut(&200).unwrap().limits = Some(RevoluteChainLimits {
            lower: -edge,
            upper: edge,
        });
        for (from, target) in [
            (-edge, edge),
            (edge, -edge),
            (-FRAC_PI_2, FRAC_PI_2),
            (FRAC_PI_2, -FRAC_PI_2),
        ] {
            coordinates.insert(200, from);
            let start = evaluate_revolute_chain(&assembly, &joints, &coordinates).unwrap();
            let drive = start
                .resolve_request(
                    &joints,
                    RevoluteChainRequest {
                        mate: 200,
                        target,
                        clamp: false,
                    },
                )
                .unwrap();
            assert_eq!(drive.applied, target);
            assert_eq!(drive.delta, target - from);
            assert!(!drive.clamped);
        }
    }

    #[test]
    fn checks_measured_twist_with_circular_tolerance_at_a_bound() {
        let tolerance = 0.5_f64.powi(28);
        for sign in [-1.0, 1.0] {
            let bound = sign * FRAC_PI_2;
            let measured_outside = bound + sign * tolerance;
            assert_eq!(check_twist(200, bound, measured_outside, tolerance), Ok(()));
            assert_eq!(
                check_twist(200, bound, bound + sign * 2.0 * tolerance, tolerance),
                Err(RevoluteChainError::UnsatisfiedTwist { mate: 200 })
            );
            let near_seam = sign * (PI - tolerance / 4.0);
            assert_eq!(check_twist(200, near_seam, -near_seam, tolerance), Ok(()));
        }
    }

    #[test]
    fn resolves_unbounded_targets_in_the_shaft_chart() {
        use RevoluteChainError::{AmbiguousHalfTurn, InvalidTarget, UnknownDriveMate};
        let (assembly, joints, mut coordinates) = offset_chain();
        let before_wrap = 7.0 * PI / 8.0;
        for (from, target, expected_delta) in [
            (before_wrap, -before_wrap, FRAC_PI_4),
            (-before_wrap, before_wrap, -FRAC_PI_4),
            (PI, -PI, 0.0),
        ] {
            coordinates.insert(200, from);
            let start = evaluate_revolute_chain(&assembly, &joints, &coordinates).unwrap();
            let drive = start
                .resolve_request(
                    &joints,
                    RevoluteChainRequest {
                        mate: 200,
                        target,
                        clamp: true,
                    },
                )
                .unwrap();
            assert!((drive.delta - expected_delta).abs() <= 1e-14);
            assert_eq!(drive.applied, target);
            assert!(!drive.clamped);
        }

        coordinates.insert(200, 0.0);
        let start = evaluate_revolute_chain(&assembly, &joints, &coordinates).unwrap();
        let resolve = |mate, target| {
            start.resolve_request(
                &joints,
                RevoluteChainRequest {
                    mate,
                    target,
                    clamp: true,
                },
            )
        };
        for target in [PI, -PI, PI - 0.5e-12, -PI + 0.5e-12] {
            assert_eq!(resolve(200, target), Err(AmbiguousHalfTurn { mate: 200 }));
        }
        assert!(resolve(200, PI - 2e-12).is_ok());
        assert!(resolve(200, FRAC_PI_4).is_ok());
        for target in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 4.0, -4.0] {
            assert_eq!(resolve(200, target), Err(InvalidTarget { mate: 200 }));
        }
        assert_eq!(resolve(300, 0.0), Err(UnknownDriveMate { mate: 300 }));

        for angle in [3.0 * PI, f64::MAX] {
            coordinates.insert(200, angle);
            let report = evaluate_revolute_chain(&assembly, &joints, &coordinates).unwrap();
            assert_eq!(report.coordinates[&200], angle);
            assert!((-PI..=PI).contains(&report.measured_twists[&200]));
            assert!(report.stops.is_empty());
        }
    }

    #[test]
    fn drives_across_the_wrap_and_retries_from_the_active_report() {
        use RevoluteChainError::{AmbiguousHalfTurn, InvalidTarget, UnknownDriveMate};
        let (assembly, joints, mut coordinates) = offset_chain();
        let before_wrap = 7.0 * PI / 8.0;
        coordinates.insert(200, before_wrap);
        let mut session = RevoluteChainSession::new(&assembly, &joints, &coordinates).unwrap();
        let request = |mate, target| RevoluteChainRequest {
            mate,
            target,
            clamp: false,
        };
        for (target, delta) in [(-before_wrap, FRAC_PI_4), (before_wrap, -FRAC_PI_4)] {
            let report = session.drive(request(200, target)).unwrap();
            assert!((report.active_drive.unwrap().delta - delta).abs() <= 1e-14);
            assert_eq!(report.coordinates[&200], target);
            assert_eq!(report.coordinates[&150], coordinates[&150]);
        }

        session.drive(request(200, 0.0)).unwrap();
        let checkpoint = session.accepted().clone();
        for (request, error) in [
            (request(200, PI), AmbiguousHalfTurn { mate: 200 }),
            (request(200, f64::NAN), InvalidTarget { mate: 200 }),
            (request(202, 0.0), UnknownDriveMate { mate: 202 }),
        ] {
            assert_eq!(session.drive(request), Err(error));
            assert_eq!(session.accepted(), &checkpoint);
        }
        let retried = session.drive(request(200, FRAC_PI_4)).unwrap();
        assert!((retried.active_drive.unwrap().delta - FRAC_PI_4).abs() <= 1e-14);
        assert_eq!(retried.coordinates[&200], FRAC_PI_4);
        assert_eq!(retried.coordinates[&150], coordinates[&150]);
    }

    #[test]
    fn rejects_disconnected_free_bodies_and_additional_chain_roots() {
        use RevoluteChainError::*;
        let (mut assembly, joints, coordinates) = offset_chain();
        let evaluate =
            |assembly: &MixedAssembly| evaluate_revolute_chain(assembly, &joints, &coordinates);
        assembly.bodies.push(Body {
            id: 4,
            pose: Pose::IDENTITY,
            grounded: false,
        });
        assert_eq!(evaluate(&assembly), Err(DisconnectedFreeBody { body: 4 }));

        assembly.bodies[3].grounded = true;
        assembly.bodies[2].grounded = true;
        assert_eq!(
            evaluate(&assembly),
            Err(InvalidMateTopology {
                mate: 150,
                parent: 2,
                child: 3
            })
        );

        assembly.bodies[2].grounded = false;
        let Reference::Axis(reference) = &mut assembly.references[2] else {
            unreachable!()
        };
        reference.body = 4;
        assert_eq!(
            evaluate(&assembly),
            Err(InvalidMateTopology {
                mate: 150,
                parent: 4,
                child: 3
            })
        );
    }

    #[test]
    fn rejects_branches_cycles_and_other_mate_kinds() {
        use RevoluteChainError::*;
        let (mut assembly, joints, coordinates) = offset_chain();
        let evaluate =
            |assembly: &MixedAssembly| evaluate_revolute_chain(assembly, &joints, &coordinates);
        let last = assembly.mates[1];
        assembly.mates[1] = Mate::Revolute(RevoluteMate {
            id: 150,
            reference_a: 10,
            reference_b: 13,
        });
        assert_eq!(
            evaluate(&assembly),
            Err(InvalidMateTopology {
                mate: 200,
                parent: 1,
                child: 2
            })
        );

        assembly.mates[1] = last;
        assembly.mates.push(Mate::Revolute(RevoluteMate {
            id: 300,
            reference_a: 13,
            reference_b: 10,
        }));
        assembly.bodies[0].grounded = false;
        assert_eq!(
            evaluate(&assembly),
            Err(InvalidMateTopology {
                mate: 200,
                parent: 1,
                child: 2
            })
        );

        assembly.mates.pop();
        assembly.bodies[0].grounded = true;
        assembly.mates[1] = Mate::Concentric(ConcentricMate {
            id: 150,
            reference_a: 12,
            reference_b: 13,
        });
        assert_eq!(evaluate(&assembly), Err(ExpectedRevoluteMate { mate: 150 }));
    }

    #[test]
    fn requires_joints_and_finite_coordinates_for_exactly_the_authored_mates() {
        use RevoluteChainError::*;
        let (assembly, mut joints, mut coordinates) = offset_chain();
        let angle = coordinates.remove(&150).unwrap();
        assert_eq!(
            evaluate_revolute_chain(&assembly, &joints, &coordinates),
            Err(MissingCoordinate { mate: 150 })
        );
        coordinates.insert(150, angle);
        coordinates.insert(300, angle);
        assert_eq!(
            evaluate_revolute_chain(&assembly, &joints, &coordinates),
            Err(ExtraCoordinate { mate: 300 })
        );
        coordinates.remove(&300);
        for invalid in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            coordinates.insert(150, invalid);
            assert_eq!(
                evaluate_revolute_chain(&assembly, &joints, &coordinates),
                Err(NonFiniteCoordinate { mate: 150 })
            );
        }

        coordinates.insert(150, angle);
        let joint = joints.remove(&150).unwrap();
        assert_eq!(
            evaluate_revolute_chain(&assembly, &joints, &coordinates),
            Err(MissingJoint { mate: 150 })
        );
        joints.insert(150, joint);
        joints.insert(300, joint);
        assert_eq!(
            evaluate_revolute_chain(&assembly, &joints, &coordinates),
            Err(ExtraJoint { mate: 300 })
        );
    }

    #[test]
    fn validates_local_registrations_and_mixed_assembly_records() {
        use RevoluteChainError::*;
        let (mut assembly, mut joints, coordinates) = offset_chain();
        let joint = joints[&200];
        for invalid in [[0.0; 3], Y, [0.1, 1.0, 0.0], [f64::NAN, 1.0, 0.0]] {
            joints.insert(
                200,
                RevoluteChainJoint {
                    parent_direction: invalid,
                    ..joint
                },
            );
            assert_eq!(
                evaluate_revolute_chain(&assembly, &joints, &coordinates),
                Err(InvalidRegistration {
                    mate: 200,
                    reference: 10,
                    body: 1
                })
            );
        }
        joints.insert(
            200,
            RevoluteChainJoint {
                child_direction: Z,
                ..joint
            },
        );
        assert_eq!(
            evaluate_revolute_chain(&assembly, &joints, &coordinates),
            Err(InvalidRegistration {
                mate: 200,
                reference: 11,
                body: 2
            })
        );

        joints.insert(200, joint);
        assembly.bodies[1].pose.translation[0] = f64::INFINITY;
        assert_eq!(
            evaluate_revolute_chain(&assembly, &joints, &coordinates),
            Err(InvalidAssembly(ValidationError::InvalidPose {
                body: 2,
                error: PoseError::NonFiniteTranslation
            }))
        );
        assembly.bodies[1].pose = Pose::IDENTITY;
        let Reference::Axis(reference) = &mut assembly.references[0] else {
            unreachable!()
        };
        reference.origin[0] = f64::NAN;
        assert_eq!(
            evaluate_revolute_chain(&assembly, &joints, &coordinates),
            Err(InvalidAssembly(ValidationError::NonFiniteAxisOrigin {
                reference: 10
            }))
        );
    }

    #[test]
    fn rejects_overflowed_child_placement_and_finite_unfitted_output() {
        use RevoluteChainError::*;
        let (mut assembly, joints, coordinates) = offset_chain();
        assembly.bodies[0].pose = Pose {
            translation: [f64::MAX, 0.0, 0.0],
            ..Pose::IDENTITY
        };
        let Reference::Axis(reference) = &mut assembly.references[0] else {
            unreachable!()
        };
        reference.origin = [f64::MAX, 0.0, 0.0];
        assert_eq!(
            evaluate_revolute_chain(&assembly, &joints, &coordinates),
            Err(InvalidPlacement {
                mate: 200,
                body: 2,
                error: PoseError::NonFiniteTranslation
            })
        );

        let Reference::Axis(reference) = &mut assembly.references[0] else {
            unreachable!()
        };
        reference.origin = [1.0, 2.0, -1.0];
        assert!(matches!(
            evaluate_revolute_chain(&assembly, &joints, &coordinates),
            Err(UnsatisfiedMate { .. })
        ));
    }

    fn offset_chain() -> (
        MixedAssembly,
        BTreeMap<MateId, RevoluteChainJoint>,
        BTreeMap<MateId, f64>,
    ) {
        let root = Pose {
            translation: [3.0, -4.0, 5.0],
            rotation: [FRAC_1_SQRT_2, 0.0, 0.0, FRAC_1_SQRT_2],
        };
        let stale = Pose {
            translation: [1e30, 0.0, 0.0],
            ..Pose::IDENTITY
        };
        let assembly = MixedAssembly {
            bodies: [(1, root, true), (2, stale, false), (3, stale, false)]
                .map(|(id, pose, grounded)| Body { id, pose, grounded })
                .to_vec(),
            references: [
                (10, 1, [1.0, 2.0, -1.0], Y),
                (11, 2, [0.0, -1.0, 2.0], Z),
                (12, 2, [-2.0, 1.0, 1.0], X),
                (13, 3, [1.0, 2.0, -1.0], Y),
            ]
            .map(|(id, body, origin, direction)| {
                Reference::Axis(AxisReference {
                    id,
                    body,
                    origin,
                    direction,
                })
            })
            .to_vec(),
            mates: [
                Mate::Revolute(RevoluteMate {
                    id: 200,
                    reference_a: 10,
                    reference_b: 11,
                }),
                Mate::Revolute(RevoluteMate {
                    id: 150,
                    reference_a: 12,
                    reference_b: 13,
                }),
            ]
            .to_vec(),
            tolerances: Tolerances {
                linear: TOLERANCE,
                angular: TOLERANCE,
            },
        };
        let joints = BTreeMap::from([
            (
                200,
                RevoluteChainJoint {
                    parent_direction: [2.0, 1.0, 0.0],
                    child_direction: Y,
                    limits: None,
                },
            ),
            (
                150,
                RevoluteChainJoint {
                    parent_direction: Z,
                    child_direction: X,
                    limits: None,
                },
            ),
        ]);
        (
            assembly,
            joints,
            BTreeMap::from([(200, FRAC_PI_2), (150, -FRAC_PI_2)]),
        )
    }

    fn evaluate_arm(
        grounded: &Placements,
        mates: &[CapturedMate; 2],
        angles: [f64; 2],
    ) -> Placements {
        let mut placements = grounded.clone();
        assert_eq!(mates.each_ref().map(|mate| mate.mate_id), [200, 201]);
        for (mate, angle) in mates.iter().zip(angles) {
            let [a, b] = &mate.references;
            let pose = child_pose(
                placements[&a.body_id],
                &a.attachment(),
                &b.attachment(),
                angle,
            )
            .unwrap();
            assert!(placements.insert(b.body_id, pose).is_none());
        }
        placements
    }

    fn assert_poses(grounded: &Placements, actual: &Placements, expected: &[BodyPose; 6]) {
        assert_eq!(actual.len(), expected.len());
        for (&id, &ground) in grounded {
            assert_eq!(actual[&id], ground);
        }
        for body in expected {
            assert_pose(actual[&body.body_id], body.pose);
        }
    }

    #[track_caller]
    fn assert_pose(actual: Pose, expected: Frame) {
        actual.validate().unwrap();
        let actual = Frame::from_pose(actual);
        let distance = norm(subtract(actual.origin, expected.origin));
        assert!(distance <= TOLERANCE, "translation error {distance} m");
        // Frobenius distance between two proper rotations is 2√2 sin(angle / 2).
        let squared_distance = actual
            .rotation_columns
            .into_iter()
            .flatten()
            .zip(expected.rotation_columns.into_iter().flatten())
            .map(|(a, b)| (a - b).powi(2))
            .sum::<f64>();
        let angle = 2.0 * (squared_distance.sqrt() / (2.0 * SQRT_2)).asin();
        assert!(angle <= TOLERANCE, "rotation error {angle} rad");
    }

    #[derive(Deserialize)]
    struct Capture {
        body_map: [Component; 6],
        initial: Initial,
        operations: [Operation; 7],
    }

    #[derive(Deserialize)]
    struct Component {
        body_id: BodyId,
        grounded: bool,
    }

    #[derive(Deserialize)]
    struct Initial {
        coordinates_rad: [f64; 2],
        mates: [CapturedMate; 2],
        poses: [BodyPose; 6],
    }

    #[derive(Deserialize)]
    struct Operation {
        operation: String,
        requested_hinge_rad: Option<f64>,
        applied_coordinates_rad: [f64; 2],
        #[serde(alias = "preview_poses", alias = "committed_poses")]
        poses: [BodyPose; 6],
        edited_reference_id: Option<crate::ReferenceId>,
        mates: Option<[CapturedMate; 2]>,
    }

    #[derive(Deserialize)]
    struct CapturedMate {
        mate_id: crate::MateId,
        references: [CapturedReference; 2],
    }

    #[derive(Deserialize)]
    struct CapturedReference {
        body_id: BodyId,
        local_frame: Frame,
    }

    impl CapturedReference {
        fn attachment(&self) -> Attachment {
            let [x, _, z] = self.local_frame.rotation_columns;
            Attachment::new(self.local_frame.origin, z, x).unwrap()
        }
    }

    #[derive(Deserialize)]
    struct BodyPose {
        body_id: BodyId,
        pose: Frame,
    }

    #[derive(Clone, Copy, Deserialize)]
    struct Frame {
        origin: [f64; 3],
        rotation_columns: [[f64; 3]; 3],
    }

    impl Frame {
        fn from_pose(pose: Pose) -> Self {
            Self {
                origin: pose.translation,
                rotation_columns: [X, Y, Z].map(|axis| rotate(pose.rotation, axis)),
            }
        }
    }
}
