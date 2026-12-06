use super::{Endpoints, FreedomReport, MateReport, Solver};
use crate::geometry::{add, cross, dot, norm, quaternion_product, rotate, subtract, unit};
use crate::spin::registered_direction;
use crate::{
    AxisReference, BodyId, MateId, MixedAssembly, Placements, Pose, PoseError, ReferenceId,
    ValidationError,
};
use std::collections::{BTreeMap, BTreeSet};
use std::{error::Error, fmt};

/// Body-local directions that register zero twist at a revolute joint.
///
/// The directions are projected onto their respective joint axis planes.
/// After normalization, each direction must project to a length of at least 0.5.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RevoluteChainJoint {
    /// Registration on the body of the mate's first endpoint.
    pub parent_direction: [f64; 3],
    /// Registration on the body of the mate's second endpoint.
    pub child_direction: [f64; 3],
}

/// Evaluated placements and undriven equality freedom of a grounded revolute chain.
#[derive(Clone, Debug, PartialEq)]
pub struct RevoluteChainReport {
    /// Local-to-world placements, with grounded poses copied exactly.
    pub placements: Placements,
    /// Supplied coordinates in radians, keyed by mate ID.
    pub coordinates: BTreeMap<MateId, f64>,
    /// Principal twists measured from the returned placements, keyed by mate ID.
    pub measured_twists: BTreeMap<MateId, f64>,
    /// Hard-mate measurements in ascending mate ID order.
    pub mates: Vec<MateReport>,
    /// Equality freedom of the hard mates.
    pub freedom: FreedomReport,
}

/// Why direct evaluation of a revolute chain failed.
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
/// axis with the right-hand rule. Free input placements are validated, then
/// recomputed from the grounded root and the local attachments. Additional
/// isolated grounded bodies keep their authored placements.
///
/// # Errors
///
/// Returns a typed error for malformed input, unsupported topology, invalid
/// registrations or coordinates, or a candidate that cannot satisfy the hard mates.
pub fn evaluate_revolute_chain(
    assembly: &MixedAssembly,
    joints: &BTreeMap<MateId, RevoluteChainJoint>,
    coordinates: &BTreeMap<MateId, f64>,
) -> Result<RevoluteChainReport, RevoluteChainError> {
    use RevoluteChainError::*;

    assembly.validate().map_err(InvalidAssembly)?;
    let mut solver = Solver::new(
        &assembly.bodies,
        assembly.references.iter().copied(),
        assembly.mates.iter().copied(),
        assembly.tolerances,
    )
    .map_err(InvalidAssembly)?;
    let mut placements: Placements = assembly
        .bodies
        .iter()
        .filter(|body| body.grounded)
        .map(|body| (body.id, body.pose))
        .collect();
    let chain = ordered_chain(&solver, &placements)?;
    let has_mate = |id| {
        solver
            .mates
            .binary_search_by_key(id, |mate| mate.id)
            .is_ok()
    };
    if let Some(&mate) = joints.keys().find(|id| !has_mate(id)) {
        return Err(ExtraJoint { mate });
    }
    if let Some(&mate) = coordinates.keys().find(|id| !has_mate(id)) {
        return Err(ExtraCoordinate { mate });
    }

    let mut measured_twists = BTreeMap::new();
    let mut length = assembly.tolerances.linear;
    for (mate, parent, child) in chain {
        let joint = joints.get(&mate).ok_or(MissingJoint { mate })?;
        let &angle = coordinates.get(&mate).ok_or(MissingCoordinate { mate })?;
        if !angle.is_finite() {
            return Err(NonFiniteCoordinate { mate });
        }
        let attachment = |axis: AxisReference, direction| {
            Attachment::new(axis.origin, axis.direction, direction).ok_or(InvalidRegistration {
                mate,
                reference: axis.id,
                body: axis.body,
            })
        };
        let a = attachment(parent, joint.parent_direction)?;
        let b = attachment(child, joint.child_direction)?;
        let parent_pose = placements[&parent.body];
        let pose = child_pose(parent_pose, &a, &b, angle).map_err(|error| InvalidPlacement {
            mate,
            body: child.body,
            error,
        })?;
        measured_twists.insert(mate, measured_twist(parent_pose, &a, pose, &b));
        placements.insert(child.body, pose);
        length = length.max(norm(a.origin)).max(norm(b.origin));
    }

    // Scale the shared rank calculation by the connected joint geometry.
    // Old free placements and isolated bodies contribute no joint rows.
    solver.length = length.min(f64::MAX);
    let evaluations = solver.evaluate_hard(&placements);
    let mates = solver.mate_reports(&evaluations.hard);
    if let Some(mate) = mates.iter().find(|mate| !mate.satisfied) {
        return Err(UnsatisfiedMate { mate: mate.mate });
    }
    let freedom = solver.freedom(&placements, &evaluations);
    Ok(RevoluteChainReport {
        placements,
        coordinates: coordinates.clone(),
        measured_twists,
        mates,
        freedom,
    })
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
                },
            ),
            (
                150,
                RevoluteChainJoint {
                    parent_direction: Z,
                    child_direction: X,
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
