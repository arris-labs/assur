use assur::{
    AxisReference, Body, BodyId, Mate, MateId, MixedAssembly, Placements, Pose, Reference,
    ReferenceId, RevoluteChainJoint, RevoluteChainLimits, RevoluteChainReport, RevoluteMate,
    Tolerances,
};
use assur_check::{MixedCheckReport, check_mixed};
use serde::Deserialize;
use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_6, SQRT_2};

const TRACE: &str = include_str!("../../../../tests/fixtures/cycle-2-consumer-trace.json");
pub(super) const TOLERANCES: Tolerances = Tolerances {
    linear: 1e-8,
    angular: 1e-8,
};
pub(super) const BODIES: [(BodyId, &str, bool); 6] = [
    (10, "C4VR764XTFX0Z", true),
    (20, "FEJ0R7MAVP776", false),
    (30, "4GM777SG0Q2K8", false),
    (40, "ACF5C6ZNQV1MW", true),
    (50, "D3R8R4JY3BKPH", true),
    (60, "1FQK0FQ03Z16X", true),
];
pub(super) const ENDPOINTS: [(MateId, ReferenceId, ReferenceId, BodyId, BodyId); 2] =
    [(200, 2000, 2001, 10, 20), (201, 2010, 2011, 20, 30)];

pub(super) fn assert_sample(
    assembly: &MixedAssembly,
    mates: &[CapturedMate; 2],
    sample: &Sample,
    hinge: f64,
) -> MixedCheckReport {
    let placements = sample.placements();
    for body in &assembly.bodies {
        let candidate = placements[&body.id];
        candidate.validate().unwrap();
        if body.grounded {
            assert_eq!(candidate, body.pose);
        }
    }
    let checked = check_mixed(assembly, &placements).unwrap();
    assert_check_ids(&checked);
    assert!(checked.is_satisfied(), "hinge {hinge} rad: {checked:?}");
    for mate in &checked.mates {
        assert!(mate.linear_deviation <= TOLERANCES.linear, "{mate:?}");
        assert!(
            mate.angular_deviation.unwrap() <= TOLERANCES.angular,
            "{mate:?}"
        );
    }

    // Measure twist from the captured frame bases because revolute fits leave it free.
    for (recorded, expected) in sample.coordinates_rad.into_iter().zip([hinge, FRAC_PI_6]) {
        assert!((recorded - expected).abs() <= TOLERANCES.angular);
    }
    let measured = coordinates_from_basis(mates, |id| {
        sample
            .poses
            .iter()
            .find(|body| body.body_id == id)
            .unwrap()
            .pose
            .rotation_columns
    });
    assert_coordinate_values(measured, sample.coordinates_rad);
    checked
}

pub(super) fn assert_coordinate_values(measured: [f64; 2], recorded: [f64; 2]) {
    for ((measured, recorded), (mate, ..)) in measured.into_iter().zip(recorded).zip(ENDPOINTS) {
        assert!(
            (measured - recorded).abs() <= TOLERANCES.angular,
            "mate {mate}: measured {measured}, recorded {recorded}"
        );
    }
}

pub(super) fn measured_coordinates(mates: &[CapturedMate; 2], placements: &Placements) -> [f64; 2] {
    coordinates_from_basis(mates, |id| {
        Frame::from_pose(placements[&id]).rotation_columns
    })
}

fn coordinates_from_basis(
    mates: &[CapturedMate; 2],
    world_basis: impl Fn(BodyId) -> [[f64; 3]; 3],
) -> [f64; 2] {
    mates.each_ref().map(|mate| {
        let [[parent_x, parent_y, _], [child_x, ..]] =
            mate.references.each_ref().map(|reference| {
                let columns = world_basis(reference.body_id);
                reference.local_frame.rotation_columns.map(|column| {
                    std::array::from_fn(|i| dot(columns.map(|world| world[i]), column))
                })
            });
        dot(parent_y, child_x).atan2(dot(parent_x, child_x))
    })
}

pub(super) fn assert_check_ids(checked: &MixedCheckReport) {
    assert_eq!(
        checked
            .mates
            .iter()
            .map(|mate| (
                mate.mate,
                mate.reference_a,
                mate.reference_b,
                mate.body_a,
                mate.body_b,
            ))
            .collect::<Vec<_>>(),
        ENDPOINTS
    );
}

pub(super) fn chain_joints(
    mates: &[CapturedMate; 2],
    hinge_limits: Option<RevoluteChainLimits>,
) -> BTreeMap<MateId, RevoluteChainJoint> {
    mates
        .iter()
        .map(|mate| {
            let [parent_direction, child_direction] = mate
                .references
                .each_ref()
                .map(|reference| reference.local_frame.rotation_columns[0]);
            (
                mate.mate_id,
                RevoluteChainJoint {
                    parent_direction,
                    child_direction,
                    limits: if mate.mate_id == 200 {
                        hinge_limits
                    } else {
                        None
                    },
                },
            )
        })
        .collect()
}

pub(super) fn assert_chain_report(
    assembly: &MixedAssembly,
    mates: &[CapturedMate; 2],
    report: &RevoluteChainReport,
    angles: [f64; 2],
    oracle: &Sample,
) {
    let ids = mates.each_ref().map(|mate| mate.mate_id);
    assert_eq!(
        report.coordinates,
        BTreeMap::from([(ids[0], angles[0]), (ids[1], angles[1])])
    );
    let checked = check_mixed(assembly, &report.placements).unwrap();
    assert_check_ids(&checked);
    assert!(checked.is_satisfied(), "{checked:?}");
    assert_eq!(
        report
            .mates
            .iter()
            .map(|mate| (
                mate.mate,
                mate.reference_a,
                mate.reference_b,
                mate.body_a,
                mate.body_b
            ))
            .collect::<Vec<_>>(),
        ENDPOINTS,
    );
    for mate in &report.mates {
        assert!(mate.satisfied, "{mate:?}");
        assert!(
            mate.linear_deviation.unwrap() <= TOLERANCES.linear,
            "{mate:?}"
        );
        assert!(
            mate.angular_deviation.unwrap() <= TOLERANCES.angular,
            "{mate:?}"
        );
    }
    for body in &assembly.bodies {
        let placement = report.placements[&body.id];
        placement.validate().unwrap();
        if body.grounded {
            assert_eq!(placement, body.pose);
        }
        let expected = oracle
            .poses
            .iter()
            .find(|pose| pose.body_id == body.id)
            .unwrap();
        assert_frame_change(expected.pose, Frame::from_pose(placement), [0.0; 3]);
    }

    assert_coordinate_values(angles, oracle.coordinates_rad);
    let measured = measured_coordinates(mates, &report.placements);
    assert_coordinate_values(measured, angles);
    assert_coordinate_values(ids.map(|id| report.measured_twists[&id]), measured);
    let driven = report.active_drive.is_some();
    let expected_freedom = if driven { (12, 0) } else { (10, 2) };
    assert_eq!(
        (report.freedom.rank, report.freedom.mechanism_dof),
        expected_freedom,
    );
    assert_eq!(
        report.freedom.body_dof,
        assembly
            .bodies
            .iter()
            .map(|body| (
                body.id,
                match (driven, body.id) {
                    (false, 20) => 1,
                    (false, 30) => 2,
                    _ => 0,
                }
            ))
            .collect()
    );
    assert!(report.freedom.floating_components.is_empty());
}

pub(super) fn assert_mate_map(mates: &[CapturedMate; 2], capture: &Capture) {
    for ((mate, joint_id), (id, reference_a, reference_b, body_a, body_b)) in mates
        .iter()
        .zip(["0G7W8ZGKFDKEV", "0M0FHYS0BH8QE"])
        .zip(ENDPOINTS)
    {
        assert_eq!(mate.mate_id, id);
        assert_eq!(mate.joint_id, joint_id);
        for (reference, (expected_id, body_id)) in mate
            .references
            .iter()
            .zip([(reference_a, body_a), (reference_b, body_b)])
        {
            assert_eq!(reference.reference_id, expected_id);
            assert_eq!(reference.body_id, body_id);
            let body = capture
                .body_map
                .iter()
                .find(|body| body.body_id == body_id)
                .unwrap();
            assert_eq!(reference.anchor.path, body.component_path);
            assert!(!reference.anchor.axis.is_empty());
            assert!(!reference.anchor.origin.is_empty());
            reference.local_frame.assert_proper_rotation();
        }
    }
}

pub(super) fn assert_frame_change(before: Frame, after: Frame, displacement: [f64; 3]) {
    let (distance, angle) = frame_difference(before, after, displacement);
    assert!(
        distance <= TOLERANCES.linear,
        "translation changed by {distance} m"
    );
    assert!(
        angle <= TOLERANCES.angular,
        "rotation changed by {angle} rad"
    );
}

pub(super) fn frame_difference(before: Frame, after: Frame, displacement: [f64; 3]) -> (f64, f64) {
    let difference = std::array::from_fn(|i| after.origin[i] - before.origin[i] - displacement[i]);
    // The Frobenius distance between two proper rotations is 2√2 sin(angle / 2).
    let squared_distance = before
        .rotation_columns
        .into_iter()
        .flatten()
        .zip(after.rotation_columns.into_iter().flatten())
        .map(|(before, after)| (after - before).powi(2))
        .sum::<f64>();
    let angle = 2.0 * (squared_distance.sqrt() / (2.0 * SQRT_2)).asin();
    (dot(difference, difference).sqrt(), angle)
}

fn rotate_by_quaternion([w, x, y, z]: [f64; 4], vector: [f64; 3]) -> [f64; 3] {
    let axis = [x, y, z];
    let uv = cross(axis, vector);
    let uuv = cross(axis, uv);
    std::array::from_fn(|i| vector[i] + 2.0 * (w * uv[i] + uuv[i]))
}

fn cross([ax, ay, az]: [f64; 3], [bx, by, bz]: [f64; 3]) -> [f64; 3] {
    [ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx]
}

pub(super) fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}

pub(super) fn capture() -> Capture {
    serde_json::from_str(TRACE).expect("valid ArriX capture JSON")
}

#[derive(Deserialize)]
pub(super) struct Capture {
    pub(super) format_version: u32,
    pub(super) pose_provider: Option<String>,
    pub(super) source_document: String,
    pub(super) assembly_id: String,
    pub(super) body_map: [Component; 6],
    pub(super) hinge_limits_rad: [f64; 2],
    pub(super) initial: Initial,
    pub(super) operations: [Operation; 7],
}

impl Capture {
    pub(super) fn assembly(&self, mates: &[CapturedMate; 2]) -> MixedAssembly {
        self.assembly_from(mates, &self.initial.sample.placements())
    }

    pub(super) fn assembly_from(
        &self,
        mates: &[CapturedMate; 2],
        placements: &Placements,
    ) -> MixedAssembly {
        MixedAssembly {
            bodies: self
                .body_map
                .iter()
                .map(|body| Body {
                    id: body.body_id,
                    pose: placements[&body.body_id],
                    grounded: body.grounded,
                })
                .collect(),
            references: mates
                .iter()
                .flat_map(|mate| &mate.references)
                .map(|reference| {
                    Reference::Axis(AxisReference {
                        id: reference.reference_id,
                        body: reference.body_id,
                        origin: reference.local_frame.origin,
                        direction: reference.local_frame.rotation_columns[2],
                    })
                })
                .collect(),
            mates: mates
                .iter()
                .map(|mate| {
                    Mate::Revolute(RevoluteMate {
                        id: mate.mate_id,
                        reference_a: mate.references[0].reference_id,
                        reference_b: mate.references[1].reference_id,
                    })
                })
                .collect(),
            tolerances: TOLERANCES,
        }
    }
}

#[derive(Deserialize)]
pub(super) struct Component {
    pub(super) body_id: BodyId,
    pub(super) component_path: [String; 1],
    pub(super) grounded: bool,
}

#[derive(Deserialize)]
pub(super) struct Initial {
    pub(super) mates: [CapturedMate; 2],
    #[serde(flatten)]
    pub(super) sample: Sample,
}

#[derive(Deserialize)]
pub(super) struct Operation {
    pub(super) outcome: String,
    #[serde(flatten)]
    pub(super) sample: Sample,
    #[serde(flatten)]
    pub(super) kind: OperationKind,
}

#[derive(Deserialize)]
#[serde(tag = "operation", rename_all = "snake_case")]
pub(super) enum OperationKind {
    Preview {
        requested_hinge_rad: f64,
        active_bound: Option<String>,
    },
    Release {
        command_count: usize,
        command: serde_json::Value,
    },
    InwardPreview {
        active_bound_at_start: String,
        allowed_direction_at_start: String,
        starting_coordinates_rad: [f64; 2],
        requested_hinge_rad: f64,
    },
    EditWidthAndEvaluate {
        edited_reference_id: ReferenceId,
        parameter: String,
        previous_metres: f64,
        requested_metres: f64,
        mates: Box<[CapturedMate; 2]>,
    },
}

#[derive(Deserialize)]
pub(super) struct Sample {
    #[serde(alias = "applied_coordinates_rad")]
    pub(super) coordinates_rad: [f64; 2],
    #[serde(alias = "preview_poses", alias = "committed_poses")]
    pub(super) poses: [BodyPose; 6],
}

impl Sample {
    pub(super) fn placements(&self) -> Placements {
        assert_eq!(
            self.poses.each_ref().map(|record| record.body_id),
            BODIES.map(|(id, _, _)| id)
        );
        self.poses
            .iter()
            .map(|record| (record.body_id, record.pose.as_pose()))
            .collect()
    }
}

#[derive(Deserialize)]
pub(super) struct CapturedMate {
    pub(super) mate_id: MateId,
    joint_id: String,
    pub(super) references: [CapturedReference; 2],
}

#[derive(Deserialize)]
pub(super) struct CapturedReference {
    pub(super) reference_id: ReferenceId,
    pub(super) body_id: BodyId,
    pub(super) local_frame: Frame,
    pub(super) anchor: Anchor,
}

#[derive(Debug, Deserialize, PartialEq, Eq)]
pub(super) struct Anchor {
    path: [String; 1],
    origin: String,
    axis: String,
}

#[derive(Deserialize)]
pub(super) struct BodyPose {
    pub(super) body_id: BodyId,
    pub(super) pose: Frame,
}

#[derive(Clone, Copy, Deserialize)]
pub(super) struct Frame {
    origin: [f64; 3],
    pub(super) rotation_columns: [[f64; 3]; 3],
}

impl Frame {
    pub(super) fn from_pose(pose: Pose) -> Self {
        Self {
            origin: pose.translation,
            rotation_columns: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
                .map(|column| rotate_by_quaternion(pose.rotation, column)),
        }
    }

    fn assert_proper_rotation(self) {
        let [x, y, z] = self.rotation_columns;
        for component in [dot(x, x) - 1.0, dot(y, y) - 1.0, dot(x, y)] {
            assert!(component.abs() <= TOLERANCES.angular);
        }
        let cross_xy = cross(x, y);
        let difference = std::array::from_fn(|i| cross_xy[i] - z[i]);
        assert!(dot(difference, difference).sqrt() <= TOLERANCES.angular);
    }

    fn as_pose(self) -> Pose {
        self.assert_proper_rotation();
        let [[xx, yx, zx], [xy, yy, zy], [xz, yz, zz]] = self.rotation_columns;
        // Use the trace when positive, or the largest matrix diagonal near half turns.
        let trace = xx + yy + zz;
        let (diagonal, components) = if trace > 0.0 {
            let diagonal = 1.0 + trace;
            (diagonal, [diagonal, zy - yz, xz - zx, yx - xy])
        } else if xx >= yy && xx >= zz {
            let diagonal = 1.0 + xx - yy - zz;
            (diagonal, [zy - yz, diagonal, xy + yx, xz + zx])
        } else if yy >= zz {
            let diagonal = 1.0 + yy - zz - xx;
            (diagonal, [xz - zx, xy + yx, diagonal, yz + zy])
        } else {
            let diagonal = 1.0 + zz - xx - yy;
            (diagonal, [yx - xy, xz + zx, yz + zy, diagonal])
        };
        Pose {
            translation: self.origin,
            rotation: components.map(|value| value / (2.0 * diagonal.sqrt())),
        }
    }
}
