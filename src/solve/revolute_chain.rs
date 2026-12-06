use crate::geometry::{add, cross, quaternion_product, rotate, subtract, unit};
use crate::spin::registered_direction;
use crate::{Pose, PoseError};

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
    use crate::{BodyId, Placements};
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
    fn composes_nonparallel_offset_pins_under_a_rotated_root() {
        // The root maps local X to world Y, local Y to world -X and preserves Z.
        let root = Pose {
            translation: [3.0, -4.0, 5.0],
            rotation: [FRAC_1_SQRT_2, 0.0, 0.0, FRAC_1_SQRT_2],
        };
        let a = Attachment::new([1.0, 2.0, -1.0], Y, [2.0, 1.0, 0.0]).unwrap();
        let b = Attachment::new([0.0, -1.0, 2.0], Z, Y).unwrap();
        let middle = child_pose(root, &a, &b, FRAC_PI_2).unwrap();
        // The first world pin is [1, -3, 4], directed along -X. The positive
        // quarter turn sends the parent registration +Y to -Z at the child.
        assert_pose(
            middle,
            Frame {
                origin: [3.0, -3.0, 3.0],
                rotation_columns: [Y, NEG_Z, NEG_X],
            },
        );

        let a = Attachment::new([-2.0, 1.0, 1.0], X, Z).unwrap();
        let b = Attachment::new([1.0, 2.0, -1.0], Y, X).unwrap();
        let tip = child_pose(middle, &a, &b, -FRAC_PI_2).unwrap();
        // The second world pin is [2, -5, 2], directed along +Y. The negative
        // quarter turn sends the parent registration -X to -Z at the child.
        assert_pose(
            tip,
            Frame {
                origin: [3.0, -7.0, 3.0],
                rotation_columns: [NEG_Z, Y, X],
            },
        );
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
