use assur::{
    AxisReference, Body, BodyId, Mate, MateId, MixedAssembly, Placements, Pose, Reference,
    ReferenceId, RevoluteMate, ShaftSpinError, ShaftSpinSession, ShaftSpinSpec, SliderCrankError,
    SliderCrankSession, SliderCrankSpec, SolveOptions, SolveOutcome, Tolerances, solve_mixed,
};
use assur_check::{MixedCheckReport, check_mixed};
use serde::Deserialize;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, FRAC_PI_6, PI, SQRT_2};
use std::time::Instant;

const TRACE: &str = include_str!("../../../tests/fixtures/cycle-2-consumer-trace.json");
const TOLERANCES: Tolerances = Tolerances {
    linear: 1e-8,
    angular: 1e-8,
};
const BODIES: [(BodyId, &str, bool); 6] = [
    (10, "C4VR764XTFX0Z", true),
    (20, "FEJ0R7MAVP776", false),
    (30, "4GM777SG0Q2K8", false),
    (40, "ACF5C6ZNQV1MW", true),
    (50, "D3R8R4JY3BKPH", true),
    (60, "1FQK0FQ03Z16X", true),
];
const ENDPOINTS: [(MateId, ReferenceId, ReferenceId, BodyId, BodyId); 2] =
    [(200, 2000, 2001, 10, 20), (201, 2010, 2011, 20, 30)];

#[test]
fn checks_every_pose_in_the_consumer_trace() {
    let capture = capture();
    assert_eq!(capture.format_version, 1);
    assert_eq!(capture.hinge_limits_rad, [-FRAC_PI_2, FRAC_PI_2]);
    for (record, (id, path, grounded)) in capture.body_map.iter().zip(BODIES) {
        assert_eq!(record.body_id, id);
        assert_eq!(record.component_path, [path]);
        assert_eq!(record.grounded, grounded);
    }

    assert_mate_map(&capture.initial.mates, &capture);
    let initial_assembly = capture.assembly(&capture.initial.mates);
    assert_sample(
        &initial_assembly,
        &capture.initial.mates,
        &capture.initial.sample,
        0.0,
    );

    let [previews @ .., release, inward, edit] = &capture.operations;
    for (operation, (request, applied, bound, expected_outcome)) in previews.iter().zip([
        (0.0, 0.0, None, "accepted"),
        (FRAC_PI_4, FRAC_PI_4, None, "accepted"),
        (FRAC_PI_2, FRAC_PI_2, Some("upper"), "accepted"),
        (2.0 * PI / 3.0, FRAC_PI_2, Some("upper"), "clamped"),
    ]) {
        let OperationKind::Preview {
            requested_hinge_rad,
            active_bound,
        } = &operation.kind
        else {
            panic!("expected preview at {request} rad");
        };
        assert!((requested_hinge_rad - request).abs() <= TOLERANCES.angular);
        assert_eq!(active_bound.as_deref(), bound);
        assert_eq!(operation.outcome, expected_outcome);
        assert_sample(
            &initial_assembly,
            &capture.initial.mates,
            &operation.sample,
            applied,
        );
    }

    let last_preview = &previews[3].sample;
    let OperationKind::Release { command_count } = &release.kind else {
        panic!("expected release after previews");
    };
    let released = &release.sample;
    assert_eq!(release.outcome, "committed");
    assert_eq!(*command_count, 1);
    assert_sample(
        &initial_assembly,
        &capture.initial.mates,
        released,
        FRAC_PI_2,
    );
    for (before, after) in last_preview.poses.iter().zip(&released.poses) {
        assert_frame_change(before.pose, after.pose, [0.0; 3]);
    }

    let OperationKind::InwardPreview {
        active_bound_at_start,
        allowed_direction_at_start,
        starting_coordinates_rad,
        requested_hinge_rad,
    } = &inward.kind
    else {
        panic!("expected inward preview after release");
    };
    assert_eq!(active_bound_at_start, "upper");
    assert_eq!(allowed_direction_at_start, "decreasing");
    assert_eq!(*starting_coordinates_rad, released.coordinates_rad);
    assert!((requested_hinge_rad - FRAC_PI_4).abs() <= TOLERANCES.angular);
    assert_eq!(inward.outcome, "accepted");
    assert_sample(
        &initial_assembly,
        &capture.initial.mates,
        &inward.sample,
        FRAC_PI_4,
    );

    let OperationKind::EditWidthAndEvaluate {
        edited_reference_id,
        parameter,
        previous_metres,
        requested_metres,
        mates,
    } = &edit.kind
    else {
        panic!("expected width edit after the inward probe");
    };
    let sample = &edit.sample;
    assert_eq!(edit.outcome, "committed");
    assert_eq!(*edited_reference_id, 2000);
    assert_eq!(parameter, "w");
    assert_eq!([*previous_metres, *requested_metres], [0.04, 0.05]);
    assert_mate_map(mates, &capture);
    let edit_assembly = capture.assembly(mates);
    assert_sample(&edit_assembly, mates, sample, FRAC_PI_2);
    let width_displacement = [0.010, 0.0, 0.0];
    for (before, after) in released.poses.iter().zip(&sample.poses) {
        let expected = if matches!(after.body_id, 20 | 30) {
            width_displacement
        } else {
            [0.0; 3]
        };
        assert_frame_change(before.pose, after.pose, expected);
    }
    for (initial, edited) in capture.initial.mates.iter().zip(mates.iter()) {
        for (before, after) in initial.references.iter().zip(&edited.references) {
            assert_eq!(before.anchor, after.anchor);
            let expected = if after.reference_id == 2000 {
                width_displacement
            } else {
                [0.0; 3]
            };
            assert_frame_change(before.local_frame, after.local_frame, expected);
        }
    }
}

#[test]
fn moving_the_servo_and_horn_together_only_breaks_the_hinge() {
    let capture = capture();
    let assembly = capture.assembly(&capture.initial.mates);
    let mut displaced = capture.initial.sample.placements();
    let hinge = capture.initial.mates[0].references[0].local_frame;
    let offset = [1e-4, 0.0, 0.0];
    // Body 10 has the identity placement, so its body-local direction is also world-space.
    assert_eq!(displaced[&10], Pose::IDENTITY);
    assert_eq!(dot(hinge.rotation_columns[2], offset), 0.0);
    for id in [20, 30] {
        let pose = displaced.get_mut(&id).unwrap();
        pose.translation = std::array::from_fn(|i| pose.translation[i] + offset[i]);
    }

    let checked = check_mixed(&assembly, &displaced).unwrap();
    assert_check_ids(&checked);
    assert!(checked.grounded_violations.is_empty());
    assert!(!checked.is_satisfied());
    let [hinge, spin] = checked.mates.as_slice() else {
        unreachable!();
    };
    assert!(!hinge.satisfied);
    assert!((hinge.linear_deviation - 1e-4).abs() <= TOLERANCES.linear);
    assert!(hinge.angular_deviation.unwrap() <= TOLERANCES.angular);
    assert!(spin.satisfied);
    assert!(spin.linear_deviation <= TOLERANCES.linear);
    assert!(spin.angular_deviation.unwrap() <= TOLERANCES.angular);
}

#[test]
fn batch_checks_consumer_proposed_placements() {
    let capture = capture();
    let operations = capture
        .operations
        .iter()
        .zip([
            "zero preview",
            "π/4 preview",
            "π/2 preview",
            "clamped preview",
            "release",
            "inward preview",
            "edited placement",
        ])
        .map(|(operation, label)| {
            let mates = match &operation.kind {
                OperationKind::EditWidthAndEvaluate { mates, .. } => mates.as_ref(),
                _ => &capture.initial.mates,
            };
            (label, &operation.sample, mates)
        });
    let initial = ("initial", &capture.initial.sample, &capture.initial.mates);
    for (label, sample, mates) in std::iter::once(initial).chain(operations) {
        let expected = sample.placements();
        let assembly = capture.assembly_from(mates, &expected);
        assert_eq!(solve_hard_mates(label, &assembly), expected);
    }
}

#[test]
fn first_moving_preview_requires_an_open_chain_drive() {
    let capture = capture();
    let [stationary, moving, ..] = &capture.operations;
    assert!(
        matches!(moving.kind, OperationKind::Preview { requested_hinge_rad, active_bound: None }
        if requested_hinge_rad == FRAC_PI_4)
    );
    let mates = &capture.initial.mates;
    let mut previous = stationary.sample.placements();
    let mut arm = capture.assembly_from(mates, &previous);
    // Omit the isolated grounded parts while retaining both arm joints.
    arm.bodies.retain(|body| matches!(body.id, 10 | 20 | 30));
    previous.retain(|id, _| matches!(id, 10 | 20 | 30));
    let mut expected = moving.sample.placements();
    expected.retain(|id, _| matches!(id, 10 | 20 | 30));
    assert!(check_mixed(&arm, &expected).unwrap().is_satisfied());
    assert_coordinate_values(
        measured_coordinates(mates, &expected),
        [FRAC_PI_4, FRAC_PI_6],
    );

    let started = Instant::now();
    let slider_crank = SliderCrankSession::new(
        &arm,
        SliderCrankSpec {
            crank_mate: 200,
            slider_mate: 201,
            ground_direction: mates[0].references[0].local_frame.rotation_columns[0],
            crank_direction: mates[0].references[1].local_frame.rotation_columns[0],
        },
    );
    let slider_crank_elapsed = started.elapsed();
    let started = Instant::now();
    let shaft_spin = ShaftSpinSession::new(
        &arm,
        ShaftSpinSpec {
            concentric_mate: 200,
            shoulder_mate: 201,
            bore_direction: mates[0].references[0].local_frame.rotation_columns[0],
            shaft_direction: mates[0].references[1].local_frame.rotation_columns[0],
        },
    );
    let shaft_spin_elapsed = started.elapsed();
    assert_eq!(
        slider_crank.err(),
        Some(SliderCrankError::ExpectedSliderMate { mate: 201 })
    );
    assert_eq!(
        shaft_spin.err(),
        Some(ShaftSpinError::ExpectedConcentricMate { mate: 200 })
    );
    eprintln!(
        "π/4 preview setup: SliderCrankSession::new ExpectedSliderMate(201), {slider_crank_elapsed:?}"
    );
    eprintln!(
        "π/4 preview setup: ShaftSpinSession::new ExpectedConcentricMate(200), {shaft_spin_elapsed:?}"
    );

    let solved = solve_hard_mates("π/4 preview from previous pose, hard mates only", &arm);
    assert_eq!(solved, previous);
    let measured = measured_coordinates(mates, &solved);
    assert_coordinate_values(measured, [0.0, FRAC_PI_6]);
    assert!((measured[0] - FRAC_PI_4).abs() > TOLERANCES.angular);
    eprintln!(
        "π/4 preview coordinates: {measured:?}, consumer {:?}",
        moving.sample.coordinates_rad
    );
    for id in [20, 30] {
        let (_, angle) = frame_difference(
            Frame::from_pose(expected[&id]),
            Frame::from_pose(solved[&id]),
            [0.0; 3],
        );
        assert!(angle > TOLERANCES.angular);
    }
}

#[test]
fn width_edit_fits_hard_mates_but_changes_the_released_coordinates() {
    let capture = capture();
    let [.., release, _, edit] = &capture.operations;
    let OperationKind::EditWidthAndEvaluate { mates, .. } = &edit.kind else {
        panic!("expected width edit");
    };
    let released = release.sample.placements();
    let expected = edit.sample.placements();
    let assembly = capture.assembly_from(mates, &released);
    let solved = solve_hard_mates("width edit from release", &assembly);
    for id in [20, 30] {
        let (distance, angle) = frame_difference(
            Frame::from_pose(expected[&id]),
            Frame::from_pose(solved[&id]),
            [0.0; 3],
        );
        eprintln!(
            "width edit body {id}: placement differs from consumer by {distance} m and {angle} rad"
        );
        assert!(distance > TOLERANCES.linear);
        assert!(angle > TOLERANCES.angular);
    }
    let coordinates = measured_coordinates(mates, &solved);
    for (actual, expected) in coordinates.into_iter().zip(edit.sample.coordinates_rad) {
        assert!((actual - expected).abs() > TOLERANCES.angular);
    }
    eprintln!(
        "width edit coordinates: {coordinates:?}, consumer {:?}",
        edit.sample.coordinates_rad
    );
}

fn solve_hard_mates(operation: &str, assembly: &MixedAssembly) -> Placements {
    let options = SolveOptions::default();
    let started = Instant::now();
    let report = solve_mixed(assembly, options).unwrap();
    let elapsed = started.elapsed();
    eprintln!(
        "{operation}: solve_mixed {:?}, budget {} trials, {:?}",
        report.outcome, options.max_iterations, elapsed
    );
    assert_eq!(report.outcome, SolveOutcome::Satisfied, "{report:?}");
    let checked = check_mixed(assembly, &report.placements).unwrap();
    assert_check_ids(&checked);
    assert!(checked.is_satisfied(), "{operation}: {checked:?}");
    assert_eq!(
        report.placements.keys().copied().collect::<Vec<_>>(),
        assembly
            .bodies
            .iter()
            .map(|body| body.id)
            .collect::<Vec<_>>()
    );
    for body in &assembly.bodies {
        let pose = report.placements[&body.id];
        pose.validate().unwrap();
        if body.grounded {
            assert_eq!(pose, body.pose);
        }
    }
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
        ENDPOINTS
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
    let freedom = report.freedom.as_ref().unwrap();
    assert_eq!((freedom.rank, freedom.mechanism_dof), (10, 2));
    assert_eq!(
        freedom.body_dof,
        assembly
            .bodies
            .iter()
            .map(|body| (
                body.id,
                match body.id {
                    20 => 1,
                    30 => 2,
                    _ => 0,
                }
            ))
            .collect()
    );
    assert!(freedom.floating_components.is_empty());
    eprintln!("{operation}: {checked:?}, {freedom:?}");
    report.placements
}

fn assert_sample(assembly: &MixedAssembly, mates: &[CapturedMate; 2], sample: &Sample, hinge: f64) {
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
}

fn assert_coordinate_values(measured: [f64; 2], recorded: [f64; 2]) {
    for ((measured, recorded), (mate, ..)) in measured.into_iter().zip(recorded).zip(ENDPOINTS) {
        assert!(
            (measured - recorded).abs() <= TOLERANCES.angular,
            "mate {mate}: measured {measured}, recorded {recorded}"
        );
    }
}

fn measured_coordinates(mates: &[CapturedMate; 2], placements: &Placements) -> [f64; 2] {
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

fn assert_check_ids(checked: &MixedCheckReport) {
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

fn assert_mate_map(mates: &[CapturedMate; 2], capture: &Capture) {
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

fn assert_frame_change(before: Frame, after: Frame, displacement: [f64; 3]) {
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

fn frame_difference(before: Frame, after: Frame, displacement: [f64; 3]) -> (f64, f64) {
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

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}

fn capture() -> Capture {
    serde_json::from_str(TRACE).expect("valid ArriX capture JSON")
}

#[derive(Deserialize)]
struct Capture {
    format_version: u32,
    body_map: [Component; 6],
    hinge_limits_rad: [f64; 2],
    initial: Initial,
    operations: [Operation; 7],
}

impl Capture {
    fn assembly(&self, mates: &[CapturedMate; 2]) -> MixedAssembly {
        self.assembly_from(mates, &self.initial.sample.placements())
    }

    fn assembly_from(&self, mates: &[CapturedMate; 2], placements: &Placements) -> MixedAssembly {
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
struct Component {
    body_id: BodyId,
    component_path: [String; 1],
    grounded: bool,
}

#[derive(Deserialize)]
struct Initial {
    mates: [CapturedMate; 2],
    #[serde(flatten)]
    sample: Sample,
}

#[derive(Deserialize)]
struct Operation {
    outcome: String,
    #[serde(flatten)]
    sample: Sample,
    #[serde(flatten)]
    kind: OperationKind,
}

#[derive(Deserialize)]
#[serde(tag = "operation", rename_all = "snake_case")]
enum OperationKind {
    Preview {
        requested_hinge_rad: f64,
        active_bound: Option<String>,
    },
    Release {
        command_count: usize,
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
struct Sample {
    #[serde(alias = "applied_coordinates_rad")]
    coordinates_rad: [f64; 2],
    #[serde(alias = "preview_poses", alias = "committed_poses")]
    poses: [BodyPose; 6],
}

impl Sample {
    fn placements(&self) -> Placements {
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
struct CapturedMate {
    mate_id: MateId,
    joint_id: String,
    references: [CapturedReference; 2],
}

#[derive(Deserialize)]
struct CapturedReference {
    reference_id: ReferenceId,
    body_id: BodyId,
    local_frame: Frame,
    anchor: Anchor,
}

#[derive(Debug, Deserialize, PartialEq, Eq)]
struct Anchor {
    path: [String; 1],
    origin: String,
    axis: String,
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
