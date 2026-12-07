use assur::{
    MixedAssembly, Placements, Pose, RevoluteChainBound, RevoluteChainDrive, RevoluteChainError,
    RevoluteChainLimits, RevoluteChainRequest, RevoluteChainSession, RevoluteChainStop,
    RevoluteChainTravel, ShaftSpinError, ShaftSpinSession, ShaftSpinSpec, SliderCrankError,
    SliderCrankSession, SliderCrankSpec, SolveOptions, SolveOutcome, evaluate_revolute_chain,
    solve_mixed,
};
use assur_check::check_mixed;
use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, FRAC_PI_6, PI};
use std::time::Instant;

#[path = "support/arm_capture.rs"]
mod arm_capture;
use arm_capture::*;

#[test]
fn checks_every_pose_in_the_consumer_trace() {
    assert_trace(&capture());
}

#[test]
#[ignore = "development capture; set ASSUR_ARM_ADAPTER_TRACE to the ArriX trace.json"]
fn checks_assur_backed_arm_capture() {
    let path = std::env::var_os("ASSUR_ARM_ADAPTER_TRACE").expect("set ASSUR_ARM_ADAPTER_TRACE");
    let path = std::path::Path::new(&path);
    let trace = std::fs::read(path)
        .unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    let actual: Capture = serde_json::from_slice(&trace)
        .unwrap_or_else(|error| panic!("invalid capture {}: {error}", path.display()));
    assert_eq!(
        actual.pose_provider.as_deref(),
        Some("assur"),
        "{} is not an Assur-backed ArriX capture",
        path.display()
    );
    let [linear, angular] = assert_trace(&actual);

    let oracle = capture();
    assert_eq!(actual.source_document, oracle.source_document);
    assert_eq!(actual.assembly_id, oracle.assembly_id);
    let compare_samples = |actual: &Sample, oracle: &Sample| {
        assert_coordinate_values(actual.coordinates_rad, oracle.coordinates_rad);
        for (actual, oracle) in actual.poses.iter().zip(&oracle.poses) {
            assert_eq!(actual.body_id, oracle.body_id);
            assert_frame_change(oracle.pose, actual.pose, [0.0; 3]);
        }
    };
    let compare_mates = |actual: &[CapturedMate; 2], oracle: &[CapturedMate; 2]| {
        for (actual, oracle) in actual.iter().zip(oracle) {
            for (actual, oracle) in actual.references.iter().zip(&oracle.references) {
                assert_eq!(actual.anchor, oracle.anchor);
                assert_frame_change(oracle.local_frame, actual.local_frame, [0.0; 3]);
            }
        }
    };
    compare_mates(&actual.initial.mates, &oracle.initial.mates);
    compare_samples(&actual.initial.sample, &oracle.initial.sample);
    for (actual, oracle) in actual.operations.iter().zip(&oracle.operations) {
        compare_samples(&actual.sample, &oracle.sample);
        match (&actual.kind, &oracle.kind) {
            (
                OperationKind::Release {
                    command: actual, ..
                },
                OperationKind::Release {
                    command: oracle, ..
                },
            ) => assert_eq!(actual, oracle),
            (
                OperationKind::EditWidthAndEvaluate { mates: actual, .. },
                OperationKind::EditWidthAndEvaluate { mates: oracle, .. },
            ) => compare_mates(actual, oracle),
            _ => {}
        }
    }
    println!("maximum checked revolute deviations: {linear:.3e} m, {angular:.3e} rad");
}

fn assert_trace(capture: &Capture) -> [f64; 2] {
    assert_eq!(capture.format_version, 1);
    assert_eq!(capture.hinge_limits_rad, [-FRAC_PI_2, FRAC_PI_2]);
    for (record, (id, path, grounded)) in capture.body_map.iter().zip(BODIES) {
        assert_eq!(record.body_id, id);
        assert_eq!(record.component_path, [path]);
        assert_eq!(record.grounded, grounded);
    }

    let mut max_linear: f64 = 0.0;
    let mut max_angular: f64 = 0.0;
    let mut check_sample = |assembly: &MixedAssembly, mates: &[CapturedMate; 2], sample, hinge| {
        for mate in assert_sample(assembly, mates, sample, hinge).mates {
            max_linear = max_linear.max(mate.linear_deviation);
            max_angular = max_angular.max(mate.angular_deviation.unwrap());
        }
    };
    assert_mate_map(&capture.initial.mates, capture);
    let initial_assembly = capture.assembly(&capture.initial.mates);
    check_sample(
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
        check_sample(
            &initial_assembly,
            &capture.initial.mates,
            &operation.sample,
            applied,
        );
    }

    let last_preview = &previews[3].sample;
    let OperationKind::Release { command_count, .. } = &release.kind else {
        panic!("expected release after previews");
    };
    let released = &release.sample;
    assert_eq!(release.outcome, "committed");
    assert_eq!(*command_count, 1);
    check_sample(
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
    check_sample(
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
    assert_mate_map(mates, capture);
    let edit_assembly = capture.assembly(mates);
    check_sample(&edit_assembly, mates, sample, FRAC_PI_2);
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
    [max_linear, max_angular]
}

#[test]
fn replays_the_full_arm_with_the_revolute_chain_session() {
    let capture = capture();
    let mates = &capture.initial.mates;
    let assembly = capture.assembly(mates);
    let [lower, upper] = capture.hinge_limits_rad;
    let limits = Some(RevoluteChainLimits { lower, upper });
    let horn = capture.initial.sample.coordinates_rad[1];
    let initial_hinge = capture.initial.sample.coordinates_rad[0];
    let mut session = RevoluteChainSession::new(
        &assembly,
        &chain_joints(mates, limits),
        &BTreeMap::from([(200, initial_hinge), (201, horn)]),
    )
    .unwrap();
    assert_eq!(session.accepted().active_drive, None);
    assert!(session.accepted().stops.is_empty());
    assert_chain_report(
        &assembly,
        mates,
        session.accepted(),
        [initial_hinge, horn],
        &capture.initial.sample,
    );

    let request = |target, clamp| RevoluteChainRequest {
        mate: 200,
        target,
        clamp,
    };
    let upper_stop = BTreeMap::from([(
        200,
        RevoluteChainStop {
            bound: RevoluteChainBound::Upper,
            inward: RevoluteChainTravel::Decreasing,
        },
    )]);
    let [previews @ .., release, inward, edit] = &capture.operations;
    for (preview, (applied, clamped)) in previews.iter().zip([
        (0.0, false),
        (FRAC_PI_4, false),
        (FRAC_PI_2, false),
        (FRAC_PI_2, true),
    ]) {
        let OperationKind::Preview {
            requested_hinge_rad,
            ..
        } = preview.kind
        else {
            panic!("expected a captured preview");
        };
        let prior = session.accepted().coordinates[&200];
        if clamped {
            let previous = session.accepted().clone();
            assert_eq!(
                session.drive(request(requested_hinge_rad, false)),
                Err(RevoluteChainError::TargetOutOfBounds {
                    mate: 200,
                    bound: RevoluteChainBound::Upper,
                }),
            );
            assert_eq!(session.accepted(), &previous);
        }
        let report = session.drive(request(requested_hinge_rad, true)).unwrap();
        assert_eq!(
            report.active_drive,
            Some(RevoluteChainDrive {
                mate: 200,
                requested: requested_hinge_rad,
                applied,
                clamped,
                delta: applied - prior,
            })
        );
        if applied == upper {
            assert_eq!(report.stops, upper_stop);
        } else {
            assert!(report.stops.is_empty());
        }
        assert_chain_report(&assembly, mates, report, [applied, horn], &preview.sample);
    }

    assert!(matches!(
        release.kind,
        OperationKind::Release {
            command_count: 1,
            ..
        }
    ));
    let driven = session.accepted().clone();
    let committed = session.release().clone();
    assert_eq!(committed.active_drive, None);
    assert_eq!(committed.stops, upper_stop);
    assert_eq!(committed.placements, driven.placements);
    assert_eq!(committed.coordinates, driven.coordinates);
    assert_eq!(committed.measured_twists, driven.measured_twists);
    assert_eq!(committed.mates, driven.mates);
    assert_eq!(session.release(), &committed);
    assert_chain_report(&assembly, mates, &committed, [upper, horn], &release.sample);

    let OperationKind::InwardPreview {
        starting_coordinates_rad,
        requested_hinge_rad,
        ..
    } = inward.kind
    else {
        panic!("expected the inward preview");
    };
    assert_coordinate_values(
        [committed.coordinates[&200], horn],
        starting_coordinates_rad,
    );
    let preview = session.drive(request(requested_hinge_rad, false)).unwrap();
    assert!(preview.stops.is_empty());
    assert_eq!(
        preview.active_drive.unwrap().delta,
        requested_hinge_rad - upper
    );
    assert_chain_report(
        &assembly,
        mates,
        preview,
        [requested_hinge_rad, horn],
        &inward.sample,
    );

    let OperationKind::EditWidthAndEvaluate {
        edited_reference_id: 2000,
        mates,
        ..
    } = &edit.kind
    else {
        panic!("expected the width edit of reference 2000");
    };
    // Preview is transient. The edit starts from the coordinates committed at release.
    let edited_assembly = capture.assembly_from(mates, &committed.placements);
    let edited = evaluate_revolute_chain(
        &edited_assembly,
        &chain_joints(mates, limits),
        &committed.coordinates,
    )
    .unwrap();
    assert_eq!(edited.active_drive, None);
    assert_eq!(edited.stops, upper_stop);
    assert_chain_report(
        &edited_assembly,
        mates,
        &edited,
        [upper, horn],
        &edit.sample,
    );
    for id in [20, 30] {
        assert_frame_change(
            Frame::from_pose(committed.placements[&id]),
            Frame::from_pose(edited.placements[&id]),
            [0.010, 0.0, 0.0],
        );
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
