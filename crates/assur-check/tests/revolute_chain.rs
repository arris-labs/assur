use assur::{
    MateId, MixedAssembly, RevoluteChainBound, RevoluteChainError, RevoluteChainLimits,
    RevoluteChainReport, RevoluteChainRequest, RevoluteChainSession, RevoluteChainStop,
    RevoluteChainTravel, evaluate_revolute_chain,
};
use assur_check::check_mixed;
use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, FRAC_PI_6};

// The consumer trace suite exercises the capture metadata and batch-only helpers.
#[allow(dead_code)]
#[path = "support/arm_capture.rs"]
mod arm_capture;
use arm_capture::{
    CapturedMate, Frame, OperationKind, Sample, TOLERANCES, assert_chain_report, assert_check_ids,
    assert_coordinate_values, assert_frame_change, capture, chain_joints, measured_coordinates,
};

#[test]
fn clamps_at_the_lower_stop_and_retries_inward_while_holding_the_horn() {
    let capture = capture();
    let mates = &capture.initial.mates;
    let assembly = capture.assembly(mates);
    let [lower, upper] = capture.hinge_limits_rad;
    let mut session = RevoluteChainSession::new(
        &assembly,
        &chain_joints(mates, Some(RevoluteChainLimits { lower, upper })),
        &BTreeMap::from([(200, 0.0), (201, FRAC_PI_6)]),
    )
    .unwrap();
    let request = |target, clamp| RevoluteChainRequest {
        mate: 200,
        target,
        clamp,
    };
    let report = session.drive(request(lower, false)).unwrap();
    let exact = report.active_drive.unwrap();
    assert_eq!(exact.applied, lower);
    assert_eq!(exact.delta, lower);
    assert!(!exact.clamped);
    let at_stop = report.clone();

    let outside = 4.0 * lower / 3.0;
    assert_eq!(
        session.drive(request(outside, false)),
        Err(RevoluteChainError::TargetOutOfBounds {
            mate: 200,
            bound: RevoluteChainBound::Lower,
        }),
    );
    assert_eq!(session.accepted(), &at_stop);
    let stopped = session.drive(request(outside, true)).unwrap();
    assert_eq!(stopped.placements, at_stop.placements);
    let clamped = stopped.active_drive.unwrap();
    assert!(clamped.clamped);
    assert_eq!(clamped.requested, outside);
    assert_eq!(clamped.applied, lower);
    assert_eq!(clamped.delta, 0.0);
    assert_eq!(
        stopped.stops,
        BTreeMap::from([(
            200,
            RevoluteChainStop {
                bound: RevoluteChainBound::Lower,
                inward: RevoluteChainTravel::Increasing,
            }
        )]),
    );
    assert!(
        check_mixed(&assembly, &stopped.placements)
            .unwrap()
            .is_satisfied()
    );
    assert_coordinate_values(
        measured_coordinates(mates, &stopped.placements),
        [lower, FRAC_PI_6],
    );

    let at_stop = stopped.clone();
    let driven_horn = session
        .drive(RevoluteChainRequest {
            mate: 201,
            target: 0.0,
            clamp: false,
        })
        .unwrap();
    assert_eq!(driven_horn.placements[&20], at_stop.placements[&20]);
    assert_eq!(driven_horn.stops, at_stop.stops);
    assert_eq!(
        driven_horn.coordinates,
        BTreeMap::from([(200, lower), (201, 0.0)])
    );
    assert!(
        check_mixed(&assembly, &driven_horn.placements)
            .unwrap()
            .is_satisfied()
    );
    assert_coordinate_values(
        measured_coordinates(mates, &driven_horn.placements),
        [lower, 0.0],
    );

    let inward = session.drive(request(-FRAC_PI_4, false)).unwrap();
    assert!(inward.stops.is_empty());
    assert_eq!(inward.active_drive.unwrap().delta, FRAC_PI_4);
    assert_eq!(
        inward.coordinates,
        BTreeMap::from([(200, -FRAC_PI_4), (201, 0.0)])
    );
    assert!(
        check_mixed(&assembly, &inward.placements)
            .unwrap()
            .is_satisfied()
    );
    assert_coordinate_values(
        measured_coordinates(mates, &inward.placements),
        [-FRAC_PI_4, 0.0],
    );
}

#[test]
fn evaluates_captured_preview_and_fits_the_reduced_arm() {
    let capture = capture();
    let mates = &capture.initial.mates;
    let [_, preview, ..] = &capture.operations;
    let OperationKind::Preview {
        requested_hinge_rad,
        ..
    } = preview.kind
    else {
        panic!("expected the first moving preview");
    };
    assert_eq!(requested_hinge_rad, FRAC_PI_4);
    let horn = capture.initial.sample.coordinates_rad[1];
    let mut assembly = capture.assembly(mates);
    let full = assert_evaluation(
        &assembly,
        mates,
        [requested_hinge_rad, horn],
        &preview.sample,
    );

    assembly
        .bodies
        .retain(|body| matches!(body.id, 10 | 20 | 30));
    assembly.bodies.reverse();
    assembly.references.reverse();
    assembly.mates.reverse();
    let reduced = assert_evaluation(
        &assembly,
        mates,
        [requested_hinge_rad, horn],
        &preview.sample,
    );
    for id in [10, 20, 30] {
        assert_eq!(reduced.placements[&id], full.placements[&id]);
    }
}

#[test]
fn evaluates_edited_local_geometry_at_committed_angles() {
    let capture = capture();
    let [.., release, _, edit] = &capture.operations;
    let OperationKind::EditWidthAndEvaluate {
        edited_reference_id: 2000,
        mates,
        ..
    } = &edit.kind
    else {
        panic!("expected the width edit of reference 2000");
    };
    let initial_mates = &capture.initial.mates;
    let committed = release.sample.coordinates_rad;
    assert_coordinate_values(committed, [FRAC_PI_2, FRAC_PI_6]);
    let released = assert_evaluation(
        &capture.assembly(initial_mates),
        initial_mates,
        committed,
        &release.sample,
    );
    let edited_assembly = capture.assembly_from(mates, &released.placements);
    assert!(
        !check_mixed(&edited_assembly, &released.placements)
            .unwrap()
            .is_satisfied()
    );
    let edited = assert_evaluation(&edited_assembly, mates, committed, &edit.sample);
    for id in [20, 30] {
        assert_frame_change(
            Frame::from_pose(released.placements[&id]),
            Frame::from_pose(edited.placements[&id]),
            [0.010, 0.0, 0.0],
        );
    }

    // Shift both free bodies together so their shared pin still fits.
    let mut corrupted = edited.placements;
    for id in [20, 30] {
        corrupted.get_mut(&id).unwrap().translation[0] += 1e-4;
    }
    let checked = check_mixed(&edited_assembly, &corrupted).unwrap();
    assert_check_ids(&checked);
    assert_eq!(
        checked
            .mates
            .iter()
            .map(|mate| mate.satisfied)
            .collect::<Vec<_>>(),
        [false, true]
    );
    assert!((checked.mates[0].linear_deviation - 1e-4).abs() <= TOLERANCES.linear);
    assert!(checked.grounded_violations.is_empty());
}

fn assert_evaluation(
    assembly: &MixedAssembly,
    mates: &[CapturedMate; 2],
    angles: [f64; 2],
    oracle: &Sample,
) -> RevoluteChainReport {
    let joints = chain_joints(mates, None);
    let ids = mates.each_ref().map(|mate| mate.mate_id);
    let coordinates: BTreeMap<MateId, _> = ids.into_iter().zip(angles).collect();
    let report = evaluate_revolute_chain(assembly, &joints, &coordinates).unwrap();
    assert_eq!(report.coordinates, coordinates);

    assert_eq!(report.active_drive, None);
    assert_chain_report(assembly, mates, &report, angles, oracle);
    report
}
