use assur::{
    MateId, MixedAssembly, RevoluteChainJoint, RevoluteChainReport, evaluate_revolute_chain,
};
use assur_check::check_mixed;
use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, FRAC_PI_6};

// The consumer trace suite exercises the capture metadata and batch-only helpers.
#[allow(dead_code)]
#[path = "support/arm_capture.rs"]
mod arm_capture;
use arm_capture::{
    CapturedMate, ENDPOINTS, Frame, OperationKind, Sample, TOLERANCES, assert_check_ids,
    assert_coordinate_values, assert_frame_change, capture, measured_coordinates,
};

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
    let joints: BTreeMap<_, _> = mates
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
                    limits: None,
                },
            )
        })
        .collect();
    let ids = mates.each_ref().map(|mate| mate.mate_id);
    let coordinates: BTreeMap<MateId, _> = ids.into_iter().zip(angles).collect();
    let report = evaluate_revolute_chain(assembly, &joints, &coordinates).unwrap();
    assert_eq!(report.coordinates, coordinates);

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
    assert_eq!((report.freedom.rank, report.freedom.mechanism_dof), (10, 2));
    assert_eq!(
        report.freedom.body_dof,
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
    assert!(report.freedom.floating_components.is_empty());
    report
}
