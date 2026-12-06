use std::f64::consts::PI;

use assur::{
    FreedomReport, InconclusiveReason, Placements, Pose, PoseError, SolveOptions, SolveOutcome,
    ValidationError, solve,
};
use assur_check::{CheckError, check};

#[path = "../../../tests/fixtures/concentric.rs"]
mod support;

use support::{concentric_fixture, scale_assembly_lengths};

#[test]
fn solves_the_displaced_shaft_in_both_unit_systems_regardless_of_record_order() {
    let (authored, _) = concentric_fixture();
    for units_per_metre in [1.0, 1000.0] {
        let mut assembly = authored.clone();
        scale_assembly_lengths(&mut assembly, units_per_metre);
        let options = SolveOptions::default();
        let solution = solve(&assembly, options).unwrap();
        assert_eq!(solution.outcome, SolveOutcome::Satisfied);
        assert_eq!(solution.placements[&10], assembly.bodies[0].pose);
        let [x, y, _] = solution.placements[&20].translation;
        assert!((x - 5.0 * units_per_metre).abs() <= assembly.tolerances.linear);
        assert!(y.abs() <= assembly.tolerances.linear);
        let checked = check(&assembly, &solution.placements).unwrap();
        assert!(checked.is_satisfied());
        let [measurement] = checked.mates.as_slice() else {
            panic!("expected one independent measurement");
        };
        let [mate] = solution.mates.as_slice() else {
            panic!("expected one solver measurement");
        };
        assert_eq!(
            (
                mate.mate,
                mate.reference_a,
                mate.reference_b,
                mate.body_a,
                mate.body_b
            ),
            (100, 11, 21, 10, 20)
        );
        assert!(mate.satisfied);
        let linear = mate.linear_deviation.unwrap();
        let angular = mate.angular_deviation.unwrap();
        assert!(linear <= assembly.tolerances.linear);
        assert!(angular <= assembly.tolerances.angular);
        assert!((linear - measurement.linear_deviation).abs() < 1e-14 * units_per_metre);
        assert!((angular - measurement.angular_deviation).abs() < 1e-14);
        assert_eq!(
            solution.freedom,
            Some(FreedomReport {
                rank: 4,
                mechanism_dof: 2,
                body_dof: [(10, 0), (20, 2)].into(),
                floating_components: Default::default(),
            })
        );

        assembly.bodies.reverse();
        assembly.references.reverse();
        let reordered = solve(&assembly, options).unwrap();
        assert_eq!(reordered, solution);
        for (body, pose) in solution.placements {
            assert_eq!(
                pose.canonical_bytes(),
                reordered.placements[&body].canonical_bytes()
            );
        }
    }
}

#[test]
fn zero_iteration_budget_reports_initial_deviations_and_placements() {
    let (assembly, _) = concentric_fixture();
    let initial: Placements = assembly
        .bodies
        .iter()
        .map(|body| (body.id, body.pose))
        .collect();
    let report = solve(&assembly, SolveOptions { max_iterations: 0 }).unwrap();
    assert_eq!(
        report.outcome,
        SolveOutcome::Inconclusive(InconclusiveReason::IterationLimit)
    );
    assert_eq!(report.placements, initial);
    assert_eq!(report.freedom, None);
    let [mate] = report.mates.as_slice() else {
        panic!("expected one mate measurement");
    };
    assert_eq!(mate.mate, 100);
    assert!(!mate.satisfied);
    assert!((mate.linear_deviation.unwrap() - 5.0_f64.sqrt()).abs() < 1e-14);
    assert!((mate.angular_deviation.unwrap() - PI / 6.0).abs() < 1e-14);
}

#[test]
fn an_exactly_flipped_axis_stalls_without_claiming_conflict() {
    let (mut assembly, candidates) = concentric_fixture();
    let flipped = candidates
        .into_iter()
        .find(|candidate| candidate.name == "flipped")
        .unwrap();
    assembly.bodies[1].pose = flipped.shaft_pose.into();
    let report = solve(&assembly, SolveOptions::default()).unwrap();
    assert_eq!(
        report.outcome,
        SolveOutcome::Inconclusive(InconclusiveReason::Stalled)
    );
    assert_eq!(report.placements[&20], assembly.bodies[1].pose);
    assert_eq!(report.mates[0].angular_deviation, Some(PI));
    assert!(!report.mates[0].satisfied);
}

#[test]
fn finite_input_with_an_out_of_range_distance_keeps_the_angular_measurement() {
    let (mut assembly, _) = concentric_fixture();
    assembly.references[0].origin[0] = f64::MAX;
    assembly.bodies[1].pose.translation[0] = -f64::MAX;
    let report = solve(&assembly, SolveOptions { max_iterations: 0 }).unwrap();
    assert_eq!(
        report.outcome,
        SolveOutcome::Inconclusive(InconclusiveReason::IterationLimit)
    );
    assert_eq!(report.placements[&20], assembly.bodies[1].pose);
    let mate = report.mates[0];
    assert_eq!(mate.mate, 100);
    assert_eq!(mate.linear_deviation, None);
    assert!((mate.angular_deviation.unwrap() - PI / 6.0).abs() < 1e-14);
    assert!(!mate.satisfied);
}

#[test]
fn measures_known_candidates_against_mate_100() {
    let (assembly, candidates) = concentric_fixture();
    let mut placements: Placements = assembly
        .bodies
        .iter()
        .map(|body| (body.id, body.pose))
        .collect();

    for candidate in candidates {
        placements.insert(20, candidate.shaft_pose.into());
        let report = check(&assembly, &placements).expect(&candidate.name);
        assert_eq!(
            report.is_satisfied(),
            candidate.satisfied,
            "{}",
            candidate.name
        );
        assert!(report.grounded_violations.is_empty());
        let [measurement] = report.mates.as_slice() else {
            panic!("expected one mate measurement")
        };
        assert_eq!(
            (
                measurement.mate,
                measurement.reference_a,
                measurement.reference_b
            ),
            (100, 11, 21)
        );
        assert_eq!((measurement.body_a, measurement.body_b), (10, 20));
        assert_eq!(measurement.satisfied, candidate.satisfied);
        assert_eq!(
            measurement.linear_deviation, candidate.linear_deviation,
            "{}",
            candidate.name
        );
        assert_eq!(
            measurement.angular_deviation, candidate.angular_deviation,
            "{}",
            candidate.name
        );
    }

    let initial: Placements = assembly
        .bodies
        .iter()
        .map(|body| (body.id, body.pose))
        .collect();
    let report = check(&assembly, &initial).unwrap();
    assert!(!report.is_satisfied());
    assert_eq!(report.mates[0].linear_deviation, 5.0_f64.sqrt());
    assert!((report.mates[0].angular_deviation - PI / 6.0).abs() < 1e-15);
}

#[test]
fn validates_ground_and_candidate_rotations() {
    let (mut assembly, _) = concentric_fixture();
    assembly.mates.clear();
    let opposite_identity = Pose {
        translation: [-0.0, 0.0, 0.0],
        rotation: [-1.0, 0.0, -0.0, 0.0],
    };
    assert_eq!(
        Pose::IDENTITY.canonical_bytes(),
        opposite_identity.canonical_bytes()
    );
    let half_turn = Pose {
        rotation: [0.0, 0.0, 1.0, 0.0],
        ..Pose::IDENTITY
    };
    let opposite_half_turn = Pose {
        rotation: half_turn.rotation.map(|component| -component),
        ..half_turn
    };
    assert_eq!(
        half_turn.canonical_bytes(),
        opposite_half_turn.canonical_bytes()
    );
    let mut placements = Placements::from([(10, opposite_identity), (20, Pose::IDENTITY)]);
    assert!(check(&assembly, &placements).unwrap().is_satisfied());

    placements.get_mut(&10).unwrap().translation[2] = 1.0;
    let report = check(&assembly, &placements).unwrap();
    assert_eq!(report.grounded_violations, [10]);
    assert!(!report.is_satisfied());

    placements.get_mut(&20).unwrap().rotation = [2.0, 0.0, 0.0, 0.0];
    assert_eq!(
        check(&assembly, &placements),
        Err(CheckError::InvalidPlacement {
            body: 20,
            error: PoseError::NonUnitRotation
        })
    );
}

#[test]
fn rotates_a_body_local_axis_origin_before_translating() {
    let (mut assembly, candidates) = concentric_fixture();
    let spin_pose = candidates
        .into_iter()
        .find(|candidate| candidate.name == "axial_spin")
        .unwrap()
        .shaft_pose
        .into();
    assembly.references[0].origin = [5.0, 2.0, 7.0];
    assembly.references[0].direction = [0.0, 0.0, f64::MAX];
    assembly.references[1].origin = [2.0, 0.0, 0.0];
    assembly.references[1].direction = [0.0, 0.0, f64::from_bits(1)];
    let placements = Placements::from([(10, Pose::IDENTITY), (20, spin_pose)]);
    let report = check(&assembly, &placements).unwrap();
    assert!(report.is_satisfied());
    assert!(report.mates[0].linear_deviation < 1e-14);
    assert_eq!(report.mates[0].angular_deviation, 0.0);
}

#[test]
fn detects_a_lateral_offset_far_from_the_world_origin() {
    let (mut assembly, _) = concentric_fixture();
    let remote_pose = Pose {
        translation: [2.0_f64.powi(53), 0.0, 0.0],
        ..Pose::IDENTITY
    };
    for body in &mut assembly.bodies {
        body.pose = remote_pose;
    }
    assembly.references[0].origin = [1.0, 0.0, 0.0];
    let placements = Placements::from([(10, remote_pose), (20, remote_pose)]);
    let report = check(&assembly, &placements).unwrap();
    assert!(!report.is_satisfied());
    assert_eq!(report.mates[0].mate, 100);
    assert_eq!(report.mates[0].linear_deviation, 1.0);
    assert_eq!(report.mates[0].angular_deviation, 0.0);
}

#[test]
fn measures_coincident_world_origins_when_relative_terms_overflow() {
    let (mut assembly, _) = concentric_fixture();
    for ((body, axis), x) in assembly
        .bodies
        .iter_mut()
        .zip(&mut assembly.references)
        .zip([f64::MAX, -f64::MAX])
    {
        body.pose = Pose {
            translation: [x, 0.0, 0.0],
            ..Pose::IDENTITY
        };
        axis.origin = [-x, 0.0, 0.0];
    }
    let placements = assembly
        .bodies
        .iter()
        .map(|body| (body.id, body.pose))
        .collect();
    let report = check(&assembly, &placements).unwrap();
    assert!(report.is_satisfied());
    assert_eq!(report.mates[0].linear_deviation, 0.0);
}

#[test]
fn rejects_malformed_records_with_caller_ids() {
    let (mut assembly, _) = concentric_fixture();
    let options = SolveOptions::default();
    assembly.bodies[1].pose.translation[0] = f64::INFINITY;
    assert_eq!(
        solve(&assembly, options),
        Err(ValidationError::InvalidPose {
            body: 20,
            error: PoseError::NonFiniteTranslation
        })
    );
    assembly.bodies[1].pose = Pose::IDENTITY;

    assembly.references[1].direction = [0.0; 3];
    assert_eq!(
        solve(&assembly, options),
        Err(ValidationError::ZeroAxisDirection { reference: 21 })
    );
    assembly.references[1].direction[2] = 1.0;

    assembly.bodies.pop();
    assert_eq!(
        solve(&assembly, options),
        Err(ValidationError::MissingBody {
            reference: 21,
            body: 20
        })
    );
}
