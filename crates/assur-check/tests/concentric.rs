use std::f64::consts::PI;

use assur::{Placements, Pose, PoseError, ValidationError};
use assur_check::{CheckError, check};

#[path = "../../../tests/fixtures/concentric.rs"]
mod support;

use support::concentric_fixture;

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
fn rejects_malformed_records_with_caller_ids() {
    let (mut assembly, _) = concentric_fixture();
    assembly.bodies[1].pose.translation[0] = f64::INFINITY;
    assert_eq!(
        assembly.validate(),
        Err(ValidationError::InvalidPose {
            body: 20,
            error: PoseError::NonFiniteTranslation
        })
    );
    assembly.bodies[1].pose = Pose::IDENTITY;

    assembly.references[1].direction = [0.0; 3];
    assert_eq!(
        assembly.validate(),
        Err(ValidationError::ZeroAxisDirection { reference: 21 })
    );
    assembly.references[1].direction[2] = 1.0;

    assembly.bodies.pop();
    assert_eq!(
        assembly.validate(),
        Err(ValidationError::MissingBody {
            reference: 21,
            body: 20
        })
    );
}
