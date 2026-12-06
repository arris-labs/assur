use assur::{
    BodyId, MateId, MixedAssembly, Placements, Pose, ShaftSpinError, ShaftSpinReport,
    ShaftSpinSession, SolveOptions, SolveOutcome, solve_mixed,
};
use assur_check::{MixedCheckReport, check_mixed};
use std::f64::consts::{FRAC_PI_2, PI};

#[path = "../../../tests/fixtures/spin.rs"]
mod support;

use support::{SpinFixture, SpinStep, spin_fixture};

#[test]
fn independently_checks_the_shaft_spin_replay_in_both_unit_systems() {
    for scale in [1.0, 1000.0] {
        let fixture = spin_fixture(scale);
        replay(&fixture, &fixture.quarter_turn);
        replay(&fixture, &fixture.wrap);
    }
}

#[test]
fn starts_from_a_displaced_and_tilted_batch_solve() {
    for scale in [1.0, 1000.0] {
        let fixture = spin_fixture(scale);
        let mut assembly = fixture.batch_assembly.clone();
        let solution = solve_mixed(&assembly, SolveOptions::default()).unwrap();
        assert_eq!(solution.outcome, SolveOutcome::Satisfied);
        for body in &mut assembly.bodies {
            body.pose = solution.placements[&body.id];
        }
        let mut session = ShaftSpinSession::new(&assembly, fixture.spec).unwrap();
        check_accepted(&fixture, &assembly, session.report(), 5);
        let driven = session
            .drive_to(FRAC_PI_2, SolveOptions::default())
            .unwrap();
        let measured = check_accepted(&fixture, &assembly, driven, 6);
        assert!(wrap_angle(measured - FRAC_PI_2).abs() <= assembly.tolerances.angular);
        check_quarter_turn_marker(&fixture, &driven.placements);
    }
}

fn replay(fixture: &SpinFixture, steps: &[SpinStep]) {
    let assembly = fixture.seated_assembly();
    let mut session = ShaftSpinSession::new(&assembly, fixture.spec).unwrap();
    let seated = session.report();
    assert_eq!(seated.placements[&fixture.shaft], fixture.seated_pose);
    assert_eq!(seated.phase, 0.0);
    assert_eq!(seated.target, None);
    assert_eq!(seated.angular_error, None);
    check_accepted(fixture, &assembly, seated, 5);

    let angular = assembly.tolerances.angular;
    for step in steps {
        let previous = session.report().clone();
        match step {
            SpinStep::Drive {
                name,
                target,
                max_iterations,
                rejection,
                expected_increment,
            } => {
                let mut options = SolveOptions::default();
                if let Some(budget) = max_iterations {
                    options.max_iterations = *budget;
                }
                let outcome = session.drive_to(*target, options);
                if let Some(reason) = rejection {
                    assert_eq!(
                        outcome,
                        Err(ShaftSpinError::Rejected((*reason).into())),
                        "{name}"
                    );
                    assert_eq!(session.report(), &previous, "{name}");
                    continue;
                }
                let report = outcome.expect(name);
                assert_eq!(report.target, Some(*target), "{name}");
                let measured = check_accepted(fixture, &assembly, report, 6);
                assert!(wrap_angle(measured - target).abs() <= angular, "{name}");
                assert!(report.angular_error.unwrap().abs() <= angular, "{name}");
                if let Some(expected) = expected_increment {
                    let increment =
                        wrap_angle(measured - marker_phase(fixture, &previous.placements));
                    assert!((increment - expected).abs() <= 2.0 * angular, "{name}");
                }
                if *target == FRAC_PI_2 {
                    check_quarter_turn_marker(fixture, &report.placements);
                    check_corruptions(fixture, &assembly, &report.placements);
                }
            }
            SpinStep::Release { name } => {
                let report = session.release();
                assert_eq!(
                    canonical_poses(&report.placements),
                    canonical_poses(&previous.placements),
                    "{name}"
                );
                assert_eq!(report.phase, previous.phase, "{name}");
                assert_eq!(report.mates, previous.mates, "{name}");
                assert_eq!(report.target, None, "{name}");
                assert_eq!(report.angular_error, None, "{name}");
                check_accepted(fixture, &assembly, report, 5);
            }
        }
    }
}

fn check_accepted(
    fixture: &SpinFixture,
    assembly: &MixedAssembly,
    report: &ShaftSpinReport,
    rank: usize,
) -> f64 {
    let grounded = assembly
        .bodies
        .iter()
        .find(|body| body.id == fixture.housing)
        .unwrap();
    assert_eq!(report.placements[&fixture.housing], grounded.pose);
    for pose in report.placements.values() {
        assert_eq!(pose.validate(), Ok(()));
    }
    let checked = check_mixed(assembly, &report.placements).unwrap();
    assert!(checked.is_satisfied(), "{checked:?}");
    let [axis, seat] = checked.mates.as_slice() else {
        panic!("expected two measurements");
    };
    assert_eq!(
        (axis.mate, seat.mate),
        (fixture.spec.concentric_mate, fixture.spec.shoulder_mate)
    );
    let linear = assembly.tolerances.linear;
    let angular = assembly.tolerances.angular;
    assert!(axis.linear_deviation <= linear);
    assert!(axis.angular_deviation.unwrap() <= angular);
    assert!(seat.linear_deviation.abs() <= linear);
    assert_eq!(seat.angular_deviation, None);
    let [x, y, z] = report.placements[&fixture.shaft].translation;
    let [seat_x, seat_y, seat_z] = fixture.seated_pose.translation;
    assert!((x - seat_x).hypot(y - seat_y) <= linear);
    assert!((z - seat_z).abs() <= linear);

    let shaft_dof = 6 - rank;
    let freedom = &report.freedom;
    assert_eq!((freedom.rank, freedom.mechanism_dof), (rank, shaft_dof));
    assert_eq!(
        freedom.body_dof,
        [(fixture.housing, 0), (fixture.shaft, shaft_dof)].into()
    );
    let measured = marker_phase(fixture, &report.placements);
    assert!(wrap_angle(report.phase - measured).abs() <= angular);
    measured
}

fn check_quarter_turn_marker(fixture: &SpinFixture, placements: &Placements) {
    let shaft = placements[&fixture.shaft];
    let [x, y, z] = rotate(shaft, fixture.marker);
    let [tx, ty, tz] = shaft.translation;
    let [mx, my, mz] = fixture.quarter_turn_marker;
    let distance = (x + tx - mx).hypot(y + ty - my).hypot(z + tz - mz);
    assert!(
        distance <= fixture.marker_tolerance,
        "marker error {distance}"
    );
}

fn check_corruptions(fixture: &SpinFixture, assembly: &MixedAssembly, placements: &Placements) {
    let mut corrupted = placements.clone();
    let shaft = placements[&fixture.shaft];
    corrupted.get_mut(&fixture.shaft).unwrap().translation[2] += fixture.axial_corruption;
    let checked = check_mixed(assembly, &corrupted).unwrap();
    assert_eq!(violated_mates(&checked), [fixture.spec.shoulder_mate]);
    assert!(
        (checked.mates[1].linear_deviation - fixture.axial_corruption).abs()
            <= assembly.tolerances.linear
    );

    corrupted.insert(
        fixture.shaft,
        Pose {
            rotation: fixture.flipped_rotation,
            ..shaft
        },
    );
    let checked = check_mixed(assembly, &corrupted).unwrap();
    assert_eq!(violated_mates(&checked), [fixture.spec.concentric_mate]);
    assert!(
        (checked.mates[0].angular_deviation.unwrap() - PI).abs() <= assembly.tolerances.angular
    );

    corrupted.insert(
        fixture.shaft,
        Pose {
            rotation: fixture.seated_pose.rotation,
            ..shaft
        },
    );
    assert!(check_mixed(assembly, &corrupted).unwrap().is_satisfied());
    let error = wrap_angle(marker_phase(fixture, &corrupted) - FRAC_PI_2);
    assert!((error + FRAC_PI_2).abs() <= assembly.tolerances.angular);
}

fn violated_mates(report: &MixedCheckReport) -> Vec<MateId> {
    assert!(report.grounded_violations.is_empty());
    report
        .mates
        .iter()
        .filter(|mate| !mate.satisfied)
        .map(|mate| mate.mate)
        .collect()
}

fn canonical_poses(placements: &Placements) -> Vec<(BodyId, [u8; 56])> {
    placements
        .iter()
        .map(|(&id, pose)| (id, pose.canonical_bytes().unwrap()))
        .collect()
}

fn marker_phase(fixture: &SpinFixture, placements: &Placements) -> f64 {
    // The local marker lies on the shaft registration ray. Measure its azimuth
    // from the bore registration in XY because the authored bore is world +Z.
    let [bx, by, _] = rotate(placements[&fixture.housing], fixture.spec.bore_direction);
    let [sx, sy, _] = rotate(placements[&fixture.shaft], fixture.marker);
    (bx * sy - by * sx).atan2(bx * sx + by * sy)
}

fn wrap_angle(angle: f64) -> f64 {
    angle.sin().atan2(angle.cos())
}

fn rotate(pose: Pose, [a, b, c]: [f64; 3]) -> [f64; 3] {
    let [w, x, y, z] = pose.rotation;
    [
        (w * w + x * x - y * y - z * z) * a + 2.0 * (x * y - w * z) * b + 2.0 * (x * z + w * y) * c,
        2.0 * (x * y + w * z) * a + (w * w - x * x + y * y - z * z) * b + 2.0 * (y * z - w * x) * c,
        2.0 * (x * z - w * y) * a + 2.0 * (y * z + w * x) * b + (w * w - x * x - y * y + z * z) * c,
    ]
}
