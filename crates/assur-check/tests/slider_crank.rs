use assur::{
    AxisReference, Mate, MateId, MixedAssembly, Pose, Reference, SliderCrankCoordinate,
    SliderCrankError, SliderCrankRejection, SliderCrankReport, SliderCrankSession, SliderCrankSpec,
    SolveOptions, SolveOutcome, ValidationError, solve_mixed,
};
use assur_check::{MixedCheckReport, check_mixed};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, FRAC_PI_4, PI, TAU};

#[allow(dead_code)]
#[path = "../../../tests/fixtures/slider_crank.rs"]
mod support;

use support::{SliderCrankFixture, slider_crank_fixture};

#[test]
fn crank_sweep_and_reversal_in_both_units_and_world_frames() {
    let options = SolveOptions::default();
    for units in [1.0, 1000.0] {
        let fixture = slider_crank_fixture(units);
        let axis_scale = libm::sin(0.33) / 14.0_f64.sqrt();
        let transformed_world = Pose {
            translation: [5.0 * units, -3.0 * units, 2.0 * units],
            rotation: [
                libm::cos(0.33),
                axis_scale,
                2.0 * axis_scale,
                -3.0 * axis_scale,
            ],
        };
        for world in [Pose::IDENTITY, transformed_world] {
            let mut assembly = fixture.assembly();
            for body in &mut assembly.bodies {
                body.pose = compose(world, body.pose);
            }
            assembly.bodies.reverse();
            assembly.references.reverse();
            assembly.mates.reverse();
            let mut session = SliderCrankSession::new(&assembly, session_spec(&fixture)).unwrap();
            let authored = session.report().clone();
            assert_crank_pose(&assembly, &fixture, &authored, 0.0, false, units);
            for target in [PI, -PI] {
                assert_eq!(
                    session.drive_crank_to(target, options),
                    Err(SliderCrankError::Rejected(
                        SliderCrankRejection::BranchAmbiguity
                    ))
                );
                assert_eq!(session.report(), &authored);
            }
            let mut previous_phase = authored.crank_phase;
            for (target, direction) in [
                (FRAC_PI_2, 1.0),
                (3.0 * FRAC_PI_4, 1.0),
                (PI, 1.0),
                (-3.0 * FRAC_PI_4, 1.0),
                (-PI, -1.0),
                (3.0 * FRAC_PI_4, -1.0),
                (FRAC_PI_2, -1.0),
                (0.0, -1.0),
                (-FRAC_PI_4, -1.0),
                (FRAC_PI_4, 1.0),
            ] {
                let accepted = session.drive_crank_to(target, options).unwrap();
                assert_crank_pose(&assembly, &fixture, accepted, target, true, units);
                assert!(signed_delta(previous_phase, accepted.crank_phase) * direction > 0.0);
                previous_phase = accepted.crank_phase;
            }
            let driven = session.report().clone();
            let released = session.release();
            assert_crank_pose(&assembly, &fixture, released, FRAC_PI_4, false, units);
            assert_eq!(released.placements, driven.placements);
            assert_eq!(
                released.freedom.body_dof,
                [(10, 0), (20, 1), (30, 1), (40, 1)].into()
            );

            let mut fold = SliderCrankSession::new(&assembly, session_spec(&fixture)).unwrap();
            for target in [3.0 * FRAC_PI_4, PI] {
                let accepted = fold.drive_crank_to(target, options).unwrap();
                assert_crank_pose(&assembly, &fixture, accepted, target, true, units);
            }
            let folded = fold.report().clone();
            let released = fold.release();
            assert_eq!(released.placements, folded.placements);
            assert_eq!(released.mates, folded.mates);
            assert_eq!(released.crank_phase, folded.crank_phase);
            assert_eq!(released.slider_position, folded.slider_position);
            assert_crank_pose(&assembly, &fixture, released, PI, false, units);
        }
    }
}

#[test]
fn crank_drive_rejection_preserves_the_full_report_for_retry() {
    use SliderCrankError::{InvalidTarget, Rejected};
    use SliderCrankRejection::IterationLimit;

    let fixture = slider_crank_fixture(1.0);
    let assembly = fixture.assembly();
    let options = SolveOptions::default();
    let mut session = SliderCrankSession::new(&assembly, session_spec(&fixture)).unwrap();
    let initial = session.report().clone();

    // Measure the budget for the first π/4 checkpoint. A request using two
    // checkpoints with that budget must spend it on the first checkpoint.
    let first_checkpoint_budget = (1..=options.max_iterations)
        .find(|&max_iterations| {
            let mut trial = SliderCrankSession::new(&assembly, session_spec(&fixture)).unwrap();
            match trial.drive_crank_to(FRAC_PI_4, SolveOptions { max_iterations }) {
                Ok(accepted) => {
                    assert_crank_pose(&assembly, &fixture, accepted, FRAC_PI_4, true, 1.0);
                    true
                }
                Err(Rejected(IterationLimit)) => {
                    assert_eq!(trial.report(), &initial);
                    false
                }
                result => panic!("unexpected first checkpoint result {result:?}"),
            }
        })
        .unwrap();
    assert_eq!(
        session.drive_crank_to(
            FRAC_PI_2,
            SolveOptions {
                max_iterations: first_checkpoint_budget
            }
        ),
        Err(Rejected(IterationLimit))
    );
    assert_eq!(session.report(), &initial);

    let accepted = session.drive_crank_to(FRAC_PI_2, options).unwrap().clone();
    assert_crank_pose(&assembly, &fixture, &accepted, FRAC_PI_2, true, 1.0);
    assert_eq!(
        session.drive_crank_to(3.0 * FRAC_PI_4, SolveOptions { max_iterations: 0 }),
        Err(Rejected(IterationLimit))
    );
    assert_eq!(session.report(), &accepted);
    for angle in [f64::NAN, f64::INFINITY, PI + 0.1] {
        assert_eq!(session.drive_crank_to(angle, options), Err(InvalidTarget));
        assert_eq!(session.report(), &accepted);
    }
    let retry = session.drive_crank_to(3.0 * FRAC_PI_4, options).unwrap();
    assert_crank_pose(&assembly, &fixture, retry, 3.0 * FRAC_PI_4, true, 1.0);
}

#[test]
fn crank_session_uses_authored_joint_roles_and_slider_zero() {
    let mut fixture = slider_crank_fixture(1.0);
    // Put the crank in the last tangent block and rename its outer pin
    // so the rod-to-slider joint is encountered first by mate ID.
    fixture.bodies[1].id = 70;
    fixture.revolutes[0].b.body = 70;
    fixture.revolutes[1].a.body = 70;
    fixture.revolutes[1].id = 204;
    fixture.slider.a.origin = [-0.25, 0.5, 0.0];
    fixture.slider.b.origin = [0.5, 0.5, 0.0];
    let mut assembly = fixture.assembly();
    for mate in &mut assembly.mates {
        match mate {
            Mate::Revolute(pin) => std::mem::swap(&mut pin.reference_a, &mut pin.reference_b),
            Mate::Slider(slider) => {
                std::mem::swap(&mut slider.reference_a, &mut slider.reference_b)
            }
            _ => unreachable!("fixture contains only revolutes and a slider"),
        }
    }

    let mut session = SliderCrankSession::new(&assembly, session_spec(&fixture)).unwrap();
    let target = FRAC_PI_2;
    let oracle = fixture.analytic_placements(target);
    let report = session
        .drive_crank_to(target, SolveOptions::default())
        .unwrap();
    let checked = check_mixed(&assembly, &report.placements).unwrap();
    assert!(checked.is_satisfied(), "{checked:?}");
    assert_eq!(report.freedom.rank, 18);
    assert!((report.crank_phase - target).abs() <= assembly.tolerances.angular);
    assert!((report.slider_position - oracle[&40].translation[0] - 0.75).abs() <= 1e-7);
    assert!(
        report.placements[&40]
            .translation
            .into_iter()
            .zip(oracle[&40].translation)
            .all(|(actual, expected)| (actual - expected).abs() <= 1e-7)
    );
    assert_eq!(
        report
            .mates
            .iter()
            .map(|mate| (mate.mate, mate.reference_a, mate.reference_b))
            .collect::<Vec<_>>(),
        [(200, 21, 11), (202, 41, 32), (203, 42, 12), (204, 31, 22)]
    );
}

#[test]
fn crank_session_validates_linkage_and_starting_pose() {
    use SliderCrankError::*;

    let fixture = slider_crank_fixture(1.0);
    let assembly = fixture.assembly();
    let spec = session_spec(&fixture);
    let start_error = |assembly: &MixedAssembly| SliderCrankSession::new(assembly, spec).err();
    assert_eq!(
        SliderCrankSession::new(
            &assembly,
            SliderCrankSpec {
                crank_mate: 999,
                ..spec
            }
        )
        .err(),
        Some(MissingMate { mate: 999 })
    );
    assert_eq!(
        SliderCrankSession::new(
            &assembly,
            SliderCrankSpec {
                crank_direction: [0.0, 0.0, 1.0],
                ..spec
            }
        )
        .err(),
        Some(InvalidRegistration {
            body: 20,
            reference: 21
        })
    );

    let mut malformed = assembly.clone();
    let Mate::Revolute(pin) = &mut malformed.mates[1] else {
        panic!("expected revolute")
    };
    pin.reference_b = 999;
    assert_eq!(
        start_error(&malformed),
        Some(InvalidAssembly(ValidationError::MissingReference {
            mate: 201,
            reference: 999
        }))
    );

    let mut misconnected = assembly.clone();
    let Mate::Revolute(pin) = &mut misconnected.mates[2] else {
        panic!("expected revolute")
    };
    pin.reference_b = 11;
    assert_eq!(
        start_error(&misconnected),
        Some(InvalidMateTopology {
            mate: 202,
            bodies: [30, 10]
        })
    );

    let mut overgrounded = assembly.clone();
    overgrounded.bodies[1].grounded = true;
    assert_eq!(
        start_error(&overgrounded),
        Some(InvalidGrounding { count: 2 })
    );

    let mut unsatisfied = assembly.clone();
    unsatisfied.bodies[2].pose.translation[1] = 1e-3;
    assert_eq!(
        start_error(&unsatisfied),
        Some(UnsatisfiedStart { mate: 201 })
    );

    let mut nonplanar = assembly.clone();
    for reference in &mut nonplanar.references {
        if let Reference::Axis(axis) = reference {
            if [22, 31].contains(&axis.id) {
                axis.direction = [0.0, 1.0, 1.0];
            }
        }
    }
    assert_eq!(
        start_error(&nonplanar),
        Some(UnsupportedJointGeometry {
            mate: 201,
            references: [21, 22]
        })
    );

    let mut rank_deficient = assembly;
    rank_deficient
        .references
        .push(Reference::Axis(AxisReference {
            id: 99,
            body: 10,
            origin: [1e15, 0.0, 0.0],
            direction: [0.0, 0.0, 1.0],
        }));
    assert!(matches!(start_error(&rank_deficient), Some(IrregularStart { rank }) if rank < 17));
}

fn session_spec(fixture: &SliderCrankFixture) -> SliderCrankSpec {
    SliderCrankSpec {
        crank_mate: fixture.revolutes[0].id,
        slider_mate: fixture.slider.id,
        ground_direction: fixture.ground_direction,
        crank_direction: fixture.crank_direction,
    }
}

fn assert_crank_pose(
    assembly: &MixedAssembly,
    fixture: &SliderCrankFixture,
    report: &SliderCrankReport,
    angle: f64,
    driven: bool,
    units: f64,
) {
    let ground = assembly
        .bodies
        .iter()
        .find(|body| body.id == 10)
        .unwrap()
        .pose;
    assert_eq!(report.placements[&10], ground);
    assert!(
        report
            .placements
            .values()
            .all(|pose| pose.validate().is_ok())
    );
    let checked = check_mixed(assembly, &report.placements).unwrap();
    assert!(checked.is_satisfied(), "{checked:?}");
    assert_endpoint_ids(&checked);
    assert_eq!(checked.mates.len(), report.mates.len());
    for (checked, measured) in checked.mates.iter().zip(&report.mates) {
        assert_eq!(
            (
                checked.mate,
                checked.reference_a,
                checked.reference_b,
                checked.body_a,
                checked.body_b
            ),
            (
                measured.mate,
                measured.reference_a,
                measured.reference_b,
                measured.body_a,
                measured.body_b
            )
        );
        assert!(measured.satisfied);
        assert!(checked.linear_deviation <= assembly.tolerances.linear);
        assert!(checked.angular_deviation.unwrap() <= assembly.tolerances.angular);
        assert!(measured.linear_deviation.unwrap() <= assembly.tolerances.linear);
        assert!(measured.angular_deviation.unwrap() <= assembly.tolerances.angular);
    }

    let ground_inverse = inverse(ground);
    let expected = fixture.analytic_placements(angle);
    for (body, pose) in &report.placements {
        let actual = compose(ground_inverse, *pose);
        let oracle = expected[body];
        let distance = actual
            .translation
            .into_iter()
            .zip(oracle.translation)
            .map(|(a, b)| (a - b).powi(2))
            .sum::<f64>()
            .sqrt();
        assert!(
            distance <= 1e-7 * units,
            "body {body}, angle {angle}: {distance}"
        );
        let [w, x, y, z] = product(inverse(oracle).rotation, actual.rotation);
        let orientation_error = 2.0 * libm::atan2((x * x + y * y + z * z).sqrt(), w.abs());
        assert!(
            orientation_error <= 1e-7,
            "body {body}, angle {angle}: {orientation_error}"
        );
    }
    let crank = compose(ground_inverse, report.placements[&20]);
    let [x, y, _] = rotate(crank.rotation, [1.0, 0.0, 0.0]);
    let measured_phase = libm::atan2(y, x);
    assert!(signed_delta(report.crank_phase, measured_phase).abs() <= 1e-14);
    let measured_slider = compose(ground_inverse, report.placements[&40]).translation[0];
    assert!((report.slider_position - measured_slider).abs() <= 1e-14 * units);
    assert!((report.slider_position - expected[&40].translation[0]).abs() <= 1e-7 * units);

    assert_eq!(report.freedom.body_dof[&10], 0);
    assert!(report.freedom.floating_components.is_empty());
    if driven {
        let active = report.active_drive.unwrap();
        assert_eq!(active.coordinate, SliderCrankCoordinate::CrankAngle);
        assert_eq!(active.mate, 200);
        assert_eq!(active.target, angle);
        assert!(active.error.abs() <= assembly.tolerances.angular);
        assert!((active.error - signed_delta(angle, measured_phase)).abs() <= 1e-14);
        assert_eq!(report.freedom.rank, 18);
        assert_eq!(report.freedom.mechanism_dof, 0);
        assert_eq!(
            report.freedom.body_dof,
            [(10, 0), (20, 0), (30, 0), (40, 0)].into()
        );
    } else {
        assert_eq!(report.active_drive, None);
        assert_eq!(report.freedom.rank, 17);
        assert_eq!(report.freedom.mechanism_dof, 1);
    }
}

fn signed_delta(from: f64, to: f64) -> f64 {
    (to - from + PI).rem_euclid(TAU) - PI
}

fn compose(a: Pose, b: Pose) -> Pose {
    let offset = rotate(a.rotation, b.translation);
    Pose {
        translation: std::array::from_fn(|i| a.translation[i] + offset[i]),
        rotation: product(a.rotation, b.rotation),
    }
}

fn inverse(pose: Pose) -> Pose {
    let [w, x, y, z] = pose.rotation;
    let rotation = [w, -x, -y, -z];
    Pose {
        translation: rotate(rotation, pose.translation.map(|x| -x)),
        rotation,
    }
}

fn rotate(rotation: [f64; 4], [x, y, z]: [f64; 3]) -> [f64; 3] {
    let [w, a, b, c] = rotation;
    let [_, x, y, z] = product(product(rotation, [0.0, x, y, z]), [w, -a, -b, -c]);
    [x, y, z]
}

fn product([w, x, y, z]: [f64; 4], [a, b, c, d]: [f64; 4]) -> [f64; 4] {
    [
        w * a - x * b - y * c - z * d,
        w * b + x * a + y * d - z * c,
        w * c - x * d + y * a + z * b,
        w * d + x * c - y * b + z * a,
    ]
}

#[test]
fn accepts_analytic_placements_at_regular_poses_and_folds() {
    for units in [1.0, 1000.0] {
        let fixture = slider_crank_fixture(units);
        let mut assembly = fixture.assembly();
        assembly.bodies.reverse();
        assembly.references.reverse();
        assembly.mates.reverse();
        for angle in [0.0, -FRAC_PI_2, FRAC_PI_2, PI] {
            let placements = fixture.analytic_placements(angle);
            assert_eq!(placements[&10], fixture.bodies[0].pose);
            assert!(placements.values().all(|pose| pose.validate().is_ok()));
            let checked = check_mixed(&assembly, &placements).unwrap();
            assert!(checked.is_satisfied(), "{checked:?}");
            assert_endpoint_ids(&checked);
            for mate in &checked.mates {
                assert!(mate.linear_deviation <= assembly.tolerances.linear);
                assert!(mate.angular_deviation.unwrap() <= assembly.tolerances.angular);
            }
        }
    }
}

#[test]
fn agrees_with_batch_deviations_before_and_after_solving() {
    for units in [1.0, 1000.0] {
        let fixture = slider_crank_fixture(units);
        let mut assembly = fixture.assembly();
        let mut initial = fixture.analytic_placements(FRAC_PI_2);
        let slider = initial.get_mut(&40).unwrap();
        slider.translation[1] += 1e-3 * units;
        slider.rotation = [libm::cos(5e-4), libm::sin(5e-4), 0.0, 0.0];
        for body in &mut assembly.bodies {
            body.pose = initial[&body.id];
        }
        for (options, satisfied) in [
            (SolveOptions { max_iterations: 0 }, false),
            (SolveOptions::default(), true),
        ] {
            let solved = solve_mixed(&assembly, options).unwrap();
            assert_eq!(solved.outcome == SolveOutcome::Satisfied, satisfied);
            assert_eq!(solved.placements == initial, !satisfied);
            assert_eq!(solved.placements[&10], fixture.bodies[0].pose);
            let checked = check_mixed(&assembly, &solved.placements).unwrap();
            assert_eq!(checked.is_satisfied(), satisfied);
            assert_endpoint_ids(&checked);
            assert_eq!(checked.mates.len(), solved.mates.len());
            for (independent, batch) in checked.mates.iter().zip(&solved.mates) {
                assert_eq!(
                    (
                        independent.mate,
                        independent.reference_a,
                        independent.reference_b,
                        independent.body_a,
                        independent.body_b,
                    ),
                    (
                        batch.mate,
                        batch.reference_a,
                        batch.reference_b,
                        batch.body_a,
                        batch.body_b
                    )
                );
                assert_eq!(independent.satisfied, batch.satisfied);
                assert!(
                    (independent.linear_deviation - batch.linear_deviation.unwrap()).abs()
                        <= 1e-12 * units
                );
                assert!(
                    (independent.angular_deviation.unwrap() - batch.angular_deviation.unwrap())
                        .abs()
                        <= 1e-12
                );
                if satisfied {
                    assert!(independent.linear_deviation <= assembly.tolerances.linear);
                    assert!(independent.angular_deviation.unwrap() <= assembly.tolerances.angular);
                }
            }
        }
    }
}

#[test]
fn identifies_displaced_rod_and_rotated_slider() {
    for units in [1.0, 1000.0] {
        let fixture = slider_crank_fixture(units);
        let assembly = fixture.assembly();
        let extended = fixture.analytic_placements(0.0);
        let rod_gap = 1e-3 * units;
        let mut displaced_rod = extended.clone();
        displaced_rod.get_mut(&30).unwrap().translation[1] += rod_gap;
        let checked = check_mixed(&assembly, &displaced_rod).unwrap();
        assert_endpoint_ids(&checked);
        assert_violations(&checked, &[201, 202]);
        for mate in &checked.mates[1..3] {
            assert_eq!(mate.linear_deviation, rod_gap);
            assert_eq!(mate.angular_deviation, Some(0.0));
        }

        let mut rotated_slider = extended;
        rotated_slider.get_mut(&40).unwrap().rotation =
            [libm::cos(0.005), 0.0, 0.0, libm::sin(0.005)];
        let checked = check_mixed(&assembly, &rotated_slider).unwrap();
        assert_endpoint_ids(&checked);
        assert_violations(&checked, &[203]);
        assert_eq!(checked.mates[3].linear_deviation, 0.0);
        assert!((checked.mates[3].angular_deviation.unwrap() - 0.01).abs() <= 1e-14);
    }
}

#[test]
fn measures_a_slider_using_body_and_local_frame_rotations() {
    let fixture = slider_crank_fixture(1.0);
    let mut assembly = fixture.assembly();
    assembly.mates.retain(|mate| mate.id() == 203);
    let half = FRAC_1_SQRT_2;
    for reference in &mut assembly.references {
        if let Reference::Frame(frame) = reference {
            if frame.id == 12 {
                frame.origin = [1.0, 0.0, 0.0];
                frame.rotation = [half, 0.0, half, 0.0];
            } else {
                frame.origin = [0.0, 0.0, 1.0];
                frame.rotation = [-0.5, 0.5, -0.5, -0.5];
            }
        }
    }
    // The ground's quarter turn about +Z maps its local origin to world
    // (0, 1, 0). Its frame points along world -Z after the local +Y turn.
    // The slider frame at (0, 1, -2) represents the same orientation with
    // the opposite quaternion sign.
    assembly.bodies[0].pose.rotation = [half, 0.0, 0.0, half];
    let mut placements = fixture.analytic_placements(0.0);
    placements.insert(10, assembly.bodies[0].pose);
    placements.insert(
        40,
        Pose {
            translation: [0.0, 1.0, -3.0],
            ..Pose::IDENTITY
        },
    );
    let checked = check_mixed(&assembly, &placements).unwrap();
    assert!(checked.is_satisfied(), "{checked:?}");
    assert!(checked.mates[0].angular_deviation.unwrap() <= 1e-14);

    placements.get_mut(&40).unwrap().translation[1] += 0.25;
    let checked = check_mixed(&assembly, &placements).unwrap();
    assert_violations(&checked, &[203]);
    assert!((checked.mates[0].linear_deviation - 0.25).abs() <= 1e-14);
}

fn assert_endpoint_ids(checked: &MixedCheckReport) {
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
        [
            (200, 11, 21, 10, 20),
            (201, 22, 31, 20, 30),
            (202, 32, 41, 30, 40),
            (203, 12, 42, 10, 40),
        ]
    );
}

fn assert_violations(checked: &MixedCheckReport, expected: &[MateId]) {
    assert!(!checked.is_satisfied());
    assert!(checked.grounded_violations.is_empty());
    assert_eq!(
        checked
            .mates
            .iter()
            .filter(|mate| !mate.satisfied)
            .map(|mate| mate.mate)
            .collect::<Vec<_>>(),
        expected
    );
}
