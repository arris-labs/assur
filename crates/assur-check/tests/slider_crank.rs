use assur::{MateId, Pose, Reference, SolveOptions, SolveOutcome, solve_mixed};
use assur_check::{MixedCheckReport, check_mixed};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI};

#[allow(dead_code)]
#[path = "../../../tests/fixtures/slider_crank.rs"]
mod support;

use support::slider_crank_fixture;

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
