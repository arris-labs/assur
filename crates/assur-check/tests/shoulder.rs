use assur::{
    InconclusiveReason, Mate, MixedAssembly, Placements, Pose, PoseError, Reference, ReferenceKind,
    SolveOptions, SolveOutcome, ValidationError, solve_mixed,
};
use assur_check::{CheckError, check_mixed};
use std::f64::consts::PI;

#[path = "../../../tests/fixtures/shoulder.rs"]
mod support;

use support::{scale_mixed_assembly_lengths, scale_pose_lengths, shoulder_fixture};

const ZERO_BUDGET: SolveOptions = SolveOptions { max_iterations: 0 };

#[test]
fn solves_the_mixed_mates_and_passes_the_independent_checker() {
    for scale in [1.0, 1000.0] {
        for distance in [0.0, -1.0] {
            let (mut assembly, _) = shoulder_fixture();
            target(&mut assembly).distance = distance;
            scale_mixed_assembly_lengths(&mut assembly, scale);
            let solution = solve_mixed(&assembly, SolveOptions::default()).unwrap();
            assert_eq!(solution.outcome, SolveOutcome::Satisfied);
            assert_eq!(solution.placements[&10], assembly.bodies[0].pose);
            let shaft = solution.placements[&20];
            assert_eq!(shaft.validate(), Ok(()));
            let [x, y, z] = shaft.translation;
            let tolerance = assembly.tolerances.linear;
            assert!((x - 5.0 * scale).hypot(y) <= tolerance);
            assert!((z - (2.0 + distance) * scale).abs() <= tolerance);

            let [axis, seat] = solution.mates.as_slice() else {
                panic!("expected two measurements");
            };
            assert_eq!((axis.mate, seat.mate), (100, 101));
            assert_eq!(
                (seat.reference_a, seat.reference_b, seat.body_a, seat.body_b),
                (12, 22, 10, 20)
            );
            assert!(axis.linear_deviation.unwrap() <= tolerance);
            assert!(axis.angular_deviation.unwrap() <= assembly.tolerances.angular);
            assert!(seat.linear_deviation.unwrap().abs() <= tolerance);
            assert_eq!(seat.angular_deviation, None);
            assert!(axis.satisfied && seat.satisfied);

            let freedom = solution.freedom.unwrap();
            assert_eq!((freedom.rank, freedom.mechanism_dof), (5, 1));
            assert_eq!(freedom.body_dof, [(10, 0), (20, 1)].into());
            let checked = check_mixed(&assembly, &solution.placements).unwrap();
            assert!(checked.is_satisfied());
            assert!(checked.mates.iter().all(|mate| mate.satisfied));
        }
    }
}

#[test]
fn measures_the_authored_placement_with_zero_trial_budget() {
    for scale in [1.0, 1000.0] {
        let (mut assembly, _) = shoulder_fixture();
        scale_mixed_assembly_lengths(&mut assembly, scale);
        assembly.mates.reverse();
        let solution = solve_mixed(&assembly, ZERO_BUDGET).unwrap();
        assert_eq!(
            solution.outcome,
            SolveOutcome::Inconclusive(InconclusiveReason::IterationLimit)
        );
        assert_eq!(solution.placements, authored_placements(&assembly));
        assert_eq!(solution.freedom, None);
        let [axis, seat] = solution.mates.as_slice() else {
            panic!("expected two measurements");
        };
        assert_eq!((axis.mate, seat.mate), (100, 101));
        assert!((axis.linear_deviation.unwrap() / scale - 5.0_f64.sqrt()).abs() < 1e-14);
        assert!((axis.angular_deviation.unwrap() - PI / 6.0).abs() < 1e-14);
        assert!((seat.linear_deviation.unwrap() / scale - 2.0).abs() < 1e-14);
        assert_eq!(seat.angular_deviation, None);
        assert!(!axis.satisfied && !seat.satisfied);
        let checked = check_mixed(&assembly, &solution.placements).unwrap();
        assert!(checked.grounded_violations.is_empty());
        assert_eq!(
            checked
                .mates
                .iter()
                .map(|mate| (mate.mate, mate.satisfied))
                .collect::<Vec<_>>(),
            [(100, false), (101, false)]
        );
    }
}

#[test]
fn reports_freedom_for_a_shoulder_with_distinct_or_shared_bodies() {
    for scale in [1.0, 1000.0] {
        let (mut assembly, _) = shoulder_fixture();
        assembly.mates.remove(0);
        scale_mixed_assembly_lengths(&mut assembly, scale);
        let solution = solve_mixed(&assembly, SolveOptions::default()).unwrap();
        assert_eq!(solution.outcome, SolveOutcome::Satisfied);
        let freedom = solution.freedom.unwrap();
        assert_eq!((freedom.rank, freedom.mechanism_dof), (1, 5));
        assert_eq!(freedom.body_dof, [(10, 0), (20, 5)].into());
        assert!(
            check_mixed(&assembly, &solution.placements)
                .unwrap()
                .is_satisfied()
        );

        plane(&mut assembly).body = 20;
        point(&mut assembly).point = [scale, -3.0 * scale, 4.0 * scale];
        target(&mut assembly).distance = 2.0 * scale;
        let solution = solve_mixed(&assembly, ZERO_BUDGET).unwrap();
        assert_eq!(solution.outcome, SolveOutcome::Satisfied);
        assert_eq!(solution.placements, authored_placements(&assembly));
        assert_eq!(
            (solution.mates[0].body_a, solution.mates[0].body_b),
            (20, 20)
        );
        assert_eq!(solution.mates[0].linear_deviation, Some(0.0));
        let freedom = solution.freedom.unwrap();
        assert_eq!((freedom.rank, freedom.mechanism_dof), (0, 6));
        assert_eq!(freedom.body_dof, [(10, 0), (20, 6)].into());
        assert!(
            check_mixed(&assembly, &solution.placements)
                .unwrap()
                .is_satisfied()
        );
    }
}

#[test]
fn applies_each_mates_inclusive_tolerances() {
    for scale in [1.0, 1000.0] {
        let (mut assembly, _) = shoulder_fixture();
        for reference in &mut assembly.references {
            match reference {
                Reference::Axis(axis) => axis.origin = [0.0; 3],
                Reference::Plane(plane) => plane.origin = [0.0; 3],
                Reference::Point(_) | Reference::Frame(_) => {}
            }
        }
        scale_mixed_assembly_lengths(&mut assembly, scale);
        let linear = assembly.tolerances.linear;
        let outside = f64::from_bits(linear.to_bits() + 1);
        for (x, z, expected) in [
            (linear, 0.0, [true, true]),
            (outside, 0.0, [false, true]),
            (0.0, linear, [true, true]),
            (0.0, -linear, [true, true]),
            (0.0, outside, [true, false]),
            (0.0, -outside, [true, false]),
        ] {
            assembly.bodies[1].pose = Pose {
                translation: [x, 0.0, z],
                ..Pose::IDENTITY
            };
            let report = solve_mixed(&assembly, ZERO_BUDGET).unwrap();
            let [axis, seat] = report.mates.as_slice() else {
                panic!("expected two measurements");
            };
            assert_eq!([axis.satisfied, seat.satisfied], expected);
            assert_eq!(axis.linear_deviation, Some(x));
            assert_eq!(seat.linear_deviation, Some(z));
        }
        assembly.bodies[1].pose = Pose {
            rotation: [0.0, 1.0, 0.0, 0.0],
            ..Pose::IDENTITY
        };
        for (bound, satisfied) in [(PI, true), (f64::from_bits(PI.to_bits() - 1), false)] {
            assembly.tolerances.angular = bound;
            let report = solve_mixed(&assembly, ZERO_BUDGET).unwrap();
            assert_eq!(report.mates[0].angular_deviation, Some(PI));
            assert_eq!(report.mates[0].satisfied, satisfied);
            assert_eq!(report.mates[1].angular_deviation, None);
            assert!(report.mates[1].satisfied);
        }
    }
}

#[test]
fn shoulder_tolerance_is_independent_of_the_solver_length_scale() {
    let tolerance: f64 = 0.875;
    let outside = f64::from_bits(tolerance.to_bits() + 1);
    for (length, offset, satisfied) in [(25.0, tolerance, true), (3.0, outside, false)] {
        for shared_body in [false, true] {
            let (mut assembly, _) = shoulder_fixture();
            assembly.tolerances.linear = tolerance;
            assembly.bodies[1].pose = Pose::IDENTITY;
            plane(&mut assembly).origin = [length, 0.0, 0.0];
            let point = point(&mut assembly);
            if shared_body {
                point.body = 10;
                point.point = [length, 0.0, offset];
            } else {
                point.point = [length, 0.0, 0.0];
                assembly.bodies[1].pose.translation[2] = offset;
            }
            assembly
                .references
                .retain(|reference| !matches!(reference, Reference::Axis(_)));
            assembly.mates.remove(0);

            let report = solve_mixed(&assembly, ZERO_BUDGET).unwrap();
            let checked = check_mixed(&assembly, &report.placements).unwrap();
            assert_eq!(checked.mates[0].linear_deviation, offset);
            assert_eq!(checked.is_satisfied(), satisfied);
            assert_eq!(report.mates[0].linear_deviation, Some(offset));
            assert_eq!(report.mates[0].satisfied, satisfied);
            assert_eq!(
                report.outcome,
                if satisfied {
                    SolveOutcome::Satisfied
                } else {
                    SolveOutcome::Inconclusive(InconclusiveReason::IterationLimit)
                }
            );
        }
    }
}

#[test]
fn shoulder_measures_along_a_unit_world_normal() {
    let (mut assembly, _) = shoulder_fixture();
    assembly.mates.remove(0);
    plane(&mut assembly).origin = [0.0; 3];
    let half_angle_component = std::f64::consts::FRAC_1_SQRT_2;
    assembly.bodies[0].pose.rotation = [half_angle_component, 0.0, half_angle_component, 0.0];
    let tolerance: f64 = 0.875;
    let outside = f64::from_bits(tolerance.to_bits() + 1);
    assembly.tolerances.linear = tolerance;
    assembly.bodies[1].pose = Pose {
        translation: [outside, 0.0, 0.0],
        ..Pose::IDENTITY
    };

    let report = solve_mixed(&assembly, ZERO_BUDGET).unwrap();
    let checked = check_mixed(&assembly, &report.placements).unwrap();
    assert_eq!(checked.mates[0].linear_deviation, outside);
    assert!(!checked.is_satisfied());
    assert_eq!(report.mates[0].linear_deviation, Some(outside));
    assert_eq!(
        report.outcome,
        SolveOutcome::Inconclusive(InconclusiveReason::IterationLimit),
    );
}

#[test]
fn measures_the_authored_candidates_in_both_unit_systems() {
    for scale in [1.0, 1000.0] {
        let (mut assembly, candidates) = shoulder_fixture();
        scale_mixed_assembly_lengths(&mut assembly, scale);
        let mut reversed = assembly.clone();
        reversed.bodies.reverse();
        reversed.references.reverse();
        reversed.mates.reverse();
        let mut placements = authored_placements(&assembly);
        for candidate in candidates {
            placements.insert(20, scale_pose_lengths(candidate.shaft_pose.into(), scale));
            let report = check_mixed(&assembly, &placements).expect(&candidate.name);
            assert_eq!(report, check_mixed(&reversed, &placements).unwrap());
            assert!(report.grounded_violations.is_empty());
            assert_eq!(
                report.is_satisfied(),
                candidate.violated_mates.is_empty(),
                "{}",
                candidate.name
            );
            let violated: Vec<_> = report
                .mates
                .iter()
                .filter(|mate| !mate.satisfied)
                .map(|mate| mate.mate)
                .collect();
            assert_eq!(violated, candidate.violated_mates, "{}", candidate.name);
            let [axis, seat] = report.mates.as_slice() else {
                panic!("expected two measurements");
            };
            assert_eq!(
                (
                    axis.mate,
                    axis.reference_a,
                    axis.reference_b,
                    axis.body_a,
                    axis.body_b
                ),
                (100, 11, 21, 10, 20)
            );
            assert_eq!(axis.linear_deviation, 0.0);
            assert_eq!(axis.angular_deviation, Some(candidate.axis_angle));
            assert_eq!(
                (
                    seat.mate,
                    seat.reference_a,
                    seat.reference_b,
                    seat.body_a,
                    seat.body_b
                ),
                (101, 12, 22, 10, 20)
            );
            assert_eq!(seat.linear_deviation, candidate.shoulder_deviation * scale);
            assert_eq!(seat.angular_deviation, None);
        }
    }
}

fn authored_placements(assembly: &MixedAssembly) -> Placements {
    assembly
        .bodies
        .iter()
        .map(|body| (body.id, body.pose))
        .collect()
}

#[test]
fn uses_inclusive_linear_tolerance_on_either_side_of_the_plane() {
    for scale in [1.0, 1000.0] {
        let (mut assembly, _) = shoulder_fixture();
        assembly.tolerances.linear = 0.125;
        plane(&mut assembly).origin[2] = 0.0;
        scale_mixed_assembly_lengths(&mut assembly, scale);
        let mut placements = authored_placements(&assembly);
        let bound = assembly.tolerances.linear;
        let outside = f64::from_bits(bound.to_bits() + 1);
        for sign in [1.0, -1.0] {
            for (magnitude, satisfied) in [(bound, true), (outside, false)] {
                let axial_error = sign * magnitude;
                placements.insert(
                    20,
                    Pose {
                        translation: [5.0 * scale, 0.0, axial_error],
                        ..Pose::IDENTITY
                    },
                );
                let report = check_mixed(&assembly, &placements).unwrap();
                assert_eq!(report.mates[1].linear_deviation, axial_error);
                assert_eq!(report.mates[1].satisfied, satisfied);
                assert_eq!(report.is_satisfied(), satisfied);
            }
        }
    }
}

#[test]
fn normal_direction_controls_the_sign_of_distance() {
    for scale in [1.0, 1000.0] {
        let (mut assembly, _) = shoulder_fixture();
        target(&mut assembly).distance = 1.0;
        scale_mixed_assembly_lengths(&mut assembly, scale);
        let mut placements = authored_placements(&assembly);
        placements.insert(
            20,
            Pose {
                translation: [5.0 * scale, 0.0, 3.0 * scale],
                ..Pose::IDENTITY
            },
        );
        assembly.bodies[1].pose = placements[&20];
        plane(&mut assembly).normal[2] = f64::MAX;
        assert!(check_mixed(&assembly, &placements).unwrap().is_satisfied());
        let aligned = solve_mixed(&assembly, ZERO_BUDGET).unwrap();
        assert!(aligned.mates[1].satisfied);

        plane(&mut assembly).normal[2] = -f64::from_bits(1);
        let reversed = check_mixed(&assembly, &placements).unwrap();
        assert!(reversed.mates[0].satisfied);
        assert!(!reversed.mates[1].satisfied);
        assert_eq!(reversed.mates[1].linear_deviation, -2.0 * scale);
        let reversed = solve_mixed(&assembly, ZERO_BUDGET).unwrap();
        assert!(!reversed.mates[1].satisfied);
        assert!((reversed.mates[1].linear_deviation.unwrap() / scale + 2.0).abs() < 1e-14);

        target(&mut assembly).distance = -scale;
        assert!(check_mixed(&assembly, &placements).unwrap().is_satisfied());
        let reversed = solve_mixed(&assembly, ZERO_BUDGET).unwrap();
        assert!(reversed.mates[1].satisfied);
    }
}

#[test]
fn transforms_the_plane_normal_and_both_local_offsets() {
    let (mut assembly, _) = shoulder_fixture();
    assembly.mates.remove(0);
    plane(&mut assembly).origin = [2.0, 0.0, 1.0];
    plane(&mut assembly).normal = [1.0, 0.0, 0.0];
    point(&mut assembly).point = [4.0, 0.0, 3.0];
    assembly.bodies[0].pose = Pose {
        translation: [3.0, 0.0, 0.0],
        rotation: [0.0, 0.0, 1.0, 0.0],
    };
    assembly.bodies[1].pose = Pose {
        translation: [2.0, 0.0, 0.0],
        rotation: [0.0, 1.0, 0.0, 0.0],
    };
    target(&mut assembly).distance = -4.0;
    let report = check_mixed(&assembly, &authored_placements(&assembly)).unwrap();
    // In world coordinates the origin is (1, 0, -1), the point (6, 0, -3),
    // and the normal is -X, so the signed distance is -5.
    assert_eq!(report.mates[0].linear_deviation, -1.0);
    assert!(!report.is_satisfied());
}

#[test]
fn preserves_the_local_offset_at_a_large_common_translation() {
    let (mut assembly, _) = shoulder_fixture();
    assembly.mates.remove(0);
    let far_pose = Pose {
        translation: [0.0, 0.0, 2.0_f64.powi(53)],
        ..Pose::IDENTITY
    };
    for body in &mut assembly.bodies {
        body.pose = far_pose;
    }
    plane(&mut assembly).origin = [0.0; 3];
    point(&mut assembly).point[2] = 1.0;
    let report = check_mixed(&assembly, &authored_placements(&assembly)).unwrap();
    assert_eq!(report.mates[0].linear_deviation, 1.0);
    assert!(!report.is_satisfied());
    let solution = solve_mixed(&assembly, ZERO_BUDGET).unwrap();
    assert_eq!(solution.placements, authored_placements(&assembly));
    assert_eq!(solution.mates[0].linear_deviation, Some(1.0));
    assert!(!solution.mates[0].satisfied);
}

#[test]
fn measures_endpoints_on_one_body_in_the_common_local_frame() {
    let (mut assembly, _) = shoulder_fixture();
    assembly.mates.remove(0);
    assembly.bodies[1].pose = Pose {
        translation: [f64::MAX, 0.0, 2.0_f64.powi(53)],
        rotation: [0.0, 1.0, 0.0, 0.0],
    };
    let plane = plane(&mut assembly);
    plane.body = 20;
    plane.origin = [f64::MAX, 0.0, 2.0];
    point(&mut assembly).point = [f64::MAX, 0.0, 3.0];
    target(&mut assembly).distance = 1.0;
    let report = check_mixed(&assembly, &authored_placements(&assembly)).unwrap();
    assert_eq!((report.mates[0].body_a, report.mates[0].body_b), (20, 20));
    assert_eq!(report.mates[0].linear_deviation, 0.0);
    assert!(report.is_satisfied());
}

#[test]
fn reports_out_of_range_signed_errors_by_mate_id() {
    let (mut assembly, _) = shoulder_fixture();
    assembly.mates.remove(0);
    plane(&mut assembly).origin[2] = -f64::MAX;
    point(&mut assembly).point[2] = f64::MAX;
    assembly.bodies[1].pose = Pose::IDENTITY;
    let placements = authored_placements(&assembly);
    assert_eq!(
        check_mixed(&assembly, &placements),
        Err(CheckError::NonFiniteMeasurement { mate: 101 }),
    );
    let solution = solve_mixed(&assembly, ZERO_BUDGET).unwrap();
    assert_eq!(solution.placements, placements);
    assert_eq!(solution.mates[0].mate, 101);
    assert_eq!(solution.mates[0].linear_deviation, None);
    assert!(!solution.mates[0].satisfied);
    target(&mut assembly).distance = f64::MAX;
    let report = check_mixed(&assembly, &placements).unwrap();
    assert_eq!(report.mates[0].linear_deviation, f64::MAX);
    let solution = solve_mixed(&assembly, ZERO_BUDGET).unwrap();
    assert_eq!(solution.mates[0].linear_deviation, Some(f64::MAX));
}

#[test]
fn validates_candidate_ids_grounding_and_rotations() {
    let (assembly, _) = shoulder_fixture();
    let mut placements = authored_placements(&assembly);
    placements.remove(&20);
    assert_eq!(
        check_mixed(&assembly, &placements),
        Err(CheckError::MissingPlacement { body: 20 }),
    );
    placements.insert(20, Pose::IDENTITY);
    placements.insert(30, Pose::IDENTITY);
    assert_eq!(
        check_mixed(&assembly, &placements),
        Err(CheckError::UnknownPlacement { body: 30 }),
    );
    placements.remove(&30);
    placements.get_mut(&20).unwrap().rotation[0] = 2.0;
    assert_eq!(
        check_mixed(&assembly, &placements),
        Err(CheckError::InvalidPlacement {
            body: 20,
            error: PoseError::NonUnitRotation
        }),
    );
    placements.insert(
        20,
        Pose {
            translation: [5.0, 0.0, 3.0],
            ..Pose::IDENTITY
        },
    );
    placements.get_mut(&10).unwrap().translation[2] = 1.0;
    let report = check_mixed(&assembly, &placements).unwrap();
    assert!(report.mates.iter().all(|mate| mate.satisfied));
    assert_eq!(report.grounded_violations, [10]);
    assert!(!report.is_satisfied());
}

#[test]
fn rejects_malformed_records_with_caller_ids() {
    let (authored, _) = shoulder_fixture();
    let placements = authored_placements(&authored);
    let verify = |assembly: &MixedAssembly, error| {
        assert_eq!(assembly.validate(), Err(error));
        assert_eq!(solve_mixed(assembly, ZERO_BUDGET), Err(error));
        assert_eq!(
            check_mixed(assembly, &placements),
            Err(CheckError::InvalidAssembly(error))
        );
    };

    let mut assembly = authored.clone();
    plane(&mut assembly).normal = [0.0; 3];
    verify(
        &assembly,
        ValidationError::ZeroPlaneNormal { reference: 12 },
    );

    let mut assembly = authored.clone();
    plane(&mut assembly).normal[1] = f64::INFINITY;
    verify(
        &assembly,
        ValidationError::NonFinitePlaneNormal { reference: 12 },
    );

    let mut assembly = authored.clone();
    plane(&mut assembly).origin[1] = f64::NAN;
    verify(
        &assembly,
        ValidationError::NonFinitePlaneOrigin { reference: 12 },
    );

    let mut assembly = authored.clone();
    point(&mut assembly).point[1] = f64::NAN;
    verify(&assembly, ValidationError::NonFinitePoint { reference: 22 });

    let mut assembly = authored.clone();
    target(&mut assembly).distance = f64::INFINITY;
    verify(&assembly, ValidationError::NonFiniteDistance { mate: 101 });

    let mut assembly = authored.clone();
    target(&mut assembly).plane = 15;
    verify(
        &assembly,
        ValidationError::MissingReference {
            mate: 101,
            reference: 15,
        },
    );

    let mut assembly = authored.clone();
    target(&mut assembly).point = 12;
    verify(
        &assembly,
        ValidationError::WrongReferenceKind {
            mate: 101,
            reference: 12,
            expected: ReferenceKind::Point,
            actual: ReferenceKind::Plane,
        },
    );

    let mut assembly = authored.clone();
    target(&mut assembly).plane = 11;
    verify(
        &assembly,
        ValidationError::WrongReferenceKind {
            mate: 101,
            reference: 11,
            expected: ReferenceKind::Plane,
            actual: ReferenceKind::Axis,
        },
    );

    let mut assembly = authored.clone();
    plane(&mut assembly).id = 11;
    verify(
        &assembly,
        ValidationError::DuplicateReference { reference: 11 },
    );

    let mut assembly = authored.clone();
    target(&mut assembly).id = 100;
    verify(&assembly, ValidationError::DuplicateMate { mate: 100 });

    let mut assembly = authored;
    point(&mut assembly).body = 30;
    verify(
        &assembly,
        ValidationError::MissingBody {
            reference: 22,
            body: 30,
        },
    );
}

fn plane(assembly: &mut MixedAssembly) -> &mut assur::PlaneReference {
    let Reference::Plane(plane) = &mut assembly.references[2] else {
        panic!("expected plane");
    };
    plane
}

fn point(assembly: &mut MixedAssembly) -> &mut assur::PointReference {
    let Reference::Point(point) = &mut assembly.references[3] else {
        panic!("expected point");
    };
    point
}

fn target(assembly: &mut MixedAssembly) -> &mut assur::SignedPointPlaneDistanceMate {
    let Mate::SignedPointPlaneDistance(mate) = assembly.mates.last_mut().unwrap() else {
        panic!("expected shoulder mate");
    };
    mate
}

#[test]
fn attributes_shoulder_duplicates_and_proven_conflicts() {
    for scale in [1.0, 1000.0] {
        let (mut assembly, _) = shoulder_fixture();
        scale_mixed_assembly_lengths(&mut assembly, scale);
        let mut extra = *target(&mut assembly);
        extra.id = 102;
        extra.distance = -0.0;
        assembly.mates.push(Mate::SignedPointPlaneDistance(extra));
        let solved = solve_mixed(&assembly, SolveOptions::default()).unwrap();
        assert_eq!(solved.outcome, SolveOutcome::Satisfied);
        assert_eq!(solved.redundant_mates, [(102, 101)].into());
        let freedom = solved.freedom.as_ref().unwrap();
        assert_eq!((freedom.rank, freedom.mechanism_dof), (5, 1));
        assert_eq!(freedom.body_dof, [(10, 0), (20, 1)].into());
        assert!(
            check_mixed(&assembly, &solved.placements)
                .unwrap()
                .is_satisfied()
        );
        assembly.mates.reverse();
        assert_eq!(
            solve_mixed(&assembly, SolveOptions::default()).unwrap(),
            solved
        );
        assembly.mates.remove(0);

        extra.id = 103;
        extra.distance = scale;
        assembly.mates.push(Mate::SignedPointPlaneDistance(extra));
        let conflict = solve_mixed(&assembly, ZERO_BUDGET).unwrap();
        assert_eq!(conflict.outcome, SolveOutcome::Conflict([101, 103]));
        assert_eq!(conflict.placements, authored_placements(&assembly));
        assert!(conflict.freedom.is_none());
        assert!(conflict.redundant_mates.is_empty());
        for (remove, seat) in [(103, 2.0), (101, 3.0)] {
            let mut reduced = assembly.clone();
            reduced.mates.retain(|mate| mate.id() != remove);
            let report = solve_mixed(&reduced, SolveOptions::default()).unwrap();
            assert_eq!(report.outcome, SolveOutcome::Satisfied);
            assert!(
                (report.placements[&20].translation[2] - seat * scale).abs()
                    <= assembly.tolerances.linear
            );
            assert!(
                check_mixed(&reduced, &report.placements)
                    .unwrap()
                    .is_satisfied()
            );
        }

        extra.id = 104;
        extra.distance = -scale;
        assembly.mates.push(Mate::SignedPointPlaneDistance(extra));
        assembly.mates.reverse();
        assert_eq!(
            solve_mixed(&assembly, ZERO_BUDGET).unwrap().outcome,
            conflict.outcome
        );
        assembly.mates.push(Mate::SignedPointPlaneDistance(extra));
        assert!(solve_mixed(&assembly, ZERO_BUDGET).is_err());
    }
}

#[test]
fn only_certifies_separated_shoulder_bands() {
    let (mut assembly, _) = shoulder_fixture();
    assembly.tolerances.linear = 0.125;
    let mut extra = *target(&mut assembly);
    extra.id = 103;
    for distance in [0.0, 0.125, 0.25, 1.0, f64::MAX] {
        extra.distance = distance;
        assembly.mates.push(Mate::SignedPointPlaneDistance(extra));
        let expected = if distance > 0.25 {
            SolveOutcome::Conflict([101, 103])
        } else {
            SolveOutcome::Inconclusive(InconclusiveReason::IterationLimit)
        };
        assert_eq!(
            solve_mixed(&assembly, ZERO_BUDGET).unwrap().outcome,
            expected
        );
        assembly.mates.pop();
    }
    assembly.tolerances.linear = f64::MAX;
    extra.distance = f64::MAX;
    assembly.mates.push(Mate::SignedPointPlaneDistance(extra));
    assert!(!matches!(
        solve_mixed(&assembly, ZERO_BUDGET).unwrap().outcome,
        SolveOutcome::Conflict(_)
    ));
}
