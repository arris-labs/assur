use std::fmt::Write as _;

use assur::{
    Assembly, Body, ConcentricMate, FreedomReport, InconclusiveReason, Mate, MateId, MateReport,
    MixedAssembly, Placements, ShaftSpinError, ShaftSpinRejection, ShaftSpinReport,
    ShaftSpinSession, ShaftSpinSpec, SolveOptions, SolveOutcome, SolveReport, solve, solve_mixed,
};
use assur_check::{CheckReport, MixedCheckReport, check, check_mixed};

#[allow(dead_code)]
#[path = "../../../tests/fixtures/spin.rs"]
mod spin;

#[path = "../../../tests/fixtures/disconnected.rs"]
mod disconnected;

#[path = "../../../tests/fixtures/point_coincidence.rs"]
mod point_coincidence;

use shoulder::concentric::{concentric_fixture, scale_assembly_lengths};
use shoulder::{scale_mixed_assembly_lengths, scale_pose_lengths, shoulder_fixture};
use spin::{SpinStep, shoulder, spin_fixture};

const ZERO_BUDGET: SolveOptions = SolveOptions { max_iterations: 0 };
const ITERATION_LIMIT: SolveOutcome =
    SolveOutcome::Inconclusive(InconclusiveReason::IterationLimit);

fn main() {
    let units = std::env::args().nth(1);
    let scale = match units.as_deref() {
        Some("metres") => 1.0,
        Some("millimetres") => 1_000.0,
        _ => panic!("expected metres or millimetres"),
    };
    replay_concentric(scale);
    replay_shoulder(scale);
    replay_spin(scale);
    replay_attribution(scale);
    replay(
        "disconnected",
        &disconnected::disconnected_fixture(scale),
        SolveOptions::default(),
        SolveOutcome::Satisfied,
    );
    replay_point_coincidence(scale);
}

fn replay_point_coincidence(scale: f64) {
    let (mut assembly, candidates) = point_coincidence::point_fixture(scale);
    let (solved, _) = replay_mixed("point-solved", &assembly, SolveOptions::default(), &[]);
    let freedom = solved.freedom.unwrap();
    assert_eq!((freedom.rank, freedom.mechanism_dof), (3, 3));
    for candidate in candidates {
        let shaft = &mut assembly.bodies[1];
        assert_eq!(shaft.id, 20);
        shaft.pose = point_coincidence::scale_pose_lengths(candidate.pose.into(), scale);
        replay_mixed(
            &candidate.name,
            &assembly,
            ZERO_BUDGET,
            &candidate.violations,
        );
    }
}

fn replay_concentric(scale: f64) {
    let (mut assembly, candidates) = concentric_fixture();
    scale_assembly_lengths(&mut assembly, scale);
    replay(
        "solved",
        &assembly,
        SolveOptions::default(),
        SolveOutcome::Satisfied,
    );

    // Two violations expose diagnostic order when the input mate order is reversed.
    let mate = assembly.mates[0];
    assembly.mates.push(ConcentricMate {
        id: mate.id + 1,
        reference_a: mate.reference_b,
        reference_b: mate.reference_a,
    });
    replay("zero-budget", &assembly, ZERO_BUDGET, ITERATION_LIMIT);
    assembly.mates.pop();

    for candidate in candidates {
        let shaft = &mut assembly.bodies[1];
        assert_eq!(shaft.id, 20);
        shaft.pose = scale_pose_lengths(candidate.shaft_pose.into(), scale);
        let expected = if candidate.satisfied {
            SolveOutcome::Satisfied
        } else {
            ITERATION_LIMIT
        };
        let checked = replay(&candidate.name, &assembly, ZERO_BUDGET, expected);
        assert_eq!(
            checked.mates[0].linear_deviation,
            candidate.linear_deviation * scale,
            "{}",
            candidate.name
        );
        assert_eq!(
            checked.mates[0].angular_deviation, candidate.angular_deviation,
            "{}",
            candidate.name
        );
    }
}

fn replay_shoulder(scale: f64) {
    let (mut assembly, candidates) = shoulder_fixture();
    scale_mixed_assembly_lengths(&mut assembly, scale);
    replay_mixed("mixed-solved", &assembly, SolveOptions::default(), &[]);
    let (report, checked) = replay_mixed("mixed-zero-budget", &assembly, ZERO_BUDGET, &[100, 101]);
    assert_eq!(report.freedom, None);
    assert_shoulder_deviation(&report, &checked, 2.0, scale, "mixed-zero-budget");

    for candidate in candidates {
        let shaft = &mut assembly.bodies[1];
        assert_eq!(shaft.id, 20);
        shaft.pose = scale_pose_lengths(candidate.shaft_pose.into(), scale);
        let name = format!("mixed-{}", candidate.name);
        let (report, checked) =
            replay_mixed(&name, &assembly, ZERO_BUDGET, &candidate.violated_mates);
        assert_shoulder_deviation(
            &report,
            &checked,
            candidate.shoulder_deviation,
            scale,
            &name,
        );
        assert_eq!(
            checked.mates[0].angular_deviation,
            Some(candidate.axis_angle),
            "{name}"
        );
    }
}

fn replay_mixed(
    name: &str,
    assembly: &MixedAssembly,
    options: SolveOptions,
    violated_mates: &[MateId],
) -> (SolveReport, MixedCheckReport) {
    let report = solve_mixed(assembly, options).unwrap();
    let expected = if violated_mates.is_empty() {
        SolveOutcome::Satisfied
    } else {
        ITERATION_LIMIT
    };
    assert_eq!(report.outcome, expected, "{name}");

    let authored: Placements = assembly
        .bodies
        .iter()
        .map(|body| (body.id, body.pose))
        .collect();
    let placements = if options.max_iterations == 0 {
        assert_eq!(report.placements, authored, "{name}");
        &authored
    } else {
        &report.placements
    };
    let checked = check_mixed(assembly, placements).unwrap();
    assert_eq!(checked.is_satisfied(), violated_mates.is_empty(), "{name}");
    assert!(checked.grounded_violations.is_empty(), "{name}");
    let mut mates = assembly.mates.clone();
    mates.sort_unstable_by_key(Mate::id);
    let verdicts = || {
        mates
            .iter()
            .map(|mate| (mate.id(), !violated_mates.contains(&mate.id())))
    };
    assert!(
        checked
            .mates
            .iter()
            .map(|mate| (mate.mate, mate.satisfied))
            .eq(verdicts()),
        "{name}"
    );
    assert!(
        report
            .mates
            .iter()
            .map(|mate| (mate.mate, mate.satisfied))
            .eq(verdicts()),
        "{name}"
    );
    for ((mate, measured), authored) in report.mates.iter().zip(&checked.mates).zip(mates) {
        if matches!(authored, Mate::SignedPointPlaneDistance(_)) {
            assert_eq!(mate.angular_deviation, None, "{name}");
            assert_eq!(measured.angular_deviation, None, "{name}");
        }
    }

    let canonical = canonical_report(&report);
    let mut variant = assembly.clone();
    variant.bodies.reverse();
    variant.references.reverse();
    variant.mates.reverse();
    assert_eq!(
        canonical_report(&solve_mixed(&variant, options).unwrap()),
        canonical,
        "{name} with reversed records"
    );
    use_equivalent_poses(&mut variant.bodies);
    let variant_report = solve_mixed(&variant, options).unwrap();
    assert_eq!(
        canonical_report(&variant_report),
        canonical,
        "{name} with reversed records, opposite quaternion signs and signed zeros"
    );
    print!("{name}\n{canonical}");
    (report, checked)
}

fn assert_shoulder_deviation(
    report: &SolveReport,
    checked: &MixedCheckReport,
    expected: f64,
    scale: f64,
    name: &str,
) {
    let measured = report.mates[1].linear_deviation.unwrap() / scale;
    assert!((measured - expected).abs() < 1e-14, "{name}: {measured}");
    assert_eq!(
        checked.mates[1].linear_deviation,
        expected * scale,
        "{name}"
    );
}

fn replay(
    name: &str,
    assembly: &Assembly,
    options: SolveOptions,
    expected: SolveOutcome,
) -> CheckReport {
    let report = solve(assembly, options).unwrap();
    assert_eq!(report.outcome, expected, "{name}");
    let checked = check(assembly, &report.placements).unwrap();
    assert_eq!(
        checked.is_satisfied(),
        expected == SolveOutcome::Satisfied,
        "{name}"
    );
    let canonical = canonical_report(&report);

    let mut variant = assembly.clone();
    variant.bodies.reverse();
    variant.references.reverse();
    variant.mates.reverse();
    assert_eq!(
        canonical_report(&solve(&variant, options).unwrap()),
        canonical,
        "{name} with reversed records"
    );
    use_equivalent_poses(&mut variant.bodies);
    assert_eq!(
        canonical_report(&solve(&variant, options).unwrap()),
        canonical,
        "{name} with reversed records, opposite quaternion signs and signed zeros"
    );
    print!("{name}\n{canonical}");
    checked
}

fn replay_spin(scale: f64) {
    let fixture = spin_fixture(scale);
    let assembly = fixture.seated_assembly();
    let mut reversed = assembly.clone();
    reversed.bodies.reverse();
    reversed.references.reverse();
    reversed.mates.reverse();
    let mut equivalent = reversed.clone();
    use_equivalent_poses(&mut equivalent.bodies);

    for (name, steps) in [
        ("spin-quarter-turn", &fixture.quarter_turn),
        ("spin-wrap", &fixture.wrap),
    ] {
        let canonical = spin_sequence(&assembly, fixture.spec, steps);
        assert_eq!(
            spin_sequence(&reversed, fixture.spec, steps),
            canonical,
            "{name} with reversed records"
        );
        assert_eq!(
            spin_sequence(&equivalent, fixture.spec, steps),
            canonical,
            "{name} with reversed records, opposite quaternion signs and signed zeros"
        );
        print!("{name}\n{canonical}");
    }
}

fn spin_sequence(assembly: &MixedAssembly, spec: ShaftSpinSpec, steps: &[SpinStep]) -> String {
    let mut session = ShaftSpinSession::new(assembly, spec).unwrap();
    let mut output = String::from("seated\noutcome initialized\n");
    let seated = session.report();
    assert_eq!(seated.target, None);
    assert_eq!(seated.angular_error, None);
    assert_eq!(seated.freedom.rank, 5);
    write_spin_report(&mut output, assembly, seated);

    for step in steps {
        let previous = session.report().clone();
        match step {
            SpinStep::Drive {
                name,
                target,
                max_iterations,
                rejection,
                ..
            } => {
                writeln!(output, "{name}\ndrive {}", canonical_float(Some(*target))).unwrap();
                let mut options = SolveOptions::default();
                if let Some(budget) = max_iterations {
                    options.max_iterations = *budget;
                }
                let outcome = match session.drive_to(*target, options) {
                    Ok(report) => {
                        assert!(rejection.is_none(), "{name}");
                        assert_eq!(report.target, Some(*target), "{name}");
                        assert!(report.angular_error.unwrap().abs() <= assembly.tolerances.angular);
                        assert_eq!(report.freedom.rank, 6, "{name}");
                        "accepted"
                    }
                    Err(ShaftSpinError::Rejected(reason)) => {
                        assert_eq!(Some(reason), rejection.map(Into::into), "{name}");
                        assert_eq!(session.report(), &previous, "{name}");
                        match reason {
                            ShaftSpinRejection::BranchAmbiguity => "branch-ambiguity",
                            ShaftSpinRejection::IterationLimit => "iteration-limit",
                            ShaftSpinRejection::Stalled => "stalled",
                        }
                    }
                    Err(error) => panic!("{name}: {error}"),
                };
                writeln!(output, "outcome {outcome}").unwrap();
            }
            SpinStep::Release { name } => {
                let report = session.release();
                assert_eq!(report.placements, previous.placements, "{name}");
                assert_eq!(report.phase, previous.phase, "{name}");
                assert_eq!(report.target, None, "{name}");
                assert_eq!(report.angular_error, None, "{name}");
                assert_eq!(report.freedom.rank, 5, "{name}");
                writeln!(output, "{name}\noutcome released").unwrap();
            }
        }
        write_spin_report(&mut output, assembly, session.report());
    }
    output
}

fn write_spin_report(output: &mut String, assembly: &MixedAssembly, report: &ShaftSpinReport) {
    let checked = check_mixed(assembly, &report.placements).unwrap();
    assert!(checked.is_satisfied(), "{checked:?}");
    // Encode the accepted phase, active target and signed angular error.
    writeln!(
        output,
        "spin {} {} {}",
        canonical_float(Some(report.phase)),
        canonical_float(report.target),
        canonical_float(report.angular_error)
    )
    .unwrap();
    write_report_records(
        output,
        &report.placements,
        &report.mates,
        Some(&report.freedom),
    );
}

fn use_equivalent_poses(bodies: &mut [Body]) {
    for body in bodies {
        body.pose.rotation = body.pose.rotation.map(|component| -component);
        body.pose.translation = body
            .pose
            .translation
            .map(|component| if component == 0.0 { -0.0 } else { component });
    }
}

// Each line encodes one report record. Floating-point values keep their bits
// except for signed zeros and the quaternion sign chosen by Pose::canonical_bytes.
fn canonical_report(report: &SolveReport) -> String {
    let mut output = String::new();
    let outcome = match report.outcome {
        SolveOutcome::Satisfied => "satisfied",
        SolveOutcome::Conflict(_) => "conflict",
        SolveOutcome::Inconclusive(InconclusiveReason::IterationLimit) => "iteration-limit",
        SolveOutcome::Inconclusive(InconclusiveReason::Stalled) => "stalled",
    };
    writeln!(output, "outcome {outcome}").unwrap();
    if let SolveOutcome::Conflict([first, second]) = report.outcome {
        writeln!(output, "conflict {first} {second}").unwrap();
    }
    for (duplicate, original) in &report.redundant_mates {
        writeln!(output, "redundant {duplicate} {original}").unwrap();
    }
    write_report_records(
        &mut output,
        &report.placements,
        &report.mates,
        report.freedom.as_ref(),
    );
    output
}

fn write_report_records(
    output: &mut String,
    placements: &Placements,
    mates: &[MateReport],
    freedom: Option<&FreedomReport>,
) {
    for (body, pose) in placements {
        write!(output, "placement {body} ").unwrap();
        for byte in pose.canonical_bytes().unwrap() {
            write!(output, "{byte:02x}").unwrap();
        }
        output.push('\n');
    }
    // Preserve report order so a change in diagnostic order changes the digest.
    assert!(
        mates.windows(2).all(|pair| pair[0].mate < pair[1].mate),
        "mate reports must be in ascending ID order"
    );
    for mate in mates {
        writeln!(
            output,
            "mate {} {} {} {} {} {} {} {}",
            mate.mate,
            mate.reference_a,
            mate.reference_b,
            mate.body_a,
            mate.body_b,
            canonical_float(mate.linear_deviation),
            canonical_float(mate.angular_deviation),
            mate.satisfied,
        )
        .unwrap();
    }
    if let Some(freedom) = freedom {
        writeln!(output, "freedom {} {}", freedom.rank, freedom.mechanism_dof).unwrap();
        for (body, dof) in &freedom.body_dof {
            writeln!(output, "body-freedom {body} {dof}").unwrap();
        }
        for (id, component) in &freedom.floating_components {
            write!(
                output,
                "floating {id} {} {}",
                component.rigid_dof, component.internal_dof
            )
            .unwrap();
            for body in &component.bodies {
                write!(output, " {body}").unwrap();
            }
            output.push('\n');
        }
    }
}

fn canonical_float(value: Option<f64>) -> String {
    match value {
        Some(value) => {
            let value = if value == 0.0 { 0.0 } else { value };
            format!("{:016x}", value.to_bits())
        }
        None => "-".into(),
    }
}

fn replay_attribution(scale: f64) {
    for (edit, expected) in shoulder::shoulder_edits()
        .into_iter()
        .zip([SolveOutcome::Satisfied, SolveOutcome::Conflict([101, 103])])
    {
        let (mut assembly, _) = shoulder_fixture();
        assembly
            .mates
            .push(assur::Mate::SignedPointPlaneDistance(edit));
        scale_mixed_assembly_lengths(&mut assembly, scale);
        let options = SolveOptions::default();
        let report = solve_mixed(&assembly, options).unwrap();
        assert_eq!(report.outcome, expected);
        if expected == SolveOutcome::Satisfied {
            assert_eq!(report.redundant_mates, [(102, 101)].into());
            assert!(
                check_mixed(&assembly, &report.placements)
                    .unwrap()
                    .is_satisfied()
            );
        }
        let canonical = canonical_report(&report);
        assembly.bodies.reverse();
        assembly.references.reverse();
        assembly.mates.reverse();
        use_equivalent_poses(&mut assembly.bodies);
        assert_eq!(
            canonical_report(&solve_mixed(&assembly, options).unwrap()),
            canonical
        );
        print!(
            "shoulder-edit {}
{canonical}",
            edit.id
        );
    }
}
