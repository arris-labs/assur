use std::fmt::Write as _;

use assur::{
    Assembly, Body, ConcentricMate, InconclusiveReason, MateId, MixedAssembly, Placements,
    SolveOptions, SolveOutcome, SolveReport, solve, solve_mixed,
};
use assur_check::{CheckReport, MixedCheckReport, check, check_mixed};

#[path = "../../../tests/fixtures/shoulder.rs"]
mod shoulder;

use shoulder::concentric::{concentric_fixture, scale_assembly_lengths};
use shoulder::{scale_mixed_assembly_lengths, scale_pose_lengths, shoulder_fixture};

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
    let verdicts = [100, 101].map(|id| (id, !violated_mates.contains(&id)));
    assert!(
        checked
            .mates
            .iter()
            .map(|mate| (mate.mate, mate.satisfied))
            .eq(verdicts),
        "{name}"
    );
    assert!(
        report
            .mates
            .iter()
            .map(|mate| (mate.mate, mate.satisfied))
            .eq(verdicts),
        "{name}"
    );
    assert_eq!(checked.mates[1].angular_deviation, None, "{name}");
    assert_eq!(report.mates[1].angular_deviation, None, "{name}");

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
        SolveOutcome::Inconclusive(InconclusiveReason::IterationLimit) => "iteration-limit",
        SolveOutcome::Inconclusive(InconclusiveReason::Stalled) => "stalled",
    };
    writeln!(output, "outcome {outcome}").unwrap();
    for (body, pose) in &report.placements {
        write!(output, "placement {body} ").unwrap();
        for byte in pose.canonical_bytes().unwrap() {
            write!(output, "{byte:02x}").unwrap();
        }
        output.push('\n');
    }
    // Preserve report order so a change in diagnostic order changes the digest.
    assert!(
        report
            .mates
            .windows(2)
            .all(|pair| pair[0].mate < pair[1].mate),
        "mate reports must be in ascending ID order"
    );
    for mate in &report.mates {
        writeln!(
            output,
            "mate {} {} {} {} {} {} {} {}",
            mate.mate,
            mate.reference_a,
            mate.reference_b,
            mate.body_a,
            mate.body_b,
            deviation(mate.linear_deviation),
            deviation(mate.angular_deviation),
            mate.satisfied,
        )
        .unwrap();
    }
    if let Some(freedom) = &report.freedom {
        writeln!(output, "freedom {} {}", freedom.rank, freedom.mechanism_dof).unwrap();
        for (body, dof) in &freedom.body_dof {
            writeln!(output, "body-freedom {body} {dof}").unwrap();
        }
    }
    output
}

fn deviation(value: Option<f64>) -> String {
    match value {
        Some(value) => {
            let value = if value == 0.0 { 0.0 } else { value };
            format!("{:016x}", value.to_bits())
        }
        None => "-".into(),
    }
}
