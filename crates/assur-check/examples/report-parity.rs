use std::fmt::Write as _;

use assur::{
    Assembly, ConcentricMate, InconclusiveReason, SolveOptions, SolveOutcome, SolveReport, solve,
};
use assur_check::{CheckReport, check};

#[path = "../../../tests/fixtures/concentric.rs"]
mod support;

use support::{concentric_fixture, scale_assembly_lengths, scale_pose_lengths};

fn main() {
    let units = std::env::args().nth(1);
    let scale = match units.as_deref() {
        Some("metres") => 1.0,
        Some("millimetres") => 1_000.0,
        _ => panic!("expected metres or millimetres"),
    };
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
    let zero_budget = SolveOptions { max_iterations: 0 };
    let iteration_limit = SolveOutcome::Inconclusive(InconclusiveReason::IterationLimit);
    replay("zero-budget", &assembly, zero_budget, iteration_limit);
    assembly.mates.pop();

    for candidate in candidates {
        let shaft = &mut assembly.bodies[1];
        assert_eq!(shaft.id, 20);
        shaft.pose = scale_pose_lengths(candidate.shaft_pose.into(), scale);
        let expected = if candidate.satisfied {
            SolveOutcome::Satisfied
        } else {
            iteration_limit
        };
        let checked = replay(&candidate.name, &assembly, zero_budget, expected);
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
    for body in &mut variant.bodies {
        body.pose.rotation = body.pose.rotation.map(|component| -component);
        body.pose.translation = body
            .pose
            .translation
            .map(|component| if component == 0.0 { -0.0 } else { component });
    }
    assert_eq!(
        canonical_report(&solve(&variant, options).unwrap()),
        canonical,
        "{name} with reversed records, opposite quaternion signs and signed zeros"
    );
    print!("{name}\n{canonical}");
    checked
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
