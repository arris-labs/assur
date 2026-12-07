use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};
use std::fmt::Write as _;

use assur::{
    Assembly, Body, ConcentricMate, FreedomReport, InconclusiveReason, Mate, MateId, MateReport,
    MixedAssembly, Placements, Reference, RevoluteChainBound, RevoluteChainError,
    RevoluteChainLimits, RevoluteChainReport, RevoluteChainRequest, RevoluteChainSession,
    RevoluteChainStop, RevoluteChainTravel, ShaftSpinError, ShaftSpinRejection, ShaftSpinReport,
    ShaftSpinSession, ShaftSpinSpec, SliderCrankCoordinate, SliderCrankError, SliderCrankRejection,
    SliderCrankReport, SliderCrankSession, SliderCrankSpec, SolveOptions, SolveOutcome,
    SolveReport, evaluate_revolute_chain, solve, solve_mixed,
};
use assur_check::{CheckReport, MixedCheckReport, check, check_mixed};

#[allow(dead_code)]
#[path = "../../../tests/fixtures/spin.rs"]
mod spin;

#[path = "../../../tests/fixtures/disconnected.rs"]
mod disconnected;

#[path = "../../../tests/fixtures/point_coincidence.rs"]
mod point_coincidence;

#[path = "../../../tests/fixtures/slider_crank.rs"]
mod slider_crank;

#[allow(dead_code)]
#[path = "../tests/support/arm_capture.rs"]
mod arm_capture;

use shoulder::concentric::{self, concentric_fixture, scale_assembly_lengths};
use shoulder::{scale_mixed_assembly_lengths, scale_pose_lengths, shoulder_fixture};
use slider_crank::{SliderCrankFixture, slider_crank_fixture};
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
    replay_slider_crank(scale);
    replay_revolute_chain(scale);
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
        shaft.pose = scale_pose_lengths(candidate.pose.into(), scale);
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

fn replay_slider_crank(scale: f64) {
    let fixture = slider_crank_fixture(scale);
    let assembly = fixture.assembly();
    let mut reversed = assembly.clone();
    reversed.bodies.reverse();
    reversed.references.reverse();
    reversed.mates.reverse();
    let mut equivalent = reversed.clone();
    use_equivalent_poses(&mut equivalent.bodies);
    for reference in &mut equivalent.references {
        if let Reference::Frame(frame) = reference {
            frame.rotation = frame.rotation.map(|component| -component);
        }
    }

    let canonical = slider_crank_sequence(&fixture, &assembly, scale);
    assert_eq!(
        slider_crank_sequence(&fixture, &reversed, scale),
        canonical,
        "slider-crank with reversed records"
    );
    assert_eq!(
        slider_crank_sequence(&fixture, &equivalent, scale),
        canonical,
        "slider-crank with reversed records, opposite quaternion signs and signed zeros"
    );
    print!("{canonical}");
}

fn slider_crank_sequence(
    fixture: &SliderCrankFixture,
    assembly: &MixedAssembly,
    scale: f64,
) -> String {
    use SliderCrankCoordinate::{CrankAngle, SliderPosition};
    use SliderCrankError::{InvalidTarget, Rejected};
    use SliderCrankRejection::{BranchAmbiguity, IterationLimit, Singularity, Stalled};

    let spec = SliderCrankSpec {
        crank_mate: fixture.revolutes[0].id,
        slider_mate: fixture.slider.id,
        ground_direction: fixture.ground_direction,
        crank_direction: fixture.crank_direction,
    };
    let mut output = String::new();
    let mut sweep = SliderCrankReplay::new(&mut output, assembly, fixture, spec, "crank sweep");
    for target in [PI, -PI] {
        sweep.reject(
            CrankAngle,
            target,
            SolveOptions::default(),
            Rejected(BranchAmbiguity),
        );
    }
    sweep.crank(FRAC_PI_2);
    sweep.reject(
        CrankAngle,
        3.0 * FRAC_PI_4,
        ZERO_BUDGET,
        Rejected(IterationLimit),
    );
    sweep.reject(
        CrankAngle,
        f64::INFINITY,
        SolveOptions::default(),
        InvalidTarget,
    );
    for (target, direction) in [
        (3.0 * FRAC_PI_4, 1.0),
        (PI, 1.0),
        (-3.0 * FRAC_PI_4, 1.0),
        (-PI, -1.0),
        (3.0 * FRAC_PI_4, -1.0),
        (FRAC_PI_2, -1.0),
        (0.0, -1.0),
        (-FRAC_PI_4, -1.0),
    ] {
        let previous = sweep.session.report().crank_phase;
        sweep.crank(target);
        assert!(phase_delta(previous, sweep.session.report().crank_phase) * direction > 0.0);
    }
    sweep.release();

    for (name, fold, seed, inward) in [
        ("retracted", 1.0, 3.0 * FRAC_PI_4, 1.0),
        ("extended", 3.0, FRAC_PI_4, -1.0),
    ] {
        for side in [-1.0, 1.0] {
            let mut approach = SliderCrankReplay::new(
                &mut output,
                assembly,
                fixture,
                spec,
                &format!("slider approach {name} {side:+}"),
            );
            approach.crank(side * seed);
            for gap in [0.05, 0.01] {
                approach.slider((fold + inward * gap) * scale, side);
            }
            for (target, reason) in [
                (fold * scale, Singularity),
                (
                    fold * scale + inward * 0.5 * assembly.tolerances.linear,
                    Singularity,
                ),
                ((fold - inward * 0.05) * scale, Stalled),
            ] {
                approach.reject(
                    SliderPosition,
                    target,
                    SolveOptions::default(),
                    Rejected(reason),
                );
            }
            approach.slider((fold + inward * 0.005) * scale, side);
            approach.release();
        }
    }

    for (name, fold, offset, target) in [
        ("retracted", PI, PI - 0.1, 1.01),
        ("extended", 0.0, 0.1, 2.99),
    ] {
        let departures = [-1.0, 1.0].map(|side| {
            let mut departure = SliderCrankReplay::new(
                &mut output,
                assembly,
                fixture,
                spec,
                &format!("slider departure {name} {side:+}"),
            );
            departure.crank(FRAC_PI_4);
            departure.crank(fold);
            departure.release();
            departure.reject(
                SliderPosition,
                target * scale,
                SolveOptions::default(),
                Rejected(BranchAmbiguity),
            );
            departure.crank(side * offset);
            let departed = departure.session.report().clone();
            departure.slider(target * scale, side);
            departed
        });
        assert_ne!(departures[0].placements, departures[1].placements);
        assert!(
            (departures[0].slider_position - departures[1].slider_position).abs() <= 1e-7 * scale
        );
    }

    write_slider_crank_corruptions(&mut output, fixture, assembly, scale);
    output
}

struct SliderCrankReplay<'a> {
    output: &'a mut String,
    assembly: &'a MixedAssembly,
    fixture: &'a SliderCrankFixture,
    session: SliderCrankSession,
}

impl<'a> SliderCrankReplay<'a> {
    fn new(
        output: &'a mut String,
        assembly: &'a MixedAssembly,
        fixture: &'a SliderCrankFixture,
        spec: SliderCrankSpec,
        name: &str,
    ) -> Self {
        let session = SliderCrankSession::new(assembly, spec).unwrap();
        let mut replay = Self {
            output,
            assembly,
            fixture,
            session,
        };
        assert_eq!(replay.session.report().active_drive, None);
        writeln!(replay.output, "slider-crank {name}\noutcome initialized").unwrap();
        replay.write_report();
        replay
    }

    fn crank(&mut self, target: f64) {
        self.drive(SliderCrankCoordinate::CrankAngle, target);
    }

    fn slider(&mut self, target: f64, side: f64) {
        self.drive(SliderCrankCoordinate::SliderPosition, target);
        assert_eq!(self.session.report().crank_phase.signum(), side);
    }

    fn drive(&mut self, coordinate: SliderCrankCoordinate, target: f64) {
        let options = SolveOptions::default();
        let (report, mate) = match coordinate {
            SliderCrankCoordinate::CrankAngle => {
                (self.session.drive_crank_to(target, options), 200)
            }
            SliderCrankCoordinate::SliderPosition => {
                (self.session.drive_slider_to(target, options), 203)
            }
        };
        let drive = report.unwrap().active_drive.unwrap();
        assert_eq!(
            (drive.coordinate, drive.mate, drive.target),
            (coordinate, mate, target)
        );
        writeln!(self.output, "outcome accepted").unwrap();
        self.write_report();
    }

    fn reject(
        &mut self,
        coordinate: SliderCrankCoordinate,
        target: f64,
        options: SolveOptions,
        expected: SliderCrankError,
    ) {
        let previous = self.session.report().clone();
        let result = match coordinate {
            SliderCrankCoordinate::CrankAngle => self.session.drive_crank_to(target, options),
            SliderCrankCoordinate::SliderPosition => self.session.drive_slider_to(target, options),
        };
        let error = result.unwrap_err();
        assert_eq!(error, expected);
        assert_eq!(self.session.report(), &previous);
        writeln!(
            self.output,
            "request {coordinate:?} {} {}\noutcome {error:?}",
            canonical_float(Some(target)),
            options.max_iterations,
        )
        .unwrap();
        self.write_report();
    }

    fn release(&mut self) {
        let previous = self.session.report().clone();
        let released = self.session.release();
        assert_eq!(released.placements, previous.placements);
        assert_eq!(released.mates, previous.mates);
        assert_eq!(released.crank_phase, previous.crank_phase);
        assert_eq!(released.slider_position, previous.slider_position);
        assert_eq!(released.active_drive, None);
        writeln!(self.output, "outcome released").unwrap();
        self.write_report();
    }

    fn write_report(&mut self) {
        let report = self.session.report();
        let checked = check_mixed(self.assembly, &report.placements).unwrap();
        assert!(checked.is_satisfied(), "{checked:?}");
        for mate in &report.mates {
            assert!(mate.satisfied);
            assert!(mate.linear_deviation.unwrap() <= self.assembly.tolerances.linear);
            assert!(mate.angular_deviation.unwrap() <= self.assembly.tolerances.angular);
        }
        write_slider_crank_check(self.output, &checked);
        write_slider_crank_report(self.output, self.assembly, self.fixture, report);
    }
}

fn write_slider_crank_report(
    output: &mut String,
    assembly: &MixedAssembly,
    fixture: &SliderCrankFixture,
    report: &SliderCrankReport,
) {
    let [w, x, y, z] = report.placements[&20].rotation;
    let phase = libm::atan2(2.0 * (x * y + w * z), w * w + x * x - y * y - z * z);
    let slider = report.placements[&40].translation[0];
    let (crank_radius, _) = fixture.lengths();
    assert!(phase_delta(phase, report.crank_phase).abs() <= 1e-14);
    assert!((report.slider_position - slider).abs() <= 1e-14 * crank_radius);

    writeln!(
        output,
        "slider-crank-state {} {}",
        canonical_float(Some(report.crank_phase)),
        canonical_float(Some(report.slider_position)),
    )
    .unwrap();
    let angle = if let Some(drive) = report.active_drive {
        let (error, tolerance, angle) = match drive.coordinate {
            SliderCrankCoordinate::CrankAngle => (
                phase_delta(drive.target, phase),
                assembly.tolerances.angular,
                drive.target,
            ),
            SliderCrankCoordinate::SliderPosition => {
                (slider - drive.target, assembly.tolerances.linear, phase)
            }
        };
        assert!(drive.error.abs() <= tolerance);
        assert!((drive.error - error).abs() <= 1e-6 * tolerance);
        writeln!(
            output,
            "active-drive {:?} {} {} {}",
            drive.coordinate,
            drive.mate,
            canonical_float(Some(drive.target)),
            canonical_float(Some(drive.error)),
        )
        .unwrap();
        angle
    } else {
        writeln!(output, "active-drive -").unwrap();
        phase
    };
    let expected_slider = fixture.analytic_placements(angle)[&40].translation[0];
    assert!((slider - expected_slider).abs() <= 1e-7 * crank_radius);

    let mobility = usize::from(report.active_drive.is_none());
    assert_eq!(report.freedom.rank, 18 - mobility);
    assert_eq!(report.freedom.mechanism_dof, mobility);
    assert_eq!(report.freedom.body_dof[&10], 0);
    if mobility == 0 || libm::sin(phase).abs() > assembly.tolerances.angular {
        assert_eq!(
            report.freedom.body_dof,
            [(10, 0), (20, mobility), (30, mobility), (40, mobility)].into()
        );
    }
    assert!(report.freedom.floating_components.is_empty());
    write_report_records(
        output,
        &report.placements,
        &report.mates,
        Some(&report.freedom),
    );
}

fn phase_delta(from: f64, to: f64) -> f64 {
    (to - from + PI).rem_euclid(TAU) - PI
}

fn write_slider_crank_corruptions(
    output: &mut String,
    fixture: &SliderCrankFixture,
    assembly: &MixedAssembly,
    scale: f64,
) {
    let extended = fixture.analytic_placements(0.0);
    let mut displaced_rod = extended.clone();
    let gap = 1e-3 * scale;
    displaced_rod.get_mut(&30).unwrap().translation[1] += gap;
    let checked = check_mixed(assembly, &displaced_rod).unwrap();
    assert!(
        checked
            .mates
            .iter()
            .map(|mate| mate.satisfied)
            .eq([true, false, false, true])
    );
    for mate in &checked.mates[1..3] {
        assert_eq!(mate.linear_deviation, gap);
        assert_eq!(mate.angular_deviation, Some(0.0));
    }
    writeln!(output, "slider-crank displaced rod").unwrap();
    write_slider_crank_check(output, &checked);

    let mut rotated_slider = extended;
    rotated_slider.get_mut(&40).unwrap().rotation = [libm::cos(0.005), 0.0, 0.0, libm::sin(0.005)];
    let checked = check_mixed(assembly, &rotated_slider).unwrap();
    assert!(
        checked
            .mates
            .iter()
            .map(|mate| mate.satisfied)
            .eq([true, true, true, false])
    );
    assert_eq!(checked.mates[3].linear_deviation, 0.0);
    assert!((checked.mates[3].angular_deviation.unwrap() - 0.01).abs() <= 1e-14);
    writeln!(output, "slider-crank rotated slider").unwrap();
    write_slider_crank_check(output, &checked);
}

fn write_slider_crank_check(output: &mut String, checked: &MixedCheckReport) {
    assert!(checked.grounded_violations.is_empty());
    assert!(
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
            .eq([
                (200, 11, 21, 10, 20),
                (201, 22, 31, 20, 30),
                (202, 32, 41, 30, 40),
                (203, 12, 42, 10, 40),
            ])
    );
    for mate in &checked.mates {
        writeln!(
            output,
            "checked {} {} {} {}",
            mate.mate,
            canonical_float(Some(mate.linear_deviation)),
            canonical_float(mate.angular_deviation),
            mate.satisfied,
        )
        .unwrap();
    }
}

fn replay_revolute_chain(scale: f64) {
    use arm_capture::{OperationKind, capture};

    let capture = capture();
    let edit = &capture.operations[6];
    let OperationKind::EditWidthAndEvaluate { mates, .. } = &edit.kind else {
        panic!("expected the captured width edit");
    };
    let mut assembly = capture.assembly(&capture.initial.mates);
    let mut edited = capture.assembly(mates);
    for assembly in [&mut assembly, &mut edited] {
        scale_mixed_assembly_lengths(assembly, scale);
    }

    let canonical = revolute_chain_sequence(&capture, &assembly, &edited, scale);
    for assembly in [&mut assembly, &mut edited] {
        assembly.bodies.reverse();
        assembly.references.reverse();
        assembly.mates.reverse();
    }
    assert_eq!(
        revolute_chain_sequence(&capture, &assembly, &edited, scale),
        canonical,
        "revolute chain with reversed records"
    );
    for assembly in [&mut assembly, &mut edited] {
        use_equivalent_poses(&mut assembly.bodies);
    }
    assert_eq!(
        revolute_chain_sequence(&capture, &assembly, &edited, scale),
        canonical,
        "revolute chain with reversed records, opposite quaternion signs and signed zeros"
    );
    print!("{canonical}");
}

fn revolute_chain_sequence(
    capture: &arm_capture::Capture,
    assembly: &MixedAssembly,
    edited_assembly: &MixedAssembly,
    scale: f64,
) -> String {
    use RevoluteChainBound::{Lower, Upper};
    use RevoluteChainError::{
        AmbiguousHalfTurn, InvalidTarget, TargetOutOfBounds, UnknownDriveMate,
    };
    use arm_capture::{OperationKind, chain_joints};

    let [lower, upper] = capture.hinge_limits_rad;
    let limits = Some(RevoluteChainLimits { lower, upper });
    let mates = &capture.initial.mates;
    let [hinge, horn] = capture.initial.sample.coordinates_rad;
    let coordinates = [(200, hinge), (201, horn)].into();
    let mut session =
        RevoluteChainSession::new(assembly, &chain_joints(mates, limits), &coordinates).unwrap();
    let mut output = String::from("revolute-chain-bounded\noutcome initialized\n");
    let initial_freedom = session.accepted().freedom.clone();
    write_chain_report(&mut output, assembly, limits, session.accepted());
    assert_chain_capture_poses(session.accepted(), &capture.initial.sample, scale);

    let [previews @ .., release, inward, edit] = &capture.operations;
    // Compare the captured poses only after evaluating each authored request.
    for preview in previews {
        let OperationKind::Preview {
            requested_hinge_rad,
            ..
        } = preview.kind
        else {
            panic!("expected a captured preview");
        };
        let applied = preview.sample.coordinates_rad[0];
        if requested_hinge_rad > upper {
            write_chain_trial(
                &mut output,
                &mut session,
                200,
                requested_hinge_rad,
                Err(TargetOutOfBounds {
                    mate: 200,
                    bound: Upper,
                }),
            );
            write_chain_report(&mut output, assembly, limits, session.accepted());
        }
        write_chain_trial(
            &mut output,
            &mut session,
            200,
            requested_hinge_rad,
            Ok(applied),
        );
        write_chain_report(&mut output, assembly, limits, session.accepted());
        assert_chain_capture_poses(session.accepted(), &preview.sample, scale);
    }

    writeln!(output, "outcome released").unwrap();
    let mut expected = session.accepted().clone();
    expected.active_drive = None;
    expected.freedom = initial_freedom;
    let committed = session.release().clone();
    assert_eq!(committed, expected);
    write_chain_report(&mut output, assembly, limits, &committed);
    assert_chain_capture_poses(&committed, &release.sample, scale);

    let OperationKind::InwardPreview {
        requested_hinge_rad,
        ..
    } = inward.kind
    else {
        panic!("expected the captured inward preview");
    };
    write_chain_trial(
        &mut output,
        &mut session,
        200,
        requested_hinge_rad,
        Ok(requested_hinge_rad),
    );
    write_chain_report(&mut output, assembly, limits, session.accepted());
    assert_chain_capture_poses(session.accepted(), &inward.sample, scale);

    let OperationKind::EditWidthAndEvaluate { mates, .. } = &edit.kind else {
        panic!("expected the captured width edit");
    };
    let edited = evaluate_revolute_chain(
        edited_assembly,
        &chain_joints(mates, limits),
        &committed.coordinates,
    )
    .unwrap();
    assert_eq!(edited.coordinates, committed.coordinates);
    assert_eq!(edited.stops, committed.stops);
    assert_eq!(edited.active_drive, None);
    writeln!(output, "outcome edited").unwrap();
    write_chain_report(&mut output, edited_assembly, limits, &edited);
    assert_chain_capture_poses(&edited, &edit.sample, scale);

    let below = -2.0 * PI / 3.0;
    for (target, outcome) in [
        (lower, Ok(lower)),
        (
            below,
            Err(TargetOutOfBounds {
                mate: 200,
                bound: Lower,
            }),
        ),
        (below, Ok(lower)),
        (-FRAC_PI_4, Ok(-FRAC_PI_4)),
    ] {
        write_chain_trial(&mut output, &mut session, 200, target, outcome);
        write_chain_report(&mut output, assembly, limits, session.accepted());
    }

    let mut session = RevoluteChainSession::new(
        assembly,
        &chain_joints(&capture.initial.mates, None),
        &coordinates,
    )
    .unwrap();
    writeln!(output, "revolute-chain-unbounded\noutcome initialized").unwrap();
    write_chain_report(&mut output, assembly, None, session.accepted());
    let wrap = 7.0 * PI / 8.0;
    for (mate, target, outcome) in [
        (200, PI, Err(AmbiguousHalfTurn { mate: 200 })),
        (200, wrap, Ok(wrap)),
        (200, f64::INFINITY, Err(InvalidTarget { mate: 200 })),
        (299, 0.0, Err(UnknownDriveMate { mate: 299 })),
        (200, -wrap, Ok(-wrap)),
        (200, wrap, Ok(wrap)),
    ] {
        let prior = session.accepted().coordinates[&200];
        write_chain_trial(&mut output, &mut session, mate, target, outcome);
        let accepted = session.accepted();
        if outcome.is_ok() {
            let delta = accepted.active_drive.unwrap().delta;
            assert!((delta - phase_delta(prior, target)).abs() <= assembly.tolerances.angular);
        }
        write_chain_report(&mut output, assembly, None, accepted);
    }
    output
}

fn write_chain_trial(
    output: &mut String,
    session: &mut RevoluteChainSession,
    mate: MateId,
    target: f64,
    expected: Result<f64, RevoluteChainError>,
) {
    let clamp = expected.is_ok_and(|applied| applied != target);
    let previous = session.accepted().clone();
    writeln!(
        output,
        "drive {mate} {} {clamp}",
        canonical_float(Some(target))
    )
    .unwrap();
    let result = session.drive(RevoluteChainRequest {
        mate,
        target,
        clamp,
    });
    match expected {
        Ok(applied) => {
            let report = result.unwrap();
            let drive = report.active_drive.unwrap();
            assert_eq!(
                (drive.mate, drive.requested, drive.applied, drive.clamped),
                (mate, target, applied, clamp)
            );
            let mut coordinates = previous.coordinates;
            coordinates.insert(mate, applied);
            assert_eq!(report.coordinates, coordinates);
            writeln!(output, "outcome accepted").unwrap();
        }
        Err(expected) => {
            let error = result.unwrap_err();
            assert_eq!(error, expected);
            assert_eq!(session.accepted(), &previous);
            writeln!(output, "outcome rejected {error:?}").unwrap();
        }
    }
}

fn assert_chain_capture_poses(
    report: &RevoluteChainReport,
    oracle: &arm_capture::Sample,
    scale: f64,
) {
    for record in &oracle.poses {
        arm_capture::assert_frame_change(
            record.pose,
            arm_capture::Frame::from_pose(scale_pose_lengths(
                report.placements[&record.body_id],
                1.0 / scale,
            )),
            [0.0; 3],
        );
    }
}

fn write_chain_report(
    output: &mut String,
    assembly: &MixedAssembly,
    limits: Option<RevoluteChainLimits>,
    report: &RevoluteChainReport,
) {
    let checked = check_mixed(assembly, &report.placements).unwrap();
    arm_capture::assert_check_ids(&checked);
    assert!(checked.is_satisfied(), "{checked:?}");
    assert!(
        report
            .mates
            .iter()
            .map(|mate| (
                mate.mate,
                mate.reference_a,
                mate.reference_b,
                mate.body_a,
                mate.body_b,
            ))
            .eq(arm_capture::ENDPOINTS)
    );
    for body in assembly.bodies.iter().filter(|body| body.grounded) {
        assert_eq!(report.placements[&body.id], body.pose);
    }
    assert_eq!(
        report.coordinates.keys().copied().collect::<Vec<_>>(),
        [200, 201]
    );
    assert_eq!(
        report.measured_twists.keys().copied().collect::<Vec<_>>(),
        [200, 201]
    );
    for (mate, &angle) in &report.coordinates {
        let twist = report.measured_twists[mate];
        assert!(phase_delta(angle, twist).abs() <= assembly.tolerances.angular);
        writeln!(
            output,
            "chain-coordinate {mate} {} {}",
            canonical_float(Some(angle)),
            canonical_float(Some(twist)),
        )
        .unwrap();
    }
    if let Some(drive) = report.active_drive {
        assert_eq!((report.freedom.rank, report.freedom.mechanism_dof), (12, 0));
        writeln!(
            output,
            "active-drive {} {} {} {} {}",
            drive.mate,
            canonical_float(Some(drive.requested)),
            canonical_float(Some(drive.applied)),
            drive.clamped,
            canonical_float(Some(drive.delta)),
        )
        .unwrap();
    } else {
        assert_eq!((report.freedom.rank, report.freedom.mechanism_dof), (10, 2));
        writeln!(output, "active-drive -").unwrap();
    }

    let hinge = report.coordinates[&200];
    let expected_stop = limits.and_then(|limits| {
        let (bound, inward) = if hinge == limits.lower {
            (RevoluteChainBound::Lower, RevoluteChainTravel::Increasing)
        } else if hinge == limits.upper {
            (RevoluteChainBound::Upper, RevoluteChainTravel::Decreasing)
        } else {
            return None;
        };
        Some((200, RevoluteChainStop { bound, inward }))
    });
    assert!(
        report
            .stops
            .iter()
            .map(|(&id, &stop)| (id, stop))
            .eq(expected_stop)
    );
    for (mate, stop) in &report.stops {
        writeln!(
            output,
            "chain-stop {mate} {:?} {:?}",
            stop.bound, stop.inward
        )
        .unwrap();
    }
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
