use super::slider_crank_fixture::{SliderCrankFixture, slider_crank_fixture};
use super::{dot, length_scale};
use crate::concentric::{eliminate_jacobian, jacobian_scale, numerical_rank};
use crate::geometry::{TANGENT_DIMENSION, Tangent, apply_increment, norm, subtract};
use crate::{
    AxisReference, BodyId, FrameReference, InconclusiveReason, Mate, MixedAssembly, Placements,
    Pose, PoseError, Reference, ReferenceKind, SliderMate, SolveOptions, SolveOutcome,
    ValidationError, joint, solve_mixed, spin,
};
use std::array::from_fn;
use std::f64::consts::{FRAC_PI_2, PI};

const COLUMNS: usize = 3 * TANGENT_DIMENSION;

#[test]
fn slider_crank_batch_reports_analytic_poses_without_trials() {
    let zero_budget = SolveOptions { max_iterations: 0 };
    for units in [1.0, 1000.0] {
        let fixture = slider_crank_fixture(units);
        let mut assembly = fixture.assembly();
        let authored = solve_mixed(&assembly, zero_budget).unwrap();
        assert_eq!(authored.placements, fixture.analytic_placements(0.0));

        for angle in [0.0, -FRAC_PI_2, FRAC_PI_2, PI] {
            let placements = fixture.analytic_placements(angle);
            for body in &mut assembly.bodies {
                body.pose = placements[&body.id];
            }
            let report = solve_mixed(&assembly, zero_budget).unwrap();
            assert_eq!(report.outcome, SolveOutcome::Satisfied);
            assert_eq!(report.placements, placements);
            assert!(report.redundant_mates.is_empty());
            assert_eq!(
                report
                    .mates
                    .iter()
                    .map(|report| (
                        report.mate,
                        report.reference_a,
                        report.reference_b,
                        report.body_a,
                        report.body_b
                    ))
                    .collect::<Vec<_>>(),
                [
                    (200, 11, 21, 10, 20),
                    (201, 22, 31, 20, 30),
                    (202, 32, 41, 30, 40),
                    (203, 12, 42, 10, 40),
                ],
            );
            for mate in &report.mates {
                assert!(mate.satisfied);
                assert!(mate.linear_deviation.unwrap() <= fixture.tolerances.linear);
                assert!(mate.angular_deviation.unwrap() <= fixture.tolerances.angular);
            }
            let freedom = report.freedom.as_ref().unwrap();
            assert_eq!(freedom.rank, 17);
            assert_eq!(freedom.mechanism_dof, 1);
            assert!(freedom.floating_components.is_empty());
            assert_eq!(freedom.body_dof[&10], 0);
            if angle.abs() == FRAC_PI_2 {
                for id in [20, 30, 40] {
                    assert_eq!(freedom.body_dof[&id], 1);
                }
            }
            assembly.bodies.reverse();
            assembly.references.reverse();
            assembly.mates.reverse();
            assert_eq!(solve_mixed(&assembly, zero_budget).unwrap(), report);
        }
    }
}

#[test]
fn slider_crank_batch_solves_small_perturbations() {
    for units in [1.0, 1000.0] {
        let fixture = slider_crank_fixture(units);
        let mut assembly = fixture.assembly();
        let analytic = fixture.analytic_placements(FRAC_PI_2);
        for body in &mut assembly.bodies {
            body.pose = analytic[&body.id];
            if !body.grounded {
                body.pose =
                    apply_increment(body.pose, [1e-3, -2e-3, 5e-4, -2e-3, 1e-3, 1e-3], units)
                        .unwrap();
            }
        }

        let initial = solve_mixed(&assembly, SolveOptions { max_iterations: 0 }).unwrap();
        assert_eq!(
            initial.outcome,
            SolveOutcome::Inconclusive(InconclusiveReason::IterationLimit)
        );
        let report = solve_mixed(&assembly, SolveOptions::default()).unwrap();
        assert_eq!(report.outcome, SolveOutcome::Satisfied);
        assert_eq!(report.placements[&10], assembly.bodies[0].pose);
        assert_ne!(report.placements, initial.placements);
        assert!(
            report
                .placements
                .values()
                .all(|pose| pose.validate().is_ok())
        );
        for mate in &report.mates {
            assert!(mate.satisfied);
            assert!(mate.linear_deviation.unwrap() <= fixture.tolerances.linear);
            assert!(mate.angular_deviation.unwrap() <= fixture.tolerances.angular);
        }

        // The fit is unactuated, so compare to the oracle at the resulting phase.
        let [w, _, _, z] = report.placements[&20].rotation;
        let expected = fixture.analytic_placements(2.0 * libm::atan2(z, w));
        for (body, pose) in &report.placements {
            assert!(norm(subtract(pose.translation, expected[body].translation)) <= 1e-7 * units);
            let expected_rotation = expected[body].rotation;
            let sign = dot(&pose.rotation, &expected_rotation).signum();
            let chord = pose
                .rotation
                .into_iter()
                .zip(expected_rotation)
                .map(|(component, expected)| (sign * component - expected).powi(2))
                .sum::<f64>()
                .sqrt();
            assert!(4.0 * libm::asin(0.5 * chord) <= 1e-7);
        }
    }
}

#[test]
fn slider_crank_batch_measures_revolute_axial_gap_and_slider_twist() {
    let fixture = slider_crank_fixture(1.0);
    let mut assembly = fixture.assembly();
    assembly.bodies[2].pose.translation[2] += 1e-3;
    assembly.bodies[3].pose.rotation = [libm::cos(0.005), libm::sin(0.005), 0.0, 0.0];
    let report = solve_mixed(&assembly, SolveOptions { max_iterations: 0 }).unwrap();

    for mate in &report.mates[1..3] {
        assert!(!mate.satisfied);
        assert!((mate.linear_deviation.unwrap() - 1e-3).abs() <= 1e-14);
        let angle = if mate.mate == 202 { 0.01 } else { 0.0 };
        assert!((mate.angular_deviation.unwrap() - angle).abs() <= 1e-14);
    }
    let slider = &report.mates[3];
    assert!(!slider.satisfied);
    assert_eq!(slider.linear_deviation, Some(0.0));
    assert!((slider.angular_deviation.unwrap() - 0.01).abs() <= 1e-14);
}

#[test]
fn slider_crank_batch_validates_joint_records() {
    let fixture = slider_crank_fixture(1.0);
    let assembly = fixture.assembly();
    let verify = |assembly: &MixedAssembly, error| {
        assert_eq!(assembly.validate(), Err(error));
        assert_eq!(solve_mixed(assembly, SolveOptions::default()), Err(error));
    };

    let mut edited = assembly.clone();
    edited.references.retain(|reference| reference.id() != 21);
    verify(
        &edited,
        ValidationError::MissingReference {
            mate: 200,
            reference: 21,
        },
    );
    let mut edited = assembly.clone();
    edited.references[1] = Reference::Frame(FrameReference {
        id: 21,
        ..fixture.slider.a
    });
    verify(
        &edited,
        ValidationError::WrongReferenceKind {
            mate: 200,
            reference: 21,
            expected: ReferenceKind::Axis,
            actual: ReferenceKind::Frame,
        },
    );
    let mut edited = assembly.clone();
    edited.mates[3] = Mate::Slider(SliderMate {
        reference_a: 11,
        reference_b: 42,
        id: 203,
    });
    verify(
        &edited,
        ValidationError::WrongReferenceKind {
            mate: 203,
            reference: 11,
            expected: ReferenceKind::Frame,
            actual: ReferenceKind::Axis,
        },
    );
    let mut edited = assembly.clone();
    edited.mates[3] = Mate::Slider(SliderMate {
        reference_a: 12,
        reference_b: 42,
        id: 200,
    });
    verify(&edited, ValidationError::DuplicateMate { mate: 200 });

    let frame_index = assembly
        .references
        .iter()
        .position(|reference| reference.id() == 12)
        .unwrap();
    for (frame, expected) in [
        (
            FrameReference {
                id: 11,
                ..fixture.slider.a
            },
            ValidationError::DuplicateReference { reference: 11 },
        ),
        (
            FrameReference {
                body: 99,
                ..fixture.slider.a
            },
            ValidationError::MissingBody {
                reference: 12,
                body: 99,
            },
        ),
        (
            FrameReference {
                origin: [f64::INFINITY, 0.0, 0.0],
                ..fixture.slider.a
            },
            ValidationError::NonFiniteFrameOrigin { reference: 12 },
        ),
        (
            FrameReference {
                rotation: [f64::NAN, 0.0, 0.0, 0.0],
                ..fixture.slider.a
            },
            ValidationError::InvalidFrameRotation {
                reference: 12,
                error: PoseError::NonFiniteRotation,
            },
        ),
        (
            FrameReference {
                rotation: [2.0, 0.0, 0.0, 0.0],
                ..fixture.slider.a
            },
            ValidationError::InvalidFrameRotation {
                reference: 12,
                error: PoseError::NonUnitRotation,
            },
        ),
    ] {
        let mut edited = assembly.clone();
        edited.references[frame_index] = Reference::Frame(frame);
        verify(&edited, expected);
    }

    let mut edited = assembly;
    edited.references[0] = Reference::Axis(AxisReference {
        direction: [0.0; 3],
        ..fixture.revolutes[0].a
    });
    verify(
        &edited,
        ValidationError::ZeroAxisDirection { reference: 11 },
    );
}

#[test]
fn slider_crank_joint_jacobians_at_both_tilted_endpoints() {
    for units_per_metre in [1.0, 1000.0] {
        let length = 3.0 * units_per_metre;
        let scale = |point: [f64; 3]| point.map(|value| value * units_per_metre);
        let tilt = |angles: [f64; 3]| {
            let [x, y, z] = angles;
            apply_increment(Pose::IDENTITY, [0.0, 0.0, 0.0, x, y, z], length)
                .unwrap()
                .rotation
        };
        let poses = [
            Pose {
                rotation: tilt([0.3, -0.2, 0.1]),
                translation: scale([2.0, -0.5, 1.0]),
            },
            Pose {
                rotation: tilt([-0.2, 0.4, 0.3]),
                translation: scale([-0.5, 1.5, 4.0]),
            },
        ];
        let axis_a = AxisReference {
            id: 11,
            body: 10,
            origin: scale([1.0, 0.5, -0.25]),
            direction: [1.0, -2.0, 3.0],
        };
        let axis_b = AxisReference {
            id: 21,
            body: 20,
            origin: scale([-0.5, 0.75, 1.0]),
            direction: [-2.0, 1.0, 3.0],
        };
        let frame_a = FrameReference {
            id: axis_a.id,
            body: axis_a.body,
            origin: axis_a.origin,
            rotation: tilt([0.1, 0.5, -0.4]),
        };
        let frame_b = FrameReference {
            id: axis_b.id,
            body: axis_b.body,
            origin: axis_b.origin,
            rotation: tilt([-0.4, -0.15, 0.2]),
        };
        check_endpoint_differences("revolute", units_per_metre, poses, length, |[a, b]| {
            joint::revolute((&axis_a, a), (&axis_b, b), length).unwrap()
        });
        check_endpoint_differences("slider", units_per_metre, poses, length, |[a, b]| {
            joint::slider((&frame_a, a), (&frame_b, b), length).unwrap()
        });
        let [ground, moving] = poses;
        let coordinate =
            |pose| joint::slider_coordinate((frame_a, ground), (frame_b, pose), length).unwrap();
        let (_, row) = coordinate(moving);
        let step = 1e-5;
        for (column, entry) in row.into_iter().enumerate() {
            let scaled_position = |change| {
                let mut increment = [0.0; TANGENT_DIMENSION];
                increment[column] = change;
                let pose = apply_increment(moving, increment, length).unwrap();
                coordinate(pose).0 / length
            };
            let numerical = (scaled_position(step) - scaled_position(-step)) / (2.0 * step);
            assert!(
                (entry - numerical).abs() <= 1e-9,
                "slider drive column {column}"
            );
        }
    }
}

fn check_endpoint_differences<const N: usize>(
    kind: &str,
    units_per_metre: f64,
    poses: [Pose; 2],
    length: f64,
    evaluate: impl Fn([Pose; 2]) -> joint::Evaluation<N>,
) {
    const STEP: f64 = 1e-5;
    const MAX_ERROR: f64 = 1e-9;
    let evaluation = evaluate(poses);
    assert!(evaluation.linear_deviation > 0.0);
    assert!(evaluation.angular_deviation > 0.0);
    let mut max_error: f64 = 0.0;
    for (endpoint, block) in evaluation.jacobians.iter().enumerate() {
        for column in 0..TANGENT_DIMENSION {
            let residual_at = |step| {
                let mut increment = [0.0; TANGENT_DIMENSION];
                increment[column] = step;
                let mut perturbed = poses;
                perturbed[endpoint] = apply_increment(poses[endpoint], increment, length).unwrap();
                evaluate(perturbed).residual
            };
            let plus = residual_at(STEP);
            let minus = residual_at(-STEP);
            for (row, entries) in block.iter().enumerate() {
                let numerical = (plus[row] - minus[row]) / (2.0 * STEP);
                let error = (numerical - entries[column]).abs();
                assert!(
                    error <= MAX_ERROR,
                    "{kind}, {units_per_metre} units per metre, endpoint {endpoint}, row {row}, column {column}: analytic {}, numerical {numerical}",
                    entries[column],
                );
                max_error = max_error.max(error);
            }
        }
    }
    eprintln!("{kind}, {units_per_metre} units per metre: max error {max_error:.6e}");
}

#[test]
fn slider_crank_rank_and_authority_on_both_sides_of_each_fold() {
    for units in [1.0, 1000.0] {
        let fixture = slider_crank_fixture(units);
        let probe = Probe::new(&fixture);
        assert_eq!(probe.length, 3.0 * units);
        assert_eq!(
            fixture.analytic_placements(0.0),
            super::initial_placements(&fixture.bodies)
        );
        for (angle, expected_x) in [
            (-FRAC_PI_2, libm::sqrt(3.0)),
            (FRAC_PI_2, libm::sqrt(3.0)),
            (0.0, 3.0),
            (PI, 1.0),
        ] {
            let folded = angle == 0.0 || angle == PI;
            let sample = probe.measure(angle, folded);
            assert!((sample.position / units - expected_x).abs() <= 1e-14);
        }
        for fold in [0.0, PI] {
            let folded = probe.measure(fold, true);
            for side in [-1.0, 1.0] {
                let mut prior = f64::INFINITY;
                for offset in [1e-1, 1e-2, 1e-3, 1e-4, 0.5 * fixture.tolerances.angular] {
                    let sample = probe.measure(fold + side * offset, false);
                    let expected_sign = if fold == 0.0 { -side } else { side };
                    assert_eq!(sample.authority.signum(), expected_sign);
                    assert!(sample.authority.abs() < prior);
                    prior = sample.authority.abs();
                    let gap = (sample.position - folded.position).abs();
                    if offset == 1e-4 {
                        assert!(0.0 < gap && gap < fixture.tolerances.linear);
                    }
                    if offset < fixture.tolerances.angular {
                        assert!(gap < fixture.tolerances.linear);
                        let at_fold = fixture.analytic_placements(fold);
                        for (body, pose) in fixture.analytic_placements(fold + side * offset) {
                            let reference = at_fold[&body];
                            assert!(
                                norm(subtract(pose.translation, reference.translation))
                                    <= fixture.tolerances.linear
                            );
                            let quaternion_dot = dot(&pose.rotation, &reference.rotation);
                            let sign = quaternion_dot.signum();
                            let chord = (0..4)
                                .map(|i| (sign * pose.rotation[i] - reference.rotation[i]).powi(2))
                                .sum::<f64>()
                                .sqrt();
                            assert!(4.0 * libm::asin(0.5 * chord) <= fixture.tolerances.angular);
                        }
                    }
                    eprintln!(
                        "{units} units per metre, fold {fold:.6}, offset {:+.2e}, normalized gap {:.6e}",
                        side * offset,
                        gap / probe.length
                    );
                }
            }
        }
    }
}

struct Probe<'a> {
    fixture: &'a SliderCrankFixture,
    length: f64,
    free: [BodyId; 3],
}

struct Sample {
    position: f64,
    authority: f64,
}

impl<'a> Probe<'a> {
    fn new(fixture: &'a SliderCrankFixture) -> Self {
        let free = fixture
            .bodies
            .iter()
            .filter(|body| !body.grounded)
            .map(|body| body.id)
            .collect::<Vec<_>>()
            .try_into()
            .unwrap();
        let assembly = fixture.assembly();
        let length = length_scale(
            &fixture.bodies,
            assembly.references,
            assembly.mates,
            fixture.tolerances.linear,
        );
        Self {
            fixture,
            length,
            free,
        }
    }

    fn measure(&self, angle: f64, folded: bool) -> Sample {
        let fixture = self.fixture;
        let placements = fixture.analytic_placements(angle);
        assert!(placements.values().all(|pose| pose.validate().is_ok()));
        assert_eq!(placements[&fixture.slider.a.body], Pose::IDENTITY);
        let hard = self.hard_jacobian(&placements);
        let crank_mate = &fixture.revolutes[0];
        let crank_geometry = spin::Geometry::new(
            placements[&crank_mate.a.body],
            crank_mate.a.direction,
            fixture.ground_direction,
            fixture.crank_direction,
        )
        .unwrap();
        let crank = crank_geometry
            .evaluate(placements[&crank_mate.b.body])
            .unwrap();
        let mut crank_row = vec![0.0; COLUMNS];
        self.add_endpoint(&mut crank_row, crank_mate.b.body, &crank.jacobian);
        let slider_mate = &fixture.slider;
        let pose_a = placements[&slider_mate.a.body];
        let pose_b = placements[&slider_mate.b.body];
        let (position, slider) = joint::slider_coordinate(
            (slider_mate.a, pose_a),
            (slider_mate.b, pose_b),
            self.length,
        )
        .unwrap();
        let mut slider_row = vec![0.0; COLUMNS];
        self.add_endpoint(&mut slider_row, slider_mate.b.body, &slider);

        let hard_probe = eliminate(&hard);
        assert_eq!(hard_probe.rank, 17);
        if !folded {
            for body in 0..self.free.len() {
                assert_eq!(numerical_rank(&hard, jacobian_scale(&hard), Some(body)), 12);
            }
        }
        let mut augmented = hard.clone();
        augmented.push(crank_row.clone());
        let crank_probe = eliminate(&augmented);
        assert_eq!(crank_probe.rank, 18);
        *augmented.last_mut().unwrap() = slider_row.clone();
        let slider_probe = eliminate(&augmented);
        assert_eq!(slider_probe.rank, if folded { 17 } else { 18 });

        let mut null = hard_probe.null_direction();
        assert!(hard.iter().all(|row| dot(row, &null).abs() <= 1e-14));
        if dot(&crank_row, &null) < 0.0 {
            null = null.map(|value| -value);
        }
        let crank_authority = dot(&crank_row, &null);
        assert!(crank_authority > 0.0);
        let authority = dot(&slider_row, &null);
        let (radius, rod) = fixture.lengths();
        let (sine, cosine) = (libm::sin(angle), libm::cos(angle));
        let pin_y = radius * sine;
        let rod_x = libm::sqrt(rod * rod - pin_y * pin_y);
        let oracle_derivative = -pin_y * (1.0 + radius * cosine / rod_x);
        assert!((authority / crank_authority - oracle_derivative / self.length).abs() <= 1e-14);
        if folded {
            assert_eq!(authority, 0.0);
        }
        let hard_last = hard_probe.pivots[16];
        let crank_last = crank_probe.pivots[17];
        let slider_last = slider_probe.pivots[17];
        eprintln!(
            "L={:.0}, angle {angle:+.10}, pivots hard/crank/slider {hard_last:.6e}/{crank_last:.6e}/{slider_last:.6e}, slider authority {authority:+.6e}",
            self.length,
        );
        Sample {
            position,
            authority,
        }
    }

    fn hard_jacobian(&self, poses: &Placements) -> Vec<Vec<f64>> {
        let fixture = self.fixture;
        assert!(fixture.revolutes.each_ref().map(|mate| mate.id).is_sorted());
        assert!(fixture.revolutes[2].id < fixture.slider.id);
        let mut hard = Vec::new();
        for mate in &fixture.revolutes {
            let a = (&mate.a, poses[&mate.a.body]);
            let b = (&mate.b, poses[&mate.b.body]);
            let evaluation = joint::revolute(a, b, self.length).unwrap();
            hard.extend(self.hard_rows(evaluation, [mate.a.body, mate.b.body]));
        }
        let mate = &fixture.slider;
        let a = (&mate.a, poses[&mate.a.body]);
        let b = (&mate.b, poses[&mate.b.body]);
        let evaluation = joint::slider(a, b, self.length).unwrap();
        hard.extend(self.hard_rows(evaluation, [mate.a.body, mate.b.body]));
        hard
    }

    fn hard_rows<const N: usize>(
        &self,
        evaluation: joint::Evaluation<N>,
        bodies: [BodyId; 2],
    ) -> [Vec<f64>; N] {
        assert!(evaluation.linear_deviation <= self.fixture.tolerances.linear);
        assert!(evaluation.angular_deviation <= self.fixture.tolerances.angular);
        from_fn(|row| {
            let mut assembled = vec![0.0; COLUMNS];
            for (body, jacobian) in bodies.into_iter().zip(&evaluation.jacobians) {
                self.add_endpoint(&mut assembled, body, &jacobian[row]);
            }
            assembled
        })
    }

    fn add_endpoint(&self, row: &mut [f64], body: BodyId, block: &Tangent) {
        if let Ok(index) = self.free.binary_search(&body) {
            let start = index * TANGENT_DIMENSION;
            for (column, entry) in row[start..start + TANGENT_DIMENSION].iter_mut().zip(block) {
                *column += entry;
            }
        }
    }
}

struct Elimination {
    matrix: Vec<Vec<f64>>,
    columns: [usize; COLUMNS],
    pivots: [f64; COLUMNS],
    rank: usize,
}

impl Elimination {
    fn null_direction(&self) -> [f64; COLUMNS] {
        assert_eq!(self.rank, COLUMNS - 1);
        let mut permuted = [0.0; COLUMNS];
        permuted[COLUMNS - 1] = 1.0;
        for i in (0..self.rank).rev() {
            let row = &self.matrix[i];
            permuted[i] = -dot(&row[i + 1..], &permuted[i + 1..]) / row[i];
        }
        let length = dot(&permuted, &permuted).sqrt();
        let mut null = [0.0; COLUMNS];
        for (value, column) in permuted.into_iter().zip(self.columns) {
            null[column] = value / length;
        }
        null
    }
}

fn eliminate(jacobian: &[Vec<f64>]) -> Elimination {
    let scale = jacobian_scale(jacobian);
    let mut matrix = jacobian
        .iter()
        .map(|row| row.iter().map(|value| value / scale).collect())
        .collect::<Vec<_>>();
    let mut columns = from_fn(|column| column);
    let mut pivots = [0.0; COLUMNS];
    let rank = eliminate_jacobian(&mut matrix, |diagonal, column, magnitude| {
        if let Some(column) = column {
            columns.swap(diagonal, column);
        }
        pivots[diagonal] = magnitude;
    });
    assert_eq!(rank, numerical_rank(jacobian, scale, None));
    Elimination {
        matrix,
        columns,
        pivots,
        rank,
    }
}
