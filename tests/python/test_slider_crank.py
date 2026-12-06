import json
import math
import unittest
from pathlib import Path

from assur import (
    AxisReference,
    Body,
    FrameReference,
    MixedAssembly,
    Pose,
    PoseError,
    RevoluteMate,
    SliderCrankCoordinate,
    SliderCrankError,
    SliderCrankRejected,
    SliderCrankRejection,
    SliderCrankSession,
    SliderCrankSpec,
    SliderMate,
    SolveOutcome,
    Tolerances,
    ValidationError,
    solve_mixed,
)

from test_spin import angle_difference, mate_measurements, placement_bytes, rotate


FIXTURE = Path(__file__).resolve().parents[1] / "fixtures" / "slider-crank.json"


def scaled(vector, scale):
    return tuple(value * scale for value in vector)


def make_assembly(records, scale):
    bodies = [
        Body(body["id"], Pose(scaled(body["translation"], scale), body["rotation"]), body["grounded"])
        for body in records["bodies"]
    ]
    references = []
    mates = []
    for joint in records["revolutes"]:
        a, b = joint["a"], joint["b"]
        for endpoint in (a, b):
            references.append(AxisReference(
                endpoint["id"], endpoint["body"], scaled(endpoint["origin"], scale),
                endpoint["direction"],
            ))
        mates.append(RevoluteMate(joint["id"], a["id"], b["id"]))
    joint = records["slider"]
    a, b = joint["a"], joint["b"]
    for endpoint in (a, b):
        references.append(FrameReference(
            endpoint["id"], endpoint["body"], scaled(endpoint["origin"], scale),
            endpoint["rotation"],
        ))
    mates.append(SliderMate(joint["id"], a["id"], b["id"]))
    return MixedAssembly(
        bodies[::-1], references[::-1], mates[::-1],
        Tolerances(records["linear_tolerance"] * scale, records["angular_tolerance"]),
    )


def pose_snapshot(report):
    return (
        placement_bytes(report), mate_measurements(report),
        report.crank_phase, report.slider_position,
    )


def snapshot(report):
    drive = report.active_drive
    return (
        pose_snapshot(report), report.freedom.rank, report.freedom.mechanism_dof,
        report.freedom.body_dof, report.freedom.floating_components,
        None if drive is None else (drive.coordinate, drive.mate, drive.target, drive.error),
    )


class SliderCrankTests(unittest.TestCase):
    def setUp(self):
        self.records = json.loads(FIXTURE.read_text(encoding="utf-8"))
        self.spec = SliderCrankSpec(
            self.records["revolutes"][0]["id"], self.records["slider"]["id"],
            self.records["ground_direction"], self.records["crank_direction"],
        )

    def assert_linkage(self, assembly, report, scale, phase, *, driven):
        placements = report.placements
        authored = sorted(assembly.bodies, key=lambda body: body.id)
        ground, crank, rod, slider = (body.id for body in authored)
        self.assertEqual(list(placements), [ground, crank, rod, slider])
        self.assertEqual(placements[ground].translation, authored[0].pose.translation)
        self.assertEqual(placements[ground].rotation, authored[0].pose.rotation)
        for pose in placements.values():
            self.assertAlmostEqual(math.hypot(*pose.rotation), 1.0, delta=1e-12)

        joint_ids = [
            (joint["id"], joint["a"]["id"], joint["b"]["id"],
             joint["a"]["body"], joint["b"]["body"])
            for joint in [*self.records["revolutes"], self.records["slider"]]
        ]
        self.assertEqual(
            [measurement[:5] for measurement in mate_measurements(report)], joint_ids,
        )
        for mate in report.mates:
            self.assertTrue(mate.satisfied)
            self.assertLessEqual(mate.linear_deviation, assembly.tolerances.linear)
            self.assertLessEqual(mate.angular_deviation, assembly.tolerances.angular)

        self.assertEqual(report.freedom.rank, 18 if driven else 17)
        self.assertEqual(report.freedom.mechanism_dof, 0 if driven else 1)
        self.assertEqual(report.freedom.floating_components, {})
        body_dof = report.freedom.body_dof
        self.assertEqual(body_dof[ground], 0)
        if driven or abs(math.sin(phase)) > 1e-7:
            self.assertEqual([body_dof[body] for body in (crank, rod, slider)], [int(not driven)] * 3)

        cos, sin = math.cos(phase), math.sin(phase)
        travel = cos + math.sqrt(4 - sin**2)
        for body, origin, axis in (
            (crank, (0, 0, 0), (cos, sin, 0)),
            (rod, (cos, sin, 0), ((travel - cos) / 2, -sin / 2, 0)),
            (slider, (travel, 0, 0), (1, 0, 0)),
        ):
            pose = placements[body]
            self.assertLessEqual(math.dist(pose.translation, scaled(origin, scale)), 1e-7 * scale)
            self.assertLessEqual(math.dist(rotate(pose, (1, 0, 0)), axis), 1e-7)
            self.assertLessEqual(math.dist(rotate(pose, (0, 0, 1)), (0, 0, 1)), 1e-7)

    def measure_crank(self, report):
        crank = self.records["revolutes"][0]["b"]["body"]
        x, y, _ = rotate(report.placements[crank], self.spec.crank_direction)
        return math.atan2(y, x)

    def assert_session_pose(self, assembly, report, scale, phase):
        drive = report.active_drive
        self.assert_linkage(assembly, report, scale, phase, driven=drive is not None)
        crank = self.measure_crank(report)
        slider = report.placements[self.records["slider"]["b"]["body"]].translation[0]
        self.assertAlmostEqual(angle_difference(report.crank_phase, crank), 0.0, delta=1e-12)
        self.assertAlmostEqual(report.slider_position, slider, delta=1e-12 * scale)
        return crank, slider

    def assert_crank(self, assembly, report, scale, target):
        crank, _ = self.assert_session_pose(assembly, report, scale, target)
        drive = report.active_drive
        self.assertEqual(
            (drive.coordinate, drive.mate, drive.target),
            (SliderCrankCoordinate.CrankAngle, self.spec.crank_mate, target),
        )
        self.assertLessEqual(abs(drive.error), assembly.tolerances.angular)
        self.assertAlmostEqual(drive.error, angle_difference(crank, target), delta=1e-12)

    def assert_slider(self, assembly, report, scale, target, side):
        phase = self.measure_crank(report)
        self.assertGreater(side * phase, 0.0)
        _, position = self.assert_session_pose(assembly, report, scale, phase)
        drive = report.active_drive
        self.assertEqual(
            (drive.coordinate, drive.mate, drive.target),
            (SliderCrankCoordinate.SliderPosition, self.spec.slider_mate, target),
        )
        self.assertLessEqual(abs(drive.error), assembly.tolerances.linear)
        self.assertAlmostEqual(drive.error, position - target, delta=1e-12 * scale)

    def assert_rejection(self, session, reason, request, *args, **kwargs):
        previous = snapshot(session.report())
        with self.assertRaises(SliderCrankRejected) as raised:
            request(*args, **kwargs)
        self.assertEqual(raised.exception.reason, reason)
        self.assertEqual(snapshot(session.report()), previous)

    def assert_release(self, assembly, session, scale, phase):
        before = pose_snapshot(session.report())
        released = session.release()
        self.assertEqual(pose_snapshot(released), before)
        self.assertIsNone(released.active_drive)
        self.assertEqual(snapshot(session.report()), snapshot(released))
        self.assert_session_pose(assembly, released, scale, phase)

    def test_batch_from_authored_and_perturbed_poses(self):
        for scale in (1, 1000):
            with self.subTest(scale=scale):
                assembly = make_assembly(self.records, scale)
                self.assertEqual(
                    [type(mate) for mate in assembly.mates], [SliderMate, *([RevoluteMate] * 3)],
                )
                frames = [ref for ref in assembly.references if isinstance(ref, FrameReference)]
                for frame, endpoint in zip(frames, ("b", "a")):
                    record = self.records["slider"][endpoint]
                    self.assertEqual(
                        (frame.id, frame.body, frame.origin, frame.rotation),
                        (record["id"], record["body"], scaled(record["origin"], scale),
                         tuple(record["rotation"])),
                    )
                batch = solve_mixed(assembly, max_iterations=0)
                self.assertEqual(batch.outcome, SolveOutcome.Satisfied)
                self.assert_linkage(assembly, batch, scale, 0.0, driven=False)

                session = SliderCrankSession(assembly, self.spec)
                regular = session.drive_crank_to(math.pi / 2)
                rod = self.records["revolutes"][1]["b"]["body"]
                bodies = []
                for body in assembly.bodies:
                    pose = regular.placements[body.id]
                    if body.id == rod:
                        x, y, z = pose.translation
                        pose = Pose((x, y + 1e-3 * scale, z), pose.rotation)
                    bodies.append(Body(body.id, pose, body.grounded))
                perturbed = MixedAssembly(
                    bodies, assembly.references, assembly.mates, assembly.tolerances,
                )
                measured = solve_mixed(perturbed, max_iterations=0)
                self.assertEqual(measured.outcome, SolveOutcome.Inconclusive)
                self.assertEqual([mate.mate for mate in measured.mates if not mate.satisfied],
                                 [201, 202])
                solved = solve_mixed(perturbed)
                self.assertEqual(solved.outcome, SolveOutcome.Satisfied)
                self.assert_linkage(assembly, solved, scale, self.measure_crank(solved), driven=False)

    def test_crank_sweep_reversal_and_retained_snapshots(self):
        for scale in (1, 1000):
            assembly = make_assembly(self.records, scale)
            session = SliderCrankSession(assembly, self.spec)
            initial = session.report()
            initial_snapshot = snapshot(initial)
            self.assertIsNone(initial.active_drive)
            self.assert_session_pose(assembly, initial, scale, 0.0)
            for tied in (math.pi, -math.pi):
                self.assert_rejection(
                    session, SliderCrankRejection.BranchAmbiguity, session.drive_crank_to, tied,
                )

            previous_phase = initial.crank_phase
            for quarter_turns, direction in (
                (2, 1), (3, 1), (4, 1), (-3, 1), (-4, -1), (3, -1), (2, -1), (0, -1), (-1, -1),
            ):
                target = quarter_turns * math.pi / 4
                with self.subTest(scale=scale, target=target):
                    report = session.drive_crank_to(target)
                    self.assert_crank(assembly, report, scale, target)
                    self.assertGreater(
                        direction * angle_difference(report.crank_phase, previous_phase), 0.0,
                    )
                    self.assertEqual(snapshot(session.report()), snapshot(report))
                    previous_phase = report.crank_phase
                    if quarter_turns == 2:
                        self.assertAlmostEqual(report.slider_position, math.sqrt(3) * scale,
                                               delta=1e-7 * scale)
                    if abs(quarter_turns) == 4:
                        self.assertAlmostEqual(report.slider_position, scale, delta=1e-7 * scale)
            self.assertEqual(snapshot(initial), initial_snapshot)
            self.assert_release(assembly, session, scale, previous_phase)
            self.assertEqual(report.active_drive.target, -math.pi / 4)

    def test_slider_approaches_both_folds_from_both_sides(self):
        for scale in (1, 1000):
            assembly = make_assembly(self.records, scale)
            for fold, seed, direction in ((1.0, 3 * math.pi / 4, 1), (3.0, math.pi / 4, -1)):
                for side in (-1, 1):
                    with self.subTest(scale=scale, fold=fold, side=side):
                        session = SliderCrankSession(assembly, self.spec)
                        crank = session.drive_crank_to(side * seed)
                        self.assert_crank(assembly, crank, scale, side * seed)
                        first = (fold + direction * 0.05) * scale
                        self.assert_rejection(
                            session, SliderCrankRejection.IterationLimit, session.drive_slider_to,
                            first, max_iterations=0,
                        )
                        for gap in (0.05, 0.01):
                            target = (fold + direction * gap) * scale
                            report = session.drive_slider_to(target)
                            self.assert_slider(assembly, report, scale, target, side)
                        before = snapshot(report)
                        for offset in (0, direction * 0.5 * assembly.tolerances.linear):
                            self.assert_rejection(
                                session, SliderCrankRejection.Singularity,
                                session.drive_slider_to, fold * scale + offset,
                            )
                        self.assert_rejection(
                            session, SliderCrankRejection.Stalled, session.drive_slider_to,
                            (fold - direction * 0.05) * scale,
                        )
                        retry = (fold + direction * 0.005) * scale
                        accepted = session.drive_slider_to(retry)
                        self.assert_slider(assembly, accepted, scale, retry, side)
                        self.assertEqual(snapshot(report), before)
                        self.assert_release(assembly, session, scale, accepted.crank_phase)

    def test_slider_departure_from_each_fold_is_ambiguous(self):
        for scale in (1, 1000):
            assembly = make_assembly(self.records, scale)
            for fold, offset, target in ((0.0, 0.1, 2.99), (math.pi, math.pi - 0.1, 1.01)):
                with self.subTest(scale=scale, fold=fold):
                    departures = []
                    for side in (-1, 1):
                        session = SliderCrankSession(assembly, self.spec)
                        seed = session.drive_crank_to(math.pi / 4)
                        self.assert_crank(assembly, seed, scale, math.pi / 4)
                        folded = session.drive_crank_to(fold)
                        self.assert_crank(assembly, folded, scale, fold)
                        self.assert_release(assembly, session, scale, fold)
                        self.assert_rejection(
                            session, SliderCrankRejection.BranchAmbiguity,
                            session.drive_slider_to, target * scale,
                        )
                        chosen = session.drive_crank_to(side * offset)
                        self.assert_crank(assembly, chosen, scale, side * offset)
                        departures.append(chosen)
                        accepted = session.drive_slider_to(target * scale)
                        self.assert_slider(assembly, accepted, scale, target * scale, side)
                    left, right = departures
                    self.assertNotEqual(placement_bytes(left), placement_bytes(right))
                    self.assertAlmostEqual(left.slider_position, right.slider_position,
                                           delta=1e-7 * scale)

    def test_typed_input_errors_and_crank_retry(self):
        assembly = make_assembly(self.records, 1)
        self.assertEqual(self.spec.ground_direction, tuple(self.records["ground_direction"]))
        wrong_mate = SliderCrankSpec(999, self.spec.slider_mate, (1, 0, 0), (1, 0, 0))
        with self.assertRaises(SliderCrankError) as raised:
            SliderCrankSession(assembly, wrong_mate)
        self.assertEqual((raised.exception.kind, raised.exception.mate), ("missing_mate", 999))
        self.assertIsNone(raised.exception.body)

        wrong_direction = SliderCrankSpec(
            self.spec.crank_mate, self.spec.slider_mate, (1, 0, 0), (0, 0, 1),
        )
        with self.assertRaises(SliderCrankError) as raised:
            SliderCrankSession(assembly, wrong_direction)
        error = raised.exception
        self.assertEqual((error.kind, error.body, error.reference), ("invalid_registration", 20, 21))

        misconnected = MixedAssembly(
            assembly.bodies, assembly.references,
            [RevoluteMate(202, mate.reference_a, 11) if mate.id == 202 else mate
             for mate in assembly.mates],
            assembly.tolerances,
        )
        with self.assertRaises(SliderCrankError) as raised:
            SliderCrankSession(misconnected, self.spec)
        error = raised.exception
        self.assertEqual((error.kind, error.mate, error.bodies),
                         ("invalid_mate_topology", 202, (30, 10)))

        nonplanar = MixedAssembly(
            assembly.bodies,
            [AxisReference(ref.id, ref.body, ref.origin, (0, 1, 1)) if ref.id in (22, 31) else ref
             for ref in assembly.references],
            assembly.mates, assembly.tolerances,
        )
        with self.assertRaises(SliderCrankError) as raised:
            SliderCrankSession(nonplanar, self.spec)
        error = raised.exception
        self.assertEqual((error.kind, error.mate, error.references),
                         ("unsupported_joint_geometry", 201, (21, 22)))

        malformed = MixedAssembly(
            assembly.bodies,
            [FrameReference(ref.id, ref.body, ref.origin, (0, 0, 0, 0)) if ref.id == 42 else ref
             for ref in assembly.references],
            assembly.mates, assembly.tolerances,
        )
        for call, args in ((solve_mixed, (malformed,)), (SliderCrankSession, (malformed, self.spec))):
            with self.assertRaises(ValidationError) as raised:
                call(*args)
            error = raised.exception
            self.assertEqual((error.kind, error.reference, error.pose_error),
                             ("invalid_frame_rotation", 42, PoseError.NonUnitRotation))

        session = SliderCrankSession(assembly, self.spec)
        accepted = session.drive_crank_to(math.pi / 2)
        self.assert_crank(assembly, accepted, 1, math.pi / 2)
        target = 3 * math.pi / 4
        self.assert_rejection(
            session, SliderCrankRejection.IterationLimit, session.drive_crank_to,
            target, max_iterations=0,
        )
        previous = snapshot(accepted)
        for call, value in (
            (session.drive_crank_to, math.nan), (session.drive_crank_to, math.pi + 0.1),
            (session.drive_slider_to, math.inf),
        ):
            with self.assertRaises(SliderCrankError) as raised:
                call(value)
            self.assertEqual(raised.exception.kind, "invalid_target")
            self.assertEqual(snapshot(session.report()), previous)
        self.assert_crank(assembly, session.drive_crank_to(target), 1, target)
