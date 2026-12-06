import json
import math
import struct
import unittest

from assur import (
    Body,
    MixedAssembly,
    PlaneReference,
    ShaftSpinError,
    ShaftSpinRejected,
    ShaftSpinRejection,
    ShaftSpinSession,
    ShaftSpinSpec,
    SolveOutcome,
    ValidationError,
    solve_mixed,
)

from test_concentric import FIXTURE, read_fixture
from test_shoulder import make_assembly, read_shoulder


def read_spin():
    return json.loads(FIXTURE.with_name("spin.json").read_text(encoding="utf-8"))


def spin_assembly(spin, scale, *, seated=True):
    records = read_fixture()["assembly"]
    shoulder = read_shoulder()
    if seated:
        candidate = next(
            candidate for candidate in shoulder["candidates"]
            if candidate["name"] == spin["seated_candidate"]
        )
        shaft = next(body for body in records["bodies"] if body["id"] == spin["shaft"])
        shaft["pose"] = candidate["shaft_pose"]
    return make_assembly(records, shoulder, scale)


def placement_bytes(report):
    return {
        body: struct.pack("<7d", *pose.translation, *pose.rotation)
        for body, pose in report.placements.items()
    }


def mate_measurements(report):
    return [
        (
            mate.mate, mate.reference_a, mate.reference_b, mate.body_a, mate.body_b,
            mate.linear_deviation, mate.angular_deviation, mate.satisfied,
        )
        for mate in report.mates
    ]


def snapshot(report):
    return (
        placement_bytes(report), mate_measurements(report), report.freedom.rank,
        report.freedom.mechanism_dof, report.freedom.body_dof, report.phase,
        report.target, report.angular_error,
    )


def rotate(pose, vector):
    w, x, y, z = pose.rotation
    a, b, c = vector
    return (
        a + 2 * (-(y * y + z * z) * a + (x * y - w * z) * b + (x * z + w * y) * c),
        b + 2 * ((x * y + w * z) * a - (x * x + z * z) * b + (y * z - w * x) * c),
        c + 2 * ((x * z - w * y) * a + (y * z + w * x) * b - (x * x + y * y) * c),
    )


def angle_difference(angle, reference):
    return math.remainder(angle - reference, math.tau)


class SpinTests(unittest.TestCase):
    def assert_accepted(self, spin, assembly, report, rank):
        housing, shaft = spin["housing"], spin["shaft"]
        placements = report.placements
        self.assertEqual(list(placements), [housing, shaft])
        ground = next(body.pose for body in assembly.bodies if body.id == housing)
        self.assertEqual(placements[housing].translation, ground.translation)
        self.assertEqual(placements[housing].rotation, ground.rotation)
        for pose in placements.values():
            self.assertAlmostEqual(math.hypot(*pose.rotation), 1, delta=1e-12)

        plane = next(ref for ref in assembly.references if isinstance(ref, PlaneReference))
        oriented_shaft_axis = rotate(placements[shaft], plane.normal)
        tilt = math.atan2(math.hypot(*oriented_shaft_axis[:2]), oriented_shaft_axis[2])
        dx, dy, dz = (x - y for x, y in zip(placements[shaft].translation, plane.origin))
        self.assertLessEqual(math.hypot(dx, dy), assembly.tolerances.linear)
        self.assertLessEqual(abs(dz), assembly.tolerances.linear)
        self.assertLessEqual(tilt, assembly.tolerances.angular)

        axis, seat = report.mates
        registration = spin["registration"]
        self.assertEqual((axis.mate, seat.mate), (
            registration["concentric_mate"], registration["shoulder_mate"],
        ))
        self.assertTrue(axis.satisfied)
        self.assertTrue(seat.satisfied)
        self.assertLessEqual(axis.linear_deviation, assembly.tolerances.linear)
        self.assertLessEqual(axis.angular_deviation, assembly.tolerances.angular)
        self.assertLessEqual(abs(seat.linear_deviation), assembly.tolerances.linear)
        self.assertIsNone(seat.angular_deviation)

        dof = 6 - rank
        self.assertEqual(report.freedom.rank, rank)
        self.assertEqual(report.freedom.mechanism_dof, dof)
        self.assertEqual(report.freedom.body_dof, {housing: 0, shaft: dof})
        sx, sy, _ = rotate(placements[shaft], spin["marker"])
        bx, by, _ = rotate(placements[housing], registration["bore_direction"])
        phase = math.atan2(bx * sy - by * sx, bx * sx + by * sy)
        self.assertLessEqual(abs(angle_difference(report.phase, phase)), assembly.tolerances.angular)
        return phase

    def assert_quarter_turn_marker(self, spin, report, scale):
        pose = report.placements[spin["shaft"]]
        local_marker = [value * scale for value in spin["marker"]]
        actual = [t + r for t, r in zip(pose.translation, rotate(pose, local_marker))]
        expected = [value * scale for value in spin["quarter_turn_marker"]]
        self.assertLessEqual(math.dist(actual, expected), spin["marker_tolerance"] * scale)

    def test_replays_quarter_turn_release_retry_and_wrap(self):
        spin = read_spin()
        spec = ShaftSpinSpec(**spin["registration"])
        reasons = {
            "branch_ambiguity": ShaftSpinRejection.BranchAmbiguity,
            "iteration_limit": ShaftSpinRejection.IterationLimit,
        }
        for scale in (1, 1000):
            assembly = spin_assembly(spin, scale)
            angular = assembly.tolerances.angular
            for sequence in ("quarter_turn", "wrap"):
                session = ShaftSpinSession(assembly, spec)
                accepted = session.report()
                self.assertEqual(
                    (accepted.phase, accepted.target, accepted.angular_error), (0, None, None),
                )
                phase = self.assert_accepted(spin, assembly, accepted, rank=5)
                for step in spin[sequence]:
                    with self.subTest(scale=scale, step=step["name"]):
                        if step["action"] == "release":
                            previous = accepted
                            accepted = session.release()
                            self.assertEqual(placement_bytes(accepted), placement_bytes(previous))
                            self.assertEqual(mate_measurements(accepted), mate_measurements(previous))
                            self.assertEqual(accepted.phase, previous.phase)
                            self.assertIsNone(accepted.target)
                            self.assertIsNone(accepted.angular_error)
                            self.assert_accepted(spin, assembly, accepted, rank=5)
                        elif "rejection" in step:
                            previous = snapshot(accepted)
                            with self.assertRaises(ShaftSpinRejected) as raised:
                                session.drive_to(
                                    step["target"], max_iterations=step.get("max_iterations"),
                                )
                            self.assertEqual(raised.exception.reason, reasons[step["rejection"]])
                            self.assertEqual(snapshot(session.report()), previous)
                        else:
                            target = step["target"]
                            accepted = session.drive_to(target)
                            measured = self.assert_accepted(spin, assembly, accepted, rank=6)
                            self.assertEqual(accepted.target, target)
                            self.assertLessEqual(abs(accepted.angular_error), angular)
                            self.assertLessEqual(abs(angle_difference(measured, target)), angular)
                            if "expected_increment" in step:
                                increment = angle_difference(measured, phase)
                                self.assertAlmostEqual(
                                    increment, step["expected_increment"], delta=2 * angular,
                                )
                            if step["name"] == "quarter-turn":
                                self.assert_quarter_turn_marker(spin, accepted, scale)
                            phase = measured
                        self.assertEqual(snapshot(session.report()), snapshot(accepted))

    def test_starts_from_batch_seating(self):
        spin = read_spin()
        spec = ShaftSpinSpec(**spin["registration"])
        for scale in (1, 1000):
            with self.subTest(scale=scale):
                batch = spin_assembly(spin, scale, seated=False)
                solution = solve_mixed(batch)
                self.assertEqual(solution.outcome, SolveOutcome.Satisfied)
                seated = MixedAssembly(
                    [Body(body.id, solution.placements[body.id], body.grounded)
                     for body in batch.bodies],
                    batch.references, batch.mates, batch.tolerances,
                )
                session = ShaftSpinSession(seated, spec)
                self.assert_accepted(spin, seated, session.report(), rank=5)
                driven = session.drive_to(math.pi / 2)
                self.assert_accepted(spin, seated, driven, rank=6)
                self.assert_quarter_turn_marker(spin, driven, scale)

    def test_typed_input_errors_retain_caller_ids_and_accepted_state(self):
        spin = read_spin()
        registration = spin["registration"]
        spec = ShaftSpinSpec(**registration)
        assembly = spin_assembly(spin, 1)
        with self.assertRaises(ShaftSpinError) as raised:
            ShaftSpinSession(assembly, ShaftSpinSpec(**(registration | {"concentric_mate": 999})))
        self.assertEqual((raised.exception.kind, raised.exception.mate), ("missing_mate", 999))

        with self.assertRaises(ShaftSpinError) as raised:
            ShaftSpinSession(assembly, ShaftSpinSpec(**(registration | {"shaft_direction": (0, 0, 1)})))
        error = raised.exception
        self.assertEqual((error.kind, error.body, error.reference), ("invalid_registration", 20, 21))

        with self.assertRaises(ShaftSpinError) as raised:
            ShaftSpinSession(spin_assembly(spin, 1, seated=False), spec)
        self.assertEqual((raised.exception.kind, raised.exception.mate), ("unsatisfied_start", 100))

        grounded = MixedAssembly(
            [Body(body.id, body.pose, True) for body in assembly.bodies],
            assembly.references, assembly.mates, assembly.tolerances,
        )
        with self.assertRaises(ShaftSpinError) as raised:
            ShaftSpinSession(grounded, spec)
        self.assertEqual((raised.exception.kind, raised.exception.bodies), ("invalid_grounding", (10, 20)))

        malformed = MixedAssembly(
            assembly.bodies, [ref for ref in assembly.references if ref.id != 11],
            assembly.mates, assembly.tolerances,
        )
        with self.assertRaises(ValidationError) as raised:
            ShaftSpinSession(malformed, spec)
        error = raised.exception
        self.assertEqual((error.kind, error.mate, error.reference), ("missing_reference", 100, 11))

        session = ShaftSpinSession(assembly, spec)
        initial = snapshot(session.report())
        for angle in (math.nan, math.inf, math.pi + 0.1):
            with self.subTest(angle=angle):
                with self.assertRaises(ShaftSpinError) as raised:
                    session.drive_to(angle)
                self.assertEqual(raised.exception.kind, "invalid_target")
                self.assertEqual(snapshot(session.report()), initial)
