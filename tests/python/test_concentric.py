import json
import math
import unittest
from pathlib import Path

from assur import (
    Assembly,
    AxisReference,
    Body,
    ConcentricMate,
    InconclusiveReason,
    Pose,
    PoseError,
    SolveOutcome,
    Tolerances,
    ValidationError,
    solve,
)


FIXTURE = Path(__file__).resolve().parents[1] / "fixtures" / "concentric.json"


def read_fixture():
    return json.loads(FIXTURE.read_text(encoding="utf-8"))


def scale_lengths(records, units_per_metre):
    for body in records["bodies"]:
        body["pose"]["translation"] = [
            component * units_per_metre for component in body["pose"]["translation"]
        ]
    for axis in records["references"]:
        axis["origin"] = [component * units_per_metre for component in axis["origin"]]
    records["tolerances"]["linear"] *= units_per_metre


def make_assembly(records):
    return Assembly(
        bodies=[
            Body(id=body["id"], pose=Pose(**body["pose"]), grounded=body["grounded"])
            for body in records["bodies"]
        ],
        references=[AxisReference(**axis) for axis in records["references"]],
        mates=[ConcentricMate(**mate) for mate in records["mates"]],
        tolerances=Tolerances(**records["tolerances"]),
    )


class ConcentricTests(unittest.TestCase):
    def assert_mate_ids(self, mate):
        self.assertEqual(
            (mate.mate, mate.reference_a, mate.reference_b, mate.body_a, mate.body_b),
            (100, 11, 21, 10, 20),
        )

    def test_solves_displaced_shaft(self):
        for units_per_metre in (1, 1000):
            with self.subTest(units_per_metre=units_per_metre):
                records = read_fixture()["assembly"]
                scale_lengths(records, units_per_metre)
                records["bodies"].reverse()
                records["references"].reverse()
                assembly = make_assembly(records)
                report = solve(assembly)
                self.assertEqual(report.outcome, SolveOutcome.Satisfied)
                self.assertIsNone(report.reason)

                placements = report.placements
                self.assertEqual(list(placements), [10, 20])
                grounded = assembly.bodies[1].pose
                self.assertEqual(placements[10].translation, grounded.translation)
                self.assertEqual(placements[10].rotation, grounded.rotation)
                shaft = placements[20]
                x, y, z = shaft.translation
                linear = math.hypot(x - 5 * units_per_metre, y)
                self.assertLessEqual(linear, assembly.tolerances.linear)
                self.assertTrue(math.isfinite(z))
                _, qx, qy, _ = shaft.rotation
                norm = math.hypot(*shaft.rotation)
                self.assertAlmostEqual(norm**2, 1, delta=1e-12)
                # The transverse quaternion components determine the tilt of local +Z.
                angle = 2 * math.asin(math.hypot(qx, qy) / norm)
                self.assertLessEqual(angle, assembly.tolerances.angular)

                (mate,) = report.mates
                self.assert_mate_ids(mate)
                self.assertTrue(mate.satisfied)
                self.assertAlmostEqual(
                    mate.linear_deviation, linear, delta=1e-14 * units_per_metre
                )
                self.assertAlmostEqual(mate.angular_deviation, angle, delta=1e-14)
                self.assertEqual(report.freedom.rank, 4)
                self.assertEqual(report.freedom.mechanism_dof, 2)
                self.assertEqual(report.freedom.body_dof, {10: 0, 20: 2})

    def test_zero_budget_returns_authored_poses_and_violations(self):
        for units_per_metre in (1, 1000):
            with self.subTest(units_per_metre=units_per_metre):
                records = read_fixture()["assembly"]
                scale_lengths(records, units_per_metre)
                assembly = make_assembly(records)
                report = solve(assembly, max_iterations=0)

                self.assertEqual(report.outcome, SolveOutcome.Inconclusive)
                self.assertEqual(report.reason, InconclusiveReason.IterationLimit)
                self.assertIsNone(report.freedom)
                placements = report.placements
                for body in assembly.bodies:
                    placement = placements[body.id]
                    self.assertEqual(placement.translation, body.pose.translation)
                    self.assertEqual(placement.rotation, body.pose.rotation)
                (mate,) = report.mates
                self.assert_mate_ids(mate)
                self.assertFalse(mate.satisfied)
                self.assertAlmostEqual(
                    mate.linear_deviation,
                    math.sqrt(5) * units_per_metre,
                    delta=1e-14 * units_per_metre,
                )
                self.assertAlmostEqual(mate.angular_deviation, math.pi / 6, delta=1e-14)

    def test_flipped_axis_reports_a_stall(self):
        fixture = read_fixture()
        records = fixture["assembly"]
        flipped = next(pose for pose in fixture["candidates"] if pose["name"] == "flipped")
        records["bodies"][1]["pose"] = flipped["shaft_pose"]
        assembly = make_assembly(records)
        report = solve(assembly)
        self.assertEqual(report.outcome, SolveOutcome.Inconclusive)
        self.assertEqual(report.reason, InconclusiveReason.Stalled)
        self.assertIsNone(report.freedom)
        (mate,) = report.mates
        self.assert_mate_ids(mate)
        self.assertFalse(mate.satisfied)
        self.assertEqual(mate.angular_deviation, flipped["angular_deviation"])

    def test_malformed_records_raise_validation_error_with_caller_ids(self):
        records = read_fixture()["assembly"]
        records["bodies"][1]["pose"]["translation"][0] = math.inf
        with self.assertRaisesRegex(ValidationError, "invalid pose for body 20") as raised:
            solve(make_assembly(records))
        self.assertEqual(raised.exception.kind, "invalid_pose")
        self.assertEqual(raised.exception.body, 20)
        self.assertEqual(raised.exception.pose_error, PoseError.NonFiniteTranslation)

        records = read_fixture()["assembly"]
        records["references"][1]["direction"] = [0, 0, 0]
        with self.assertRaisesRegex(ValidationError, "direction for reference 21") as raised:
            solve(make_assembly(records))
        self.assertEqual(raised.exception.kind, "zero_axis_direction")
        self.assertEqual(raised.exception.reference, 21)
        self.assertIsNone(raised.exception.body)

        records = read_fixture()["assembly"]
        records["bodies"].pop()
        with self.assertRaisesRegex(ValidationError, "reference 21 names missing body 20") as raised:
            solve(make_assembly(records))
        self.assertEqual(raised.exception.kind, "missing_body")
        self.assertEqual(raised.exception.reference, 21)
        self.assertEqual(raised.exception.body, 20)
