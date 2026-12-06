import json
import math
import unittest

from assur import (
    AxisReference,
    Body,
    ConcentricMate,
    InconclusiveReason,
    MixedAssembly,
    PlaneReference,
    PointReference,
    Pose,
    SignedPointPlaneDistanceMate,
    SolveOutcome,
    Tolerances,
    ValidationError,
    solve_mixed,
)

from test_concentric import FIXTURE, read_fixture, scale_lengths


def read_shoulder():
    return json.loads(FIXTURE.with_name("shoulder.json").read_text(encoding="utf-8"))


def make_assembly(records, shoulder, units_per_metre, edits=()):
    scale_lengths(records, units_per_metre)
    plane = shoulder["plane"]
    point = shoulder["point"]
    return MixedAssembly(
        bodies=tuple(
            Body(id=body["id"], pose=Pose(**body["pose"]), grounded=body["grounded"])
            for body in reversed(records["bodies"])
        ),
        references=(
            PointReference(
                id=point["id"],
                body=point["body"],
                point=[value * units_per_metre for value in point["point"]],
            ),
            PlaneReference(
                id=plane["id"],
                body=plane["body"],
                origin=[value * units_per_metre for value in plane["origin"]],
                normal=plane["normal"],
            ),
            *(AxisReference(**axis) for axis in reversed(records["references"])),
        ),
        mates=[
            SignedPointPlaneDistanceMate(
                id=mate["id"],
                plane=mate["plane"],
                point=mate["point"],
                distance=mate["distance"] * units_per_metre,
            )
            for mate in (shoulder["mate"], *edits)
        ] + [
            ConcentricMate(**mate) for mate in records["mates"]
        ],
        tolerances=Tolerances(**records["tolerances"]),
    )


class ShoulderTests(unittest.TestCase):
    def test_attribution(self):
        self.assertEqual(int(SolveOutcome.Satisfied), 0)
        self.assertEqual(int(SolveOutcome.Inconclusive), 1)
        for scale in (1, 1000):
            shoulder = read_shoulder()
            for edit in shoulder["edits"]:
                assembly = make_assembly(read_fixture()["assembly"], shoulder, scale, [edit])
                report = solve_mixed(assembly)
                self.assertIsNone(report.reason)
                if edit["id"] == 102:
                    self.assertEqual(report.outcome, SolveOutcome.Satisfied)
                    self.assertEqual(report.redundant_mates, {102: 101})
                    self.assertIsNone(report.conflict_mates)
                    self.assertEqual(report.freedom.mechanism_dof, 1)
                else:
                    self.assertEqual(report.outcome, SolveOutcome.Conflict)
                    self.assertEqual(report.conflict_mates, (101, 103))
                    self.assertEqual(report.redundant_mates, {})
                    self.assertIsNone(report.freedom)

    def assert_mate_ids(self, report):
        self.assertEqual(
            [
                (mate.mate, mate.reference_a, mate.reference_b, mate.body_a, mate.body_b)
                for mate in report.mates
            ],
            [(100, 11, 21, 10, 20), (101, 12, 22, 10, 20)],
        )

    def test_solves_with_zero_and_negative_targets(self):
        for units_per_metre in (1, 1000):
            for target in (0, -1):
                with self.subTest(units_per_metre=units_per_metre, target=target):
                    records = read_fixture()["assembly"]
                    shoulder = read_shoulder()
                    shoulder["mate"]["distance"] = target
                    assembly = make_assembly(records, shoulder, units_per_metre)
                    report = solve_mixed(assembly)
                    self.assertEqual(report.outcome, SolveOutcome.Satisfied)
                    self.assertIsNone(report.reason)
                    self.assert_mate_ids(report)

                    point, plane, *_ = assembly.references
                    self.assertIsInstance(point, PointReference)
                    self.assertIsInstance(plane, PlaneReference)
                    self.assertEqual((point.id, point.body, point.point), (22, 20, (0, 0, 0)))
                    self.assertEqual((plane.id, plane.body, plane.normal), (12, 10, (0, 0, 1)))
                    shoulder_mate = assembly.mates[0]
                    self.assertIsInstance(shoulder_mate, SignedPointPlaneDistanceMate)
                    self.assertEqual(
                        (
                            shoulder_mate.id,
                            shoulder_mate.plane,
                            shoulder_mate.point,
                            shoulder_mate.distance,
                        ),
                        (101, 12, 22, target * units_per_metre),
                    )

                    placements = report.placements
                    self.assertEqual(list(placements), [10, 20])
                    grounded = assembly.bodies[1].pose
                    self.assertEqual(placements[10].translation, grounded.translation)
                    self.assertEqual(placements[10].rotation, grounded.rotation)
                    shaft = placements[20]
                    x, y, z = shaft.translation
                    bore_x, bore_y, shoulder_z = plane.origin
                    linear = math.hypot(x - bore_x, y - bore_y)
                    signed_error = z - shoulder_z - shoulder_mate.distance
                    _, qx, qy, _ = shaft.rotation
                    norm = math.hypot(*shaft.rotation)
                    self.assertAlmostEqual(norm, 1, delta=1e-12)
                    tilt = 2 * math.asin(math.hypot(qx, qy) / norm)
                    self.assertLessEqual(linear, assembly.tolerances.linear)
                    self.assertLessEqual(abs(signed_error), assembly.tolerances.linear)
                    self.assertLessEqual(tilt, assembly.tolerances.angular)

                    concentric, distance = report.mates
                    self.assertTrue(concentric.satisfied)
                    self.assertTrue(distance.satisfied)
                    linear_delta = 1e-14 * units_per_metre
                    self.assertAlmostEqual(concentric.linear_deviation, linear, delta=linear_delta)
                    self.assertAlmostEqual(concentric.angular_deviation, tilt, delta=1e-14)
                    self.assertAlmostEqual(distance.linear_deviation, signed_error, delta=linear_delta)
                    self.assertIsNone(distance.angular_deviation)
                    self.assertEqual(report.freedom.rank, 5)
                    self.assertEqual(report.freedom.mechanism_dof, 1)
                    self.assertEqual(report.freedom.body_dof, {10: 0, 20: 1})

    def test_zero_budget_returns_authored_poses_and_violations(self):
        for units_per_metre in (1, 1000):
            with self.subTest(units_per_metre=units_per_metre):
                records = read_fixture()["assembly"]
                assembly = make_assembly(records, read_shoulder(), units_per_metre)
                report = solve_mixed(assembly, max_iterations=0)

                self.assertEqual(report.outcome, SolveOutcome.Inconclusive)
                self.assertIsNone(report.conflict_mates)
                self.assertEqual(report.redundant_mates, {})
                self.assertEqual(report.reason, InconclusiveReason.IterationLimit)
                self.assertIsNone(report.freedom)
                for body in assembly.bodies:
                    placement = report.placements[body.id]
                    self.assertEqual(placement.translation, body.pose.translation)
                    self.assertEqual(placement.rotation, body.pose.rotation)
                self.assert_mate_ids(report)
                concentric, distance = report.mates
                self.assertFalse(concentric.satisfied)
                self.assertFalse(distance.satisfied)
                self.assertAlmostEqual(
                    concentric.linear_deviation,
                    math.sqrt(5) * units_per_metre,
                    delta=1e-14 * units_per_metre,
                )
                self.assertAlmostEqual(concentric.angular_deviation, math.pi / 6, delta=1e-14)
                self.assertAlmostEqual(
                    distance.linear_deviation, 2 * units_per_metre, delta=1e-14 * units_per_metre
                )
                self.assertIsNone(distance.angular_deviation)

    def test_measures_signed_candidate_deviations(self):
        for units_per_metre in (1, 1000):
            for candidate in read_shoulder()["candidates"]:
                with self.subTest(units_per_metre=units_per_metre, candidate=candidate["name"]):
                    records = read_fixture()["assembly"]
                    records["bodies"][1]["pose"] = candidate["shaft_pose"]
                    assembly = make_assembly(records, read_shoulder(), units_per_metre)
                    report = solve_mixed(assembly, max_iterations=0)

                    self.assert_mate_ids(report)
                    self.assertEqual(
                        [mate.mate for mate in report.mates if not mate.satisfied],
                        candidate["violated_mates"],
                    )
                    concentric, distance = report.mates
                    self.assertAlmostEqual(
                        concentric.angular_deviation, candidate["axis_angle"], delta=1e-14
                    )
                    self.assertAlmostEqual(
                        distance.linear_deviation,
                        candidate["shoulder_deviation"] * units_per_metre,
                        delta=1e-14 * units_per_metre,
                    )
                    self.assertIsNone(distance.angular_deviation)

    def test_malformed_records_raise_validation_error_with_caller_ids(self):
        cases = [
            ("plane", "normal", [0, 0, 0], "zero_plane_normal", None, 12, None),
            ("plane", "normal", [0, 0, math.nan], "nonfinite_plane_normal", None, 12, None),
            ("plane", "origin", [math.inf, 0, 0], "nonfinite_plane_origin", None, 12, None),
            ("point", "point", [0, math.nan, 0], "nonfinite_point", None, 22, None),
            ("mate", "distance", math.inf, "nonfinite_distance", None, None, 101),
            ("mate", "plane", 99, "missing_reference", None, 99, 101),
            ("mate", "plane", 11, "wrong_reference_kind", None, 11, 101),
            ("point", "id", 21, "duplicate_reference", None, 21, None),
            ("mate", "id", 100, "duplicate_mate", None, None, 100),
            ("plane", "body", 99, "missing_body", 99, 12, None),
        ]
        for record, field, value, kind, body, reference, mate in cases:
            with self.subTest(kind=kind):
                records = read_fixture()["assembly"]
                shoulder = read_shoulder()
                shoulder[record][field] = value
                with self.assertRaises(ValidationError) as raised:
                    solve_mixed(make_assembly(records, shoulder, 1))
                error = raised.exception
                self.assertEqual(
                    (error.kind, error.body, error.reference, error.mate),
                    (kind, body, reference, mate),
                )
                self.assertIsNone(error.pose_error)
