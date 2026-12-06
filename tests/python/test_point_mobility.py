import json
import unittest

from assur import (
    Body,
    InconclusiveReason,
    MixedAssembly,
    PlaneReference,
    PointReference,
    Pose,
    SignedPointPlaneDistanceMate,
    SolveOutcome,
    Tolerances,
    solve_mixed,
)

from test_concentric import FIXTURE, make_assembly, read_fixture, scale_lengths


class PointMobilityTests(unittest.TestCase):
    def test_three_planes_fix_the_point_and_leave_all_rotations_free(self):
        fixture = json.loads(FIXTURE.with_name("point-coincidence.json").read_text(encoding="utf-8"))
        for scale in (1, 1000):
            with self.subTest(scale=scale):
                records = read_fixture()["assembly"]
                scale_lengths(records, scale)
                ground, shaft = make_assembly(records).bodies
                point = PointReference(
                    21, 20, [coordinate * scale for coordinate in fixture["moving_point"]]
                )
                target = [coordinate * scale for coordinate in fixture["target"]]
                planes = [
                    PlaneReference(plane["reference"], 10, target, plane["normal"])
                    for plane in fixture["planes"]
                ]
                mates = [
                    SignedPointPlaneDistanceMate(plane["mate"], plane["reference"], 21, 0)
                    for plane in fixture["planes"]
                ]
                tolerances = Tolerances(**records["tolerances"])
                assembly = MixedAssembly([ground, shaft], [point, *planes], mates, tolerances)
                report = solve_mixed(assembly)
                self.assertEqual(report.outcome, SolveOutcome.Satisfied)
                self.assertEqual((report.freedom.rank, report.freedom.mechanism_dof), (3, 3))
                self.assertEqual(report.freedom.body_dof, {10: 0, 20: 3})
                self.assertEqual(report.freedom.floating_components, {})
                self.assertEqual([mate.mate for mate in report.mates], [110, 111, 112])
                for mate in report.mates:
                    self.assertLessEqual(abs(mate.linear_deviation), tolerances.linear)
                    self.assertIsNone(mate.angular_deviation)

                for candidate in fixture["candidates"]:
                    with self.subTest(candidate=candidate["name"]):
                        pose = candidate["pose"]
                        placed = Body(
                            20,
                            Pose([x * scale for x in pose["translation"]], pose["rotation"]),
                            grounded=False,
                        )
                        case = MixedAssembly(
                            [placed, ground], [*reversed(planes), point],
                            list(reversed(mates)), tolerances,
                        )
                        checked = solve_mixed(case, max_iterations=0)
                        violations = candidate["violations"]
                        expected = SolveOutcome.Inconclusive if violations else SolveOutcome.Satisfied
                        self.assertEqual(checked.outcome, expected)
                        reason = InconclusiveReason.IterationLimit if violations else None
                        self.assertEqual(checked.reason, reason)
                        self.assertEqual(
                            [mate.mate for mate in checked.mates if not mate.satisfied], violations
                        )
                        if not violations:
                            self.assertEqual(checked.freedom.mechanism_dof, 3)
