import copy
import json
import unittest

from assur import FloatingComponentFreedom, SolveOutcome, solve

from test_concentric import FIXTURE, make_assembly, read_fixture, scale_lengths


def disconnected_records(scale):
    records = read_fixture()["assembly"]
    floating = copy.deepcopy(records)
    edit = json.loads(FIXTURE.with_name("disconnected.json").read_text(encoding="utf-8"))
    offset = edit["floating_id_offset"]
    for body in floating["bodies"]:
        body["id"] += offset
        body["grounded"] = False
        body["pose"]["translation"] = [
            coordinate + delta
            for coordinate, delta in zip(body["pose"]["translation"], edit["floating_translation"])
        ]
    for reference in floating["references"]:
        reference["id"] += offset
        reference["body"] += offset
    for mate in floating["mates"]:
        for key in ("id", "reference_a", "reference_b"):
            mate[key] += offset
    for key in ("bodies", "references", "mates"):
        records[key].extend(floating[key])
    scale_lengths(records, scale)
    return records


class DisconnectedTests(unittest.TestCase):
    def test_orders_floating_components_and_reports_internal_freedom(self):
        for scale in (1, 1000):
            with self.subTest(scale=scale):
                records = disconnected_records(scale)
                base_report = solve(make_assembly(records))
                self.assertEqual(base_report.outcome, SolveOutcome.Satisfied)
                self.assertEqual(
                    (base_report.freedom.rank, base_report.freedom.mechanism_dof), (8, 10)
                )
                self.assertEqual(list(base_report.freedom.floating_components), [30])
                records["bodies"].append({
                    "id": 5,
                    "grounded": False,
                    "pose": {"translation": [0, 0, 0], "rotation": [1, 0, 0, 0]},
                })
                for key in ("bodies", "references", "mates"):
                    records[key].reverse()
                report = solve(make_assembly(records))
                self.assertEqual(report.outcome, SolveOutcome.Satisfied)
                self.assertEqual((report.freedom.rank, report.freedom.mechanism_dof), (8, 16))
                self.assertEqual(report.freedom.body_dof, {5: 6, 10: 0, 20: 2, 30: 6, 40: 6})
                floating = report.freedom.floating_components
                self.assertEqual(list(floating), [5, 30])
                for component_id, bodies, internal in ((5, [5], 0), (30, [30, 40], 2)):
                    component = floating[component_id]
                    self.assertIsInstance(component, FloatingComponentFreedom)
                    self.assertEqual(component.bodies, bodies)
                    self.assertEqual(component.rigid_dof, 6)
                    self.assertEqual(component.internal_dof, internal)
