import json
import math
import unittest
from pathlib import Path

from assur import (
    AxisReference,
    Body,
    MixedAssembly,
    Pose,
    RevoluteChainBound,
    RevoluteChainError,
    RevoluteChainJoint,
    RevoluteChainLimits,
    RevoluteChainRequest,
    RevoluteChainSession,
    RevoluteChainTravel,
    RevoluteMate,
    Tolerances,
    ValidationError,
    evaluate_revolute_chain,
)

from test_spin import angle_difference, mate_measurements, placement_bytes, rotate


FIXTURE = Path(__file__).resolve().parents[1] / "fixtures" / "cycle-2-consumer-trace.json"
TOLERANCE = 1e-8
MATE_IDS = (200, 201)
BASIS = ((1, 0, 0), (0, 1, 0), (0, 0, 1))


def rotation_columns(pose):
    return tuple(rotate(pose, axis) for axis in BASIS)


def angular_distance(actual, expected):
    # The Frobenius distance between two proper rotations is 2√2 sin(angle / 2).
    gap = math.hypot(*(math.dist(a, b) for a, b in zip(actual, expected)))
    return 2 * math.asin(gap / (2 * math.sqrt(2)))


def stop_snapshot(report):
    return {mate: (stop.bound, stop.inward) for mate, stop in report.stops.items()}


def pose_snapshot(report):
    return (
        placement_bytes(report), mate_measurements(report), report.coordinates,
        report.measured_twists, stop_snapshot(report),
    )


def snapshot(report):
    drive = report.active_drive
    return (
        pose_snapshot(report), report.freedom.rank, report.freedom.mechanism_dof,
        report.freedom.body_dof, report.freedom.floating_components,
        None if drive is None else (
            drive.mate, drive.requested, drive.applied, drive.clamped, drive.delta,
        ),
    )


class RevoluteChainTests(unittest.TestCase):
    def setUp(self):
        self.capture = json.loads(FIXTURE.read_text(encoding="utf-8"))
        self.initial = self.capture["initial"]
        self.coordinates = dict(zip(MATE_IDS, self.initial["coordinates_rad"]))
        self.lower, self.upper = self.capture["hinge_limits_rad"]
        seed_poses = {
            entry["body_id"]: Pose(
                entry["pose"]["origin"],
                # The isolated body 40 is rotated by π/2 about +Z.
                (math.sqrt(0.5), 0, 0, math.sqrt(0.5))
                if entry["body_id"] == 40 else (1, 0, 0, 0),
            )
            for entry in self.initial["poses"]
        }
        self.assembly, self.joints = self.assemble(self.initial["mates"], seed_poses)

    def assemble(self, mate_records, poses):
        references, mates, joints = [], [], {}
        bodies = [
            Body(body["body_id"], poses[body["body_id"]], body["grounded"])
            for body in reversed(self.capture["body_map"])
        ]
        for record in reversed(mate_records):
            mate = record["mate_id"]
            parent, child = record["references"]
            mates.append(RevoluteMate(mate, parent["reference_id"], child["reference_id"]))
            directions = []
            for reference in (parent, child):
                frame = reference["local_frame"]
                x_axis, _, z_axis = frame["rotation_columns"]
                directions.append(x_axis)
                references.append(AxisReference(
                    reference["reference_id"], reference["body_id"], frame["origin"], z_axis,
                ))
            limits = RevoluteChainLimits(self.lower, self.upper) if mate == 200 else None
            joints[mate] = RevoluteChainJoint(*directions, limits=limits)
        assembly = MixedAssembly(bodies, references, mates, Tolerances(TOLERANCE, TOLERANCE))
        return assembly, joints

    def assert_capture(self, assembly, report, coordinates, poses, *, driven):
        placements = report.placements
        self.assertEqual(list(placements), sorted(body.id for body in assembly.bodies))
        self.assertEqual(report.coordinates, dict(zip(MATE_IDS, coordinates)))
        self.assertEqual(list(report.coordinates), list(MATE_IDS))
        self.assertEqual(list(report.measured_twists), list(MATE_IDS))
        for mate, angle in report.coordinates.items():
            self.assertLessEqual(
                abs(angle_difference(report.measured_twists[mate], angle)), TOLERANCE,
            )
        for body in assembly.bodies:
            if body.grounded:
                self.assertEqual(placements[body.id].translation, body.pose.translation)
                self.assertEqual(placements[body.id].rotation, body.pose.rotation)
        for entry in poses:
            pose = placements[entry["body_id"]]
            expected = entry["pose"]
            self.assertAlmostEqual(math.hypot(*pose.rotation), 1.0, delta=1e-12)
            self.assertLessEqual(math.dist(pose.translation, expected["origin"]), TOLERANCE)
            self.assertLessEqual(
                angular_distance(rotation_columns(pose), expected["rotation_columns"]), TOLERANCE,
            )
        self.assertEqual(
            [measurement[:5] for measurement in mate_measurements(report)],
            [(200, 2000, 2001, 10, 20), (201, 2010, 2011, 20, 30)],
        )
        for mate in report.mates:
            self.assertTrue(mate.satisfied)
            self.assertLessEqual(mate.linear_deviation, TOLERANCE)
            self.assertLessEqual(mate.angular_deviation, TOLERANCE)
        self.assertEqual(report.freedom.rank, 12 if driven else 10)
        self.assertEqual(report.freedom.mechanism_dof, 0 if driven else 2)
        self.assertEqual(report.freedom.floating_components, {})
        body_dof = {body.id: 0 for body in assembly.bodies}
        if not driven:
            body_dof.update({20: 1, 30: 2})
        self.assertEqual(report.freedom.body_dof, body_dof)

    def test_evaluates_preview_at_explicit_coordinates(self):
        preview = self.capture["operations"][1]
        angles = preview["applied_coordinates_rad"]
        coordinates = dict(zip(reversed(MATE_IDS), reversed(angles)))
        report = evaluate_revolute_chain(self.assembly, self.joints, coordinates)
        self.assert_capture(self.assembly, report, angles, preview["preview_poses"], driven=False)
        self.assertIsNone(report.active_drive)
        self.assertEqual(report.stops, {})

    def test_replays_clamp_release_inward_retry_and_width_edit(self):
        session = RevoluteChainSession(self.assembly, self.joints, self.coordinates)
        initial = session.accepted
        self.assert_capture(
            self.assembly, initial, self.initial["coordinates_rad"], self.initial["poses"],
            driven=False,
        )
        self.assertIsNone(initial.active_drive)
        start, quarter, upper, outside, release, inward, edit = self.capture["operations"]
        for operation in (start, quarter, upper, outside):
            with self.subTest(target=operation["requested_hinge_rad"]):
                clamped = operation["outcome"] == "clamped"
                target = operation["requested_hinge_rad"]
                previous = session.accepted
                if clamped:
                    accepted = snapshot(previous)
                    with self.assertRaises(RevoluteChainError) as rejected:
                        session.drive(RevoluteChainRequest(200, target))
                    error = rejected.exception
                    self.assertEqual(error.kind, "target_out_of_bounds")
                    self.assertEqual(error.mate, 200)
                    self.assertEqual(error.bound, RevoluteChainBound.Upper)
                    self.assertIsNone(error.body)
                    self.assertEqual(snapshot(session.accepted), accepted)
                report = session.drive(RevoluteChainRequest(200, target, clamp=clamped))
                angles = operation["applied_coordinates_rad"]
                self.assert_capture(
                    self.assembly, report, angles, operation["preview_poses"], driven=True,
                )
                drive = report.active_drive
                self.assertEqual(
                    (drive.mate, drive.requested, drive.applied, drive.clamped, drive.delta),
                    (200, target, angles[0], clamped, angles[0] - previous.coordinates[200]),
                )
                if operation["active_bound"] == "upper":
                    self.assertEqual(stop_snapshot(report), {
                        200: (RevoluteChainBound.Upper, RevoluteChainTravel.Decreasing),
                    })
                else:
                    self.assertEqual(report.stops, {})
                self.assertEqual(snapshot(session.accepted), snapshot(report))
        at_stop = session.accepted
        released = session.release()
        self.assert_capture(
            self.assembly, released, release["applied_coordinates_rad"],
            release["committed_poses"], driven=False,
        )
        self.assertIsNone(released.active_drive)
        self.assertEqual(pose_snapshot(released), pose_snapshot(at_stop))
        self.assertEqual(snapshot(session.accepted), snapshot(released))

        report = session.drive(RevoluteChainRequest(200, inward["requested_hinge_rad"]))
        self.assert_capture(
            self.assembly, report, inward["applied_coordinates_rad"], inward["preview_poses"],
            driven=True,
        )
        self.assertEqual(report.active_drive.delta, -math.pi / 4)
        self.assertEqual(report.stops, {})
        self.assertEqual(released.coordinates, dict(zip(MATE_IDS, release["applied_coordinates_rad"])))
        self.assertEqual(pose_snapshot(released), pose_snapshot(at_stop))

        assembly, joints = self.assemble(edit["mates"], released.placements)
        edited = evaluate_revolute_chain(assembly, joints, released.coordinates)
        self.assert_capture(
            assembly, edited, edit["applied_coordinates_rad"], edit["committed_poses"],
            driven=False,
        )
        self.assertEqual(stop_snapshot(edited), stop_snapshot(released))
        for body in (20, 30):
            before, after = released.placements[body], edited.placements[body]
            shift = tuple(a - b for a, b in zip(after.translation, before.translation))
            self.assertLessEqual(math.dist(shift, (0.010, 0, 0)), TOLERANCE)
            self.assertEqual(after.rotation, before.rotation)

    def test_lower_bound_classifies_exact_endpoint(self):
        inside = math.nextafter(self.lower, self.upper)
        outside = math.nextafter(self.lower, -math.inf)
        session = RevoluteChainSession(
            self.assembly, self.joints, self.coordinates | {200: inside},
        )
        self.assertEqual(session.accepted.stops, {})

        with self.assertRaises(RevoluteChainError) as invalid:
            evaluate_revolute_chain(
                self.assembly, self.joints, self.coordinates | {200: outside},
            )
        error = invalid.exception
        self.assertEqual(
            (error.kind, error.mate, error.bound),
            ("coordinate_out_of_bounds", 200, RevoluteChainBound.Lower),
        )

        with self.assertRaises(RevoluteChainError) as rejected:
            session.drive(RevoluteChainRequest(200, outside))
        error = rejected.exception
        self.assertEqual(
            (error.kind, error.mate, error.bound),
            ("target_out_of_bounds", 200, RevoluteChainBound.Lower),
        )
        report = session.drive(RevoluteChainRequest(200, outside, clamp=True))
        self.assertEqual(report.active_drive.delta, self.lower - inside)
        self.assertTrue(report.active_drive.clamped)
        self.assertEqual(report.coordinates[200], self.lower)
        self.assertEqual(stop_snapshot(report), {
            200: (RevoluteChainBound.Lower, RevoluteChainTravel.Increasing),
        })

    def test_reports_chain_and_assembly_validation_errors(self):
        with self.assertRaises(RevoluteChainError) as missing:
            RevoluteChainSession(self.assembly, self.joints, {200: 0.0})
        self.assertEqual(
            (missing.exception.kind, missing.exception.mate), ("missing_coordinate", 201),
        )

        joints = self.joints | {200: RevoluteChainJoint((0, 0, 0), BASIS[0])}
        with self.assertRaises(RevoluteChainError) as invalid:
            evaluate_revolute_chain(self.assembly, joints, self.coordinates)
        error = invalid.exception
        self.assertEqual(
            (error.kind, error.mate, error.reference, error.body),
            ("invalid_registration", 200, 2000, 10),
        )

        assembly = MixedAssembly(
            self.assembly.bodies, self.assembly.references, self.assembly.mates,
            Tolerances(0.0, TOLERANCE),
        )
        with self.assertRaises(ValidationError) as malformed:
            evaluate_revolute_chain(assembly, self.joints, self.coordinates)
        self.assertEqual(malformed.exception.kind, "invalid_linear_tolerance")

    def test_unbounded_wrap_rejection_and_retry(self):
        limit = 7 * math.pi / 8
        session = RevoluteChainSession(
            self.assembly, self.joints, self.coordinates | {201: limit},
        )
        for target, direction in ((-limit, 1), (limit, -1)):
            report = session.drive(RevoluteChainRequest(201, target))
            self.assertEqual(report.coordinates, {200: 0.0, 201: target})
            self.assertAlmostEqual(report.active_drive.delta, direction * math.pi / 4)
        accepted = snapshot(session.accepted)
        with self.assertRaises(RevoluteChainError) as tied:
            session.drive(RevoluteChainRequest(201, -math.pi / 8))
        self.assertEqual((tied.exception.kind, tied.exception.mate), ("ambiguous_half_turn", 201))
        self.assertEqual(snapshot(session.accepted), accepted)
        report = session.drive(RevoluteChainRequest(201, math.pi / 2))
        self.assertAlmostEqual(report.active_drive.delta, -3 * math.pi / 8)
