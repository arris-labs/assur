from collections.abc import Sequence
from typing import ClassVar, Literal

def coincident_point_translation(
    fixed: Sequence[float], moving: Sequence[float]
) -> tuple[float, float, float]: ...

class Pose:
    """Local-to-world pose with a scalar-first unit quaternion."""

    def __init__(
        self, translation: Sequence[float], rotation: Sequence[float]
    ) -> None: ...
    @property
    def translation(self) -> tuple[float, float, float]: ...
    @property
    def rotation(self) -> tuple[float, float, float, float]: ...

class Body:
    def __init__(self, id: int, pose: Pose, grounded: bool) -> None: ...
    @property
    def id(self) -> int: ...
    @property
    def pose(self) -> Pose: ...
    @property
    def grounded(self) -> bool: ...

class AxisReference:
    """Directed line in its owning body's coordinate frame."""

    def __init__(
        self, id: int, body: int, origin: Sequence[float], direction: Sequence[float]
    ) -> None: ...
    @property
    def id(self) -> int: ...
    @property
    def body(self) -> int: ...
    @property
    def origin(self) -> tuple[float, float, float]: ...
    @property
    def direction(self) -> tuple[float, float, float]: ...

class PointReference:
    """Point in its owning body's coordinate frame."""

    def __init__(self, id: int, body: int, point: Sequence[float]) -> None: ...
    @property
    def id(self) -> int: ...
    @property
    def body(self) -> int: ...
    @property
    def point(self) -> tuple[float, float, float]: ...

class PlaneReference:
    """Directed plane in its owning body's coordinate frame."""

    def __init__(
        self, id: int, body: int, origin: Sequence[float], normal: Sequence[float]
    ) -> None: ...
    @property
    def id(self) -> int: ...
    @property
    def body(self) -> int: ...
    @property
    def origin(self) -> tuple[float, float, float]: ...
    @property
    def normal(self) -> tuple[float, float, float]: ...

class FrameReference:
    """Body-local frame with a scalar-first unit quaternion, +X travel and +Z twist."""

    def __init__(
        self, id: int, body: int, origin: Sequence[float], rotation: Sequence[float]
    ) -> None: ...
    @property
    def id(self) -> int: ...
    @property
    def body(self) -> int: ...
    @property
    def origin(self) -> tuple[float, float, float]: ...
    @property
    def rotation(self) -> tuple[float, float, float, float]: ...

class ConcentricMate:
    def __init__(self, id: int, reference_a: int, reference_b: int) -> None: ...
    @property
    def id(self) -> int: ...
    @property
    def reference_a(self) -> int: ...
    @property
    def reference_b(self) -> int: ...

class SignedPointPlaneDistanceMate:
    """Set a point's signed distance from a plane with a directed normal."""

    def __init__(self, id: int, plane: int, point: int, distance: float) -> None: ...
    @property
    def id(self) -> int: ...
    @property
    def plane(self) -> int: ...
    @property
    def point(self) -> int: ...
    @property
    def distance(self) -> float: ...

class RevoluteMate:
    """Join two axis origins with same-sense directions and allow spin."""

    def __init__(self, id: int, reference_a: int, reference_b: int) -> None: ...
    @property
    def id(self) -> int: ...
    @property
    def reference_a(self) -> int: ...
    @property
    def reference_b(self) -> int: ...

class SliderMate:
    """Align two frames and allow translation along frame A's +X."""

    def __init__(self, id: int, reference_a: int, reference_b: int) -> None: ...
    @property
    def id(self) -> int: ...
    @property
    def reference_a(self) -> int: ...
    @property
    def reference_b(self) -> int: ...

class Tolerances:
    """Positive finite bounds in assembly length units and radians."""

    def __init__(self, linear: float, angular: float) -> None: ...
    @property
    def linear(self) -> float: ...
    @property
    def angular(self) -> float: ...

class Assembly:
    def __init__(
        self,
        bodies: Sequence[Body],
        references: Sequence[AxisReference],
        mates: Sequence[ConcentricMate],
        tolerances: Tolerances,
    ) -> None: ...
    @property
    def bodies(self) -> list[Body]: ...
    @property
    def references(self) -> list[AxisReference]: ...
    @property
    def mates(self) -> list[ConcentricMate]: ...
    @property
    def tolerances(self) -> Tolerances: ...

class MixedAssembly:
    def __init__(
        self,
        bodies: Sequence[Body],
        references: Sequence[AxisReference | PlaneReference | PointReference | FrameReference],
        mates: Sequence[ConcentricMate | SignedPointPlaneDistanceMate | RevoluteMate | SliderMate],
        tolerances: Tolerances,
    ) -> None: ...
    @property
    def bodies(self) -> list[Body]: ...
    @property
    def references(self) -> list[AxisReference | PlaneReference | PointReference | FrameReference]: ...
    @property
    def mates(self) -> list[ConcentricMate | SignedPointPlaneDistanceMate | RevoluteMate | SliderMate]: ...
    @property
    def tolerances(self) -> Tolerances: ...

class SolveOutcome:
    Satisfied: ClassVar[SolveOutcome]
    Conflict: ClassVar[SolveOutcome]
    Inconclusive: ClassVar[SolveOutcome]

class InconclusiveReason:
    IterationLimit: ClassVar[InconclusiveReason]
    Stalled: ClassVar[InconclusiveReason]

class MateReport:
    @property
    def mate(self) -> int: ...
    @property
    def reference_a(self) -> int: ...
    @property
    def reference_b(self) -> int: ...
    @property
    def body_a(self) -> int: ...
    @property
    def body_b(self) -> int: ...
    @property
    def linear_deviation(self) -> float | None: ...
    @property
    def angular_deviation(self) -> float | None: ...
    @property
    def satisfied(self) -> bool: ...

class FloatingComponentFreedom:
    @property
    def bodies(self) -> list[int]: ...
    @property
    def rigid_dof(self) -> int: ...
    @property
    def internal_dof(self) -> int: ...

class FreedomReport:
    @property
    def rank(self) -> int: ...
    @property
    def mechanism_dof(self) -> int: ...
    @property
    def body_dof(self) -> dict[int, int]: ...
    @property
    def floating_components(self) -> dict[int, FloatingComponentFreedom]: ...

class SolveReport:
    @property
    def outcome(self) -> SolveOutcome: ...
    @property
    def reason(self) -> InconclusiveReason | None: ...
    @property
    def conflict_mates(self) -> tuple[int, int] | None: ...
    @property
    def redundant_mates(self) -> dict[int, int]: ...
    @property
    def placements(self) -> dict[int, Pose]: ...
    @property
    def mates(self) -> list[MateReport]: ...
    @property
    def freedom(self) -> FreedomReport | None: ...

class ShaftSpinSpec:
    """Hard mate IDs and body-local directions that define zero spin."""

    def __init__(
        self,
        concentric_mate: int,
        shoulder_mate: int,
        bore_direction: Sequence[float],
        shaft_direction: Sequence[float],
    ) -> None: ...
    @property
    def concentric_mate(self) -> int: ...
    @property
    def shoulder_mate(self) -> int: ...
    @property
    def bore_direction(self) -> tuple[float, float, float]: ...
    @property
    def shaft_direction(self) -> tuple[float, float, float]: ...

class ShaftSpinReport:
    """Accepted state with phase, target and signed angular error in radians."""

    @property
    def placements(self) -> dict[int, Pose]: ...
    @property
    def mates(self) -> list[MateReport]: ...
    @property
    def freedom(self) -> FreedomReport: ...
    @property
    def phase(self) -> float: ...
    @property
    def target(self) -> float | None: ...
    @property
    def angular_error(self) -> float | None: ...

class ShaftSpinSession:
    """Drive a seated shaft about the bore of its grounded housing."""

    def __init__(self, assembly: MixedAssembly, spec: ShaftSpinSpec) -> None: ...
    def report(self) -> ShaftSpinReport: ...
    def drive_to(
        self, angle: float, *, max_iterations: int | None = None
    ) -> ShaftSpinReport: ...
    def release(self) -> ShaftSpinReport: ...

class ShaftSpinError(ValueError):
    kind: Literal[
        "missing_mate",
        "expected_concentric_mate",
        "expected_shoulder_mate",
        "unsupported_body_count",
        "unsupported_mate_count",
        "invalid_grounding",
        "invalid_mate_topology",
        "nonparallel_shoulder",
        "invalid_registration",
        "unsatisfied_start",
        "irregular_start",
        "invalid_target",
    ]
    mate: int | None
    body: int | None
    reference: int | None
    bodies: tuple[int, int] | None
    bore: int | None
    plane: int | None
    count: int | None
    rank: int | None

class ShaftSpinRejection:
    BranchAmbiguity: ClassVar[ShaftSpinRejection]
    IterationLimit: ClassVar[ShaftSpinRejection]
    Stalled: ClassVar[ShaftSpinRejection]

class ShaftSpinRejected(RuntimeError):
    reason: ShaftSpinRejection

class SliderCrankSpec:
    """Grounded joint IDs and body-local directions that define zero crank angle."""

    def __init__(
        self,
        crank_mate: int,
        slider_mate: int,
        ground_direction: Sequence[float],
        crank_direction: Sequence[float],
    ) -> None: ...
    @property
    def crank_mate(self) -> int: ...
    @property
    def slider_mate(self) -> int: ...
    @property
    def ground_direction(self) -> tuple[float, float, float]: ...
    @property
    def crank_direction(self) -> tuple[float, float, float]: ...

class SliderCrankCoordinate:
    CrankAngle: ClassVar[SliderCrankCoordinate]
    SliderPosition: ClassVar[SliderCrankCoordinate]

class SliderCrankDrive:
    """Active target and measured-minus-target error in radians or caller length units."""

    @property
    def coordinate(self) -> SliderCrankCoordinate: ...
    @property
    def mate(self) -> int: ...
    @property
    def target(self) -> float: ...
    @property
    def error(self) -> float: ...

class SliderCrankReport:
    """Accepted state with crank phase in radians and slider position in caller units."""

    @property
    def placements(self) -> dict[int, Pose]: ...
    @property
    def mates(self) -> list[MateReport]: ...
    @property
    def freedom(self) -> FreedomReport: ...
    @property
    def crank_phase(self) -> float: ...
    @property
    def slider_position(self) -> float: ...
    @property
    def active_drive(self) -> SliderCrankDrive | None: ...

class SliderCrankSession:
    """Drive an inline planar linkage with a grounded crank and slider."""

    def __init__(self, assembly: MixedAssembly, spec: SliderCrankSpec) -> None: ...
    def report(self) -> SliderCrankReport: ...
    def drive_crank_to(
        self, angle: float, *, max_iterations: int | None = None
    ) -> SliderCrankReport: ...
    def drive_slider_to(
        self, position: float, *, max_iterations: int | None = None
    ) -> SliderCrankReport: ...
    def release(self) -> SliderCrankReport: ...

class SliderCrankError(ValueError):
    kind: Literal[
        "missing_mate",
        "expected_revolute_mate",
        "expected_slider_mate",
        "unsupported_body_count",
        "unsupported_mate_count",
        "invalid_grounding",
        "invalid_mate_topology",
        "unsupported_joint_geometry",
        "invalid_registration",
        "unsatisfied_start",
        "irregular_start",
        "unresolved_start_branch",
        "invalid_target",
    ]
    mate: int | None
    body: int | None
    reference: int | None
    bodies: tuple[int, int] | None
    references: tuple[int, int] | None
    count: int | None
    rank: int | None

class SliderCrankRejection:
    Singularity: ClassVar[SliderCrankRejection]
    BranchAmbiguity: ClassVar[SliderCrankRejection]
    IterationLimit: ClassVar[SliderCrankRejection]
    Stalled: ClassVar[SliderCrankRejection]

class SliderCrankRejected(RuntimeError):
    reason: SliderCrankRejection

class RevoluteChainLimits:
    """Inclusive travel limits in radians strictly inside (-pi, pi)."""

    def __init__(self, lower: float, upper: float) -> None: ...
    @property
    def lower(self) -> float: ...
    @property
    def upper(self) -> float: ...

class RevoluteChainJoint:
    """Body-local directions defining zero twist at the parent and child endpoints."""

    def __init__(
        self,
        parent_direction: Sequence[float],
        child_direction: Sequence[float],
        limits: RevoluteChainLimits | None = None,
    ) -> None: ...
    @property
    def parent_direction(self) -> tuple[float, float, float]: ...
    @property
    def child_direction(self) -> tuple[float, float, float]: ...
    @property
    def limits(self) -> RevoluteChainLimits | None: ...

class RevoluteChainBound:
    Lower: ClassVar[RevoluteChainBound]
    Upper: ClassVar[RevoluteChainBound]

class RevoluteChainTravel:
    Increasing: ClassVar[RevoluteChainTravel]
    Decreasing: ClassVar[RevoluteChainTravel]

class RevoluteChainStop:
    @property
    def bound(self) -> RevoluteChainBound: ...
    @property
    def inward(self) -> RevoluteChainTravel: ...

class RevoluteChainRequest:
    """A target in radians for one joint, with optional clamping."""

    def __init__(self, mate: int, target: float, clamp: bool = False) -> None: ...
    @property
    def mate(self) -> int: ...
    @property
    def target(self) -> float: ...
    @property
    def clamp(self) -> bool: ...

class RevoluteChainDrive:
    @property
    def mate(self) -> int: ...
    @property
    def requested(self) -> float: ...
    @property
    def applied(self) -> float: ...
    @property
    def clamped(self) -> bool: ...
    @property
    def delta(self) -> float: ...

class RevoluteChainReport:
    """Evaluated placements, twists in radians, equality freedom and travel stops."""

    @property
    def placements(self) -> dict[int, Pose]: ...
    @property
    def coordinates(self) -> dict[int, float]: ...
    @property
    def measured_twists(self) -> dict[int, float]: ...
    @property
    def mates(self) -> list[MateReport]: ...
    @property
    def freedom(self) -> FreedomReport: ...
    @property
    def active_drive(self) -> RevoluteChainDrive | None: ...
    @property
    def stops(self) -> dict[int, RevoluteChainStop]: ...

class RevoluteChainSession:
    """Drive one joint at a time in a grounded serial revolute chain."""

    def __init__(
        self,
        assembly: MixedAssembly,
        joints: dict[int, RevoluteChainJoint],
        coordinates: dict[int, float],
    ) -> None: ...
    @property
    def accepted(self) -> RevoluteChainReport: ...
    def drive(self, request: RevoluteChainRequest) -> RevoluteChainReport: ...
    def release(self) -> RevoluteChainReport: ...

class RevoluteChainError(ValueError):
    kind: Literal[
        "empty_chain",
        "expected_revolute_mate",
        "invalid_mate_topology",
        "disconnected_free_body",
        "missing_joint",
        "extra_joint",
        "missing_coordinate",
        "extra_coordinate",
        "nonfinite_coordinate",
        "invalid_limits",
        "coordinate_out_of_bounds",
        "unknown_drive_mate",
        "invalid_target",
        "target_out_of_bounds",
        "ambiguous_half_turn",
        "invalid_registration",
        "invalid_placement",
        "unsatisfied_mate",
        "unsatisfied_twist",
    ]
    mate: int | None
    body: int | None
    reference: int | None
    parent: int | None
    child: int | None
    bound: RevoluteChainBound | None
    pose_error: PoseError | None

class PoseError:
    NonFiniteTranslation: ClassVar[PoseError]
    NonFiniteRotation: ClassVar[PoseError]
    NonUnitRotation: ClassVar[PoseError]

class ValidationError(ValueError):
    kind: Literal[
        "invalid_linear_tolerance",
        "invalid_angular_tolerance",
        "duplicate_body",
        "invalid_pose",
        "duplicate_reference",
        "missing_body",
        "nonfinite_axis_origin",
        "nonfinite_axis_direction",
        "zero_axis_direction",
        "nonfinite_point",
        "nonfinite_plane_origin",
        "nonfinite_plane_normal",
        "zero_plane_normal",
        "nonfinite_frame_origin",
        "invalid_frame_rotation",
        "nonfinite_distance",
        "wrong_reference_kind",
        "duplicate_mate",
        "missing_reference",
    ]
    body: int | None
    reference: int | None
    mate: int | None
    pose_error: PoseError | None

def solve(assembly: Assembly, *, max_iterations: int | None = None) -> SolveReport: ...
def solve_mixed(
    assembly: MixedAssembly, *, max_iterations: int | None = None
) -> SolveReport: ...
def evaluate_revolute_chain(
    assembly: MixedAssembly,
    joints: dict[int, RevoluteChainJoint],
    coordinates: dict[int, float],
) -> RevoluteChainReport: ...
