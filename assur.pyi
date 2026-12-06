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

class ConcentricMate:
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

class SolveOutcome:
    Satisfied: ClassVar[SolveOutcome]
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

class FreedomReport:
    @property
    def rank(self) -> int: ...
    @property
    def mechanism_dof(self) -> int: ...
    @property
    def body_dof(self) -> dict[int, int]: ...

class SolveReport:
    @property
    def outcome(self) -> SolveOutcome: ...
    @property
    def reason(self) -> InconclusiveReason | None: ...
    @property
    def placements(self) -> dict[int, Pose]: ...
    @property
    def mates(self) -> list[MateReport]: ...
    @property
    def freedom(self) -> FreedomReport | None: ...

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
        "duplicate_mate",
        "missing_reference",
    ]
    body: int | None
    reference: int | None
    mate: int | None
    pose_error: PoseError | None

def solve(assembly: Assembly, *, max_iterations: int | None = None) -> SolveReport: ...
