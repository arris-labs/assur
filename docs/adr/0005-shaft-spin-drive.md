# 0005. Shaft spin drive

The maintainer approved a transient shaft session with a principal angle
for Cycle 1 on 2026-12-06. An unwrapped coordinate would also require a
winding representation and a policy for multi-turn targets.

The assembly has exactly one grounded bore body, one free shaft body and
two hard mates connecting them. The selected concentric mate aligns the
bore and shaft axes in the same sense. The selected shoulder mate uses
a plane on the grounded body with normal parallel or antiparallel to the
bore axis and a point on the shaft. The start must satisfy both mates
and have regular rank five.

Each body registers a finite nonzero local direction. Normalize before
projection so direction magnitude has no effect. Require its projection
normal to its own local axis to have norm at least 0.5. Apply the same
bound to the projections in the world angle chart at initialization and
for every trial. This bounds the angular derivative denominator below
by 0.25 for normalized directions.

Measure the right-handed angle about the grounded bore using the signed
triple product and dot product of the projected directions. Targets are
finite radians in the closed interval [−π, π]. Choose the nearest lift
from the measured phase at the start of the call and reject a half-turn
tie within 1e-12 radians. Only evaluate trial residuals in the open
chart of radius π − 1e-12 about that starting phase. Angular error is
measured lift minus target lift. Append the temporary row after the hard
rows, using radians with the fixed scaled translation and world rotation
tangent metric and damped update of [ADR 0003](0003-concentric-scaling-and-rank.md).

Invalid IDs, geometry, target, topology and initial state have typed
input errors, carrying caller IDs where applicable. Return distinct
rejections for branch ambiguity, iteration exhaustion and numerical
stalling. Accept only within hard and angular tolerances at driven rank
six. Rejection preserves the last accepted placements, angle and active
target. Release clears the target at identical placements and recomputes
hard-mate freedom.

With both local registrations +X and bore +Z, the seated shaft at
(5, 0, 2) turns from 0 to π/2 and takes its local marker (2, 0, 0) to
(5, 2, 2). Rank goes from five to six and returns to five on release,
as required by the [charter](../../SEED.md#cycle-1--seat-and-rotate-a-shaft).
From 7π/8 to −7π/8 the nearest lift advances by π/4. The reverse
retreats by π/4. From zero, either endpoint ±π requires an intermediate
target to resolve direction. These rules apply to the shaft coordinate.
The grounded slider-crank reuses the angular chart and adds a continuation
rule for its closed loop and a separate fold guard for slider targets.
[Slider-crank drive contract](0009-slider-crank-drive.md)
