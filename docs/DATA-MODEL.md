# Data model

## Fixed-orientation point coincidence

`coincident_point_translation(fixed, moving)` accepts two triples in a
common coordinate frame and returns `fixed - moving`. The shipped example
moves `(1, 3, 2)` to `(5, 0, 2)` with translation `(4, -3, 0)`.
Rust distinguishes non-finite inputs from a non-finite result caused by
overflow. Python exposes both as `ValueError`. [Public Rust API](../src/lib.rs) ·
[Python type stub](../assur.pyi)

## Assembly records

| Record | Contract |
| --- | --- |
| `Body` | A caller ID, a local-to-world `Pose` and a grounded flag. A grounded body retains its authored placement. |
| `Pose` | Translation and a scalar-first unit quaternion `[w, x, y, z]`. A local point maps to `R p + t` and a direction maps to `R d`. |
| `AxisReference` | A caller ID, an owning body ID, and a finite body-local origin and direction. The direction must be nonzero and its magnitude is ignored. |
| `PlaneReference` | A caller ID, an owning body ID, and a finite body-local origin and normal. The normal must be nonzero and its magnitude is ignored. |
| `PointReference` | A caller ID, an owning body ID, and finite body-local coordinates. |
| `FrameReference` | A caller ID, an owning body ID, a finite body-local origin and a scalar-first unit quaternion. Frame +X defines slider travel and +Z fixes twist. |
| `ConcentricMate` | A caller ID and two axis reference IDs. The axes must lie on the same line and point the same way. |
| `SignedPointPlaneDistanceMate` | A caller ID, a plane reference ID, a point reference ID and a finite signed target in assembly length units. Positive distance points along the plane normal. |
| `RevoluteMate` | A caller ID and two axis reference IDs. The origins coincide and the axes align in the same sense, permitting spin about the pin. |
| `SliderMate` | A caller ID and two frame reference IDs. The frames align in orientation and may separate along frame A's +X axis. |
| `Tolerances` | Two positive, finite inclusive bounds, one in the assembly's consistent length units and one in radians. |

Body, reference and mate IDs are unsigned 64-bit values and must be
unique within their respective namespaces. In `MixedAssembly`, axes,
planes, points and frames use the same reference namespace, and all four
mate kinds use the same mate namespace. Rust wraps the concrete records in
`Reference` and `Mate`. Python accepts the concrete records in each list.
The homogeneous `Assembly` serves concentric batches. [Joint contract](adr/0008-revolute-and-slider-joints.md)

The solver returns a typed `ValidationError` for malformed records and
includes the relevant caller IDs where applicable. In Rust, a wrong
endpoint kind carries the mate and reference IDs and the expected and
actual kinds. Python raises a `ValidationError` subclass of `ValueError`
with a `kind` and optional body, reference, mate and pose error fields.
[Rust model](../src/model.rs) · [Python type stub](../assur.pyi)

## Solve reports

Placements and per-body freedom are keyed by body ID in ascending order.
Mate reports are ordered by mate ID and carry their endpoint reference and
body IDs. For concentric mates, the linear deviation measures the second
axis origin's distance from the first line, and the angular deviation
measures the angle between the directed axes. For signed point-to-plane
mates, endpoint A is the plane and B is the point. The linear deviation is
the projected distance minus the target in assembly length units. Its
absolute value is compared to the inclusive linear tolerance, and the
angular deviation is absent. Revolutes report the Euclidean origin gap and
the angle between the directed axes. Sliders report the lateral gap from
frame A's +X line and the full relative orientation angle. Joint gaps use
assembly length units and angles use radians. A deviation is also absent if
its evaluation fails or the result lies outside floating-point range.
[Signed distance contract](adr/0004-signed-point-plane-distance.md) ·
[Joint contract](adr/0008-revolute-and-slider-joints.md)

The independent Rust checker accepts caller-supplied placements through
`assur_check::check` or `assur_check::check_mixed`. The mixed measurement
reports an optional angular deviation, and an out-of-range measurement
returns `CheckError::NonFiniteMeasurement` with the mate ID.
[Checker API](../crates/assur-check/src/lib.rs)

A satisfied report includes the scaled equality Jacobian rank and its
instantaneous nullity, plus each body's local DoF. Its
`floating_components` map contains components without a grounded body,
keyed by their lowest body ID. Each `FloatingComponentFreedom` lists the
member IDs in ascending order, six common rigid DoF and the internal
DoF measured in a frame fixed to the first member. An isolated free body
has six common rigid DoF and zero internal DoF.
[Component freedom contract](adr/0007-floating-component-freedom.md)

Satisfied mixed reports
map duplicate shoulder mate IDs to the lowest mate ID with the same
references and target. A proven conflict between shoulder targets gives the
pair in ascending ID order, with the authored placements and measurements.
[Attribution contract](adr/0006-shoulder-mate-attribution.md)

An inconclusive solve
returns its last accepted candidate with a reason of `IterationLimit` or
`Stalled`. With a zero trial budget the solver measures and returns the
initial candidate. [Solver](../src/solve.rs) ·
[Pose encoding](adr/0001-rigid-poses.md) · [Scaling and rank](adr/0003-concentric-scaling-and-rank.md)

In the shaft fixture, housing 10 is grounded. Bore reference 11 passes
through `(5, 0, 2)` along +Z. Reference 21 on shaft 20 points along its
local +Z axis through the shaft origin. Mate 100 aligns the axes, leaving
two local freedoms for the shaft and mechanism, axial travel and spin.
Mate 101 uses the +Z shoulder plane 12 through `(5, 0, 2)` and the seat
point 22 at the shaft's local origin. A zero target seats the shaft and
leaves spin as the single freedom.
[Shaft acceptance](ROADMAP.md#cycle-1--seat-and-rotate-a-shaft)

## Shaft spin session

`ShaftSpinSession` starts from the supplied placements in a `MixedAssembly`.
The supported assembly has one grounded housing, one free shaft, a
same-sense concentric mate and a shoulder distance mate between them. The
shoulder plane belongs to the housing and its normal is parallel or
antiparallel to the bore axis. The starting placements must satisfy both
mates at rank five. Callers can apply a seated `solve_mixed` result before
creating the session.

`ShaftSpinSpec` names both hard mates by caller ID and supplies one
body-local direction for each body to define angular zero. Each direction
must be finite and nonzero. After normalization, the projection normal
to the body's own axis must have length at least 0.5. The world angle
evaluation enforces the same bound about the grounded bore. It measures
the right-handed principal angle between the two projected directions.

`drive_to` takes a target in radians in the closed interval `[-π, π]`.
Both endpoints represent the same phase. Each step follows the nearest arc
from the last accepted phase. A step within `1e-12 rad` of a half turn
requires an intermediate target to choose direction. The report's signed
angular error is the measured angle minus the target in that step's local
chart. In the shaft fixture, a quarter turn moves the registered +X
marker from `(7, 0, 2)` to `(5, 2, 2)` in metres.

`ShaftSpinReport` contains placements and body freedom keyed by ID, sorted
hard-mate reports, measured `phase`, and optional `target` and
`angular_error`. A successful drive has rank six and consumes the shaft's
remaining freedom. `release` clears the target and angular error at the
existing pose and measures freedom with the two hard mates. The session
owns the transient target and accepted report. The caller owns the
authored assembly, persistence and placement updates in its document.

Rust returns `ShaftSpinError` for invalid setup, invalid targets and
rejected drives. Python uses `ValidationError` for malformed assembly
records and `ShaftSpinError` for other invalid inputs, with relevant caller
IDs where applicable. A rejected drive carries a `ShaftSpinRejection`
reason (`BranchAmbiguity`, `IterationLimit` or `Stalled`). Python exposes
it on `ShaftSpinRejected.reason`. Rejection preserves placements, phase
and any active target in the last accepted report.
[Drive contract](adr/0005-shaft-spin-drive.md) · [Rust API](../src/solve/shaft_spin.rs) ·
[Python type stub](../assur.pyi)

## Slider-crank session

`SliderCrankSession` starts at the authored placements of a fitted
`MixedAssembly` with one ground body, three moving bodies, three revolutes
and a slider. The joint geometry forms an inline planar linkage with a rod
longer than the crank radius. The start must have hard rank 17 on 18 free-body
columns. `SliderCrankSpec` names the grounded crank and slider mates and
supplies body-local directions on the ground and crank to register angular
zero. The sign of the rod's projection along slider travel identifies the
assembly branch. [Session contract](adr/0009-slider-crank-drive.md)

`drive_crank_to` takes a principal target in `[-π, π]` radians and follows
the nearest arc from the accepted phase, using intermediate targets in the
same chart when needed. A half-turn tie requires an intermediate target
from the caller. `drive_slider_to` takes a signed position in assembly
length units. Zero is the grounded frame origin and positive travel is
its +X, regardless of authored endpoint order. The slider request must stay
between the same two folds and outside their tolerance margins. From dead
centre, a crank target selects an outgoing side. [Fold and interval rules](adr/0009-slider-crank-drive.md#slider-interval-and-fold-band)

`SliderCrankReport` contains placements and body freedom keyed by ID,
sorted hard-joint reports, measured `crank_phase` in radians and
`slider_position` in assembly length units. Its optional `active_drive`
names the coordinate and mate ID and carries the target and signed
measured-minus-target error in that coordinate's units. Crank error uses
the request's local angle chart. Acceptance requires a hard and target fit
at rank 18. Release clears the drive and measures freedom at the accepted
placements. [Rust API](../src/solve/slider_crank.rs)

Rust returns `SliderCrankError` for invalid setup, invalid targets and
rejected drives. Python raises `ValidationError` for malformed assembly
records and `SliderCrankError` for other invalid inputs, with relevant
caller IDs where applicable. A rejected request carries a
`SliderCrankRejection` reason (`Singularity`, `BranchAmbiguity`,
`IterationLimit` or `Stalled`). Python exposes it on
`SliderCrankRejected.reason`. Every rejection preserves the whole accepted
report, including any active drive. [Python type stub](../assur.pyi)

## Revolute-chain evaluation and session

`evaluate_revolute_chain` and `RevoluteChainSession` take a `MixedAssembly`
with one directed serial chain rooted at a grounded body. Each revolute's
first endpoint is on its parent and its second endpoint is on its child.
Additional grounded bodies may be isolated. Supply a `RevoluteChainJoint`
and an angle in radians for every mate ID. The joint record supplies
body-local registration directions and optional numeric limits. Each pin
axis defines local +Z and the projected registration defines +X. The angle
is right-handed about the parent pin axis. The evaluator composes each
child from the grounded root, both local attachments and its angle.
[Attachment composition and API](adr/0010-open-chain-revolute-drive.md#attachment-composition-and-api)

Bounded angles use a closed interval with both endpoints strictly inside
`(-π, π)`. The drive applies the nearest endpoint for a finite exterior
target when the caller enables clamping. Exact accepted coordinates
activate stops. The lower stop permits increasing angle and the upper
permits decreasing angle. Unbounded drive targets use `[-π, π]` and the
nearest arc from the accepted measured twist, with a typed rejection for
half-turn ambiguity. [Angle and stop rules](adr/0010-open-chain-revolute-drive.md#angle-semantics-and-records)

`RevoluteChainReport` contains placements and accepted coordinates,
measured principal twists, sorted hard-mate measurements,
equality freedom, the optional active drive and all applicable stops.
The active drive reports the mate ID, requested and applied angles,
clamping and signed travel. During a drive, held and driven coordinates
are temporary equalities. Release clears the drive and restores hard-mate
freedom at the accepted placements and coordinates with their stops.
The caller can reevaluate refreshed local attachments at the committed
coordinates after a geometry edit.

A rejected drive preserves the complete accepted report. Rust returns
`RevoluteChainError` with applicable caller IDs. Python raises
`ValidationError` for invalid assembly records and `RevoluteChainError`
for other chain failures. [Rust API](../src/solve/revolute_chain.rs) ·
[Python type stub](../assur.pyi)
