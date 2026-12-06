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
| `ConcentricMate` | A caller ID and two axis reference IDs. The axes must lie on the same line and point the same way. |
| `SignedPointPlaneDistanceMate` | A caller ID, a plane reference ID, a point reference ID and a finite signed target in assembly length units. Positive distance points along the plane normal. |
| `Tolerances` | Two positive, finite inclusive bounds, one in the assembly's consistent length units and one in radians. |

Body, reference and mate IDs are unsigned 64-bit values and must be
unique within their respective namespaces. In `MixedAssembly`, axes,
planes and points use the same reference namespace, and both mate kinds
use the same mate namespace. Rust wraps the concrete records in
`Reference` and `Mate`. Python accepts the concrete records in each list.
The homogeneous `Assembly` serves concentric batches.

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
angular deviation is absent. A deviation is also absent if its evaluation
fails or the result lies outside floating-point range.
[Signed distance contract](adr/0004-signed-point-plane-distance.md)

The independent Rust checker accepts caller-supplied placements through
`assur_check::check` or `assur_check::check_mixed`. The mixed measurement
reports an optional angular deviation, and an out-of-range measurement
returns `CheckError::NonFiniteMeasurement` with the mate ID.
[Checker API](../crates/assur-check/src/lib.rs)

A satisfied report includes the scaled equality Jacobian rank and its
instantaneous nullity, plus each body's local DoF. An inconclusive solve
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
