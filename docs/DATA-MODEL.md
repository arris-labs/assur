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
| `ConcentricMate` | A caller ID and two axis reference IDs. The axes must lie on the same line and point the same way. |
| `Tolerances` | Two positive, finite inclusive bounds, one in the assembly's consistent length units and one in radians. |

Body, reference and mate IDs are unsigned 64-bit values, checked for
uniqueness within their respective record types. The solver returns a
typed `ValidationError` for malformed records and includes the relevant
caller IDs where applicable. Python raises a `ValidationError` subclass
of `ValueError` with a `kind` and optional body, reference, mate and pose
error fields. [Rust model](../src/model.rs) · [Python type stub](../assur.pyi)

## Solve reports

Placements and per-body freedom are keyed by body ID in ascending order.
Mate reports are ordered by mate ID and carry their endpoint reference and
body IDs. The linear deviation measures the second axis origin's distance
from the first line. The angular deviation measures the angle between the
directed axes. A deviation is absent if its evaluation fails or the
result lies outside floating-point range.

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
The planned shoulder mate 101 removes axial travel by setting the signed
distance to the shoulder plane to zero.
[Shaft acceptance](ROADMAP.md#cycle-1--seat-and-rotate-a-shaft)
