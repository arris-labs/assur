# Data model

## Implemented

`coincident_point_translation(fixed, moving)` accepts two triples in a
common coordinate frame and returns `fixed - moving`. The shipped example
moves `(1, 3, 2)` to `(5, 0, 2)` with translation `(4, -3, 0)`.
Rust distinguishes non-finite inputs from a non-finite result caused by
overflow. Python exposes both as `ValueError`. [Public Rust API](../src/lib.rs) ·
[Python type stub](../assur.pyi)

## Planned assembly records

Body records use caller IDs and local-to-world placements. References
carry the owning body ID and body-local geometry. Mates identify the
references and the geometric relationship to enforce. Each assembly
uses consistent caller length units and angles in radians.

In the shaft fixture, housing 10 is grounded. Its bore passes through
`(5, 0, 2)` along +Z and its shoulder plane passes through that point.
Shaft 20 has an axis through its local origin along +Z and a seat point
at the origin. Mate 100 aligns the axes in the same sense and leaves
axial travel and spin. Mate 101 removes axial travel by setting the
signed distance to the shoulder plane to zero.

Reports will carry placements, measured mate status and local remaining
freedom in caller IDs. Pose encoding, residual scaling, numerical rank
thresholds and blame guarantees are kickoff decisions for ADRs.
[Shaft acceptance](ROADMAP.md#cycle-1--seat-and-rotate-a-shaft) ·
[Kickoff decisions](../SEED.md#9-decisions-at-kickoff)
