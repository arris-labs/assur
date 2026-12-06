# Idea: cycle-1-freedom-acceptance

- Status: Accepted (A) → [plan](../plans/cycle-1-freedom-acceptance.md)
- Raised: 2026-12-06
- Prompt (verbatim from the human): "continue"

## Problem

The shaft replay passes. The [Cycle 1 review](../ROADMAP.md#cycle-acceptance)
found two remaining charter requirements. A caller needs evidence that
coincident points leave three rotational freedoms. A caller reading the
freedom of a disconnected assembly needs to distinguish each floating
component's common rigid motions from its internal mobility.

## Constraints it runs into

Preserve the shipped fixed-orientation helper, caller IDs and existing
mechanism and per-body DoF meanings. Keep the fixture independent of
consumer geometry and the checker independent of the solver's equations
and convergence flags. Compare the Rust and installed Python results and
exercise native/Wasm canonical ordering.
[Charter](../../SEED.md#cycle-1--seat-and-rotate-a-shaft) ·
[Freedom contract](../../SEED.md#5-solve-and-verification-contracts) ·
[Rank contract](../adr/0003-concentric-scaling-and-rank.md)

The point case grounds body 10 with its target at world `(5, 0, 2)`
and attaches an offset point to initially displaced and tilted body 20.
The solved world point must meet the target and the equality Jacobian
must have rank 3. Independently rotate about the coincident point and
verify that the two points stay together. The offset makes the
rotational Jacobian block observable away from the solution.

The disconnected case copies the concentric fixture into a floating
pair (bodies 30 and 40, mate 120). Combined with bodies 10 and 20 and
mate 100, it gives rank 8 and mechanism DoF 10. The floating pair
contributes six common motions and two internal freedoms. Also cover an
isolated free body and a self-mate so grouping follows body connectivity
even when the equality contributes zero rank.

## Options

### A — Verify coincidence with existing batch mates

Give body 10 three mutually perpendicular planes through the target and
constrain one moving point to zero signed distance from each. The three
equalities have the same exact solution set as point coincidence. The
checker reports three mate IDs and acceptance uses three independent
linear bounds. Use the existing batch API in Rust and Python and keep
the helper regression alongside this case. One plan step with a shared
fixture and replay.

A Rust probe used planes 11–13, moving point 21 at local `(2, 0, 0)` m
and mates 110–112. Starting at `(3, -1, 4)` m with a 30° tilt about +Y,
it solved at rank 3 with body DoF 0 and 3. The independent checker accepted
the solve and three constructed half-turn poses with the moving point
fixed at the target, in metres and millimetres.

For disconnected freedom, extend the existing Rust and Python freedom
report with floating components keyed by lowest body ID. Include member
IDs, common rigid DoF and internal DoF. Use the authored mate graph for
membership and evaluate component rank with the existing scaled Jacobian
and rank cutoff. Keep isolated bodies and deterministic member order.
Allow two or three plan steps for the rank contract, bindings and replay.

### B — Add an explicit point coincidence mate

Keep the component reporting from A. Add a dedicated mixed mate taking
two point reference IDs. It gives callers one mate ID and a Euclidean
distance to compare to the linear tolerance. Specify the three residual
rows and their derivatives, extend the Rust mate enum, and add independent
measurements, a Python binding and a parity replay. Allow three or four
steps for the mate in addition to the component steps.

### Do nothing

The verified shaft edits remain usable. Both acceptance items stay open.

## Recommendation

Choose A. It exercises free rotation through the existing solver and
checker and leaves a public point mate available for a consumer that
needs a single mate ID and a Euclidean error bound. Record the component
ordering and rank contract in an ADR before publishing the report fields.

## Decision for the human

1. **Point coincidence acceptance.** Approve option A's three-plane
   fixture, or choose B to add a first-class point coincidence mate?
2. **Floating component reports.** Approve extending Rust and Python
   freedom reports with ordered floating component membership, common
   rigid motions and internal DoF?

## Decision

The maintainer approved option A and the floating component report on
2026-12-06.
