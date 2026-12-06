# Idea: slider-crank-drive

- Status: Accepted (A) and implemented. See the [joint records](../adr/0008-revolute-and-slider-joints.md),
  [drive contract](../adr/0009-slider-crank-drive.md) and
  [analytic verification](../ROADMAP.md#slider-crank-verification).
- Raised: 2026-12-06
- Prompt (verbatim from the human): "$idea slider-crank drive and dead-centre branch policy"

## Problem

A CAD caller driving a closed linkage needs each accepted step to preserve
the joints and continue from the last accepted pose. At dead centre, a
slider target can describe two crank poses. If the solver silently chooses
a side, a retry or reversal can send the linkage in an unexpected direction.
The current shaft session drives one grounded-to-free angle. Its solver
appends a row for that one free body and checks driven rank six.
[Shaft drive contract](../adr/0005-shaft-spin-drive.md) ·
[Solver](../../src/solve.rs)

## Constraints it runs into

Use the charter's grounded planar linkage in 3D. Put the crank pivot at
the origin, give the crank radius 1 and the rod length 2, and use three
revolute joints with parallel +Z axes and a slider on the ground's +X
axis. Start at crank angle `θ = 0` with the slider at `x = 3`. The
crank pin is `(cos θ, sin θ, 0)`. With the slider ahead of that pin in
+X, the rod length gives `x(θ) = cos θ + √(4 − sin² θ)`.
[Cycle 2 acceptance](../../SEED.md#cycle-2--drive-a-closed-mechanism)

This gives `x = √3` at `π/2` and `x = 1` at `π`. Around `π`, equal
offsets on opposite sides give identical slider coordinates, with
`x(π + δ) = 1 + δ²/4 + O(δ⁴)`. The hard linkage remains locally
parameterized by `θ` because the rod's horizontal projection stays
positive. The exact hard-joint Jacobian has rank 17 across 18 free-body
columns, including at `π`. A crank-angle drive raises the rank to 18
there. A slider drive leaves rank 17 at the fold because `dx/dθ = 0`.
Its driven Jacobian has one instantaneous null direction, while holding
`x = 1` isolates the pose locally on this branch. The extended pose at
`θ = 0`, `x = 3` is the other fold and has the same rank distinction.

The caller supplies stable IDs, body-local joint geometry and a target
in radians or caller length units. Assur owns iteration, accepted state
and drive diagnostics. The caller owns selections, documents, undo and
the decision to apply a result. The checker measures joint geometry from
transformed attachments, independently of solver rows. The replay also
measures the driven coordinate and compares it with the analytic linkage.
The current model and checker support concentric and signed point-to-plane
distance mates. A revolute needs coincident attachment origins and aligned
axes. A slider needs axial translation with fixed relative orientation.
[Charter contracts](../../SEED.md#5-solve-and-verification-contracts) ·
[Implemented records](../DATA-MODEL.md) · [Checker ADR](../adr/0002-independent-checker.md)

## Options

### A — Local continuation with explicit rejection at the slider fold

Start each step at the accepted placements. Use the fixed authored length
scale `L` and the existing per-trial damped tangent penalty
`λ Σ (‖δt/L‖² + ‖δω‖²)` across free bodies. Keep the principal-angle
chart for a crank target, including the half-turn tie rule. Scale a slider
target row by `L`. Require the hard joints and the drive to meet their
geometric tolerances, and require the candidate to remain on the local
continuation from the accepted pose. The tangent penalty measures the size
of each trial update. The continuation rule governs which candidates
the session may accept.
[Pose update](../adr/0001-rigid-poses.md) · [Scaling and rank](../adr/0003-concentric-scaling-and-rank.md)

For a slider step, stay on the same local interval where `x(θ)` is
monotone. Near `π`, those intervals lie on opposite sides of the same
fold. Detect loss of drive authority from the scaled slider row along the
hard-joint null direction. A guard also needs to account for pose and
target tolerance, since a candidate can appear full rank slightly off
the fold while already satisfying the slider target within tolerance.
Reject a step when the requested target reaches the fold, or when the
step cannot stay on the same regular interval. Report singularity when
the drive loses rank and ambiguity when an outgoing side is unspecified.
Keep numerical exhaustion and stalling distinct from either, and reserve
an unreachable outcome for a target with supporting geometric evidence.
Use the closed form as an independent replay oracle.

Rejection preserves placements, measurements and the active target.
Release clears the drive at the accepted pose and recomputes hard-joint
freedom. To choose a side at dead centre, the caller can release the
slider drive if active and prescribe a crank angle. This adds typed drive
rejections and a release contract for the new joint coordinates in Rust
and Python. It needs no caller-supplied direction hint. About six to eight
plan steps for the joints, checker, session, bindings and replays.

### B — Accept the fold and let the caller choose the departure direction

Allow the slider to reach a checker-accepted singular pose and report its
driven instantaneous nullity and the ambiguity on departure. A subsequent
slider request that admits either side would need a direction hint, such
as the requested sign of crank motion relative to the registered revolute
coordinate. The caller can keep driving by slider position after choosing
a side. Assur must define and validate the hint, use it during continuation,
and preserve the accepted singular pose if the hinted step fails. About
eight to ten plan steps, including singular acceptance, hint semantics and
retry coverage on both sides.

### Do nothing

Keep batch placement and `ShaftSpinSession`. A caller could compute this
linkage's placements from the formula, supplying its own branch handling
and verification. No Assur API changes and zero plan steps. The Cycle 2
mechanism drive acceptance remains open.

## Recommendation

Choose **A**. Start with the one-DoF grounded linkage. A crank-angle drive
can traverse dead centre with a unique pose on the local branch, while a
slider drive should preserve the last pose when the target ceases to
identify a regular continuation. Choose **B** if a consumer trace requires
the slider drive to remain active at the fold and depart under slider
control.

Use these replay cases to verify the decision.

| Request | Expected result |
| --- | --- |
| Crank sweep from `0` through `π/2`, `3π/4`, `π`, `5π/4`, then back, using principal targets | Follow the same linkage branch through the angle wrap in both directions. Check every accepted pose and slider coordinate. Release at `π` in a separate trial and report one hard-joint DoF at the same placements. |
| Start on each side of `π`, drive the slider to `1.05` and `1.01`, then request `1` | Accept the regular steps on the starting side. Reject the fold target with the accepted report and target `1.01` intact. Retry with `1.005` and remain on that side. |
| Reach `π` under crank drive, release, then request slider target `1.01` | Report ambiguous departure and preserve the pose. In separate trials, prescribe crank targets on opposite sides and verify distinct crank poses with the same slider coordinate. |

Replay from Rust and an installed Python wheel. Compare native and Wasm
canonical reports, including the rejection reasons and shuffled inputs.
Verify hard-joint rank independently of acceptance and exercise the
fold guard in metres and millimetres. Include an intentionally corrupted
hard-joint candidate for the checker.

## Decision for the human

1. **Approve option A for Cycle 2?** Use the accepted pose and local
   continuation for both drives, reject slider steps at the fold or on
   ambiguous departure, and use a crank-angle target to choose the side.

Record the approved contract in an ADR with the two-sided replay and add
*dead centre* to the glossary as a pose where the slider coordinate
has zero first-order change along the crank's allowed motion. Describe
*drive* for both angular and linear coordinates when the API lands.

*Later*

- The maintainer approved the public joint and session records from the
  off-solution row probe and the fold guard from the two-sided replay.
  [Joint contract](../adr/0008-revolute-and-slider-joints.md) ·
  [Fold and interval rules](../adr/0009-slider-crank-drive.md#slider-interval-and-fold-band)
- ⚠ OPEN: The maintainer can revisit general drag, travel limits and
  branch hints when a [consumer trace](../ROADMAP.md#consumer-integration)
  exercises those operations.

### Arm trace follow-up

The [reduced arm replay](../../crates/assur-check/tests/consumer_trace.rs)
retains the bracket, servo and horn with revolutes 200 and 201. From the
accepted `0` hinge and `π/6` horn spin, request `π/4` at hinge 200. The
expected preview matches the recorded ArriX pose and keeps mate 201 at
`π/6`. The independent checker accepts both desired hard fits. The
shipped slider-crank and shaft sessions reject the arm's joint kinds at
construction, and the batch solve from the previous fitted pose leaves
the hinge at `0`. The first gap is an open-chain drive for a revolute.

The same trace requests `2π/3` with an authored upper bound of `π/2`,
releases at `π/2`, and confirms that decreasing the hinge to `π/4` is
available. ArriX verifies these interactions and commits the last preview
once. After the bracket edit, Assur can solve the edited hard mates from
release but drifts to `1.5987619175 rad` at the hinge and `0.4909434291 rad`
at the horn. The recorded result preserves `π/2` and `π/6`. An Assur drive
would need a way to express the retained coordinate when another joint
moves or the resolved geometry changes.
[Operation evidence](../ROADMAP.md#consumer-integration)

⚠ OPEN: The Assur maintainer decides whether to add an open-chain
revolute drive, how to express the unchanged horn coordinate, and
whether the caller or session applies authored stops and reports the
allowed direction. Use the `π/4` preview as the first acceptance case.
Then replay the clamp, inward continuation, release and edited reference
with the same pose and coordinate tolerances. The arm is regular through
this range and provides no evidence for a new branch-hint contract.

## Decision

1. **Approve option A for Cycle 2?** "I approve"
