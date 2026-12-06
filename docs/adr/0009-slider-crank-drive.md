# 0009. Slider-crank drive

The maintainer approved local continuation with explicit slider fold and
departure rejections for Cycle 2. [Approved proposal](../ideas/slider-crank-drive.md#decision)

The [analytic fixture](../../tests/fixtures/slider-crank.json) has a grounded
crank pivot, three revolutes, a directed slider, a crank radius of 1 m and a
rod length of 2 m. The crank can pass both dead centres. At either dead centre,
a slider target toward the interior permits two outgoing crank directions.
The [row probe](../../src/solve/slider_crank_probe.rs) gives hard rank 17 at
both folds. An appended crank row gives rank 18 there. A slider row loses
rank exactly at the fold but can recover numerical rank inside the linear
tolerance of the fold. At `1e-4 rad` from the extended and retracted folds,
the slider gaps were `7.50e-9 m` and `2.50e-9 m`, respectively, within the
fixture's `1e-8 m` tolerance. The driven pivots were about `5.00e-5` and
`1.67e-5`, both above the `1e-10` rank cutoff.

## Session

`SliderCrankSession::new(&MixedAssembly, SliderCrankSpec)` starts at the authored
placements. The spec supplies the grounded crank and slider mate IDs and
body-local crank zero registrations. The session resolves one ground body and
three moving bodies by their joint connectivity. It requires the pin origins
and axes to describe an inline planar linkage with a rod longer than the
crank radius, a fitted start and hard rank 17. The sign of the rod's axial
projection chooses its assembly branch.

`drive_crank_to` takes a finite principal angle in `[-π, π]` and uses the
[shaft drive's nearest-angle chart](0005-shaft-spin-drive.md). A half-turn tie
returns `BranchAmbiguity`. A request can solve intermediate crank targets at
most π/4 apart in the same chart. Each trial stays within π/2 of its checkpoint
and retains the rod's axial sign. A crank target can cross dead centre.

`drive_slider_to` takes a finite position in caller length units. Travel is
the signed origin separation along the grounded slider frame's +X. The
grounded attachment defines zero regardless of authored endpoint order.
The temporary row measures the scaled travel error with a Jacobian in the
moving endpoint's columns. Both drives append their row to the sorted hard
equations and use the damped tangent updates of
[ADR 0003](0003-concentric-scaling-and-rank.md).

The report contains placements, ordered hard-joint measurements, equality
freedom, principal crank phase and slider position. The active drive records
coordinate kind, mate ID, target and signed measured-minus-target error in the
coordinate's units. A successful request replaces the active drive and must
satisfy the hard and target tolerances at driven rank 18. Release clears the
drive and recomputes hard-joint freedom at identical placements. Every
rejection preserves the entire accepted report. All damped trials, including
trials that fail a continuation guard and trials at intermediate crank
targets, share the request's trial budget.

## Slider interval and fold band

The maintainer approved the interval guard and fold margin on 2026-12-06
after reviewing the solved two-sided replay.

Let `a` and `b` be the crank and rod lengths divided by the fixed authored
length scale `L`. The two geometric folds occur when the crank arm is
parallel to slider travel. Their positions in scaled slider coordinates are
`z + s b ± a`, where `z` is the axial offset from the authored slider zero to
the pivot after accounting for the carriage pin offset, and `s` is the
accepted rod's axial sign.

Within either open half turn between those folds, the sign of the crank arm's
transverse projection identifies the regular interval. To see the monotonicity,
let `θ` be geometric phase increasing about the grounded crank axis from the
positive slider direction. The rod's axial magnitude `q` satisfies
`q² = b² − a² sin²θ > a² cos²θ`. Differentiating the pin closure gives travel
slope `−a sinθ (1 + s a cosθ/q)`. The factor in parentheses is positive on
either rod branch. This gives the nominal interval sign directly from
geometry and leaves the travel solve to the damped iteration.

For each trial, project the normalized crank arm onto the transverse
direction and the normalized rod arm onto slider travel, with the accepted
signs. For either vector, let `m` be the smaller of the two signed endpoint
projections and `ω` its rotation increment. The retraction follows a fixed axis
through angle at most `‖ω‖`. Along this arc the second derivative of either
projection with respect to the normalized arc parameter is bounded by
`‖ω‖²`, so the projection throughout the arc is at least `m − ‖ω‖²/8`.
Require this bound to exceed the crank guard `μ = 4(α + p)` or the rod
roundoff allowance `p = 64 ε`, respectively, where `α` is angular tolerance
and `ε` is f64 machine epsilon. The iteration can try a smaller correction by
increasing damping. A fitted candidate also requires the slider row
projected onto the scaled hard-joint null direction, divided by the
projected crank row, to agree with the interval sign of the travel slope.
An alternative was to sample the slope and subdivide checkpoints using a
bound on slope variation. The inline pin geometry supplies the slope sign
over the entire interval, and the retraction bound covers the full trial
arc, so no additional checkpoint solves are needed for a slider request.

For the position guard, let `δ = linear tolerance / L`, and let `f` and `c`
be the scaled magnitudes of the ground-frame offset from the pivot and
carriage pin offset from the moving slider frame. The total ground-to-slider
reach is bounded by `R = a + b + 3δ + f + c`. The scaled closure allowance is
`e = 4δ + α(a + c + R) + 8p(1 + R)`. It includes three pin gaps, slider
lateral gap, crank tilt, carriage pin error due to orientation, the
possible change of measurement axis when the hard slider endpoints are
reversed, and roundoff in the authored inline geometry and measurements.
The error in the rod's squared transverse projection is at most
`e(2a + e)`. The exact axial magnitude at a given phase is at least
`h = √((b − a)(b + a))`. The actual and nominal axial projections have the
same sign, so their difference is at most `e(2a + e)/h` in magnitude.
The fold position allowance is therefore `E = e + e(2a + e)/h`.
The authored geometry gives both fold coordinates directly.

- Return `Singularity` when the target's tolerance band intersects either fold
  band. Equivalently, its distance to a computed fold is at most `E + δ`.
- A start with crank transverse projection at most `μ` in magnitude is
  classified at a fold if its travel lies within
  `E + 2(a + a²/b)μ²` of that fold. The extra term bounds the travel
  variation over the phase allowance. A target whose band lies wholly inside
  the regular travel range then returns `BranchAmbiguity`. A crank target can
  choose either outgoing side.
- An unconfirmed near-fold start, overlapping guard bands or an off-interval
  target returns `Stalled`. If the iteration reaches its trial budget
  before it finds a certified result, it returns `IterationLimit`. The
  session provides no general unreachable, authored travel limit or
  branch-hint outcome.

The [checker replay](../../crates/assur-check/tests/slider_crank.rs) exercises
both sides of each fold in metres and millimetres, including a rotated and
translated world frame. On the fixture the target guard is about
1.824 × 10⁻⁷ m. Targets 1.8 × 10⁻⁷ m inside the regular range are rejected
and targets 2.0 × 10⁻⁷ m inside are accepted at rank 18. The replay includes
solved crank poses 10⁻⁴ rad from each fold whose measured positions fall in
the guard band, shortened-budget failures, same-side retries and distinct
crank-selected departures from each fold. An independently measured replay
also covers the opposite rod assembly branch and an offset angle registration.
