# Plan: slider-crank-drive

- Started: 2026-12-06
- Milestone: [Cycle 2 analytic mechanism acceptance](../ROADMAP.md#cycle-2--drive-a-closed-mechanism)
- Origin: [Maintainer-approved option A](../ideas/slider-crank-drive.md#decision)

## Goal

A Rust or Python caller can start at a valid pose of a grounded planar
slider-crank, drive its crank through dead centre in either direction,
drive its slider on either side of dead centre, and release at the
accepted pose. A slider target at a fold or an ambiguous departure
returns a typed rejection and preserves the entire accepted report for
retry. The caller can choose an outgoing side with a crank-angle target.
The same authored linkage supports batch solve and independent checking.

## Non-goals

General drag, authored travel limits, caller-supplied branch hints,
winding counts, arbitrary closed mechanisms and general conflict or
redundancy attribution. The real multi-part consumer trace remains an
open Cycle 2 integration criterion. [Charter](../../SEED.md#cycle-2--drive-a-closed-mechanism)

## Design deltas

- Use caller-ID, body-local joint attachments. A revolute constrains
  coincident origins and same-sense axes and permits spin about that
  axis. A slider constrains perpendicular separation and fixes relative
  orientation while allowing axial translation. Measure revolute origin
  gap or slider lateral gap in caller length units, and revolute axis
  angle or slider relative orientation angle in radians. A registration
  around the crank pivot defines angular zero. Slider zero is the
  authored origin of the ground attachment, and the ground attachment's
  directed axis defines positive travel.
- The proposed joint boundary adds `RevoluteMate` and `SliderMate`
  variants to `Mate` in `MixedAssembly`. Reuse `AxisReference` for the
  revolute endpoints if the row probe supports it, and use an oriented
  attachment for each slider endpoint to define twist. Preserve the
  shared reference and mate ID namespaces, validation and ascending
  report order. Exercise `solve_mixed` and `assur_check::check_mixed`
  with the new records. Adding Rust enum variants affects downstream
  exhaustive matches, including matches on `Reference` and
  `ReferenceKind` if a new attachment variant is added. Document the
  required match arms and Python union additions. Existing constructors,
  mate semantics, homogeneous batch and checker entry points,
  `ShaftSpinSession` and the point helper retain their contracts.
  Assur introduces no persisted assembly or session schema.
- The proposed session boundary is `SliderCrankSession::new(&MixedAssembly, spec)`,
  `report()`, `drive_crank_to(angle, options)`,
  `drive_slider_to(position, options)` and `release()`, with Python
  counterparts. The spec identifies the grounded crank and slider
  joints by mate ID and supplies local angular registration. Validate
  the initial hard fit and rank and the supported inline planar loop
  of one ground body, three free bodies, three revolutes and one slider.
  Resolve the linkage by geometry and connectivity using caller IDs.
  The report carries placements, ordered hard-joint measurements,
  freedom, measured crank phase and slider coordinate, plus the active
  joint ID, target and signed error in that coordinate's units when
  driven. A successful request replaces the active drive. Release clears
  it at identical placements and recomputes hard-joint freedom. Input
  errors carry the responsible IDs where applicable. A drive rejection
  distinguishes singularity, branch ambiguity, iteration limit and
  stalling. An unreachable verdict requires a geometric certificate.
- Start every request from the accepted placements. Extend the fixed
  authored scale `L` to include new attachment origins. Assemble rows
  by mate ID and columns by free body ID, then append the temporary row.
  Retain the damped tangent penalty
  `λ Σ (‖δt/L‖² + ‖δω‖²)`. This penalty controls trial updates.
  Continuation controls acceptance. Use the existing nearest-lift
  principal-angle chart and half-turn tie rule for crank targets, and
  scale slider error by `L` in the iteration. Require hard-joint and
  target measurements to satisfy their respective physical tolerances.
  A successful drive has full rank on the 18 free-body columns.
- Use the slider row projected along the scaled hard-joint null
  direction to assess drive authority. Orient that direction by
  increasing crank angle so the projection's sign can identify the
  local side of a fold. Track the regular interval connected to the
  accepted pose. Bound the continuation between
  checkpoints as well as at the final pose. Use a fold margin that
  accounts for pose error, target tolerance and roundoff so a candidate
  slightly off dead centre cannot satisfy a fold target by tolerance.
  The production solver uses authored geometry and numerical
  continuation. The closed form in Acceptance belongs to the replay.
- The caller owns selections, documents, undo and application of
  placements. The Rust checker shares validated input records and
  tolerances and independently measures transformed geometry. Preserve
  the existing pose, rank, checker and shaft-drive contracts.
  [Rigid poses](../adr/0001-rigid-poses.md) ·
  [Checker](../adr/0002-independent-checker.md) ·
  [Scaling and rank](../adr/0003-concentric-scaling-and-rank.md) ·
  [Shaft drive](../adr/0005-shaft-spin-drive.md)

## Steps

- [x] Step 1 **[3]** — Probe joint rows and fold conditioning before
  freezing records. Deliver `tests/fixtures/slider-crank.json` and its
  Rust loader at `tests/fixtures/slider_crank.rs`. Add private
  joint-row evaluations and test both endpoint Jacobians off solution,
  including tilted frames and nonzero local offsets. Compare dimensionless
  entries with central differences at tangent step `1e-5` and absolute
  error at most `1e-9`. Measure hard rank and crank- and slider-augmented
  ranks at exact regular and folded poses, and record pivots and projected
  slider authority for samples on both sides approaching each fold.
  Include tolerance-sized perturbations that give a full-rank slider
  row while the measured target is already within tolerance of a fold.
  Check both unit systems. Record a candidate interval and tolerance
  guard and use the row evidence to settle the attachment and session
  record shapes. Run `cargo test --locked -p assur --lib slider_crank`.
  Include any test fixture referenced from the root crate in its
  [package include list](../../Cargo.toml).
- [x] Step 2 **[2]** — Record joint semantics in
  `docs/adr/0008-revolute-and-slider-joints.md` and index it. Wire the
  settled Rust reference and mate records through [validation](../../src/model.rs),
  endpoint resolution, the tested joint rows and `solve_mixed` in the
  [shared solver](../../src/solve.rs). Verify malformed endpoints,
  duplicate IDs and invalid local geometry. Verify a satisfied
  zero-budget report at the authored pose, and a batch solve from a
  small off-solution perturbation. Confirm hard rank on the analytic
  poses and retain existing shoulder attribution. Run
  `cargo test --locked -p assur --lib` and
  `cargo check --locked --workspace --all-features`.
- [x] Step 3 **[2]** — Extend `assur-check::check_mixed` to measure
  revolute and slider fits from the caller's placements in the
  [independent checker](../../crates/assur-check/src/lib.rs). Deliver
  `crates/assur-check/tests/slider_crank.rs` with analytic, batch and
  corrupted placements. Verify the violations in Acceptance and
  compare physical deviations to the batch measurements. Run
  `cargo test --locked -p assur-check --test slider_crank`.
- [x] Step 4 **[3]** — Deliver the Rust session and crank drive. Extend
  the shared trial loop to assemble a drive row in the sorted free-body
  columns and accept by the session's active equations and chart.
  Preserve the shaft's behavior through its existing entry point.
  Use the crank coordinate to continue along the accepted linkage
  branch across both folds, taking bounded intermediate trials when
  necessary. Test the sweep, release, malformed initial state,
  half-turn rejection and zero-budget retry. Compare every accepted
  pose with the independent checker and the analytic linkage. Run
  `cargo test --locked --workspace`.
- [x] Step 5 **[3]** — Complete the slider drive and record the
  continuation decision in `docs/adr/0009-slider-crank-drive.md` and the
  ADR index. Refine the Step 1 guard against the solved two-sided replay.
  Test targets whose tolerance bands reach the fold, rejection when
  leaving an accepted fold by slider target, and restoration of the
  same side on retry. Account for all continuation work in the
  caller's trial budget and commit state only on success. Run
  `cargo test --locked -p assur --lib slider_crank` and
  `cargo test --locked -p assur-check --test slider_crank`.
- [x] Step 6 **[2]** — Expose the joint records, session, reports and
  typed errors in `src/python.rs` and `assur.pyi`. Add
  `tests/python/test_slider_crank.py` using the shared JSON fixture.
  Verify the batch and interactive scenarios through the installed
  wheel, including snapshots, IDs and failed requests. Run
  `ASSUR_CHECK_PYTHON=3.10 tools/check-python.sh -p test_slider_crank.py`.
- [x] Step 7 **[2]** — Extend
  `crates/assur-check/examples/report-parity.rs` with the shared
  replay. Compare canonical placements, measurements, freedom,
  drive coordinate, target, error and outcome including rejection
  reasons. Assert state preservation and independent checker verdicts
  during each execution. Compare reordered records and equivalent
  quaternion signs and signed zeros in both unit systems.
  Record the consumer-visible API and Rust match changes under
  `Unreleased` in `CHANGELOG.md` and add a runnable README example.
  Run the full acceptance commands below, including the parity replay
  and README example through the shared gate.

## Step 1 evidence and record shapes

The [fixture](../../tests/fixtures/slider-crank.json) fixes caller IDs,
local attachments, grounded placement and tolerances. The
[probe](../../src/solve/slider_crank_probe.rs) uses the fixture's closed
form to construct placements and the production rank elimination to
recover normalized pivots and a unit hard-null tangent. The tangent
points toward increasing registered crank angle. Slider authority is
the dot product of that tangent with the scaled slider row.

Central differences at tangent step `1e-5` measured maximum entry
errors of `2.78e-11` for the revolute and `4.09e-11` for the slider.
Both checks perturbed every column of both endpoints at different
tilts with nonzero local offsets. The results agree in metres and
millimetres, with `L = 3 m = 3,000 mm` on the authored assembly.

| Exact crank angle | Hard rank | Crank rank | Slider rank | Hard pivot 17 | Crank pivot 18 | Slider pivot 18 | Signed slider authority |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| −π/2 | 17 | 18 | 18 | 0.577350 | 0.577350 | 0.333333 | +0.301511 |
| +π/2 | 17 | 18 | 18 | 0.577350 | 0.577350 | 0.333333 | −0.301511 |
| 0 | 17 | 18 | 17 | 0.666667 | 0.666667 | 0 | 0 |
| π | 17 | 18 | 17 | 0.666667 | 0.666667 | 0 | 0 |

| Fold | Absolute phase offset in radians | Slider pivot 18 | Absolute slider authority | Slider gap from fold in metres |
| --- | ---: | ---: | ---: | ---: |
| Extended | 1e-1 | 4.985425e-2 | 4.272261e-2 | 7.489068e-3 |
| Extended | 1e-2 | 4.999854e-3 | 4.285579e-3 | 7.499891e-5 |
| Extended | 1e-3 | 4.999999e-4 | 4.285713e-4 | 7.499999e-7 |
| Extended | 1e-4 | 5.000000e-5 | 4.285714e-5 | 7.500000e-9 |
| Extended | 5e-9 | 2.500000e-9 | 2.142857e-9 | 0 (rounded) |
| Retracted | 1e-1 | 1.670136e-2 | 1.432385e-2 | 2.502603e-3 |
| Retracted | 1e-2 | 1.666701e-3 | 1.428610e-3 | 2.500026e-5 |
| Retracted | 1e-3 | 1.666667e-4 | 1.428572e-4 | 2.500000e-7 |
| Retracted | 1e-4 | 1.666667e-5 | 1.428571e-5 | 2.500000e-9 |
| Retracted | 5e-9 | 8.333333e-10 | 7.142857e-10 | 0 (rounded) |

The values are the same to the precision shown on either side of a
fold. The authority is positive before the extended fold and after the
retracted fold in increasing phase. The opposite sides have negative
authority. The final hard and crank pivots stay above 0.665 in these
approaches.
At `5e-9 rad` all poses are within the linear and angular tolerances of
the folded pose while each slider pivot remains above the `1e-10` rank
cutoff. The `1e-4 rad` samples show the same gap overlap with measurable
nonzero travel from the fold.

Use `AxisReference` for each `RevoluteMate` endpoint. Three scaled
origin-gap rows and three same-sense axis chord rows preserve the
rotation about the axis. Use `FrameReference { id, body, origin,
rotation }` for each `SliderMate` endpoint. The local orientation is a
scalar-first unit quaternion with +X along travel and +Z fixing twist.
Combine three scaled lateral cross-product rows and two three-component
chords for frame +X and +Z. This leaves five independent constraints
at a satisfied slider. Measure the lateral gap and full relative rotation
angle. For the temporary slider coordinate, use the signed axial
projection of the endpoint origin separation, with the ground frame
establishing zero and positive travel. The existing crank-angle
geometry evaluates the crank coordinate about the grounded revolute.

Shape the session spec as `SliderCrankSpec { crank_mate, slider_mate,
ground_direction, crank_direction }`. The two mate IDs identify
the grounded joints, and the two body-local directions register the
crank phase. Report placements, ordered `MateReport` values,
`FreedomReport`, `crank_phase`, `slider_position` and an optional
active drive record with coordinate kind, `mate`, `target` and signed
`error`. The latter two fields use radians for a crank drive and
caller length units for a slider drive. Use the existing `SolveOptions`.
Steps 2 and 5 record the public joint and session contracts.

For the Step 5 interval candidate, use a lifted phase interval
bounded by the consecutive folds around the accepted pose. In the
supported inline geometry, parallelism between the crank arm and the
ground slider direction identifies the two fold phases. Keep the rod's
axial direction on the accepted side and confirm the signed slider
authority throughout continuation. Bound the full trial arc before
accepting a checkpoint. With `g = L (J_slider n)/(J_crank n)` and
`|dg/dθ| ≤ K` in the interval, equal endpoint signs and
`min(|g_a|, |g_b|) > K |θ_b − θ_a| / 2 + E_g` certify the sign between
phase checkpoints after allowing derivative error `E_g`. Subdivide
when the bound is inconclusive. The trial retraction also needs a
phase bound if its intermediate poses can leave the checkpoint phase
span. For an inline branch with crank length `a` and rod length `b > a`,
the positive lower bound `h = sqrt(b² − a²)` on the magnitude of the
rod's axial projection gives the candidate
`K = a + 2a²/h + a⁴/h³` by differentiating the rod length constraint.

In caller units, reject a target whose tolerance band overlaps
`[x_fold − E_fold, x_fold + E_fold]`. Estimate `E_fold` from the
hard-fit positional and angular error propagated to the slider
coordinate, plus roundoff and any unresolved fold-bracket width.
Use the scaled ratio of those bounds to `L` in the numerical tests.
With a certified folded start and two outgoing solutions, report
branch ambiguity on a slider departure. With a certified fold band
that overlaps a target from the regular side, report singularity.
Step 5 must establish the bounds from authored geometry and test them
against the solved two-sided replay. Failure to establish the bounds
within the trial budget remains a numerical rejection.

## Step 2 evidence

The maintainer approved the Step 1 joint and session record shapes.
[ADR 0008](../adr/0008-revolute-and-slider-joints.md) records the joint
contract. Step 5 records the session contract.

The Rust batch entry point reports the authored and analytic poses
as satisfied without trials and gives hard rank 17 at the two regular
samples and both folds. It converges from a small translation and tilt
on all three moving bodies. The checks cover metre and millimetre
assemblies, ID ordering, malformed joint data and the distinction
between a revolute axial gap and slider twist. The workspace tests
also verify existing shoulder attribution. The checker returns a
typed unsupported-mate error for the new joint kinds until Step 3
adds its independent measurements.

## Step 3 evidence

The independent checker measures revolute origin gaps and directed axis
angles, and slider lateral gaps and relative quaternion angles. It accepts
analytic poses at ±π/2 and both folds in metres and millimetres. Independent
and batch deviations agree to within `1e-12 m` (`1e-9 mm`) and `1e-12 rad`
at the perturbed starting pose and the solved pose. The two corruptions
identify exactly the expected joints. The checks also exercise a slider
with nonzero local offsets and composed body and attachment orientations.
[Checker tests](../../crates/assur-check/tests/slider_crank.rs)

## Step 4 evidence

The crank drive keeps one principal-angle chart for the entire request.
It spaces continuation targets at most π/4 apart, restricts trial phases
to within π/2 of the preceding accepted checkpoint and requires the rod's
projection along slider travel to retain its starting sign. The supported
inline linkage has a rod longer than its crank radius, so that projection
can identify the branch through both dead centres. All checkpoints share
one trial budget. The session commits only after the final checkpoint
satisfies the hard joints and the crank target at rank 18.

The Rust replay compares the sweep, reversal and release with the
independent checker and the analytic poses in metres and millimetres
under both the identity and a rotated, translated world frame. It also
checks the half-turn tie, invalid targets, malformed and rank-deficient
starts, and preservation of the accepted report when the budget expires
before or after an intermediate checkpoint. Renumbered and reversed
joints exercise the sorted crank columns and authored slider zero.
[Session](../../src/solve/slider_crank.rs) ·
[Checker replay](../../crates/assur-check/tests/slider_crank.rs)

## Step 5 evidence

The maintainer approved the Step 5 guard and margin on 2026-12-06.
The [continuation decision](../adr/0009-slider-crank-drive.md) derives the
interval sign from the crank and rod geometry and bounds the crank and rod
projections throughout each damped retraction. The fitted candidate must
also agree with the signed slider authority from the scaled hard null
direction. The fixture's fold target margin is about `1.824e-7 m`.
The solved replay rejects targets `1.8e-7 m` and accepts targets `2.0e-7 m`
inside either fold. It also rejects the measured position of a solved crank
pose `1e-4 rad` from a fold. The checks cover both outgoing directions, both
unit systems, a common rigid world-frame change, an opposite rod assembly
branch and angle registration away from the folds. Budget, fold, off-interval
and invalid-target rejections preserve the full report. Same-side retry
restores progress, and a crank target selects either departure from a fold.
[Checker replay](../../crates/assur-check/tests/slider_crank.rs)

## Step 6 evidence

The Python session follows the shaft binding's keyword-only
`max_iterations` option and returns snapshots of each accepted state.
Assembly validation raises `ValidationError`. Invalid linkage or drive
inputs raise `SliderCrankError` with a kind and applicable caller IDs.
A well-formed rejected request raises `SliderCrankRejected` with a
`SliderCrankRejection` reason.

The installed abi3 wheel on CPython 3.10.18 passed the shared fixture
replay in metres and millimetres. It covers batch fit and correction,
caller ID ordering, crank reversal and wrap, two-sided slider approaches,
release at both folds, typed rejections and retry from an unchanged
report. The full installed-wheel Python suite passed all 22 tests.

## Step 7 evidence

The [canonical replay](../../crates/assur-check/examples/report-parity.rs)
covers crank sweep and reversal, slider approach and departure on both
sides of each fold, release, rejection and retry, and independent
checker detection of both corrupted poses. Each sequence produces the
same report bytes with reversed records and equivalent quaternion signs
and signed zeros. The digest includes the per-body freedom at dead
centre, where instantaneous slider travel vanishes while the released
mechanism still has one degree of freedom.

The focused Rust and checker suites, the shared gate on CPython 3.13.14,
the installed-wheel suite on CPython 3.10.18 and the isolated Rust 1.85.0
workspace suite with all features passed. The README examples ran against
both installed wheels. Native and WASI report SHA-256 digests matched.

| Units | SHA-256 |
| --- | --- |
| Metres | `85349fe1774552453650d0016f30694fec6a496358399afbf6adf51c6e120f71` |
| Millimetres | `c0318a23d0e479080fe625ef86c961563337a24c62259124d64103005c8d5951` |

## Acceptance

The shared fixture uses metres and radians. In the millimetre replay,
multiply all lengths, length targets and length tolerances by 1,000.
Use inclusive linear tolerance `1e-8 m` or `1e-5 mm`, and angular
tolerance `1e-8 rad` in both. Ground body 10 at the identity, with
crank 20, rod 30 and slider 40 initially at translations `(0,0,0)`,
`(1,0,0)` and `(3,0,0)`, respectively, and identity orientations.
Each origin and direction below is body-local.

| Mate | Kind | Endpoint A (ref, body, origin) | Endpoint B (ref, body, origin) |
| --- | --- | --- | --- |
| 200 | Revolute +Z | 11, 10, (0,0,0) | 21, 20, (0,0,0) |
| 201 | Revolute +Z | 22, 20, (1,0,0) | 31, 30, (0,0,0) |
| 202 | Revolute +Z | 32, 30, (2,0,0) | 41, 40, (0,0,0) |
| 203 | Slider +X, with +Z fixing twist | 12, 10, (0,0,0) | 42, 40, (0,0,0) |

Use +X on the ground and crank for angular zero at mate 200.
In ground coordinates the analytic crank pin is
`P = (cos θ, sin θ, 0)`. The slider origin is `S = (x,0,0)`,
where `x = cos θ + √(4 − sin² θ)`. The rod origin is `P`
and its +X direction is `(S − P)/2`. Crank +X follows `P`
and slider orientation stays aligned with ground. Compare the
transformed origins and orientations to this oracle within
`1e-7 m` (`1e-4 mm`) and `1e-7 rad`. Use the requested crank
angle for crank drive and independently measure the angle and
select the expected side of the analytic branch for slider drive.
Check signed target error independently in its own units.

At every accepted or released pose, assert that body 10 retains
its authored placement, the rotations are proper and the checker
accepts all four mates with the specified endpoint IDs. Both the
checker and solver's hard-joint deviations must meet the physical
tolerances above. On the exact analytic poses, the hard rank is
17 with one mechanism DoF at regular samples and at both dead
centres. In the regular undriven case bodies 20, 30 and 40 each
have one local DoF. Ground has zero and the floating-components
map is empty. A crank row gives rank 18 even at a fold. A slider
row gives rank 18 at regular samples and rank 17 at a fold in the
row probe. A successful drive gives rank 18 and zero mechanism
and per-body DoF. Release gives rank 17 and one mechanism DoF at
unchanged placements.

| Replay | Assertions |
| --- | --- |
| Crank sweep and reversal | From zero drive `π/2`, `3π/4`, `π`, `−3π/4`, then reverse through `−π`, `3π/4`, `π/2`, `0`, `−π/4`. Verify the sign of the accepted angular increments on the crossings, `x = √3` at `π/2` and `x = 1` at `π`. In a separate trial release at `π` and retain the same placements and coordinate measurements. |
| Slider approach from either side of the retracted fold | Seed via crank targets `±3π/4` in separate trials. Drive to `1.05` then `1.01`. Target `1` returns singularity and preserves the full report including target `1.01`. Retry at `1.005` on the same side. Exercise a tolerance-overlap target such as `1 + 0.5 × linear_tolerance` in metre coordinates and convert it to millimetres. Reject it as within the fold margin. |
| Slider approach at the extended fold | Seed via crank targets `±π/4` and accept `2.95`, then `2.99`. Target `3` returns singularity. Retry at `2.995` on the starting side. |
| Ambiguous departure | Crank to `π`, release, and request slider target `1.01`. Assert branch ambiguity and unchanged report. In separate trials drive crank to `π − 0.1` and `−π + 0.1`. Verify distinct poses on opposite sides and equal slider coordinates within the oracle bound. Check analogous departure from `0` toward `x = 2.99`. |
| Chart, budget and invalid requests | From zero, a crank request of `π` or `−π` returns branch ambiguity. After accepting `π/2`, request `3π/4` with zero trials and expect iteration limit. Preserve the full report and retry with the default budget. Reject a non-finite target as invalid with the same state preservation. Check an off-interval request in the numerical tests and require rejection without jumping to the opposite side. |
| Independent corruptions | At the extended pose translate rod 30 by `1e-3 m` along +Y. The checker rejects exactly 201 and 202, with that linear gap and zero angular error. Separately rotate slider 40 by `0.01 rad` about its own +Z at its origin. The checker rejects exactly 203 with zero linear gap and a `0.01 rad` orientation deviation. |

In Rust, also replay under a common nontrivial rigid change of world
frame and compare in ground coordinates. Replay the interactive cases
through both Rust and the installed Python wheel. Run the independent
checker and native/Wasm canonical replay with the same authored IDs,
including rejection reports and input permutations. Keep fixture
construction and the analytic oracle independent of consumer kernels.

```sh
cargo test --locked -p assur --lib slider_crank
cargo test --locked -p assur-check --test slider_crank
ASSUR_CHECK_PYTHON=3.13 tools/check.sh
ASSUR_CHECK_PYTHON=3.10 tools/check-python.sh
cargo +1.85.0 test --locked --workspace --all-features
```

## Docs to update on completion

- Record verified analytic replay evidence in [Cycle 2](../ROADMAP.md#cycle-2--drive-a-closed-mechanism)
  and leave the consumer trace criterion open. Update [AGENTS.md](../../AGENTS.md)
  with the public Rust and Python capabilities.
- Update [Architecture](../ARCHITECTURE.md) and [Data model](../DATA-MODEL.md)
  with solver/checker ownership, joint conventions, session state, error
  units and continuation behavior. Define *dead centre* and extend
  *drive* in the [glossary](../../GLOSSARY.md).
- Link the new ADRs from the [ADR index](../adr/README.md) and from
  [the shaft drive ADR](../adr/0005-shaft-spin-drive.md) where it points
  to the open Cycle 2 decision. Link the earlier drive ideas to the
  durable decision. Update [README](../../README.md) and
  [CHANGELOG](../../CHANGELOG.md) with the verified public surface.

## Open questions

- ⚠ OPEN: The maintainer revisits general drag, travel limits and
  branch hints when a real consumer trace needs them. These remain
  in the [idea](../ideas/slider-crank-drive.md#decision-for-the-human).
