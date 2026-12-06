# Plan: concentric-mate

- Started: 2026-12-06
- Milestone: [Cycle 1, concentric mate 100](../ROADMAP.md#cycle-1--seat-and-rotate-a-shaft)
- Origin: [Option A](../ideas/start-with-concentric-solve.md#decision), approved on 2026-12-06

## Goal

A caller supplies a grounded housing, a displaced and tilted shaft, and
one same-sense concentric mate. The Rust API and installed Python wheel
return a pose with aligned axes, independent measurements that pass,
and two remaining freedoms for the shaft and mechanism.

## Non-goals

Shoulder seating, redundancy and conflict attribution, interactive drag
and drive, floating-component mobility, and additional mates belong to
later Cycle 1 work. Assembly documents and topology repair stay with
the caller.

## Design deltas

Add a batch solve through the `assur` facade and its Python binding.
The first records cover caller-owned body, reference and mate IDs,
local-to-world rigid placements, body-local directed axes, tolerances,
typed validation failures and a solve report. Preserve the existing
`coincident_point_translation(fixed, moving)` behavior in both languages.

Give `assur-check` access to the assembly records and candidate
placements through the public model. Its measurements use geometry and
tolerances independently of solver residuals, Jacobians and outcomes.
Keep the replay fixture format internal to verification.

Write ADRs for the pose representation, update convention and canonical
encoding, the checker boundary, and residual scaling, tolerances and rank.
[Kickoff decisions](../../SEED.md#9-decisions-at-kickoff)

Step 1 records the [pose representation and canonical encoding](../adr/0001-rigid-poses.md)
and the [independent checker boundary](../adr/0002-independent-checker.md).
Step 2 extends the pose ADR with the world-frame update and records the
[concentric residuals, scaling and rank](../adr/0003-concentric-scaling-and-rank.md).
Step 4 uses one [replay example](../../crates/assur-check/examples/report-parity.rs)
for native and `wasm32-wasip1`. Its transcript uses the pose bytes from
ADR 0001 and records diagnostic rows in solver order with exact floating-point
bits for the deviations and positive zeros. The zero-budget replay adds mate
101 with reversed endpoints to exercise ordering across different violations.
Both targets produced matching SHA-256 digests in metres and millimetres
with Wasmtime 50.0.4. The shared gate now executes the comparison.

Step 5 exposes the assembly records as read-only Python classes and
calls the Rust solver through `solve(assembly, *, max_iterations=None)`.
The report exposes a typed outcome and an optional inconclusive reason.
Malformed assembly records raise `ValidationError`, a `ValueError`
subclass that exposes the validation kind and any associated caller IDs.

## Steps

- [x] Step 1 **[2]** — Define the minimal assembly and pose records and
  their validation. Record the pose encoding and checker boundary in ADRs.
  Add the shared fixture at `tests/fixtures/concentric.json`, with a reader
  and independent measurements in `assur-check`. Test known aligned,
  displaced and flipped candidates and check the measured deviations and
  caller IDs in the trace. Run
  `cargo test --locked -p assur-check --test concentric`.
- [x] Step 2 **[3]** — Derive the pose update, linear and angular residuals,
  scaling and rank test against the fixture in metres and millimetres.
  Record the tangent frame and update side, convergence and rank thresholds,
  and behavior near rank loss in the ADRs. Implement the residuals and
  analytic Jacobian. Compare with finite differences at displaced and tilted
  poses using the same update convention. Verify rank 4 at the hand-authored
  aligned pose. Run `cargo test --locked -p assur --lib concentric`.
- [x] Step 3 **[3]** — Add the f64 damped least-squares batch solve.
  Report stable placements, separate measured deviations, local freedom
  and a distinct inconclusive outcome for exhausted iterations. Check solved
  poses through the independent checker. Exercise malformed input, a zero
  iteration budget and permutations of the body and reference records in
  `cargo test --locked -p assur-check --test concentric`.
- [x] Step 4 **[3]** — Replay the fixture on native and Wasm from the same
  source. Canonically encode placements and diagnostic order, including
  equivalent rotation inputs and shuffled records. Add
  `tools/check-report-parity.sh` for the executed digest comparison, run it
  in the shared gate and install Wasmtime and the `wasm32-wasip1` target in
  the release verification job. Document the prerequisites in the Git rules.
- [x] Step 5 **[2]** — Bind the same batch solve in PyO3 and extend
  `assur.pyi`. Add `tests/python/test_concentric.py` to replay the shared
  fixture against the installed wheel and check the same IDs, outcomes and
  expected geometry and mobility. Run `ASSUR_CHECK_PYTHON=3.10 tools/check-python.sh`
  and the full `tools/check.sh` gate.

## Acceptance

Ground body 10 at the identity with bore reference 11 passing through
`(5, 0, 2)` along +Z. Shaft 20 starts at `(3, -1, 4)`, rotated 30° about +Y,
with local axis reference 21 through its origin along +Z. Mate 100 aligns
the axes in the same sense. Use metres and a variant with all lengths multiplied by 1,000
and interpreted in millimetres. Angles use radians. The fixture bounds
are `1e-8 m` (`1e-5 mm`) and `1e-8 rad`. The finite-difference comparison
and rank threshold are recorded in [ADR 0003](../adr/0003-concentric-scaling-and-rank.md).

| Case | Expected result |
| --- | --- |
| Known candidates | The checker accepts `(5, 0, 4)` with identity rotation and accepts an axial shift with a spin about +Z. It rejects a one-metre lateral shift and a 180° rotation about +X, each against mate 100. |
| Solve from the initial pose | Housing 10 retains its input placement. Shaft 20 has x = 5 and y = 0 within linear tolerance and points along +Z within angular tolerance. The candidate rotations are proper and the independent checker accepts the pose. |
| Freedom at the regular solution | The scaled equality Jacobian has rank 4. Housing 10 has 0 DoF. Shaft 20 and the mechanism each have 2 DoF. Axial position and spin may vary within the solution set. |
| Malformed inputs | A non-finite shaft placement names body 20. A zero direction in reference 21 names that reference. If body 20 is missing, validation identifies reference 21 and body 20. |
| Zero iteration budget | The displaced and tilted fixture yields an inconclusive outcome with the initial pose as its last finite candidate and measured violations against mate 100. |
| Permutations and targets | Shuffled body and reference records preserve canonical placement and report bytes. Native and Wasm digests match for each units variant. |
| Installed wheel | The same valid fixture produces the same typed outcome, caller IDs and expected geometry and mobility. Malformed input and budget exhaustion remain distinguishable. The shipped helper regressions pass. |

Use the step commands for focused verification. The final gate is
`tools/check.sh`, including executed native/Wasm parity. Repeat
`tools/check-python.sh` on Python 3.10 using the selector from step 5.

## Docs to update on completion

- Record verified evidence in [Cycle 1](../ROADMAP.md#cycle-1--seat-and-rotate-a-shaft)
  and update the [current state](../../AGENTS.md#current-state).
- Document the model, solver/checker boundary, and public examples in
  [architecture](../ARCHITECTURE.md), [data model](../DATA-MODEL.md)
  and [README](../../README.md). List the ADRs in the [index](../adr/README.md).
- Record the new API under [Unreleased](../../CHANGELOG.md#unreleased).
