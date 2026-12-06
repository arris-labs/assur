# Plan: shaft-spin-drive

- Started: 2026-12-06
- Milestone: [Cycle 1 shaft spin and release](../ROADMAP.md#cycle-1--seat-and-rotate-a-shaft)
- Origin: The request to plan the next roadmap item and the [charter's shaft fixture](../../SEED.md#cycle-1--seat-and-rotate-a-shaft)
- Status: Active. [ADR 0005](../adr/0005-shaft-spin-drive.md) records the approved contract.

## Goal

From a seated shaft pose, drive the shaft's registered +X direction from
0 to π/2 through Rust and an installed Python wheel. Keep concentric mate
100 and shoulder mate 101 satisfied at each accepted target. The drive
consumes the remaining spin freedom. Release it at the driven pose and
recover one DoF. A rejected step preserves the last accepted state for retry.

## Non-goals

General revolute joints, motion limits on joints, drag, closed mechanisms,
and dead-centre branch selection are later work. Duplicate mate 102,
conflicting mate 103, free-orientation point coincidence and the rest of the
Cycle 1 exit gate have separate acceptance.

## Design deltas

The following contract follows [ADR 0005](../adr/0005-shaft-spin-drive.md).

- Add a shaft-specific session over a seated `MixedAssembly`. Proposed
  `ShaftSpinSpec` selects the concentric and shoulder mate IDs and registers
  one body-local radial direction per side to define angular zero. The bore
  side is grounded. The initial scope is one grounded body, one free
  shaft and those two hard mates between them. The shoulder normal is
  parallel to the bore axis so the drive represents seated spin.
  The initial placements must satisfy the hard mates at regular rank 5.
  Callers can seed the session with placements from `solve_mixed`.
- Proposed Rust entry points are `ShaftSpinSession::new(assembly, spec)`,
  `drive_to(&mut self, angle, options)` and `release(&mut self)`. Mirror the
  session in Python with `drive_to(angle, *, max_iterations=None)`. The
  active-step report carries the target, measured signed angle and signed
  angular error in radians, alongside the hard-mate reports and active
  freedom. Typed input errors carry the responsible caller IDs when
  applicable. Typed rejected steps distinguish a branch ambiguity from
  numerical exhaustion or stalling.
- Use a right-handed signed angle about the grounded bore. The proposed
  principal coordinate accepts targets in `[-π, π]`, with both endpoints
  representing the same angle. Each call follows the nearest arc from the
  measured accepted phase. Reject a half-turn tie within `1e-12 rad` of
  π and let the caller retry in smaller steps. This is a per-step branch
  boundary. The shaft has unrestricted physical spin.
- Keep the drive transient and report it separately from authored mates.
  Reuse the tangent update, fixed scale, damping and rank rules from
  [ADRs 0001](../adr/0001-rigid-poses.md) and
  [0003](../adr/0003-concentric-scaling-and-rank.md). Retain the current
  batch entry points, records, report layouts and Python behavior. There
  is no stored assembly migration.

## Steps

- [x] Step 1 **[3]** — Resolve the [shaft drive idea](../ideas/shaft-spin-contract.md)
  with the maintainer before freezing public types. Work the quarter-turn,
  wrap and half-turn examples and record the choice in
  `docs/adr/0005-shaft-spin-drive.md` and the ADR index. Specify supported
  topology, registration validation and its conditioning bound, angle
  convention, tangent metric, branch guard for trials, typed outcomes,
  release and retry. Record how the shaft choice leaves the general
  dead-centre decision open. Reconcile the remaining steps and acceptance
  with the ADR. Review all worked examples against the charter and
  validate the ADR links as the focused check.
- [x] Step 2 **[3]** — Implement and test the angular kernel in `src/spin.rs`
  with the world-frame update. For the proposed angle, project both rotated
  radial directions into the plane normal to bore unit axis `n`. Use
  portable `libm::atan2` with the signed triple product and dot product.
  With the grounded side fixed, let `d` be the rotated shaft direction
  and `p` its projection. The angular derivative is
  `n · (p × (ω × d)) / (p · p)` and the translation block is zero.
  Compare the derivative of the locally unwrapped error in all six free
  tangent columns, away from branch and projection boundaries. Use a
  rotated housing, off-solution shaft tilt and both length variants.
  Run `cargo test --locked -p assur --lib spin`.
  The chart stores lifts as offsets from the accepted phase. The measured
  phase is +π for exactly antiparallel projections with zero signed triple
  product. The largest entry error in either length variant was `1.33e-11`.
- [x] Step 3 **[3]** — Expose the Rust session through `src/lib.rs` and
  reuse the trial loop and freedom calculation in `src/solve.rs`.
  Append the temporary angular row after the sorted hard-mate rows.
  Anchor each trial's angle chart at the accepted phase at the start of
  the call. Commit a new state only when the hard and spin tolerances,
  branch guard and regular driven rank all pass. Preserve the accepted
  placements, phase and active target on rejection. Releasing removes
  the temporary row and recomputes freedom at the existing pose. Exercise
  typed malformed and unsupported input, zero-budget rollback and the
  batch regressions. Run `cargo test --locked -p assur --lib`.
  The session owns resolved hard mates and reports the accepted
  `ShaftSpinReport` through `report()`, `drive_to()` and `release()`.
  `drive_to()` returns a typed error on rejection and leaves the report
  intact. For the shoulder normal check, the cross product of the
  normalized housing-local directions allows eight machine epsilons of
  roundoff. An external Rust caller exercised drive and release with the
  Python feature enabled. The native and Wasm batch digests matched the
  recorded shoulder digests in both units.
- [x] Step 4 **[2]** — Add `tests/fixtures/spin.json` and its shared Rust
  reader `tests/fixtures/spin.rs`, reusing the authored concentric and
  shoulder fixtures and the analytic seated candidate. Add the new
  fixture files to the package include list in `Cargo.toml`. Replay the
  sequence in `crates/assur-check/tests/spin.rs`. Call
  `assur_check::check_mixed` at each accepted pose. Independently transform
  the shaft marker for the angle check, using the accepted placements
  and fixture directions. Exercise the corrupted poses and retry cases
  below. Run `cargo test --locked -p assur-check --test spin`.
  The shared fixture uses the shoulder candidates for the seated pose
  and flipped rotation. The checker replay measures spin from the
  transformed marker's azimuth and passes in both units.
- [x] Step 5 **[2]** — Extend
  `crates/assur-check/examples/report-parity.rs` with accepted,
  rejected, wrap and released states. Encode phase, outcome, angular
  error, placements, hard-mate diagnostics and freedom canonically.
  Run the shuffled and equivalent-pose variants and preserve the
  existing batch replays. Run `tools/check-report-parity.sh` and record
  both unit-variant digests.
  The batch prefix still matches the recorded shoulder digests. Native
  and Wasm replay matched with Wasmtime 50.0.1. The combined SHA-256
  digests are
  `7e19088551dbc8c3cfefc6994dbde80492e56a80a4d417838bd84ba15c119386`
  in metres and
  `a08fed5b94bb573f9c328a354f254aee927e15e5b5ef04b4b29a2082490bb96b`
  in millimetres.
- [x] Step 6 **[2]** — Bind the session and reports in `src/python.rs`,
  update `assur.pyi` and replay the shared fixture in
  `tests/python/test_spin.py`. Assert typed errors, rollback with retry,
  ranks, marker position and release from the installed wheel. Add Rust
  and Python examples to `README.md` and an Unreleased entry to
  `CHANGELOG.md`. Run the minimum-version and shared checks below.
  The Python session returns immutable report snapshots. Malformed
  assembly records raise the existing `ValidationError`. Invalid spin
  input raises `ShaftSpinError` with a `kind` and applicable caller IDs.
  Rejected drives raise `ShaftSpinRejected` with a `ShaftSpinRejection`
  reason. The installed-wheel replay passed in both units on Python
  3.10.18 and 3.13.14, Rust 1.85.0 passed the all-features workspace
  tests, and the shared gate reproduced the step 5 digests.

## Acceptance

Use the [concentric](../../tests/fixtures/concentric.json) and
[shoulder](../../tests/fixtures/shoulder.json) data. Housing 10 is grounded
at identity. Bore 11 and shoulder 12 pass through `(5, 0, 2)` with
direction and normal +Z. Shaft 20 has local axis 21 through its origin along
+Z, seat point 22 at its origin, and the marker `(2, 0, 0)`. The radial
directions are local +X on both bodies. Mate 100 aligns axes 11 and 21.
Mate 101 seats point 22 on plane 12 at signed distance zero.

Run in metres and millimetres. Multiply all lengths by 1,000 for the
millimetre variant, including the marker and corruption offsets. Use
inclusive bounds of `1e-8 m` or `1e-5 mm` and `1e-8 rad` in both runs.
At each accepted pose, housing 10 retains its authored placement and
all rotations are proper. The checker accepts mate 100's two deviations
and mate 101's absolute signed linear deviation. Mate 101 has no angular
deviation. The shaft origin remains laterally within linear tolerance of
`(5, 0)` and axially within linear tolerance of z = 2.

| Case | Expected result |
| --- | --- |
| Seated start and quarter turn | Start with the shared seated identity-rotation pose. Rank is 5, with body DoF `{10: 0, 20: 1}` and mechanism DoF 1. Drive through 0, π/8, π/4 and π/2. Every accepted driven pose has rank 6, body DoF `{10: 0, 20: 0}`, mechanism DoF 0 and absolute measured spin error at most `1e-8 rad`. The final marker reaches `(5, 2, 2)` within Euclidean error `1e-7 m` or `1e-4 mm`, allowing for both position and orientation tolerances. Also exercise session initialization from a displaced-and-tilted batch solve after applying its seated placements. |
| Release | Release from π/2 and compare canonical pose bytes with the driven pose. Rank returns to 5, shaft and mechanism DoF return to 1, and the checker still accepts both mates. A later drive starts from the released pose. |
| Wrap and retry | From 0, a target of π hits the branch boundary and leaves the accepted state intact. Retry through π/8 and π/4. From π/4, request π/2 with zero trials and observe iteration exhaustion with the π/4 state and rank intact. Retry with the normal budget and reach π/2. In a separate sequence, cross from 7π/8 to −7π/8 and back. The measured incremental turns are +π/4 and −π/4 within `2e-8 rad`, and the checker accepts both mates. |
| Independent corruption | From the driven candidate, shift the shaft by +1 m along +Z and expect violation 101 with signed error +1 m. Flip the shaft axis with seating translation preserved and expect only violation 100 with axis deviation π. Substitute the seated identity rotation at the π/2 target. The hard checker accepts both mates and the independent marker check detects the π/2 spin error. |
| Angular derivative | Compare central differences at tangent step `1e-5` with absolute entry error at most `1e-9` in the fixture and the rotated, tilted variant. Also check the residual across the principal-angle wrap within one local chart. |
| Input and ordering | Invalid IDs, non-finite targets and degenerate registration produce typed errors. Unsupported topology and unsatisfied starting placements are rejected. The public batch solves and legacy helper retain their behavior. Shuffle authored records and use equivalent quaternion signs and signed zeros. Check canonical replay equality and matching native and executed `wasm32-wasip1` SHA-256 digests per unit variant. |

Use the focused checks from the steps, then run:

```sh
cargo +1.85.0 test --locked --workspace --all-features
ASSUR_CHECK_PYTHON=3.10 tools/check-python.sh
tools/check.sh
```

## Docs to update on completion

- Record verified drive and release results and replay digests in the
  [roadmap](../ROADMAP.md#cycle-1--seat-and-rotate-a-shaft) and update
  [current state](../../AGENTS.md#current-state).
- Describe the shipped session, coordinate, outcomes and ownership in the
  [data model](../DATA-MODEL.md), [architecture](../ARCHITECTURE.md) and
  [glossary](../../GLOSSARY.md). Verify the [ADR index](../adr/README.md),
  [examples](../../README.md) and [Unreleased notes](../../CHANGELOG.md#unreleased).

## Open questions

- ⚠ OPEN: The maintainer owns the general least-change and branch policy
  against the Cycle 2 slider-crank dead-centre replay, and redundancy and
  conflict attribution against mates 102 and 103. Those remain in the
  [starting-slice idea](../ideas/start-with-concentric-solve.md#decision-for-the-human).
