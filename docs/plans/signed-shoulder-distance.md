# Plan: signed-shoulder-distance

- Started: 2026-12-06
- Milestone: [Cycle 1, seat the shaft with mate 101](../ROADMAP.md#cycle-1--seat-and-rotate-a-shaft)
- Origin: The request to plan the next roadmap item and the [charter's shaft fixture](../../SEED.md#cycle-1--seat-and-rotate-a-shaft)

## Goal

Solve the same-sense concentric mate 100 and signed point-to-plane distance
mate 101 in one batch through Rust and an installed Python wheel. A zero
target seats shaft 20 against grounded housing 10. The solution leaves one
spin freedom and passes the independent checker.

## Non-goals

Spin driving and release, redundancy for mate 102, conflict attribution
for mate 103, free-orientation point coincidence and floating-component
mobility remain separate Cycle 1 work. Geometry extraction, documents and
selection repair belong to the consumer.

## Design deltas

- Add `PointReference { id, body, point }` and
  `PlaneReference { id, body, origin, normal }`. Coordinates are body-local.
  The normal is directed, finite and nonzero. Its magnitude is ignored.
  Add `SignedPointPlaneDistanceMate { id, plane, point, distance }`, with the
  plane reference first and the point reference second. The target is any
  finite signed value in caller length units. Reversing the normal reverses
  the measured distance. Negating the target as well preserves the equation.
- Add `MixedAssembly` with the existing body and tolerance fields and
  heterogeneous reference and mate lists. Rust uses `Reference::{Axis, Plane,
  Point}` and `Mate::{Concentric, SignedPointPlaneDistance}` to wrap concrete
  records. Python lists accept the corresponding concrete classes. Use one
  reference ID namespace and one mate ID namespace across kinds. Reuse typed
  errors for missing records and duplicate IDs, and add ID-bearing errors
  for wrong endpoint kinds, malformed points or planes and non-finite targets.
- Expose `solve_mixed(&MixedAssembly, SolveOptions)` in Rust and
  `solve_mixed(assembly, *, max_iterations=None)` in Python, using the existing
  solve report. Keep concentric-only `Assembly`, `solve` and the point
  coincidence helper source-compatible. New Rust `ValidationError` variants
  require updates to exhaustive matches. The fixtures are internal replay
  inputs, so callers have no stored assembly data to migrate.
- For a shoulder report, A is the plane and B is the point. The
  `linear_deviation` is the signed error from the target in caller units.
  Satisfaction uses its absolute value against the inclusive linear
  tolerance. The solver's `angular_deviation` is absent for this mate.
  Add `assur_check::check_mixed` with mixed measurements whose angular
  field is optional. Preserve the existing `check` and its concentric report
  types. A checker measurement outside floating-point range returns the
  existing error naming the mate. The solver keeps its last accepted finite
  placements and represents an unavailable deviation as absent.

Use the [pose update](../adr/0001-rigid-poses.md),
[checker boundary](../adr/0002-independent-checker.md) and
[scaling and rank rules](../adr/0003-concentric-scaling-and-rank.md). Extend
the fixed characteristic length `L` candidate set to include the norms of
local plane origins and points and the magnitudes of signed targets.
The existing concentric candidate set is identical for axis-only input.
Record the signed-distance, row assembly, scaling and report contracts in
`docs/adr/0004-signed-point-plane-distance.md`.

## Steps

- [x] Step 1 **[3]** — Implement the one-row kernel in `src/shoulder.rs`
  and record its derivation in ADR 0004. In scaled coordinates let
  `s = (p_b - p_a)/L`, where `p_a` is the world plane origin and `p_b` is the
  world point, and let `n` be the world plane unit normal. Use
  `r = dot(n, s) - distance/L` and
  `δr = dot(n, δs) + dot(ω_a × n, s)`, with
  `δs = u_b - u_a + ω_b × v_b - ω_a × v_a` and each `v` the rotated,
  scaled local offset. Compute relative separation without losing local
  offsets to a common world translation. Compare all six columns of each
  endpoint block against central differences using a tangent step of
  `1e-5` and an absolute bound of `1e-9` in both unit variants. Use nonzero
  local offsets, rotated endpoints and an off-solution separation with a
  component tangent to the plane so the moving-normal derivative is
  exercised. Run `cargo test --locked -p assur --lib shoulder`.
- [x] Step 2 **[2]** — Add the public records and mixed validation in
  `src/model.rs` and expose them in `src/lib.rs`. Add shared fixture data and
  the Rust reader at `tests/fixtures/shoulder.json` and
  `tests/fixtures/shoulder.rs`, reusing the authored concentric assembly.
  Add the fixture paths to the package include list in `Cargo.toml` for
  packaged Rust tests. Add the independent measurement and candidate
  validation in `crates/assur-check/src/lib.rs` and the integration tests
  in `crates/assur-check/tests/shoulder.rs`. Measure relative rotated
  offsets and project on the independently transformed plane normal.
  Use the common local frame for endpoints owned by the same body.
  Exercise the known candidates, common-translation precision and malformed
  records below. Run `cargo test --locked -p assur-check --test shoulder`.
- [x] Step 3 **[3]** — Wire mixed assembly solving into `src/solve.rs`.
  Reuse one batch loop for both solve entry points. Build rows and residuals
  in the same mate ID order with six concentric rows and one shoulder row
  per evaluated mate. Keep free-body columns in body ID order and omit
  grounded columns. A shoulder with both endpoints on one body is rigidly
  invariant. Evaluate its distance in that common local frame and give it
  an exact zero tangent contribution so roundoff alone cannot create rank.
  Test the shoulder-only and mixed ranks, each mate's tolerance and
  diagnostics, the zero trial budget, and checker verdicts on solver
  placements. Run `cargo test --locked -p assur-check --test shoulder`
  and `cargo test --locked -p assur --lib`.
- [x] Step 4 **[2]** — Extend
  `crates/assur-check/examples/report-parity.rs` with mixed solved,
  zero-budget and corrupted-candidate cases. Assert checker verdicts by
  mate ID, and exercise canonical placement bytes, signed diagnostics
  and absent angles with reversed body, reference and mate records,
  opposite quaternion signs and signed zeros. Use the existing
  concentric replay cases as regressions. Run
  `tools/check-report-parity.sh` and record both unit-variant digests.
- [x] Step 5 **[2]** — Bind the new input types and `solve_mixed` in
  `src/python.rs` and update `assur.pyi`. Add
  `tests/python/test_shoulder.py` using the shared JSON fixture data.
  Assert signed diagnostics, typed validation with IDs, accepted placement,
  freedom and the zero-budget outcome through the installed wheel. Add
  a Rust and Python seating example to `README.md` and record the
  public additions under Unreleased in `CHANGELOG.md`. Run
  `ASSUR_CHECK_PYTHON=3.10 tools/check-python.sh` and `tools/check.sh`.

## Acceptance

Ground body 10 at the identity. Bore 11 passes through `(5, 0, 2)`
along +Z. Shoulder plane 12 passes through the same point with normal
+Z. Shaft 20 starts at `(3, -1, 4)` rotated 30° about +Y. Shaft axis 21
is its local +Z axis and seat point 22 is its local origin. Mate 100
uses axes 11 and 21. Mate 101 uses plane 12 and point 22 with target 0.
Use metres and a millimetre variant with every length multiplied by 1,000,
including nonzero targets, fixture offsets and the linear tolerance.
Use `1e-8 m` or `1e-5 mm` and `1e-8 rad` in both runs. Coordinates and
nonzero errors in the table are expressed in metres.

| Case | Expected result |
| --- | --- |
| Mixed solve | Grounded housing 10 retains its authored placement. Shaft 20 has horizontal distance at most the linear tolerance from `(5, 0)`, z within the linear tolerance of 2 and its +Z axis aligned within angular tolerance. Rotations are proper. Mate 100 has both deviations within tolerance. Mate 101 has absolute linear deviation within tolerance and no angular deviation. The checker accepts both mates. Rank is 5, housing DoF is 0, and shaft and mechanism DoF are each 1. |
| Known candidates | The checker accepts `(5, 0, 2)` with identity rotation or a quarter turn about +Z. With the same translation and a half turn about +X, it rejects only mate 100 with angular deviation π. With aligned axes at z = 3 or z = 1, it rejects only mate 101 with signed error +1 or −1 respectively and identifies endpoints 12 and 22 on bodies 10 and 20. Exercise equality at the inclusive linear bound with exactly representable inputs and rejection just outside it. |
| Signed target and normal | Substitute target −1 for mate 101. The mixed solve seats the shaft at z = 1, with the same rank, mobility and passing checker verdict. Against a point one unit on the +Z side, target +1 and normal +Z give zero deviation. Reversing only the normal gives −2. Reversing the normal and target together gives zero. |
| Shoulder Jacobian and freedom | An isolated shoulder mate with one free endpoint body has rank 1 and leaves 5 DoF for that body and the mechanism. Attach both endpoints to one free body in a translated and rotated pose and set a satisfied local distance. Rank is 0 and all 6 freedoms remain. Both endpoint derivatives pass the off-solution comparison in step 1. |
| Common translation | Mount the plane and point on bodies sharing a world z of `2^53` in a dedicated unit-scale regression. A one-unit local offset along +Z gives a signed error of +1 at a zero target for both the solver's zero-budget measurement and the independent checker. |
| Malformed input | Reject a zero or non-finite plane normal, a non-finite plane origin or point, and a non-finite target with the relevant reference or mate ID. Report mate 101 and the offending reference ID for a missing or wrong-kind endpoint. Reject a duplicate reference or mate ID across record kinds and continue to validate the body owning each reference. |
| Zero trial budget | The authored mixed fixture returns `Inconclusive(IterationLimit)`, its authored placements and no freedom report. Ordered diagnostics name 100 and 101. Mate 100 reports approximately √5 and π/6. Mate 101 reports +2 with its angular field absent. The checker rejects both mates on that placement. |
| Public and parity replays | The installed wheel checks the fixture in both unit variants, preserves the existing Python helper behavior and distinguishes malformed input from a numerical outcome. The same canonical replay bytes are produced after input permutations and equivalent pose encodings. SHA-256 digests match between native and executed `wasm32-wasip1` for each unit variant. |

Use the focused checks from the steps. Verify the Rust 1.85 baseline with
`cargo +1.85.0 test --locked --workspace --all-features`. The shared gate
also covers the `wasm32-unknown-unknown` core build. Carry the focused and
gate results into the roadmap at retirement.

Step 4 matched native and executed WASI replay bytes with Wasmtime 50.0.1.
The digests cover the concentric and mixed reports together. The
concentric cases alone reproduce the shaft alignment digests in the roadmap.

| Units | Native and Wasm SHA-256 |
| --- | --- |
| Metres | `81377ca19fe22bb511d7879478da73548fbf95b330ce55efd0b19f256652d6f4` |
| Millimetres | `8c4e326195ee92b49c03befad5544a8803240ed770801cc5bd3234bc9bbb6583` |

## Docs to update on completion

- Record seating verification, tolerances and both replay digests in the
  [roadmap](../ROADMAP.md#cycle-1--seat-and-rotate-a-shaft) and update
  [current state](../../AGENTS.md#current-state).
- Update the [data model](../DATA-MODEL.md), [architecture](../ARCHITECTURE.md)
  and [glossary](../../GLOSSARY.md). Index ADR 0004 in the [ADR index](../adr/README.md).
- Verify the examples and API notes in [README](../../README.md) and
  [Unreleased](../../CHANGELOG.md#unreleased).

## Open questions

The [starting-slice idea](../ideas/start-with-concentric-solve.md#decision-for-the-human)
retains two decisions for later Cycle 1 work. The maintainer owns redundancy
and conflict attribution, informed by mates 102 and 103, and drag and drive
branch policy, informed by the shaft angle wrap and slider-crank dead centre.
