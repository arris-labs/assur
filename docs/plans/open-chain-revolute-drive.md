# Plan: open-chain-revolute-drive

- Started: 2026-12-07
- Milestone: [Cycle 2 consumer integration](../ROADMAP.md#consumer-integration)
- Origin: [Approved arm follow-up](../ideas/slider-crank-drive.md#arm-follow-up-decision) and [ADR 0010](../adr/0010-open-chain-revolute-drive.md)

## Goal

Evaluate a grounded revolute chain from joint angles in Rust and Python.
Drive one angle while retaining the other accepted angles, report travel
stops, and release at the same pose. Evaluate refreshed local geometry
at the caller's committed angles. Demonstrate the complete path in the
ArriX arm capture through an ArriX-owned adapter.

## Non-goals

General Cartesian drag, inverse kinematics, loops, branching trees,
floating chains, mixed joint kinds, winding counts and new batch mate
records. The viewport drag remains a source of joint-angle targets.
Cycle closure is a separate review against the charter.

## Design deltas

- Add a Rust chain evaluation and interaction surface and matching Python
  bindings and types. Use the existing `MixedAssembly` and revolute
  records. Require a directed serial chain rooted at one grounded body,
  with additional isolated grounded bodies permitted. The authored first
  endpoint is the parent. Use stable IDs for registrations, limits,
  coordinates, reports and diagnostics.
- Evaluate from a complete mate-ID keyed coordinate set and the current
  resolved body-local geometry. For each joint let `F_a` and `F_b` be
  the two local attachment transforms, with +Z along the pin and +X
  along the normalized projected registration. Place the child at
  `parent · F_a · Rz(q) · inverse(F_b)`. Use the caller's grounded
  placements as roots, even if the free bodies' old placements are
  out of fit after a reference edit.
- Provide evaluation or session initialization from explicit coordinates,
  an accepted report, single-joint drive with optional clamping, and
  release. The report carries placements, coordinates, hard-mate
  deviations, equality freedom, drive details and applicable stop
  information. Count held and driven coordinates as temporary equalities
  while driving. Release clears them and preserves the accepted pose,
  measured coordinates and applicable stop information. Use typed
  failures with caller IDs where applicable and replace accepted state
  only after a successful evaluation.
- Add the interaction API without changing existing entry points,
  serialized assembly records, solver outcomes or the existing shaft
  and slider-crank contracts. The Assur maintainer approved the public
  records, coordinate exchange and Step 3 bound and seam semantics
  documented in ADR 0010 for the Python binding.
- Keep anchor resolution, limit expressions, viewport target mapping,
  document commands and undo in the consumer. The core accepts numeric
  limits and applies them when requested. Production Assur, its checker
  and the regular verification gate stay independent of consumer CAD
  code. The consumer adapter is development-only.

## Steps

- [x] Step 1 **[3]** — Prove the attachment composition with a private
  Rust probe in `src/solve/revolute_chain.rs`, wired into the core test
  build. Use inputs from the frozen trace for the `π/4` preview and the
  width edit at released coordinates. Compare to recorded poses as
  oracles. Add a constructed non-parallel two-pin case with offset
  attachments, an offset registration and a rotated and translated root
  so the probe can detect a world-axis, sign or composition-order error.
  Keep any fixture read by core tests in the package include list.
  Inspect ArriX's local attachment inputs before its kinematics pass and
  the raw request before `Values::trial`. Record the adapter seams, the
  evaluation/initialization and release data flow, and the proposed
  signatures in ADR 0010. Check
  `cargo test --locked -p assur --lib revolute_chain`.
- [x] Step 2 **[2]** — Promote the evaluator through `src/lib.rs`.
  Reuse mixed assembly validation and hard-joint measurement and rank
  where applicable. Validate serial topology, registration, complete
  coordinate coverage and finite, proper output. Exercise disconnected
  free bodies, a second ground on the chain, branches, cycles, wrong mate
  kinds, missing or extra coordinates, invalid registrations, non-finite
  inputs and finite inputs whose composition overflows. Add
  `crates/assur-check/tests/revolute_chain.rs` with independent hard-fit,
  twist and freedom assertions for direct evaluation and the width edit.
  Check `cargo test --locked -p assur --lib revolute_chain` and
  `cargo test --locked -p assur-check --test revolute_chain`.
- [x] Step 3 **[3]** — Settle bounded and unbounded angle semantics before
  wiring them into the session. Reuse the principal nearest-arc and
  half-turn behavior of ADR 0005 for unbounded drives. Start from ordered
  finite intervals strictly inside the principal seam for bounded drives,
  compare targets in interval coordinates, and test exact endpoints,
  targets just inside and outside, and requests with and without clamping.
  Specify whether bound classification uses exact accepted coordinates or
  a tolerance, how measured twist is checked near a bound, and the typed
  outcome when clamping is absent. Record the fixture-backed rules and
  final request and report records in ADR 0010. Check
  `cargo test --locked -p assur --lib revolute_chain`.
- [x] Step 4 **[2]** — Add the drive, accepted report and release through
  the Rust facade. Evaluate from the accepted coordinate set, adjusting
  only the selected mate. Test fitted previews, upper and lower stops,
  inward continuation, release at the exact accepted pose, and a typed
  failed request that preserves the entire active report before a
  successful retry. Extend the independent Rust replay to the full arm
  sequence. Check `cargo test --locked -p assur-check --test revolute_chain`
  and `cargo test --locked -p assur-check --test consumer_trace`.
- [x] Step 5 **[2]** — Expose matching records, calls and typed failures
  in `src/python.rs` and `assur.pyi`. Add
  `tests/python/test_revolute_chain.py` for direct evaluation, held
  coordinates, clamping, inward retry, release and the edited geometry.
  Document a runnable example in `README.md`. Check
  `ASSUR_CHECK_PYTHON=3.10 tools/check-python.sh -p test_revolute_chain.py`.
- [x] Step 6 **[2]** — Extend
  `crates/assur-check/examples/report-parity.rs` with a chain replay in
  metres and millimetres. Include sorted IDs, equivalent quaternion signs
  and signed zeros, reordered inputs, bound outcomes, rejected drives,
  release and edited evaluation in the canonical output. Use shared
  authored replay inputs without consumer geometry dependencies.
  Check `tools/check-report-parity.sh` and record both digests.
  The replay shares inputs with the checker, uses the frozen placements
  for comparison, and matches native and Wasm with Wasmtime 50.0.1.
  SHA-256 in metres is
  `5637a7393e7ba9a678342cdca655f89a2b543f5501bd9743a5c3b7986d4ffc9b`.
  SHA-256 in millimetres is
  `97f7692c8a4cc650ed8fb75acc1247fdf8501f1a4d12ce3d39972b485236e462`.
- [x] Step 7 **[3]** — Run the ArriX capture with an Assur-backed pose
  provider. Use a separate ArriX worktree at the pinned baseline, follow
  its project rules and keep the adapter and dependency test-only.
  Send the raw drag-derived angle to Assur with resolved limits and
  caller-selected clamping. Feed the accepted angle to ArriX's existing
  formatting and release command path. At the captured upper stop,
  assert command formatting round-trips the Assur angle. For the width
  edit, send refreshed local attachments and committed coordinates before
  placement. Verify that neither the preview nor the edit uses ArriX
  forward-kinematics placements as Assur inputs. Run the existing
  `joint_drag_capture::capture_arm_drag` as the baseline and add
  `joint_drag_capture::capture_arm_drag_with_assur` for the independent
  Assur path. Add an ignored `checks_assur_backed_arm_capture` case in
  `crates/assur-check/tests/consumer_trace.rs` to read the new capture via
  `ASSUR_ARM_ADAPTER_TRACE` and compare it to the frozen oracle and the
  independent checker. An explicit run must fail if the capture is
  missing. Record pinned ArriX and Assur revisions, exact dependency
  resolution and commands, a checked trace and separate pose-provider
  and document evaluation times in Assur's roadmap.
  [Capture verification](../ROADMAP.md#assur-backed-arrix-capture)
- [x] Step 8 **[2]** — Run the full acceptance commands and update the
  durable contract and evidence. Record remaining Cycle 2 acceptance
  questions for `/close-cycle`. The current Assur batch, shaft and
  slider-crank tests and parity cases must still pass. The combined
  digests will include the new replay.
  [Acceptance evidence](../ROADMAP.md#open-chain-revolute-drive-verification) ·
  [Cycle closure question](../ROADMAP.md#cycle-2-closure-question)

## Acceptance

Use the [frozen consumer trace](../../tests/fixtures/cycle-2-consumer-trace.json)
and [existing independent replay](../../crates/assur-check/tests/consumer_trace.rs).
Use metres and radians with inclusive `1e-8 m` and `1e-8 rad` tolerances.
In millimetres use `1e-5 mm` and the same angular tolerance. Use the
initial or last accepted coordinates and authored inputs to drive the
sequence. Compare recorded poses as outputs.

| Case | Expected result |
| --- | --- |
| Reduced arm and full capture | Grounded bracket 10 and isolated bodies 40, 50 and 60, when present, stay exact. Bodies 20 and 30 have finite proper rotations. Mate reports sort as `[200, 201]` and preserve references `[2000, 2001]` and `[2010, 2011]` in endpoint order. `check_mixed` accepts both origin gaps and axis deviations at each fitted sample. |
| Preview hinge `0 → π/4` | Compare the servo and horn to the captured preview within the stated pose tolerances. Independently measured hinge and horn angles are `π/4` and `π/6`. The driven rank is 12 on 12 free-body columns with zero equality DoF. |
| Drive `π/2`, then request `2π/3` with clamping | Both land at `π/2`. Only the latter is clamped. Mate 200 reports the upper bound and decreasing travel. The lower-bound mirror reports increasing travel. Test the Step 3 tolerance and no-clamp outcomes on both sides. |
| Release, then preview `π/4` inward | Release preserves placements and coordinates, clears the active drive, and keeps the upper-bound state. Hard rank is 10 with two mechanism DoF. The servo has one, the horn has two and grounded bodies have zero. The consumer commits exactly once. The inward preview leaves the document at the committed stop. |
| Edit width `40 → 50 mm` | Reference 2000 keeps its ID. At committed `{200: π/2, 201: π/6}`, bodies 20 and 30 move `0.010 m` along world +X within tolerance and retain orientation. The checker accepts both joints and independent twist agrees with each committed value. |
| Unbounded wrap, rejection and retry | Wrap from `7π/8` to `−7π/8` along the positive short arc and reverse along the negative arc. Reject a half-turn tie and invalid requests without changing any accepted report field. An intermediate valid target retries from that state. |
| Corrupted pose | Shift both moving bodies `0.1 mm` normal to hinge 200. The independent checker rejects 200 alone and still accepts 201. |

Run from the Assur repository root.

```sh
cargo test --locked -p assur --lib revolute_chain
cargo test --locked -p assur-check --test revolute_chain --test consumer_trace
ASSUR_CHECK_PYTHON=3.13 tools/check.sh
ASSUR_CHECK_PYTHON=3.10 tools/check-python.sh
cargo +1.85.0 test --locked --workspace --all-features
```

For the consumer replay, start Step 7 from ArriX
`8b5b73876b773208427b58cf1b67f7233a5e84ef`. Record the adapter's resulting
revision and the local dependency resolution so the checks can be repeated
from the two revisions. From that ArriX worktree run the capture commands
below. Step 7 supplies the second test and writes `trace.json` in the
requested directory. Keep the reported absolute trace path for the Assur
checker command.
[Baseline capture commands](../ROADMAP.md#reproduction-and-verification)

```sh
ARRIX_ARM_TRACE_DIR=$(mktemp -d) scripts/heavy cargo test --locked -j 6 -p arrix-app --lib \
  joint_drag_capture::capture_arm_drag -- --ignored --exact
arm_adapter_trace_dir=$(mktemp -d)
ARRIX_ARM_TRACE_DIR="$arm_adapter_trace_dir" scripts/heavy cargo test --locked -j 6 -p arrix-app --lib \
  joint_drag_capture::capture_arm_drag_with_assur -- --ignored --exact
printf '%s\n' "$arm_adapter_trace_dir/trace.json"
```

Back in Assur, run the Step 7 checker with that absolute path.

```sh
ASSUR_ARM_ADAPTER_TRACE=/absolute/path/to/trace.json \
  cargo test --locked -p assur-check --test consumer_trace \
  checks_assur_backed_arm_capture -- --ignored --exact
```

## Docs to update on completion

- [ADR 0010](../adr/0010-open-chain-revolute-drive.md) with the verified API,
  angle and stop semantics and consumer boundary.
- [Data model](../DATA-MODEL.md), [architecture](../ARCHITECTURE.md),
  [glossary](../../GLOSSARY.md), [README](../../README.md) and
  [changelog](../../CHANGELOG.md) with the shipped interaction.
- [Roadmap](../ROADMAP.md#consumer-integration) and
  [AGENTS.md](../../AGENTS.md) with verified status. Record checker results,
  native and Wasm digests, consumer revisions, commands and cost in the
  roadmap. Record cycle closure through `/close-cycle`.

## Open questions

- ⚠ OPEN: After Step 7, the Assur maintainer checks whether the
  joint-coordinate viewport replay satisfies the Cycle 2 drag requirement
  in [SEED §6](../../SEED.md#cycle-2--drive-a-closed-mechanism). The
  [arm follow-up idea](../ideas/slider-crank-drive.md#arm-trace-follow-up)
  remains open for that acceptance question.
