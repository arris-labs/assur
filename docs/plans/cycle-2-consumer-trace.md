# Plan — cycle-2-consumer-trace

- **Started** 2026-12-06
- **Milestone** [Cycle 2 consumer integration](../ROADMAP.md#consumer-integration)
- **Origin** [Cycle 2 charter acceptance](../../SEED.md#cycle-2--drive-a-closed-mechanism)

## Goal

Replay one multi-part consumer workflow through a consumer-owned adapter.
Capture a drag, a drive to an authored travel limit, release, a reference
edit and the next solve. Use the consumer's placements as the reference
result. Show which operations Assur can perform through its shipped
entry points and identify the first operation that needs a new contract,
if any. A complete replay can go to `/close-cycle 2`.

Start with ArriX's [arm document](../../../arrix/tests/docs/arm/document.json)
at commit `72b6d4495e48f9fbb0e2962377d05734237c109d`. Its bracket, servo
and horn form a grounded two-revolute chain. The saved hinge has a
±90° bound and the horn spin starts at 30°. ArriX already defines the
drag, clamp and commit behavior. Its existing forward kinematics
provides an independent reference for the adapter replay.
[Arm assembly](../../../arrix/tests/docs/arm/assemblies/6NDZZ2CNWB0X9.json)
· [ArriX drag agreement](../../../arrix/docs/adr/0030-assemblies-in-the-app.md)

## Non-goals

A general drag API, authored bounds in Assur's data model, caller branch
hints, general conflict attribution, a production ArriX dependency or
changes to either application's saved records.

## Design deltas

- Use `MixedAssembly` with directed revolute attachments, `solve_mixed`
  and `assur_check::check_mixed` for the hard-mate baseline. The arm is
  an open chain. Its hinge target requires separate verification
  because the revolute equations leave twist free. The slider-crank
  session requires an inline closed loop. Record the distinction
  between solving an operation from its previous accepted pose and
  checking a pose proposed by ArriX.
- Keep reference resolution, units conversion, stable ID mapping,
  gesture interpretation and document updates in the consumer adapter.
  ArriX's existing clamp is the bound oracle. An Assur drive verdict
  must come from an Assur entry point. Capture plain body-local
  geometry, placements and operation records for the kernel-free
  replay. The capture is a development fixture.
- This plan uses the existing Rust and Python contracts. It adds no
  public types, signatures, migrations or ADR. Route any required
  public decision through the [open interaction idea](../ideas/slider-crank-drive.md#decision-for-the-human)
  with the reduced failing operation and its expected result.
  [Ownership](../../SEED.md#3-the-assembly-boundary) ·
  [Joint contract](../adr/0008-revolute-and-slider-joints.md) ·
  [Session contract](../adr/0009-slider-crank-drive.md)

## Steps

- [x] Step 1 **[2]** — Confirm the arm can supply the entire gesture and
  edit sequence at a pinned ArriX revision. Run the existing ArriX
  checks below. Add an ArriX-owned development capture command for the
  arm using its drag value, clamp and release path plus document
  evaluation. Use the existing visual scenario if the gesture cannot
  be captured through the headless seam. Record ordered requested and
  applied coordinates, resolved local frames, preview and committed
  poses, and the edited reference from the same document. Run the
  capture twice and compare the non-timing records. If the sequence
  cannot be captured, record the missing operation and stop here.
- [x] Step 2 **[2]** — Add the captured analytic records at
  `tests/fixtures/cycle-2-consumer-trace.json` and a Rust integration
  test at `crates/assur-check/tests/consumer_trace.rs`. Freeze the ID
  map, expected poses and tolerances against the ArriX reference
  results before running Assur. Check every accepted consumer pose
  independently. Move body 20 and body 30 together by 0.1 mm
  perpendicular to hinge 200 so the checker must reject 200 while
  accepting 201. Run the focused Rust command below without ArriX.
- [x] Step 3 **[2]** — Run the recorded operations through the adapter
  and shipped Assur entry points. Start the reference-edit batch
  solve from released placements using the newly resolved geometry.
  Compare the result to the recorded post-edit pose and check the
  hard mates independently. For drag, drive and release, log the
  invoked entry point, starting pose, target, accepted pose, active
  bound and allowed direction, retry behavior and discrepancies.
  Compare the bound and branch assertions below. If an operation
  cannot be expressed or verified, preserve a focused reproduction
  of the first gap, record the successful operations, and leave the
  integration gate open. Extend the existing interaction idea if a
  product or API decision is needed. A reduced gap replay should
  reproduce the observed behavior and state the desired behavior.
- [x] Step 4 **[2]** — Re-run the pinned adapter and kernel-free Rust
  replay and record their commands, revisions and verdicts. If the
  replay exercises the full interaction contract, add its supported
  public path to the installed-wheel replay in
  `tests/python/test_consumer_trace.py` and add the canonical
  deterministic records to the existing native/Wasm replay. Run
  the checks below. If the result is a baseline plus a gap, record
  the first missing operation and its reproduction for the next
  decision. Keep timing outside canonical comparisons.

## Acceptance

Use the following IDs in the adapter's Assur records and retain a
reverse map to ArriX component paths, joint IDs and anchor endpoints.

| Assur IDs | ArriX records |
| --- | --- |
| Body 10 | Grounded bracket `C4VR764XTFX0Z` |
| Body 20 | Servo `FEJ0R7MAVP776` |
| Body 30 | Horn `4GM777SG0Q2K8` |
| Bodies 40, 50, 60 | Grounded vendor `ACF5C6ZNQV1MW`, left screw `D3R8R4JY3BKPH`, right screw `1FQK0FQ03Z16X` |
| Mate 200, references 2000 and 2001 | Hinge `0G7W8ZGKFDKEV`, parent then child |
| Mate 201, references 2010 and 2011 | Spin `0M0FHYS0BH8QE`, parent then child |

- Record positions in metres and angles in radians. Use inclusive
  tolerances of `1e-8 m` for joint gaps and placement comparisons
  and `1e-8 rad` for axis and orientation comparisons. If capture
  cannot support these bounds, record the measured discrepancy and
  its source before changing any expected value. Check proper
  rotations, identical grounded poses, all reported body and mate
  IDs, mate order `[200, 201]`, and the independent checker verdict.
  The regular hard-mate system has rank 10 across 12 free-body
  columns, mechanism DoF 2 and zero DoF for each grounded body.
- Record ordered hinge targets `0`, `π/4`, `π/2` and a raw
  request of `2π/3` that clamps to the authored upper bound
  `π/2`. Check the applied bound, that inward motion remains
  available, and that accepted hinge and horn coordinates follow the
  recorded continuation. Keep the horn's commanded spin at `π/6`.
  Compare each applied pose to the consumer reference. If a
  solver request rejects, compare the complete accepted report and
  retry a smaller inward request from that report.
- Check that release commits the consumer's last preview once and
  preserves all accepted placements. If Assur represents the
  temporary drive, verify that release clears it and restores the
  hard-mate freedom. Change bracket width `w` from 40 to 50 mm
  with the accepted hinge angle held. Re-resolve the parent anchor
  of 200 under reference 2000. The width edit should move the bore,
  servo and horn by `(+0.010, 0, 0) m` in the fixture's world
  frame, retaining their release orientations. Check this
  prediction against the consumer capture before using it as a solve
  assertion. Check both mates against the edited geometry and verify
  the final hinge and spin coordinates separately from the hard fit.
  [ArriX width-edit baseline](../../../arrix/crates/arrix-cli/tests/c2_m1.rs)
- Record each operation's outcome, solve budget and elapsed solve
  time separately from adapter extraction and application. Record
  build profile and machine details. Count trials only where the
  entry point exposes them. The trace establishes cost evidence.
- The integration gate requires an Assur-backed drag and drive,
  observed travel-limit behavior, release and a checked solve after
  the reference edit. ArriX forward kinematics alone establishes
  the expected poses for that gate. An independently verified
  baseline with a reduced gap can complete this evidence plan
  while the Cycle 2 integration gate remains open.

Run the existing ArriX seams from the Assur repo root. Step 1 records
the new pinned capture command alongside them.

```sh
cargo test --locked --manifest-path ../arrix/Cargo.toml -p arrix-app --lib a_trial_stays_inside_the_limits
cargo test --locked --manifest-path ../arrix/Cargo.toml -p arrix-cli --test c2_m1 the_servo_follows_its_joint_and_the_plates_width
cargo test --locked --manifest-path ../arrix/Cargo.toml -p arrix-cli --test c2_m2_fk
```

Run the Rust replay delivered by Step 2. Run the remaining checks
when Step 4 adds the complete trace to the shared replays. The
minimum-Python invocation selects the new module. The shared gate
also executes the native and Wasm replay.

```sh
cargo test --locked -p assur-check --test consumer_trace
ASSUR_CHECK_PYTHON=3.10 tools/check-python.sh -p test_consumer_trace.py
ASSUR_CHECK_PYTHON=3.13 tools/check.sh
```

## ArriX capture evidence

Use ArriX `8b5b73876b773208427b58cf1b67f7233a5e84ef` for the capture.
This development-only commit sits directly on `72b6d4495e48f9fbb0e2962377d05734237c109d`
and preserves its arm document and lockfile (arm document tree `a9a54a35875349d98fe1700af3e08951ebefa6df`, Arris
`0.9.1`). The headless capture supplies the prescribed deltas at the
viewport reader's output, then uses ArriX's drag trial, preview and
release functions and submits the release and width edit to a local
session. The captured anchor frames use each component's inverse pose
on the evaluated assembly-space frames. The arm directory is read-only.

From the Assur repository, the three ArriX commands above passed with
`../arrix/scripts/heavy` and `-j 6`. Capture twice and compare the trace:

```sh
for run in a b; do
  ARRIX_ARM_TRACE_DIR="/tmp/assur-cycle-2-capture-$run" \
    ../arrix/scripts/heavy cargo test --locked --manifest-path ../arrix/Cargo.toml \
    -j 6 -p arrix-app --lib joint_drag_capture::capture_arm_drag -- --ignored --exact || exit
done
cmp /tmp/assur-cycle-2-capture-a/trace.json /tmp/assur-cycle-2-capture-b/trace.json
sha256sum /tmp/assur-cycle-2-capture-a/trace.json
```

The files matched byte for byte with SHA-256
`e4b27932dd668bbc56c82de66723e6233d7b8e355043dc036962433fa8e16342`.
The upper-bound preview accepted `π/2` for `2π/3` and release applied
one command. The committed poses matched the preview within `4e-18 m`
with identical rotation columns. An inward probe from the released
pose returned to `π/4` without writing a command. The `w` edit retained
both coordinates and moved the bore, servo and horn along +X by
`0.010 m` within `1.1e-14 m`. ArriX's recorded 30° in SI is
`0.5235987755982988 rad`, within one ULP of Rust's `FRAC_PI_6`.
The other resolved endpoints changed by floating-point roundoff when
transformed back to component space.

Each output directory has a separate `timing.json`. On Ubuntu 24.04.5
(Linux 7.0.0-44-generic, x86-64, Ryzen 9 7950X) with Rust 1.99.0
(`b940084d7`) and ArriX's optimized dev/test profile, preview calls took
2.64–9.93 μs. Release took 1.97–1.99 ms and the width edit 354–362 ms
from submission through the session's finished event. These wall times
cover session evaluation. The trace uses ArriX's deterministic forward
kinematics, which has no iterative solve budget or trial count.

ArriX verification also passed the default and all-features workspace
suites (1,392 and 1,426 tests), doctests, the Wasm and web builds, Wasm
tests, both Rust plugin workspace checks and the gate self-test. The
all-features stage passed on retry after an intermittent generation-zero
event-order failure and a disk-space failure in the plugin-copy test.

## Kernel-free reference checks

The [analytic trace](../../tests/fixtures/cycle-2-consumer-trace.json)
keeps the canonical ArriX capture byte for byte, including the reverse
ID map and consumer placement columns. The
[Rust checker replay](../../crates/assur-check/tests/consumer_trace.rs)
uses each local frame's +Z as the directed revolute attachment. It
measures twist separately from the captured +X and +Y frame directions.
At the planned `1e-8 m` and `1e-8 rad` tolerances, all eight samples
pass, including the released and edited placements. An added `0.0001 m`
world +X translation of both moving bodies leaves spin mate 201
satisfied and produces a gap at hinge 200. The geometric verdicts come
from the independent `check_mixed` entry point.

## Shipped Assur replay

Run the [Rust replay](../../crates/assur-check/tests/consumer_trace.rs) with
`cargo test --locked -p assur-check --test consumer_trace -- --nocapture --test-threads=1`.
`solve_mixed` preserves each of the eight ArriX-proposed placements exactly
when given the corresponding geometry and pose as input. Each report has
both mates satisfied in order `[200, 201]`, rank 10 across 12 free-body
columns, mechanism DoF 2 and zero DoF for each grounded body. `check_mixed`
independently accepts each report. The largest linear deviation among these
poses is `1.64e-17 m`, and the measured axes agree in all eight samples.

The table refers to the full starting and accepted placements by their
records in the [capture](../../tests/fixtures/cycle-2-consumer-trace.json).
The previews read the original ArriX document until release. The previous
accepted preview is the intended starting pose for an Assur continuation.
The proposal checks pass each ArriX result as the starting placement to
`solve_mixed` and get that placement back. The target, stop, and commit
verdicts in these rows come from ArriX.

| Operation | Previous placement | Hinge target | ArriX accepted placement | Active bound and direction | Assur result |
| --- | --- | --- | --- | --- | --- |
| First preview | Initial | `0` | Preview 1 at `0` | Interior | Batch accepts proposed pose |
| First motion | Preview 1 | `π/4` | Preview 2 at `π/4` | Interior | Batch from preview 1 leaves hinge at `0`. Batch accepts proposed preview 2 |
| Drive to stop | Preview 2 | `π/2` | Preview 3 at `π/2` | Upper, decreasing | Batch accepts proposed pose. Assur has no limit verdict for this chain |
| Drive past stop | Preview 3 | `2π/3` | Preview 4 clamped to `π/2` | Upper, decreasing | Batch accepts proposed pose. ArriX clamps the raw request |
| Release | Preview 4 | Commit last preview | Released at `π/2`, one command, same pose within tolerance | Upper still authored | Batch accepts committed pose with DoF 2. There is no Assur drive to clear |
| Inward probe | Released | `π/4` | Inward preview at `π/4`, no commit | Upper at start, decreasing allowed | Batch accepts proposed pose. ArriX supplies the inward continuation |
| Width edit | Released | `w = 0.050 m`, hold both angles | Edited pose at `π/2` | ArriX retains upper bound | Batch from release fits edited geometry and changes both angles. Batch accepts proposed edited pose |

The horn command stays at `π/6` throughout the ArriX capture. The first
missing operation is the move from `0` to `π/4`. The reduced replay keeps
bodies 10, 20 and 30 and both revolutes. With their authored mate IDs,
`SliderCrankSession::new` returns `ExpectedSliderMate { mate: 201 }` and
`ShaftSpinSession::new` returns `ExpectedConcentricMate { mate: 200 }`.
Neither constructor creates a session, so no drive rejection or retry
report is available. `solve_mixed` has no target input and returns the
same fitted starting placements at hinge `0` and spin `π/6`. The recorded
desired result has hinge `π/4` and horn spin `π/6`, and the independent
checker accepts both hard mates at that result. The subsequent clamp,
inward probe and release demonstrate the expected ArriX behavior while
the Assur interaction gate stays open.

Starting from the released placements after resolving reference 2000,
`solve_mixed` returns `Satisfied`. The checker measures `1.40e-13 m` and
`1.90e-12 rad` at hinge 200 and `7.32e-14 m` and `7.24e-13 rad` at spin
201. The result measures hinge `1.5987619175 rad` and spin `0.4909434291 rad`
while the consumer retains `π/2` and `π/6`. Body 20 differs from the
consumer by `0.00039548 m` and `0.02796559 rad`. Body 30 differs by
`0.00062514 m` and `0.00468976 rad`. Both pose and coordinate discrepancies
exceed the original `1e-8` tolerances. The test records the discrepancy
while the independent consumer checks retain the prescribed +X shift,
orientations and both coordinates.

On Ubuntu 24.04.5 (Linux 7.0.0-44-generic, x86-64, Ryzen 9 7950X) with
Rust 1.99.0 (`b940084d7`) and Cargo's unoptimized test profile, one serial
replay measured the following time inside the Assur entry points. These
timings exclude record extraction, application and the independent
checker. The two constructor rejections took about 26 and 10 μs,
respectively, and perform no drive trials. Each batch call has a budget of
64 trials. `SolveReport` exposes no trial count.

| Batch input | Time (μs) |
| --- | ---: |
| Initial | 195 |
| Preview 1 proposal | 124 |
| Preview 2 proposal | 124 |
| Preview 3 proposal | 121 |
| Preview 4 proposal | 119 |
| Release proposal | 120 |
| Inward preview proposal | 122 |
| Edited placement proposal | 121 |
| Preview 1 on reduced arm | 150 |
| Released placements with edited geometry | 352 |

The [interaction idea](../ideas/slider-crank-drive.md#arm-trace-follow-up)
records the remaining contract decision for the first moving preview and
the angular drift after the edit.

## Step 4 verification

Replayed ArriX `8b5b73876b773208427b58cf1b67f7233a5e84ef` and Assur
`07cd7bcc4fde1ef7d3cbf6e8cb7b0dbafb63476c` from the Assur repo root.

```sh
set -e
run_dir=$(mktemp -d /tmp/assur-cycle-2-step-4.XXXXXX)
for run in a b; do
  ARRIX_ARM_TRACE_DIR="$run_dir/$run" \
    ../arrix/scripts/heavy cargo test --locked --manifest-path ../arrix/Cargo.toml \
    -j 6 -p arrix-app --lib joint_drag_capture::capture_arm_drag -- --ignored --exact
done
fixture=tests/fixtures/cycle-2-consumer-trace.json
cmp "$run_dir/a/trace.json" "$run_dir/b/trace.json"
cmp "$run_dir/a/trace.json" "$fixture"
sha256sum "$run_dir/a/trace.json" "$run_dir/b/trace.json" "$fixture"
cargo test --locked -p assur-check --test consumer_trace -- --nocapture --test-threads=1
```

Both captures passed and matched the frozen fixture byte for byte.
All three trace files had SHA-256
`e4b27932dd668bbc56c82de66723e6233d7b8e355043dc036962433fa8e16342`.
The three ArriX acceptance commands above also passed with
`../arrix/scripts/heavy` and `-j 6` (five tests total).
All five Rust tests passed. The independent checker accepted the eight
consumer poses and rejected hinge 200 alone in the 0.1 mm corruption.
The batch replay preserved all eight proposed placements with rank 10
and mechanism DoF 2.

The first missing operation remains the hinge drive from `0` to `π/4`
with horn spin held at `π/6`. Reproduce it with
`cargo test --locked -p assur-check --test consumer_trace first_moving_preview_requires_an_open_chain_drive -- --exact --nocapture`.
The reduced two-revolute arm reproduces both typed session setup errors
and the unchanged hinge at `0` from `solve_mixed`. After the width edit,
the checked batch solve from the released pose again satisfied both mates
and returned hinge `1.5987619175 rad` and spin `0.4909434291 rad`. The
ArriX reference retained `π/2` and `π/6`. Cycle 2 consumer integration
remains open pending the [interaction decision](../ideas/slider-crank-drive.md#arm-trace-follow-up).
The installed-wheel and native/Wasm trace extensions require a complete
interaction replay.

### Rerun timings

On Ubuntu 24.04.5 (Linux 7.0.0-44-generic, x86-64, Ryzen 9 7950X) with
Rust 1.99.0 (`b940084d7`), ArriX's optimized test profile recorded
preview forward kinematics of 3.76–15.46 μs in `timing.json`. Release
took 2.34–2.64 ms and the width edit took 386–389 ms from submission to
the session's finished event. ArriX forward kinematics has no iterative
solve budget.

In Assur's unoptimized test profile, the eight batch proposal calls took
111–183 μs, the reduced arm batch call took 150 μs, and the width edit
from release took 358 μs. The slider-crank and shaft-spin setup errors
took 25 μs and 11 μs, respectively. These Assur measurements cover only
the entry point calls. Each batch call had a budget of 64 trials.

## Docs to update on completion

Record capture provenance, exact commands, covered operations and any
open gate under [Consumer integration](../ROADMAP.md#consumer-integration).
Update the current state in [AGENTS.md](../../AGENTS.md) when cycle
acceptance changes. Use `/close-cycle 2` when the shared acceptance has
evidence for the entire sequence.

## Open questions

- ⚠ OPEN — The Assur maintainer settles any drag, limit or branch
  contract raised by Step 3 using the reproduced operation.
  [Interaction idea](../ideas/slider-crank-drive.md#decision-for-the-human)
- ⚠ OPEN — General conflict and redundancy attribution remains with
  the Assur maintainer pending a mixed-measurement fixture.
  [Starting-slice idea](../ideas/start-with-concentric-solve.md#decision-for-the-human)
