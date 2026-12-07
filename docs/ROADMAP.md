# Roadmap

## 0.1.0 baseline

Commit `82a8546` implements fixed-orientation point coincidence.
The [shared gate](../tools/check.sh) verified formatting, Clippy, one Rust
unit test, one doctest and a Wasm core build. The
[installed-wheel check](../tools/check-python.sh) passed the README example
and [three Python regressions](../tests/python/test_point_coincidence.py)
on CPython 3.10 and 3.13.

## Cycle 1 — seat and rotate a shaft

Closed. [Shared acceptance](../SEED.md#cycle-1--seat-and-rotate-a-shaft)
passed at `f72c2f8cdf815ae7d25f30a866c495976e87c69b`.

### Concentric mate 100 verification

Grounded housing 10 stayed fixed. Shaft 20 aligned with the +Z bore
at x = 5 m and y = 0, with housing DoF 0 and shaft and mechanism DoF 2.
Mate 101 seated the shaft at `(5, 0, 2)` m with one spin DoF. Duplicate
mate 102 was attributed to 101 in a satisfied report with one DoF.
The conflict edit reported [101, 103]. Removing either shoulder
restored a checker-accepted fit with mate 100. [Alignment replay](../crates/assur-check/tests/concentric.rs) ·
[Seating and attribution replay](../crates/assur-check/tests/shoulder.rs)

### Shaft spin drive verification

Driving from 0 to π/2 consumed the remaining DoF and took local
`(2, 0, 0)` to world `(5, 2, 2)` m. Both hard mates held at accepted
steps. Releasing restored one DoF at the same pose. The wrap replay
followed the nearest arc, and half-turn ambiguity and a zero trial budget
preserved the accepted report for retry. The independent checker assigned
a shifted seat to mate 101 and a flipped axis to mate 100.
[Spin replay and corruptions](../crates/assur-check/tests/spin.rs)

### Cycle acceptance

The three-plane point case left three rotational freedoms at the fixed
point. The checker accepted the solved pose and three rotations about
that point and rejected a shifted point against mate 112. The disconnected
assembly had rank 8 and mechanism DoF 10. Its floating pair, bodies 30
and 40, had six common rigid motions and two internal freedoms.
[Point fixture](../tests/fixtures/point-coincidence.json) ·
[Disconnected fixture](../tests/fixtures/disconnected.json) ·
[Component freedom contract](adr/0007-floating-component-freedom.md)

The Rust and installed Python replays exercised the shared inputs in
metres and millimetres. Linear bounds were `1e-8 m` and `1e-5 mm`
with an angular bound of `1e-8 rad` in both. The gate passed the
fixed-orientation helper regressions, off-solution finite differences
for concentric, shoulder and spin Jacobians, typed non-finite input
checks and zero-budget reports. The installed wheel passed the README
examples and 17 tests each on CPython 3.10.18 and 3.13.14. All four Rust
README snippets also passed as doctests against the built library.
[Shared gate](../tools/check.sh) · [Installed-wheel tests](../tests/python/)

```sh
ASSUR_CHECK_PYTHON=3.13 tools/check.sh
ASSUR_CHECK_PYTHON=3.10 tools/check-python.sh
cargo +1.85.0 test --locked --workspace --all-features
```

With Wasmtime 50.0.1, the [native and Wasm replay](../tools/check-report-parity.sh)
matched canonical reports, including shuffled records, equivalent pose
encodings and ordered diagnostics and component records.

| Units | Native and Wasm SHA-256 |
| --- | --- |
| Metres | `2a058178c7c256abe9a9c9526f13e2b6b3d5063d61f2a73af4c8976f0ca0638e` |
| Millimetres | `08762f4bc1b8d476e7099c8c974bbb2d064df925b616fda58aab0f83e588f966` |

## Cycle 2 — drive a closed mechanism

The analytic mechanism acceptance passed at
`b4d3439a717e4315408b74fe21117ffbee577902`. The open-chain drive plan is
retired after verification of the drive and the Assur-backed ArriX
capture. Cycle closure awaits the maintainer's review of the viewport
replay.
[Shared acceptance](../SEED.md#cycle-2--drive-a-closed-mechanism)

### Slider-crank verification

The fixture grounds body 10 and joins crank 20, rod 30 and slider 40 with
revolutes 200–202 and slider mate 203. The hard rank is 17 across 18 free-body
columns at regular samples and both dead centres. An active crank drive
gives rank 18 even at a fold. A slider drive gives rank 18 at regular
samples, and the row probe gives rank 17 at either exact fold.
[Authored fixture](../tests/fixtures/slider-crank.json) ·
[Rank probe](../src/solve/slider_crank_probe.rs) ·
[Joint contract](adr/0008-revolute-and-slider-joints.md)

The crank swept forward and back across π. The measured slider travel
matched `cos(θ) + √(4 − sin²(θ))` in metres, including `√3 m` at π/2 and
`1 m` at π. Release preserved the accepted placements and restored one
mechanism DoF. Slider steps approached both folds from both sides.
Fold targets and targets whose tolerance bands reach the fold were
rejected as singular. From an accepted fold, an interior slider target
was rejected as ambiguous. Each rejection preserved the complete report.
A smaller step retried successfully on the same side, and crank targets
selected either departure from a fold. [Continuation contract](adr/0009-slider-crank-drive.md) ·
[Rust replay](../crates/assur-check/tests/slider_crank.rs)

The independent checker accepted every replayed fit, including a common
rotated and translated world frame in Rust. It rejected a `1e-3 m` lateral
rod shift against mates 201 and 202, and a `0.01 rad` slider rotation against
mate 203. The focused suites passed joint finite differences, validation,
batch correction and the checker regression for a finite joint measurement
whose rotation intermediates overflow. The fixture used inclusive linear
tolerances of `1e-8 m` and `1e-5 mm` and an angular tolerance of `1e-8 rad`
in both units. [Checker replay and corruptions](../crates/assur-check/tests/slider_crank.rs)

The shared gate and Rust 1.85.0 workspace suite with all features passed.
The installed wheel ran the README examples and 22 tests each on CPython
3.10.18 and 3.13.14. Native and WASI runs with Wasmtime 50.0.1 matched the
canonical reports, including rejections, reordered records, and equivalent
quaternion signs and signed zeros. [Shared gate](../tools/check.sh) ·
[Python replay](../tests/python/test_slider_crank.py) ·
[Native and Wasm replay](../tools/check-report-parity.sh)

```sh
cargo test --locked -p assur --lib slider_crank
cargo test --locked -p assur-check --test slider_crank
ASSUR_CHECK_PYTHON=3.13 tools/check.sh
ASSUR_CHECK_PYTHON=3.10 tools/check-python.sh
cargo +1.85.0 test --locked --workspace --all-features
```

| Units | Native and Wasm SHA-256 |
| --- | --- |
| Metres | `85349fe1774552453650d0016f30694fec6a496358399afbf6adf51c6e120f71` |
| Millimetres | `c0318a23d0e479080fe625ef86c961563337a24c62259124d64103005c8d5951` |

### Consumer integration

The ArriX arm trace establishes the hard-mate baseline. The Assur-backed
capture exercises the authored stop, inward continuation, release and a
checked evaluation after the reference edit.

#### ArriX arm capture

The development capture at ArriX
`8b5b73876b773208427b58cf1b67f7233a5e84ef` is in
`crates/arrix-app/tests/capture/arm_drag.rs` and uses assembly
`6NDZZ2CNWB0X9` from `tests/docs/arm`. Its parent commit
`72b6d4495e48f9fbb0e2962377d05734237c109d` has the same arm tree
(`a9a54a35875349d98fe1700af3e08951ebefa6df`) and lockfile (Arris
0.9.1). The capture supplies prescribed deltas at the viewport reader's
output and uses ArriX's trial, clamp, preview and release paths. A local
ArriX session evaluates the release and width edit. The capture converts
resolved assembly-space anchors to body-local frames in metres and
records angles in radians.

Bodies 10, 20 and 30 are the grounded bracket, servo and horn. Bodies 40,
50 and 60 are grounded vendor and screw components. Mate 200 is the hinge
with references 2000 and 2001. Mate 201 is horn spin with references 2010
and 2011. The frozen fixture retains the reverse map to ArriX component
paths, joints and anchor endpoints. [Frozen fixture](../tests/fixtures/cycle-2-consumer-trace.json)

ArriX held horn spin at π/6 and previewed hinge targets 0, π/4 and π/2.
It clamped a request of 2π/3 to the authored upper stop π/2 and committed
the last preview once, with identical rotation columns and translation
changes below `4e-18 m`. An inward preview from release returned to π/4
without committing. Editing bracket width `w` from 40 to 50 mm resolved
the bore again under reference 2000. ArriX moved the bore, servo and horn
along world +X by `0.010 m` within `1.1e-14 m`, retaining both angles
and pose orientations.

#### Assur batch replay before the open-chain drive

`check_mixed` independently accepted all eight captured poses and
rejected hinge 200 alone after both moving bodies shifted by 0.1 mm
perpendicular to the hinge. `solve_mixed` preserved all eight proposed
placements exactly. Reports preserved the grounded placements, used
proper rotations and returned mates in order `[200, 201]`, with rank
10 across 12 free-body columns, mechanism DoF 2 and zero DoF for each
grounded body. The largest checked joint gap was `1.64e-17 m` and
measured axis deviations were zero. The replay uses inclusive tolerances
of `1e-8 m` and `1e-8 rad` and measures joint twist separately.
[Rust replay](../crates/assur-check/tests/consumer_trace.rs)

The first missing operation was the drive from hinge 0 to π/4 with horn
spin held at π/6. The reduced replay keeps bodies 10, 20 and 30 and both
revolutes. `SliderCrankSession::new` returns
`ExpectedSliderMate { mate: 201 }` and `ShaftSpinSession::new` returns
`ExpectedConcentricMate { mate: 200 }`. The target-free batch solve
from the previous preview holds the hinge at 0. The independent checker
accepts the hard mates at the desired ArriX preview.
[Interaction decision](ideas/slider-crank-drive.md#arm-trace-follow-up)

The batch solve from the released placements after the reference edit
returned `Satisfied`. The checker measured `1.40e-13 m` and
`1.90e-12 rad` at hinge 200 and `7.32e-14 m` and `7.24e-13 rad` at
spin 201. The resulting coordinates were `1.5987619175 rad` and
`0.4909434291 rad` versus the captured π/2 and π/6. Body 20 differed from
the reference pose by `0.00039548 m` and `0.02796559 rad`. Body 30
differed by `0.00062514 m` and `0.00468976 rad`.

#### Reproduction and verification

At Assur `682b219144686e8d5c705f1c6bd4558847edeeb8`, both ArriX
captures matched the fixture byte for byte with SHA-256
`e4b27932dd668bbc56c82de66723e6233d7b8e355043dc036962433fa8e16342`.
All five ArriX seam tests, all five Assur trace tests and the shared
Assur gate passed. The gate exercised the existing native/Wasm replays
and ran the README examples and 22 tests against a wheel installed on
CPython 3.13.14.
Run from the Assur repo root with the pinned ArriX checkout at `../arrix`.

```sh
set -e
../arrix/scripts/heavy cargo test --locked --manifest-path ../arrix/Cargo.toml -j 6 -p arrix-app --lib a_trial_stays_inside_the_limits
../arrix/scripts/heavy cargo test --locked --manifest-path ../arrix/Cargo.toml -j 6 -p arrix-cli --test c2_m1 the_servo_follows_its_joint_and_the_plates_width
../arrix/scripts/heavy cargo test --locked --manifest-path ../arrix/Cargo.toml -j 6 -p arrix-cli --test c2_m2_fk
run_dir=$(mktemp -d /tmp/assur-cycle-2-capture.XXXXXX)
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
cargo test --locked -p assur-check --test consumer_trace first_moving_preview_requires_an_open_chain_drive -- --exact --nocapture
ASSUR_CHECK_PYTHON=3.13 tools/check.sh
```

In the retirement rerun on Ubuntu 24.04.5 (Linux 7.0.0-44-generic,
x86-64, Ryzen 9 7950X) with Rust 1.99.0 (`b940084d7`), ArriX's
optimized test profile measured 4.04–18.26 μs for preview forward
kinematics. From submission to session completion, release took
2.83–2.84 ms and the width edit 514–523 ms. These measurements are in
the separate `timing.json`. ArriX forward kinematics has no iterative
solve budget.

In Assur's unoptimized test profile, the eight batch proposal calls took
120–202 μs, the reduced arm batch call took 128 μs and the solve after
the width edit took 365 μs. The slider-crank and shaft-spin setup errors
took about 17 μs and 9 μs, respectively. These timings cover the entry
point calls, excluding record extraction, application and the checker.
Each batch call had a budget of 64 trials. The batch report does not
expose a trial count.

#### Assur-backed ArriX capture

The development adapter at ArriX
`a5b18156a5b2938ea35c43771cfc0b28a2123fad` is based on
`8b5b73876b773208427b58cf1b67f7233a5e84ef`. Its native test lock
resolves `assur 0.1.0` from Git commit
`1950c6345edaaefbdbfd0f6bdf4c1ce60795d7d6` with its default features
and ArriX's locked `libm 0.2.16`. The capture takes authored grounded
poses, refreshed local attachment frames and evaluated coordinates
before ArriX calls forward kinematics. It uses identity input poses for
the free bodies. Assur drives the raw angle from the viewport reader seam
with the resolved hinge limits. The horn stays at its accepted angle in
unbounded mode because its authored limits reach the principal seam.
The accepted upper-stop angle π/2 round-trips exactly through ArriX's
command formatting.
ArriX commits it once. The inward preview leaves the document there.
After the width edit Assur evaluates the refreshed local reference 2000
at the committed coordinates.
[Adapter seams](adr/0010-open-chain-revolute-drive.md#arrix-adapter-seams)

The external checker accepted all eight samples at `1e-8 m` and
`1e-8 rad`, including independent twist measurements. The maximum
revolute origin gap was `1.70e-17 m` and both measured axis deviations
were zero throughout. The checker matched the frozen poses, local
attachments and release command. It failed as expected when explicitly
run without `ASSUR_ARM_ADAPTER_TRACE` or with a missing file.
[Checker](../crates/assur-check/tests/consumer_trace.rs)

ArriX's `scripts/gate` passed 1,392 default and 1,426 all-features
workspace tests, doctests, the wasm and web builds, the wasm determinism
tests, both plugin workspaces and the gate self-tests. Its pre-commit
formatting, Clippy and repository lints passed.

The checked Assur-backed run wrote
`/tmp/assur-arm-adapter.6Vq6wX/trace.json` with SHA-256
`09bbb8ac40143d9b8e7c2f43aff6d9c23a33221e3be94f000035804c63c97685`.
The run at the committed adapter revision reproduced those bytes.
The pinned ArriX baseline again matched the frozen fixture byte for byte
at `e4b27932dd668bbc56c82de66723e6233d7b8e355043dc036962433fa8e16342`.
Both runs used ArriX's optimized test profile on Linux 7.0.0-44-generic,
x86-64, Ryzen 9 7950X, with Rust 1.99.0 (`b940084d7`). The calls to
each pose provider are timed directly. Document times span opening or
submitting through receipt of `Finished`. Each capture writes these
measurements to its own `timing.json`.

| Phase | ArriX baseline | Assur-backed capture |
| --- | ---: | ---: |
| Document open | 440.34 ms | 446.92 ms |
| Assur session initialization | — | 35.21 μs |
| Pose provider, four previews | 2.43–12.17 μs | 6.59–10.02 μs |
| Pose provider, release | — | 0.13 μs |
| Document release evaluation | 1.99 ms | 2.15 ms |
| Pose provider, inward preview | 5.98 μs | 11.90 μs |
| Document width edit evaluation | 340.23 ms | 342.30 ms |
| Assur evaluation at the edited width | — | 20.97 μs |

Run from the Assur repository root with both ArriX revisions available
locally. Cargo locks the exact Assur Git object. The command-local Git
settings fetch that object from the Assur checkout and preserve the
manifest and lockfile's canonical source URL.

```sh
set -e
assur_repo=$(pwd -P)
assur_revision=1950c6345edaaefbdbfd0f6bdf4c1ce60795d7d6
arrix_base=8b5b73876b773208427b58cf1b67f7233a5e84ef
arrix_adapter=a5b18156a5b2938ea35c43771cfc0b28a2123fad
git cat-file -e "$assur_revision^{commit}"
replay_dir=$(mktemp -d)
git -C ../arrix worktree add --detach "$replay_dir/arrix-baseline" "$arrix_base"
git -C ../arrix worktree add --detach "$replay_dir/arrix-adapter" "$arrix_adapter"
(
  cd "$replay_dir/arrix-baseline"
  ARRIX_ARM_TRACE_DIR="$replay_dir/baseline" scripts/heavy cargo test --locked -j 6 \
    -p arrix-app --lib joint_drag_capture::capture_arm_drag -- --ignored --exact
)
(
  cd "$replay_dir/arrix-adapter"
  GIT_CONFIG_COUNT=1 GIT_CONFIG_KEY_0="url.file://$assur_repo.insteadOf" \
    GIT_CONFIG_VALUE_0=https://github.com/arris-labs/assur.git CARGO_NET_GIT_FETCH_WITH_CLI=true \
    ARRIX_ARM_TRACE_DIR="$replay_dir/adapter" scripts/heavy cargo test --locked -j 6 \
    -p arrix-app --lib joint_drag_capture::capture_arm_drag_with_assur -- --ignored --exact
)
cmp "$replay_dir/baseline/trace.json" tests/fixtures/cycle-2-consumer-trace.json
ASSUR_ARM_ADAPTER_TRACE="$replay_dir/adapter/trace.json" \
  cargo test --locked -p assur-check --test consumer_trace \
  checks_assur_backed_arm_capture -- --ignored --exact --nocapture
sha256sum "$replay_dir/baseline/trace.json" "$replay_dir/adapter/trace.json"
```

#### Open-chain revolute drive verification

The reduced and full arm replays matched the recorded poses within the
inclusive `1e-8 m` and `1e-8 rad` tolerances. The `π/4` hinge preview
held horn spin at `π/6` and had rank 12 on 12 free-body columns. An exact
`π/2` request reached the upper stop without clamping, and a `2π/3`
request clamped to the same angle. The lower-stop mirror and adjacent
representable targets verified exact stop classification, no-clamp
rejection and inward continuation. Release kept the pose, angles and
upper stop while restoring hard rank 10 and two mechanism DoF. The servo
had one DoF, the horn two and grounded bodies zero.
[Angle rules](adr/0010-open-chain-revolute-drive.md#angle-semantics-and-records) ·
[Arm replay](../crates/assur-check/tests/consumer_trace.rs) ·
[Lower-stop fixture](../crates/assur-check/tests/revolute_chain.rs)

The independent checker accepted both joints after the 40 to 50 mm width
edit at the committed coordinates. Both moving bodies translated `0.010 m`
along world +X and kept their orientations. Shifting both by 0.1 mm
perpendicular to the hinge caused the checker to reject mate 200 alone.
Unbounded drive tests followed the nearest arc across the seam in both
directions and retried after a guarded half turn preserved the accepted
report. [Rust angle tests](../src/solve/revolute_chain.rs) ·
[Installed Python replay](../tests/python/test_revolute_chain.py)

The retirement review reran full acceptance at Assur
`1d709c1fc17c613902232a6c79b9c18431cbfead`. Both pinned ArriX captures
reproduced their recorded digests. The explicit checker accepted all
eight adapter samples, with maximum deviations of `1.70e-17 m` and
`0 rad`. The shared gate and Rust 1.85.0 all-features workspace suite
passed the existing batch, shaft and slider-crank regressions alongside
the new chain cases. The installed wheel ran the README examples and
27 tests each on CPython 3.13.14 and 3.10.18.
[Shared gate](../tools/check.sh) · [ArriX capture commands](#assur-backed-arrix-capture)

```sh
cargo test --locked -p assur --lib revolute_chain
cargo test --locked -p assur-check --test revolute_chain --test consumer_trace
ASSUR_CHECK_PYTHON=3.13 tools/check.sh
ASSUR_CHECK_PYTHON=3.10 tools/check-python.sh
cargo +1.85.0 test --locked --workspace --all-features
```

The combined replay matched native and WASI canonical reports with
Wasmtime 50.0.1. It retains the earlier cases and includes reordered
records, equivalent quaternion signs and signed zeros, bound outcomes,
drive rejection, release and edited evaluation for the chain. The linear
tolerance in millimetres is `1e-5 mm`, with the same angular tolerance.
[Parity gate](../tools/check-report-parity.sh) ·
[Replay source](../crates/assur-check/examples/report-parity.rs)

| Units | Native and Wasm SHA-256 |
| --- | --- |
| Metres | `5637a7393e7ba9a678342cdca655f89a2b543f5501bd9743a5c3b7986d4ffc9b` |
| Millimetres | `97f7692c8a4cc650ed8fb75acc1247fdf8501f1a4d12ce3d39972b485236e462` |

#### Cycle 2 closure question

- ⚠ OPEN: At `/close-cycle`, the Assur maintainer decides whether a replay
  that injects prescribed joint-angle deltas at the viewport reader's
  output satisfies the charter's drag requirement. If pointer-to-angle
  or general Cartesian target evidence is required, record the missing
  capture before closing the cycle.
  [Charter](../SEED.md#cycle-2--drive-a-closed-mechanism) ·
  [Arm follow-up decision](ideas/slider-crank-drive.md#arm-follow-up-decision)
