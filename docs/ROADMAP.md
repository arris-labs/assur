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

Closed. [Shared acceptance](../SEED.md#cycle-2--drive-a-closed-mechanism)
passed at `e37671c8bee3d288e109d5dfc502a3aaccf0632a`.

### Slider-crank verification

The fixture grounds body 10 and joins crank 20, rod 30 and slider 40 with
revolutes 200–202 and slider mate 203. The crank swept forward and back
across π. At every accepted step the independent checker accepted the
hard joints and slider travel matched `cos(θ) + √(4 − sin²(θ))`, including
3 m at the start, √3 m at π/2 and 1 m at π. The hard rank was 17 across
18 free-body columns. Release kept the accepted pose and restored one
mechanism degree of freedom. [Authored fixture](../tests/fixtures/slider-crank.json) ·
[Rust replay](../crates/assur-check/tests/slider_crank.rs)

Slider drives approached both dead centres from both sides. A target at
a fold returned a singular rejection. A slider target departing an
accepted fold returned branch ambiguity. Both preserved the accepted
report. A smaller slider step could retry on its original side, and a
crank target could select either departure from a fold. The checker
rejected a displaced rod against mates 201 and 202 and a rotated slider
against mate 203. [Continuation contract](adr/0009-slider-crank-drive.md) ·
[Installed Python replay](../tests/python/test_slider_crank.py)

### Consumer integration

#### ArriX arm capture

ArriX baseline `8b5b73876b773208427b58cf1b67f7233a5e84ef` replays
assembly `6NDZZ2CNWB0X9` from `tests/docs/arm`. Body 10 is the grounded
bracket. Bodies 20 and 30 are the moving servo and horn. Bodies 40, 50 and
60 are isolated grounded components. The fixture maps hinge 200, horn
spin 201 and their references back to ArriX component paths, joints and
anchor endpoints. The baseline trace matched the frozen fixture byte for
byte. [Frozen fixture](../tests/fixtures/cycle-2-consumer-trace.json)

#### Assur batch replay before the open-chain drive

The batch solver preserved the captured proposals and fit the hard mates
after the width edit. The target-free solve held the hinge at zero when
started from the preceding preview. After the width edit, the solve
started from the released pose and changed both joint coordinates.
These cases motivated the open-chain drive and explicit coordinate
evaluation. [Baseline checks](../crates/assur-check/tests/consumer_trace.rs) ·
[Drive decision](ideas/slider-crank-drive.md#arm-follow-up-decision)

#### Assur-backed ArriX capture

The development adapter at ArriX `a5b18156a5b2938ea35c43771cfc0b28a2123fad`
locks Assur at `1950c6345edaaefbdbfd0f6bdf4c1ce60795d7d6`. It starts the
drag with prescribed joint-angle deltas at the viewport reader’s output.
The preview drove the hinge from 0 to π/4 with horn spin held at π/6.
An exact π/2 request reached the upper stop, and a 2π/3 request clamped
to the same angle. Release kept the pose and committed the angle once.
An inward preview from π/2 returned to π/4 while the document kept the
committed angle. Editing the bracket width from 40 to 50 mm refreshed
reference 2000. Evaluation at the committed coordinates translated both
moving bodies 0.010 m along world +X and preserved their orientations.
[Adapter seams](adr/0010-open-chain-revolute-drive.md#arrix-adapter-seams)

The closure rerun measured 6.47–8.68 μs for the four Assur preview calls,
11.28 μs for the inward preview, 0.13 μs for release and 21.75 μs for
edited evaluation. ArriX took 1.88 ms from release submission to document
completion and 344.40 ms for the width edit. The optimized native test
writes these measurements to `timing.json` beside the trace.

<a id="cycle-2-closure-question"></a>

#### Cycle 2 drag acceptance

The maintainer accepted the replay at the viewport reader’s output on
2026-12-07. It exercises the temporary drag preview, travel stop, release
and reference edit through the consumer-owned adapter. ArriX’s separate
pointer-to-angle unit test passed. A supplemental viewport visual test
timed out during closure verification. [Charter](../SEED.md#cycle-2--drive-a-closed-mechanism)

#### Open-chain revolute drive verification

The independent checker accepted all eight Assur-backed poses at
`1e-8 m` and `1e-8 rad`. The maximum joint-origin gap was `1.70e-17 m`
and the maximum axis deviation was `0 rad`. The checker also measured
joint twist and rejected only hinge 200 when both moving bodies were
shifted 0.1 mm perpendicular to it. The Rust replay verified stop
classification, report preservation after rejection and inward retry.
The driven arm had rank 12 across 12 free-body columns. Release restored
hard rank 10 and two mechanism degrees of freedom at the accepted pose.
[Arm replay and checker](../crates/assur-check/tests/consumer_trace.rs) ·
[Lower-stop fixture](../crates/assur-check/tests/revolute_chain.rs) ·
[Installed Python replay](../tests/python/test_revolute_chain.py)

### Cycle acceptance

The shared gate and Rust 1.85.0 all-features workspace suite passed. The
installed wheel ran the README examples and 27 tests each on CPython
3.10.18 and 3.13.14. Native and WASI canonical reports matched with
Wasmtime 50.0.1, including reordered records, equivalent pose encodings,
bound outcomes, rejections, release and edited evaluation.
[Shared gate](../tools/check.sh) · [Replay source](../crates/assur-check/examples/report-parity.rs)

| Replay | SHA-256 |
| --- | --- |
| Native and Wasm, metres | `5637a7393e7ba9a678342cdca655f89a2b543f5501bd9743a5c3b7986d4ffc9b` |
| Native and Wasm, millimetres | `97f7692c8a4cc650ed8fb75acc1247fdf8501f1a4d12ce3d39972b485236e462` |
| ArriX baseline | `e4b27932dd668bbc56c82de66723e6233d7b8e355043dc036962433fa8e16342` |
| Assur-backed ArriX | `09bbb8ac40143d9b8e7c2f43aff6d9c23a33221e3be94f000035804c63c97685` |

Run the checks from the recorded Assur checkout with both ArriX commits
available in `../arrix`. The command-local Git redirect resolves the
adapter’s locked Assur commit from the local checkout.

```sh
set -eu
ASSUR_CHECK_PYTHON=3.13 tools/check.sh
ASSUR_CHECK_PYTHON=3.10 tools/check-python.sh
cargo +1.85.0 test --locked --workspace --all-features

assur_repo=$(pwd -P)
replay_dir=$(mktemp -d)
git -C ../arrix worktree add --detach "$replay_dir/arrix-baseline" 8b5b73876b773208427b58cf1b67f7233a5e84ef
git -C ../arrix worktree add --detach "$replay_dir/arrix-adapter" a5b18156a5b2938ea35c43771cfc0b28a2123fad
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
