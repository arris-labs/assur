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
`b4d3439a717e4315408b74fe21117ffbee577902`. The real consumer trace remains
open. [Shared acceptance](../SEED.md#cycle-2--drive-a-closed-mechanism)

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

Open. Replay a real multi-part drag, drive to a travel limit, release,
reference edit and subsequent solve through a consumer-owned adapter.
Record caller IDs, residuals, limits, branch continuity and solve cost.
[Charter](../SEED.md#cycle-2--drive-a-closed-mechanism)
