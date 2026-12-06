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

Open. Replay the planar slider-crank and check regular mobility, positions
and behavior at dead centre. Use a consumer-owned adapter to replay a real
multi-part edit trace when it becomes available. The [charter](../SEED.md#cycle-2--drive-a-closed-mechanism)
defines the analytic and consumer acceptance.
