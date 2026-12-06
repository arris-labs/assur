# Roadmap

## 0.1.0 baseline

Commit `82a8546` implements fixed-orientation point coincidence.
The [shared gate](../tools/check.sh) verified formatting, Clippy, one Rust
unit test, one doctest and a Wasm core build. The
[installed-wheel check](../tools/check-python.sh) passed the README example
and [three Python regressions](../tests/python/test_point_coincidence.py)
on CPython 3.10 and 3.13.

## Cycle 1 — seat and rotate a shaft

Open. Shaft alignment, seating, spin, release and shoulder mate
attribution are verified. The shared cycle acceptance is still open.

| Edit | Expected result |
| --- | --- |
| Add concentric mate 100 | Shaft 20 aligns with the +Z bore of grounded housing 10. Its origin has x = 5, y = 0. The shaft and mechanism each have 2 DoF. |
| Add zero signed shoulder distance mate 101 | The shaft origin is (5, 0, 2). Spin remains as 1 DoF. |
| Drive spin by π/2 and release | The shaft's local (2, 0, 0) reaches world (5, 2, 2). The hard mates hold at each accepted step. Releasing the drive restores 1 DoF. |
| Duplicate mate 101 as 102 | The fit is satisfied with 1 DoF and reports 102 as redundant in canonical ID order. |
| Require distance 1 with mate 103 on the seated case | The report identifies conflict [101, 103]. Removing either mate restores feasibility. |

### Concentric mate 100 verification

At `aa0451f`, the [concentric fixture](../tests/fixtures/concentric.json)
solved from a displaced, tilted shaft in metres and millimetres. Housing 10
stayed fixed and shaft 20 aligned with the +Z bore at x = 5 m and y = 0.
Rank was 4, with 0 DoF for the housing and 2 DoF for the shaft and mechanism.
The angular tolerance was `1e-8 rad` in both variants. The linear tolerances
were `1e-8 m` and `1e-5 mm`. The independent checker accepted aligned and
axially shifted, spun poses and rejected lateral displacement and a flipped
axis against mate 100. It also measured a unit lateral offset correctly
when both bodies shared a world coordinate of `2^53`. The tests cover
typed validation with caller IDs, a zero trial budget that returns the
initial pose, and finite differences for both Jacobian endpoint blocks.

```sh
cargo test --locked -p assur --lib concentric
cargo test --locked -p assur-check --test concentric
cargo +1.85.0 test --locked --workspace --all-features
tools/check.sh
ASSUR_CHECK_PYTHON=3.10 tools/check-python.sh
```

The [README examples](../README.md) passed for Rust and for wheels installed
on CPython 3.13 and 3.10. The shared gate executes the
[native and Wasm replay](../tools/check-report-parity.sh) with shuffled
records, equivalent quaternion signs, signed zeros and ordered diagnostics.
With Wasmtime 50.0.1 the paired SHA-256 digests matched in each unit variant.

| Units | Native and Wasm SHA-256 |
| --- | --- |
| Metres | `95cf53be5d87d9bdbf0103c706765881699e3ecefeb807c365976acccd91040b` |
| Millimetres | `6c6994288fa0763f2898c94ff7635ff1ee7a4c05e87fc5a642014fd428dbf299` |

### Signed shoulder distance mate 101 verification

At `277a6b139545470181352360a9af19180fd65e3b`, the mixed fixture
solved mates 100 and 101 together in metres and millimetres. Housing 10
stayed fixed and shaft 20 seated at `(5, 0, 2)` m with its +Z axis aligned.
Target −1 m seated the shaft at z = 1 m. Both targets gave rank 5, with
0 DoF for the housing and 1 DoF each for the shaft and mechanism. The
linear tolerances were `1e-8 m` and `1e-5 mm`. The angular tolerance was
`1e-8 rad` in both variants. [Fixture](../tests/fixtures/shoulder.json) ·
[Seating contract](adr/0004-signed-point-plane-distance.md)

The independent checker accepted seated and spun poses, rejected the
flipped axis against mate 100, and rejected seats shifted by ±1 m against
mate 101 with signed errors. The solver and checker agreed at and just
outside the inclusive linear tolerance for different characteristic
lengths. They also agreed just outside the bound with a rotated plane.
The focused tests cover normal and target reversal, a local offset at a
shared world z of `2^53`,
typed validation with caller IDs, and a zero trial budget that returns
the authored placements and ordered deviations. An isolated shoulder
gave rank 1 with one free endpoint body and rank 0 with both endpoints on
the same free body. Both endpoint Jacobian blocks met the `1e-9` central
difference bound at tangent step `1e-5` in each unit variant.
[Integration tests](../crates/assur-check/tests/shoulder.rs)

The following checks passed, including the Wasm core build and the Rust
and installed-wheel [README examples](../README.md). The installed wheel
passed all 11 Python tests on CPython 3.10 and 3.13.

```sh
cargo test --locked -p assur --lib shoulder
cargo test --locked -p assur-check --test shoulder
cargo test --locked -p assur --lib
cargo +1.85.0 test --locked --workspace --all-features
tools/check.sh
tools/check-report-parity.sh
ASSUR_CHECK_PYTHON=3.10 tools/check-python.sh
```

The shared gate ran the [native and Wasm replay](../tools/check-report-parity.sh)
with Wasmtime 50.0.1. It exercised solved, zero-budget and corrupted
candidates, reordered records, and equivalent pose encodings. Each SHA-256
digest covers both the concentric and mixed reports in its unit variant.

| Units | Native and Wasm SHA-256 |
| --- | --- |
| Metres | `84b92c7a07ffb146639eb621c9c17d2e2e1614559c63a3b3183250d30f90fab5` |
| Millimetres | `1ab9ae3f1ede934401f9d735997b9b203e31ab859fa464009a12aa4359def304` |

### Shaft spin drive verification

At `9ecb28996bbf2dde5706bde529fd48fb5e998c3b`, the seated shaft drove
through 0, π/8, π/4 and π/2 in metres and millimetres. Each accepted
step preserved grounded housing 10 and satisfied mates 100 and 101.
The linear tolerances were `1e-8 m` and `1e-5 mm`, and angular deviations
and spin error stayed within `1e-8 rad`. The shaft's local +X marker
reached world `(5, 2, 2)` m within `1e-7 m` or `1e-4 mm`. The drive
raised rank from 5 to 6 and reduced the shaft and mechanism DoF from 1
to 0. Release restored rank 5 and 1 DoF at identical canonical placements.
The tests also drove from the released pose and from the batch solution
of a displaced, tilted shaft. [Shared fixture](../tests/fixtures/spin.json) ·
[Drive contract](adr/0005-shaft-spin-drive.md)

A half-turn tie and a zero trial budget preserved the last accepted
report for retry. The wrap replay measured +π/4 from 7π/8 to −7π/8 and
−π/4 on the return. The independent checker accepted both hard mates
at each accepted pose. It assigned a +1 m axial shift to mate 101 and
a flipped axis to mate 100. An independent marker measurement detected
the π/2 spin error when the seated rotation replaced the driven rotation.
The angular tangent row met the `1e-9` central-difference bound at step
`1e-5` in both units, including a rotated housing and tilted shaft.
[Angular tests](../src/spin.rs) · [Checker replay](../crates/assur-check/tests/spin.rs)

The following checks passed, including the Rust README examples, the
Wasm core build, and the Python README examples and 14 tests on wheels
installed under CPython 3.10.18 and 3.13.14.

```sh
cargo test --locked -p assur --lib spin
cargo test --locked -p assur --lib
cargo test --locked -p assur-check --test spin
cargo +1.85.0 test --locked --workspace --all-features
ASSUR_CHECK_PYTHON=3.10 tools/check-python.sh
tools/check.sh
```

The [native and Wasm replay](../tools/check-report-parity.sh) matched on
Wasmtime 50.0.1 with reordered records and equivalent quaternion signs
and signed zeros. Each digest includes the batch reports and the spin
initialization, accepted steps, rejected requests, wrap and release.
The batch prefixes retained the shoulder verification digests above.

| Units | Native and Wasm SHA-256 |
| --- | --- |
| Metres | `7e19088551dbc8c3cfefc6994dbde80492e56a80a4d417838bd84ba15c119386` |
| Millimetres | `a08fed5b94bb573f9c328a354f254aee927e15e5b5ef04b4b29a2082490bb96b` |

### Shoulder mate attribution verification

In metres and millimetres, duplicate mate 102 was attributed to mate 101.
The checker accepted the seated shaft with all three mates satisfied,
rank 5 and 1 DoF. The separate conflict edit reported [101, 103]. Removing
either mate produced a checker-accepted alignment and a seat at z = 2 m
or z = 3 m, depending on the remaining target.
[Shared fixture](../tests/fixtures/shoulder.json) ·
[Attribution contract](adr/0006-shoulder-mate-attribution.md)

Retirement verification at `b4361f3e76824791e465a2bae0e942fbe61024d0`
passed the shared gate and the Rust 1.85 workspace tests with all features.
The installed wheel passed the README examples and 15 tests each on
CPython 3.10.18 and 3.13.14. Reordered inputs and equivalent pose encodings
kept the canonical reports identical. The executed native and Wasm replay
matched in both unit variants.

| Units | Native and Wasm SHA-256 |
| --- | --- |
| Metres | `bb7b27723ec2e6fef498ad4fbf8661b25802a94f044e8945b6a50b1c4c7eeb4c` |
| Millimetres | `16d4a4de10ffacd9a2d123b19d2db2838126dc965cd43be57ff2601056fcdb2d` |

### Cycle acceptance

Closing the cycle requires checker corruption tests, finite-difference
checks, Rust and installed-wheel replays, and matching executed native and
Wasm report digests with shuffled inputs. The [charter fixture](../SEED.md#cycle-1--seat-and-rotate-a-shaft)
specifies the complete acceptance, including failure cases.

## Cycle 2 — drive a closed mechanism

Open. Replay the planar slider-crank and check regular mobility, positions
and behavior at dead centre. Use a consumer-owned adapter to replay a real
multi-part edit trace when it becomes available. The [charter](../SEED.md#cycle-2--drive-a-closed-mechanism)
defines the analytic and consumer acceptance.
