# Roadmap

## 0.1.0 baseline

Commit `82a8546` implements fixed-orientation point coincidence.
The [shared gate](../tools/check.sh) verified formatting, Clippy, one Rust
unit test, one doctest and a Wasm core build. The
[installed-wheel check](../tools/check-python.sh) passed the README example
and [three Python regressions](../tests/python/test_point_coincidence.py)
on CPython 3.10 and 3.13.

## Cycle 1 — seat and rotate a shaft

Open. The concentric solve is verified. Next, add signed shoulder distance
mate 101 to remove axial travel while leaving spin.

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
