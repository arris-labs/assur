# Roadmap

## 0.1.0 baseline

Commit `82a8546` implements fixed-orientation point coincidence.
The [shared gate](../tools/check.sh) verified formatting, Clippy, one Rust
unit test, one doctest and a Wasm core build. The
[installed-wheel check](../tools/check-python.sh) passed the README example
and [three Python regressions](../tests/python/test_point_coincidence.py)
on CPython 3.10 and 3.13.

## Cycle 1 — seat and rotate a shaft

Open. The first implementation slice is a concentric solve through Rust
and Python, with an independent measurement of the resulting pose.
Resolve the applicable [kickoff questions](../SEED.md#9-decisions-at-kickoff)
in ADRs as the corresponding public types and numerical checks are defined.

| Edit | Expected result |
| --- | --- |
| Add concentric mate 100 | Shaft 20 aligns with the +Z bore of grounded housing 10. Its origin has x = 5, y = 0. The shaft and mechanism each have 2 DoF. |
| Add zero signed shoulder distance mate 101 | The shaft origin is (5, 0, 2). Spin remains as 1 DoF. |
| Drive spin by π/2 and release | The shaft's local (2, 0, 0) reaches world (5, 2, 2). The hard mates hold at each accepted step. Releasing the drive restores 1 DoF. |
| Duplicate mate 101 as 102 | The fit is satisfied with 1 DoF and reports 102 as redundant in canonical ID order. |
| Require distance 1 with mate 103 on the seated case | The report identifies conflict [101, 103]. Removing either mate restores feasibility. |

Closing the cycle requires checker corruption tests, finite-difference
checks, Rust and installed-wheel replays, and matching executed native and
Wasm report digests with shuffled inputs. The [charter fixture](../SEED.md#cycle-1--seat-and-rotate-a-shaft)
specifies the complete acceptance, including failure cases. Add the exact
fixture commands and tolerances as the solver, checker and replay land.

## Cycle 2 — drive a closed mechanism

Open. Replay the planar slider-crank and check regular mobility, positions
and behavior at dead centre. Use a consumer-owned adapter to replay a real
multi-part edit trace when it becomes available. The [charter](../SEED.md#cycle-2--drive-a-closed-mechanism)
defines the analytic and consumer acceptance.
