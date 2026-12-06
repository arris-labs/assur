# Architecture

## Implemented

The root `assur` crate exposes the fixed-orientation point coincidence
helper, assembly records and two batch entry points. `solve` accepts
same-sense concentric mates. `solve_mixed` also accepts signed
point-to-plane distance mates. Both validate authored records, resolve
mate endpoints and use the same damped least squares loop to update
free-body placements. The loop assembles six rows per concentric mate and
one per signed distance mate in mate ID order. The report contains the
last accepted placements, per-mate deviations and an outcome. Satisfied
poses include local equality freedom. [Rust facade](../src/lib.rs) ·
[Solver](../src/solve.rs) · [Signed distance ADR](adr/0004-signed-point-plane-distance.md)

The optional PyO3 module calls the same Rust entry points. Maturin builds
the Python wheel with the type stub. The Rust core builds for
`wasm32-unknown-unknown` without Python. [Python binding](../src/python.rs) ·
[Packaging](../pyproject.toml) · [Shared gate](../tools/check.sh)

The workspace crate `assur-check` depends on the public assembly records
and validation in `assur`. Its `check` and `check_mixed` entry points
verify candidate poses and grounded placements, then measure each mate
directly from the authored geometry using the checker's own transforms.
Both crates use shared authored fixtures, and a development-only replay
checks canonical reports on native and `wasm32-wasip1` with Wasmtime.
[Checker ADR](adr/0002-independent-checker.md) ·
[Replay source](../crates/assur-check/examples/report-parity.rs)

## Consumer boundary

A consumer resolves the bore and shoulder plane on housing 10 and the
axis and seat point on shaft 20, then supplies their IDs, body-local
geometry and initial placements. The solver returns candidate placements
and measurements in the caller's IDs. The consumer owns geometry
extraction, selection repair, persistence and whether to apply the
placements. [Charter boundary](../SEED.md#3-the-assembly-boundary)

## Planned interaction

An interactive session will keep its last accepted placements as the start
for the next drag or drive. A rejected step preserves that state for retry.
[Solve contracts](../SEED.md#5-solve-and-verification-contracts)
