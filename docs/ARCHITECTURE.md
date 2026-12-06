# Architecture

## Implemented

The root `assur` crate exposes the fixed-orientation point coincidence
helper, assembly records and a batch solver for same-sense concentric
mates. The solver validates the authored records, resolves mate endpoints
and uses damped least squares to update free-body placements. The report
contains the last accepted placements, per-mate deviations and an outcome.
Satisfied poses include local equality freedom. [Rust facade](../src/lib.rs) ·
[Solver](../src/solve.rs)

The optional PyO3 module calls the same Rust entry points. Maturin builds
the Python wheel with the type stub. The Rust core builds for
`wasm32-unknown-unknown` without Python. [Python binding](../src/python.rs) ·
[Packaging](../pyproject.toml) · [Shared gate](../tools/check.sh)

The workspace crate `assur-check` depends on the public assembly records
and validation in `assur`. It verifies candidate poses and grounded
placements, then measures each mate directly from the authored geometry.
The checker computes its own transforms and geometric deviations. Both
crates use the same test fixture, and a development-only replay checks
canonical reports on native and `wasm32-wasip1` with Wasmtime.
[Checker ADR](adr/0002-independent-checker.md) ·
[Replay source](../crates/assur-check/examples/report-parity.rs)

## Consumer boundary

A consumer resolves the bore on housing 10 and the axis on shaft 20, then
supplies their IDs, body-local geometry and initial placements. The solver
returns candidate placements and measurements in the caller's IDs. The
consumer owns geometry extraction, selection repair, persistence and
whether to apply the placements. [Charter boundary](../SEED.md#3-the-assembly-boundary)

## Planned interaction

An interactive session will keep its last accepted placements as the start
for the next drag or drive. A rejected step preserves that state for retry.
[Solve contracts](../SEED.md#5-solve-and-verification-contracts)
