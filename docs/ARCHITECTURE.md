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

`ShaftSpinSession` owns the resolved hard mates, grounded bore geometry,
fixed length scale and last accepted report for a seated shaft. Each
drive starts from that report and uses the same trial loop, appending one
angular row after the authored hard-mate rows. A local angle chart anchored
at the accepted phase bounds the trial steps. The session replaces its
report when a candidate satisfies both hard mates and the spin tolerance at
rank six. A rejected request leaves that report available for retry.
Release clears the target and recomputes hard-mate freedom at the same
placements. [Rust session](../src/solve/shaft_spin.rs) ·
[Angular evaluation](../src/spin.rs) · [Drive ADR](adr/0005-shaft-spin-drive.md)

The optional PyO3 module calls the same Rust entry points. Maturin builds
the Python wheel with the type stub. The Python session exposes snapshots
of the accepted Rust report. The Rust core builds for
`wasm32-unknown-unknown` without Python. [Python binding](../src/python.rs) ·
[Packaging](../pyproject.toml) · [Shared gate](../tools/check.sh)

The workspace crate `assur-check` depends on the public assembly records
and validation in `assur`. Its `check` and `check_mixed` entry points
verify candidate poses and grounded placements, then measure each mate
directly from the authored geometry using the checker's own transforms.
Both crates use shared authored fixtures, and a development-only replay
checks canonical reports on native and `wasm32-wasip1` with Wasmtime.
The shaft integration replay checks each accepted pose with `check_mixed`
and measures spin independently from the transformed shaft marker.
[Checker ADR](adr/0002-independent-checker.md) ·
[Shaft integration tests](../crates/assur-check/tests/spin.rs) ·
[Replay source](../crates/assur-check/examples/report-parity.rs)

## Consumer boundary

A consumer resolves the bore and shoulder plane on housing 10 and the
axis and seat point on shaft 20, then supplies their IDs, body-local
geometry and initial placements. The solver returns candidate placements
and measurements in the caller's IDs. The consumer owns geometry
extraction, selection repair, persistence and whether to apply the
placements. For a drive, the consumer also supplies the local registration
directions and chooses intermediate targets when needed. The session
holds the drive in memory and the caller retains ownership of authored
assembly records and undo. [Charter boundary](../SEED.md#3-the-assembly-boundary)

## Planned interaction

General drag and drive behavior remains open. The Cycle 2 slider-crank
replay will inform branch selection and the least-change policy at dead
centre. [Cycle 2 acceptance](ROADMAP.md#cycle-2--drive-a-closed-mechanism)
