# Architecture

## Implemented

The root `assur` crate exposes the fixed-orientation point coincidence
helper, assembly records and two batch entry points. `solve` accepts
same-sense concentric mates. `solve_mixed` also accepts signed
point-to-plane distance, revolute and slider mates. Both validate authored
records, resolve mate endpoints and use the same damped least squares loop
to update free-body placements. The loop assembles hard rows in mate ID
order and free-body columns in body ID order. The report contains the last
accepted placements, per-mate deviations and an outcome. Satisfied poses
include local equality freedom. [Rust facade](../src/lib.rs) ·
[Solver](../src/solve.rs) · [Signed distance ADR](adr/0004-signed-point-plane-distance.md) ·
[Joint ADR](adr/0008-revolute-and-slider-joints.md)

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

`SliderCrankSession` owns the resolved linkage, fixed authored scale and
last accepted report for a grounded inline planar loop. Crank targets can
cross dead centre through intermediate targets in one local angle chart.
Slider targets stay on the regular interval containing the accepted pose.
The session bounds trial rotation arcs and checks slider drive authority
along the hard-joint null direction before accepting a fitted candidate.
Both drives append one temporary row in the driven body's columns, share
one trial budget per request and accept only at full driven rank. Rejected
requests preserve the entire report. Release clears the drive and measures
hard-joint freedom at the accepted placements. [Rust session](../src/solve/slider_crank.rs) ·
[Continuation ADR](adr/0009-slider-crank-drive.md)

`evaluate_revolute_chain` resolves a directed serial chain and composes
child poses from the grounded root, body-local attachment frames and
explicit joint coordinates. It shares hard-joint measurement and rank
with the mixed solver. `RevoluteChainSession` retains the resolved chain
and last accepted report. A drive replaces one coordinate, composes a
candidate and accepts it after hard-joint fit and twist checks. Release
restores the retained hard-mate freedom at the accepted pose.
[Rust evaluator and session](../src/solve/revolute_chain.rs) ·
[Revolute-chain ADR](adr/0010-open-chain-revolute-drive.md)

The optional PyO3 module calls the same Rust entry points. Maturin builds
the Python wheel with the type stub. Python sessions expose snapshots of
the accepted Rust reports. The Rust core builds for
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
The slider-crank replay uses `check_mixed` for the hard joints and compares
the driven poses and coordinates to an independently evaluated analytic
linkage. The closed form is confined to the replay and tests.
The revolute-chain replay compares the composed poses to the frozen ArriX
capture and uses `check_mixed` and separate twist measurements to check
the fit. The same authored replay cases participate in native/Wasm parity.
[Checker ADR](adr/0002-independent-checker.md) ·
[Shaft integration tests](../crates/assur-check/tests/spin.rs) ·
[Slider-crank integration tests](../crates/assur-check/tests/slider_crank.rs) ·
[Revolute-chain integration tests](../crates/assur-check/tests/consumer_trace.rs) ·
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

For the ArriX arm, a development adapter supplies resolved attachments
and committed joint coordinates before pose evaluation. ArriX maps drag
motion to a joint angle, resolves limit expressions, selects the clamp
policy and formats the accepted angle for the document command. After
the width edit ArriX supplies refreshed geometry at the committed angles.
[ArriX adapter and replay](ROADMAP.md#assur-backed-arrix-capture)

## Planned interaction

General drag, travel limits for other joint types and general caller branch
hints remain open. [Cycle 2 acceptance](ROADMAP.md#cycle-2--drive-a-closed-mechanism)
